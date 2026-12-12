//! Prova motori e calibrazione degli ESC nel worker, con la scheda scritta
//! dal test (`ScriptedBoard`) che serve i parametri del banco: controlli
//! prima di ogni avvio, seguiti permessi con la scheda armata dalla prova,
//! STOP a riposo, collegamento perso, «Scollega», blocco reciproco con le
//! altre calibrazioni, scritture rifiutate, uscite degli ESC lette solo da
//! SERVO_OUTPUT_RAW con `port` 0.
//!
//! Nessuna attesa conta sul tempo per dimostrare qualcosa: si aspetta un
//! evento entro `LONG_WAIT`, e che un comando non sia partito lo dice il
//! registro degli invii, già completo quando il worker pubblica il suo esito
//! o manda un messaggio dopo. I tempi esatti (rinnovi, STOP ogni 300 ms,
//! segnale di vita, rampa, discesa degli ESC) li provano i test di
//! `calib::motors` con istanti virtuali. La pagina manda un segnale di vita a
//! ogni frame: qui lo fa `Alive`, ogni 100 ms.

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread::{self, JoinHandle};
use std::time::Duration;

use gc_core::calc::motors::Letter;
use gc_core::calib::mag::MagRequest;
use gc_core::calib::motors::{MotorPhase, MotorRequest, MotorView, StopReason};
use gc_core::calib::{CalError, CalRequest, Flow};
use gc_core::link::{Command, Gcs, LinkState};
use gc_core::params::{Download, WriteError};
use gc_core::sim::bench_params;
use mavlink::dialects::ardupilotmega::{MavCmd, MavMessage, MavResult, SERVO_OUTPUT_RAW_DATA};

mod common;
use common::board::{scripted_gcs, ScriptedBoard};
use common::{wait_for, LONG_WAIT};

const MOTOR_TEST: MavCmd = MavCmd::MAV_CMD_DO_MOTOR_TEST;
const STOP: [f32; 7] = [1.0, 0.0, 0.0, 0.0, 1.0, 1.0, 0.0];

fn motor(gcs: &Gcs, r: MotorRequest) {
    gcs.send(Command::Calib(CalRequest::Motor(r)));
}

fn view(gcs: &Gcs) -> MotorView {
    gcs.read(|s| s.calib.motors.clone())
}

fn wait_view(gcs: &Gcs, what: &str, cond: impl Fn(&MotorView) -> bool) {
    assert!(
        wait_for(gcs, LONG_WAIT, |s| cond(&s.calib.motors)),
        "{what}: {:?}",
        view(gcs)
    );
}

fn refusals(gcs: &Gcs) -> Vec<CalError> {
    gcs.read(|s| s.calib.refusals.iter().map(|r| r.error.clone()).collect())
}

/// Il rifiuto numero `n` (da 0), entro `LONG_WAIT`.
fn refusal(gcs: &Gcs, n: usize) -> CalError {
    assert!(
        wait_for(gcs, LONG_WAIT, |s| s.calib.refusals.len() > n),
        "nessun rifiuto numero {n}"
    );
    refusals(gcs)[n].clone()
}

/// I parametri dei `MAV_CMD_DO_MOTOR_TEST` mandati finora.
fn tests(board: &ScriptedBoard) -> Vec<[f32; 7]> {
    board
        .commands(MOTOR_TEST)
        .iter()
        .map(|c| {
            [
                c.param1, c.param2, c.param3, c.param4, c.param5, c.param6, c.param7,
            ]
        })
        .collect()
}

fn is_test(m: &MavMessage, params: Option<[f32; 7]>) -> bool {
    matches!(m, MavMessage::COMMAND_LONG(c)
        if c.command == MOTOR_TEST
            && params.is_none_or(|p| p == [c.param1, c.param2, c.param3, c.param4, c.param5, c.param6, c.param7]))
}

/// Il prossimo STOP mandato dal worker, entro `LONG_WAIT`.
fn next_stop(board: &ScriptedBoard) {
    assert!(
        board
            .expect(LONG_WAIT, |m| is_test(m, Some(STOP)))
            .is_some(),
        "nessuno STOP"
    );
}

/// La GCS collegata alla scheda del banco, con tutti i parametri scaricati.
fn bench_gcs() -> (Gcs, ScriptedBoard) {
    let (gcs, board) = scripted_gcs();
    board.serve_params(bench_params());
    gcs.send(Command::RequestParams);
    assert!(
        wait_for(&gcs, LONG_WAIT, |s| *s.params.state() == Download::Complete),
        "parametri non scaricati"
    );
    (gcs, board)
}

/// `bench_gcs` con le eliche tolte confermate.
fn props_confirmed() -> (Gcs, ScriptedBoard) {
    let (gcs, board) = bench_gcs();
    gcs.send(Command::Calib(CalRequest::PropsRemoved(true)));
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.calib.props_removed));
    (gcs, board)
}

/// La conferma «ESC spenti», voluta da EscMax.
fn escs_off(gcs: &Gcs) {
    gcs.send(Command::Calib(CalRequest::EscUnpowered(true)));
    assert!(wait_for(gcs, LONG_WAIT, |s| s.calib.esc_unpowered));
}

fn arm(gcs: &Gcs, board: &ScriptedBoard, on: bool) {
    board.set_armed(on);
    assert!(wait_for(gcs, LONG_WAIT, |s| s.vehicle.armed == on));
}

/// Il segnale di vita della pagina, ogni 100 ms finché non cade.
struct Alive {
    on: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}

impl Alive {
    fn start(gcs: &Gcs) -> Alive {
        let on = Arc::new(AtomicBool::new(true));
        let flag = on.clone();
        let gcs = gcs.clone();
        let thread = thread::spawn(move || {
            while flag.load(Ordering::Relaxed) {
                motor(&gcs, MotorRequest::KeepAlive);
                thread::sleep(Duration::from_millis(100));
            }
        });
        Alive {
            on,
            thread: Some(thread),
        }
    }
}

impl Drop for Alive {
    fn drop(&mut self) {
        self.on.store(false, Ordering::Relaxed);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

/// Le uscite 1-4 del banco con B (OUT4) tenuto al 10 %: 1100 µs.
const B_AT_10: [u16; 4] = [1000, 1000, 1000, 1100];

/// `body` con la scheda che manda ogni 100 ms SERVO_OUTPUT_RAW (`port` 0)
/// con le uscite 1-4 a `out`: i rinnovi vogliono le uscite viste dopo il
/// comando precedente.
fn with_outputs<R>(board: &ScriptedBoard, out: [u16; 4], body: impl FnOnce() -> R) -> R {
    let on = AtomicBool::new(true);
    thread::scope(|s| {
        s.spawn(|| {
            while on.load(Ordering::Relaxed) {
                board.send(MavMessage::SERVO_OUTPUT_RAW(SERVO_OUTPUT_RAW_DATA {
                    servo1_raw: out[0],
                    servo2_raw: out[1],
                    servo3_raw: out[2],
                    servo4_raw: out[3],
                    ..SERVO_OUTPUT_RAW_DATA::DEFAULT
                }));
                thread::sleep(Duration::from_millis(100));
            }
        });
        // Il filo si ferma anche se `body` va in panico.
        let _off = Off(&on);
        body()
    })
}

/// Spegne il flag quando cade.
struct Off<'a>(&'a AtomicBool);

impl Drop for Off<'_> {
    fn drop(&mut self) {
        self.0.store(false, Ordering::Relaxed);
    }
}

fn hold_b() -> MotorRequest {
    MotorRequest::Hold {
        letter: Letter::B,
        throttle_pct: 10.0,
    }
}

#[test]
fn start_refused_without_props_or_when_armed() {
    let (gcs, board) = bench_gcs();
    motor(&gcs, hold_b());
    assert_eq!(refusal(&gcs, 0), CalError::PropsNotConfirmed);
    gcs.send(Command::Calib(CalRequest::PropsRemoved(true)));
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.calib.props_removed));
    arm(&gcs, &board, true);
    for (n, r) in [
        hold_b(),
        MotorRequest::EscMax,
        MotorRequest::Ramp { letter: Letter::A },
    ]
    .into_iter()
    .enumerate()
    {
        motor(&gcs, r);
        assert_eq!(refusal(&gcs, n + 1), CalError::Armed);
    }
    assert!(
        tests(&board).is_empty(),
        "comando partito: {:?}",
        tests(&board)
    );
    assert_eq!(view(&gcs).phase, MotorPhase::Idle);
}

#[test]
fn continuation_allowed_while_armed_by_the_test() {
    let (gcs, board) = props_confirmed();
    let _alive = Alive::start(&gcs);
    motor(&gcs, hold_b());
    assert!(board
        .expect(LONG_WAIT, |m| is_test(
            m,
            Some([2.0, 0.0, 10.0, 2.0, 1.0, 1.0, 0.0])
        ))
        .is_some());
    // La prova arma la scheda.
    arm(&gcs, &board, true);
    motor(&gcs, MotorRequest::KeepAlive);
    motor(&gcs, MotorRequest::Stop);
    next_stop(&board);
    assert!(refusals(&gcs).is_empty(), "{:?}", refusals(&gcs));
    arm(&gcs, &board, false);
    // Lo STOP può partire anche dal rinnovo, che qui non vede l'uscita di B:
    // conta che nessun seguito sia rifiutato e che lo STOP sia confermato.
    wait_view(&gcs, "STOP confermato", |v| {
        matches!(v.phase, MotorPhase::Stopped(_)) && v.disarmed_after_stop
    });
}

#[test]
fn stop_from_idle_only_when_armed() {
    let (gcs, board) = bench_gcs();
    // A riposo e disarmata: niente. La conferma delle eliche dopo dice che
    // il worker ha già trattato lo STOP.
    motor(&gcs, MotorRequest::Stop);
    gcs.send(Command::Calib(CalRequest::PropsRemoved(true)));
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.calib.props_removed));
    assert!(tests(&board).is_empty(), "STOP partito a riposo");
    assert_eq!(view(&gcs).phase, MotorPhase::Idle);
    // Armata da altro: lo STOP parte, rimandato finché la scheda non si dice
    // disarmata.
    arm(&gcs, &board, true);
    motor(&gcs, MotorRequest::Stop);
    next_stop(&board);
    next_stop(&board);
    assert!(tests(&board).iter().all(|p| *p == STOP));
    assert!(refusals(&gcs).is_empty(), "{:?}", refusals(&gcs));
    arm(&gcs, &board, false);
    wait_view(&gcs, "STOP confermato", |v| {
        v.phase == MotorPhase::Stopped(StopReason::User) && v.disarmed_after_stop
    });
}

/// Punto di attenzione 1: il collegamento cade durante un motore tenuto.
#[test]
fn lost_link_stops_renewals() {
    let (gcs, board) = props_confirmed();
    let alive = Alive::start(&gcs);
    motor(&gcs, hold_b());
    assert!(board
        .expect(LONG_WAIT, |m| is_test(
            m,
            Some([2.0, 0.0, 10.0, 2.0, 1.0, 1.0, 0.0])
        ))
        .is_some());
    arm(&gcs, &board, true);
    board.pause_heartbeat(Duration::from_millis(3500));
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.link.state == LinkState::Lost));
    let at_loss = board.commands(MOTOR_TEST).len();
    wait_view(&gcs, "fase dopo Lost", |v| {
        v.phase == MotorPhase::Stopped(StopReason::LinkLost)
            && v.spin_unknown
            && v.remaining_after_loss.is_some_and(|r| r <= 3.0)
    });
    // Le procedure restano bloccate finché non si sa se i motori girano.
    assert_eq!(gcs.read(|s| s.calib.busy()), Some(Flow::Motors));
    // Già prima di Lost l'heartbeat vecchio ferma i rinnovi (STOP rimandati,
    // ancora in coda). Finita la pausa la scheda torna, armata: le arriva lo
    // STOP. Dalla perdita in poi nessun rinnovo, solo STOP.
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.link.state == LinkState::Connected));
    while tests(&board).len() <= at_loss {
        next_stop(&board);
    }
    drop(alive);
    let after: Vec<[f32; 7]> = tests(&board).split_off(at_loss);
    assert!(
        !after.is_empty() && after.iter().all(|p| *p == STOP),
        "dopo Lost solo STOP: {after:?}"
    );
    arm(&gcs, &board, false);
    wait_view(&gcs, "motori fermi", |v| {
        v.phase == MotorPhase::Stopped(StopReason::LinkLost) && !v.spin_unknown
    });
    assert_eq!(gcs.read(|s| s.calib.busy()), None);
}

#[test]
fn disconnect_during_motor_phase_sends_stop_first() {
    let (gcs, board) = props_confirmed();
    let _alive = Alive::start(&gcs);
    escs_off(&gcs);
    motor(&gcs, MotorRequest::EscMax);
    let max = [1.0, 1.0, 2000.0, 2.0, 1.0, 1.0, 0.0];
    assert!(board.expect(LONG_WAIT, |m| is_test(m, Some(max))).is_some());
    gcs.send(Command::Disconnect);
    next_stop(&board);
    wait_view(&gcs, "chiusura", |v| {
        v.phase == MotorPhase::Stopped(StopReason::LinkReset)
    });
    // L'ultimo comando della prova è lo STOP.
    assert_eq!(tests(&board).last(), Some(&STOP));
}

#[test]
fn esc_outputs_come_from_port_zero_only() {
    let (gcs, board) = props_confirmed();
    let _alive = Alive::start(&gcs);
    escs_off(&gcs);
    motor(&gcs, MotorRequest::EscMax);
    let max = |seq: u8| [f32::from(seq), 1.0, 2000.0, 2.0, 1.0, 1.0, 0.0];
    assert!(board
        .expect(LONG_WAIT, |m| is_test(m, Some(max(1))))
        .is_some());
    let raw = |port: u8, v: u16| {
        MavMessage::SERVO_OUTPUT_RAW(SERVO_OUTPUT_RAW_DATA {
            port,
            servo1_raw: v,
            servo2_raw: v,
            servo3_raw: v,
            servo4_raw: v,
            ..SERVO_OUTPUT_RAW_DATA::DEFAULT
        })
    };
    // Le uscite 17-32 al massimo non contano.
    board.send(raw(1, 2000));
    board.send(raw(0, 1000));
    assert!(wait_for(&gcs, LONG_WAIT, |s| s
        .vehicle
        .servo
        .is_some_and(|o| o[0] == 1000)));
    // La discesa solo con le quattro uscite viste al massimo.
    motor(&gcs, MotorRequest::EscDescend);
    assert_eq!(refusal(&gcs, 0), CalError::NotActive);
    // Una lettera alla volta: la dopo parte quando la lettura arrivata dopo
    // il comando mostra al massimo quella prima.
    for seq in 2..=4u8 {
        board.send(raw(0, 2000));
        assert!(board
            .expect(LONG_WAIT, |m| is_test(m, Some(max(seq))))
            .is_some());
    }
    // Le quattro al massimo, lette di continuo: i rinnovi di D.
    with_outputs(&board, [2000; 4], || {
        wait_view(&gcs, "uscite al massimo", |v| {
            matches!(v.phase, MotorPhase::EscMax { at_max: true, .. })
        });
        // La discesa è lo STOP; finisce con le quattro uscite viste al
        // minimo e la conferma della scheda (heartbeat disarmato).
        motor(&gcs, MotorRequest::EscDescend);
        next_stop(&board);
    });
    board.send(raw(0, 1000));
    wait_view(&gcs, "ESC al minimo", |v| {
        v.phase == MotorPhase::Stopped(StopReason::EscAtMin)
    });
}

#[test]
fn motors_and_other_calibrations_block_each_other() {
    let (gcs, board) = props_confirmed();
    let _alive = Alive::start(&gcs);
    with_outputs(&board, B_AT_10, || {
        motor(&gcs, hold_b());
        assert!(board.expect(LONG_WAIT, |m| is_test(m, None)).is_some());
        // Con i motori in corso: niente bussola, niente scritture.
        gcs.send(Command::Calib(CalRequest::Mag(MagRequest::Start {
            mask: 1,
        })));
        assert_eq!(refusal(&gcs, 0), CalError::Busy(Flow::Motors));
        gcs.send(Command::SetParam {
            name: "MOT_PWM_MIN".to_string(),
            value: 1100.0,
        });
        assert!(
            wait_for(&gcs, LONG_WAIT, |s| s.write_log.iter().any(|(n, r)| n
                == "MOT_PWM_MIN"
                && *r == Err(WriteError::CalibrationRunning))),
            "scrittura non rifiutata"
        );
        motor(&gcs, MotorRequest::Release);
        next_stop(&board);
    });
    // Fino alla conferma dello STOP la prova è in corso.
    assert_eq!(gcs.read(|s| s.calib.busy()), Some(Flow::Motors));
    board.ack(MOTOR_TEST, MavResult::MAV_RESULT_FAILED);
    wait_view(&gcs, "STOP confermato", |v| {
        v.phase == MotorPhase::Stopped(StopReason::User)
    });
    // Con la bussola in corso, niente motori.
    gcs.send(Command::Calib(CalRequest::Mag(MagRequest::Start {
        mask: 1,
    })));
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.calib.busy() == Some(Flow::Mag)));
    let before = tests(&board).len();
    motor(&gcs, MotorRequest::EscMax);
    assert_eq!(refusal(&gcs, 1), CalError::Busy(Flow::Mag));
    assert_eq!(tests(&board).len(), before);
}
