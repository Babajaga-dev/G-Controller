//! La GCS vera (il worker, `calib::motors`) contro il veicolo finto: prova
//! motori e calibrazione degli ESC dal comando della pagina a quello che
//! arriva agli ESC. Il test fa solo quello che fa la pagina: le richieste e il
//! segnale di vita ogni 100 ms (`Alive`). Che cosa fa la scheda quando la GCS
//! non la vede lo dicono `FakeVehicle::esc_outputs` e `motor_test_active`.
//!
//! Ogni attesa è di una condizione, con una scadenza che non conta sulla
//! durata della procedura.

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use gc_core::calc::motors::Letter;
use gc_core::calib::motors::{MotorPhase, MotorRequest, MotorView, StopReason, HOLD_TIMEOUT_S};
use gc_core::calib::{CalError, CalRequest};
use gc_core::link::{Command, Gcs, LinkState};
use gc_core::params::Download;
use gc_core::pilot::{CommandId, CommandResult, VehicleCommand};
use gc_core::sim::{bench_params, FakeVehicle};
use mavlink::dialects::ardupilotmega::{MavCmd, MavMessage};

mod common;
use common::{listening_gcs, wait_for, HELD_PAUSE, LONG_WAIT};

const MIN: u16 = 1000;
const MAX: u16 = 2000;

fn motor(gcs: &Gcs, r: MotorRequest) {
    gcs.send(Command::Calib(CalRequest::Motor(r)));
}

fn view(gcs: &Gcs) -> MotorView {
    gcs.read(|s| s.calib.motors.clone())
}

fn wait_view(gcs: &Gcs, timeout: Duration, what: &str, cond: impl Fn(&MotorView) -> bool) {
    assert!(
        wait_for(gcs, timeout, |s| cond(&s.calib.motors)),
        "{what}: {:?}, rifiuti {:?}",
        view(gcs),
        gcs.read(|s| s.calib.refusals.clone())
    );
}

/// Le uscite 1-4 dell'ultimo SERVO_OUTPUT_RAW visto dalla GCS.
fn servo4(gcs: &Gcs) -> Option<[u16; 4]> {
    gcs.read(|s| s.vehicle.servo)
        .map(|[a, b, c, d, ..]| [a, b, c, d])
}

fn wait_servo(gcs: &Gcs, what: &str, cond: impl Fn([u16; 4]) -> bool) {
    assert!(
        wait_for(gcs, LONG_WAIT, |s| s
            .vehicle
            .servo
            .is_some_and(|[a, b, c, d, ..]| cond([a, b, c, d]))),
        "{what}: {:?}",
        servo4(gcs)
    );
}

/// Aspetta che `cond` valga sul finto, con l'istante in cui lo vede.
fn wait_fake(timeout: Duration, cond: impl Fn() -> bool) -> Option<Instant> {
    let deadline = Instant::now() + timeout;
    while Instant::now() < deadline {
        if cond() {
            return Some(Instant::now());
        }
        thread::sleep(Duration::from_millis(2));
    }
    None
}

/// Quanti `MAV_CMD_DO_MOTOR_TEST` ha ricevuto il finto.
fn motor_commands(fake: &FakeVehicle) -> usize {
    fake.received()
        .iter()
        .filter(|m| matches!(m, MavMessage::COMMAND_LONG(c) if c.command == MavCmd::MAV_CMD_DO_MOTOR_TEST))
        .count()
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

/// La GCS collegata al finto del banco, scheda riconosciuta, parametri
/// scaricati, eliche tolte confermate.
fn ready() -> (Gcs, FakeVehicle) {
    ready_with(bench_params())
}

fn ready_with(params: Vec<(String, f32)>) -> (Gcs, FakeVehicle) {
    let (gcs, listen) = listening_gcs();
    let fake = FakeVehicle::with_params(listen, params);
    assert!(wait_for(&gcs, LONG_WAIT, |s| {
        s.link.state == LinkState::Connected
            && s.link.identity_confirmed
            && *s.params.state() == Download::Complete
    }));
    gcs.send(Command::Calib(CalRequest::PropsRemoved(true)));
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.calib.props_removed));
    (gcs, fake)
}

/// `ready_with`, con gli ESC spenti confermati e il segnale di vita acceso.
fn ready_for_escs(params: Vec<(String, f32)>) -> (Gcs, FakeVehicle, Alive) {
    let (gcs, fake) = ready_with(params);
    let alive = Alive::start(&gcs);
    gcs.send(Command::Calib(CalRequest::EscUnpowered(true)));
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.calib.esc_unpowered));
    (gcs, fake, alive)
}

/// Le quattro uscite al massimo, viste dalla GCS (`EscMax` con D confermata)
/// e dal finto.
fn raise_escs(gcs: &Gcs, fake: &FakeVehicle) {
    motor(gcs, MotorRequest::EscMax);
    wait_view(gcs, LONG_WAIT, "quattro uscite al massimo", |v| {
        v.phase
            == MotorPhase::EscMax {
                letter: Letter::D,
                at_max: true,
            }
    });
    assert_eq!(fake.esc_outputs()[..4], [MAX; 4]);
    assert!(fake.motor_test_active());
}

/// Dopo la fine: nessuna prova nella scheda, niente in alto agli ESC né in
/// SERVO_OUTPUT_RAW.
fn nothing_high(gcs: &Gcs, fake: &FakeVehicle) {
    assert!(!fake.motor_test_active());
    assert_eq!(fake.esc_outputs()[..4], [MIN; 4]);
    wait_servo(gcs, "uscite al minimo", |o| o == [MIN; 4]);
}

/// I `MAV_CMD_DO_MOTOR_TEST` ricevuti dal finto, persi in rete compresi:
/// lettera (`param1`) e valore (`param3`).
fn motor_list(fake: &FakeVehicle) -> Vec<(f32, f32)> {
    fake.received()
        .iter()
        .filter_map(|m| match m {
            MavMessage::COMMAND_LONG(c) if c.command == MavCmd::MAV_CMD_DO_MOTOR_TEST => {
                Some((c.param1, c.param3))
            }
            _ => None,
        })
        .collect()
}

fn hold_a() -> MotorRequest {
    MotorRequest::Hold {
        letter: Letter::A,
        throttle_pct: 10.0,
    }
}

/// La sequenza della pagina: un motore tenuto alla volta, lasciato alla risposta
/// dell'operatore; appena lo STOP è confermato parte il motore dopo, che il gate
/// d'avvio accetta (scheda disarmata, nessuna prova in corso).
#[test]
fn gcs_runs_the_motors_one_after_the_other_on_the_fake() {
    let (gcs, fake) = ready();
    let _alive = Alive::start(&gcs);
    for (letter, outputs) in [
        (Letter::A, [1100, MIN, MIN, MIN]),
        (Letter::B, [MIN, MIN, MIN, 1100]),
    ] {
        motor(
            &gcs,
            MotorRequest::Hold {
                letter,
                throttle_pct: 10.0,
            },
        );
        wait_servo(&gcs, "il motore tenuto in SERVO_OUTPUT_RAW", |o| {
            o == outputs
        });
        assert_eq!(view(&gcs).phase, MotorPhase::Hold { letter });
        motor(&gcs, MotorRequest::Release);
        wait_view(&gcs, LONG_WAIT, "STOP confermato", |v| {
            v.phase == MotorPhase::Stopped(StopReason::User) && v.disarmed_after_stop
        });
        assert!(!fake.motor_test_active());
    }
    let refusals = gcs.read(|s| s.calib.refusals.clone());
    assert!(refusals.is_empty(), "{refusals:?}");
}

#[test]
fn gcs_holds_one_motor_renews_it_and_the_stop_is_confirmed() {
    let (gcs, fake) = ready();
    let _alive = Alive::start(&gcs);
    motor(&gcs, hold_a());
    wait_servo(&gcs, "A a 1100 in SERVO_OUTPUT_RAW", |o| {
        o == [1100, MIN, MIN, MIN]
    });
    // Oltre il timeout del comando (2 s): tre rinnovi arrivati, e il motore
    // gira ancora.
    assert!(
        wait_fake(LONG_WAIT, || motor_commands(&fake) >= 4).is_some(),
        "rinnovi non arrivati"
    );
    assert!(fake.motor_test_active());
    assert_eq!(fake.esc_outputs()[0], 1100);
    assert!(matches!(view(&gcs).phase, MotorPhase::Hold { .. }));
    motor(&gcs, MotorRequest::Release);
    wait_view(&gcs, LONG_WAIT, "STOP confermato", |v| {
        v.phase == MotorPhase::Stopped(StopReason::User) && v.disarmed_after_stop
    });
    assert!(!fake.motor_test_active());
    wait_servo(&gcs, "uscite da disarmata", |o| o == [MIN; 4]);
}

#[test]
fn gcs_loses_the_link_and_the_fake_keeps_the_motor_until_its_own_timeout() {
    let (gcs, fake) = ready();
    let _alive = Alive::start(&gcs);
    motor(&gcs, hold_a());
    wait_servo(&gcs, "A a 1100", |o| o[0] == 1100);
    let dropped = Instant::now();
    fake.drop_link(Duration::from_secs(60));
    // La scheda non vede più niente e va avanti: il motore gira fino al
    // timeout dell'ultimo comando arrivato, mai oltre.
    assert!(fake.motor_test_active());
    let ended = wait_fake(LONG_WAIT, || !fake.motor_test_active()).expect("la prova non finisce");
    let ran = ended - dropped;
    assert!(
        ran <= Duration::from_secs_f32(HOLD_TIMEOUT_S) + Duration::from_millis(500),
        "{ran:?}"
    );
    // La GCS: collegamento perso, «non si sa se i motori girano».
    wait_view(&gcs, LONG_WAIT, "collegamento perso", |v| {
        v.phase == MotorPhase::Stopped(StopReason::LinkLost)
            && v.spin_unknown
            && v.remaining_after_loss.is_some()
    });
    // Il collegamento torna: la scheda riconosciuta riceve lo STOP, che a
    // riposo è una prova di durata zero; l'heartbeat disarmato lo conferma.
    fake.end_pause();
    wait_view(&gcs, LONG_WAIT, "STOP confermato al ritorno", |v| {
        !v.spin_unknown
    });
    assert!(!fake.motor_test_active());
    assert_eq!(fake.esc_outputs()[..4], [MIN; 4]);
}

#[test]
fn gcs_ends_the_motor_test_when_the_board_restarts_beyond_lost() {
    // Il riavvio vero del Pi con un motore tenuto: silenzio oltre 3 s, Lost,
    // la scheda torna con l'orologio da capo e la prova finita. Al ritorno la
    // GCS manda solo STOP (mai un rinnovo), conta il riavvio una volta quando
    // la versione dice la stessa scheda, e la prova finisce «riavviata», con
    // il dubbio chiuso dallo STOP confermato.
    let (gcs, fake) = ready();
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.vehicle.baro[0]
        .is_some_and(|b| b.at_ms >= 3000)));
    let _alive = Alive::start(&gcs);
    motor(&gcs, hold_a());
    wait_servo(&gcs, "A a 1100", |o| o[0] == 1100);
    fake.pause_heartbeat(HELD_PAUSE);
    wait_view(&gcs, LONG_WAIT, "collegamento perso", |v| {
        v.phase == MotorPhase::Stopped(StopReason::LinkLost) && v.spin_unknown
    });
    assert!(wait_fake(LONG_WAIT, || !fake.motor_test_active()).is_some());
    let before = fake.received().len();
    fake.end_pause();
    wait_view(&gcs, LONG_WAIT, "prova finita dal riavvio", |v| {
        v.phase == MotorPhase::Stopped(StopReason::BoardRestarted) && !v.spin_unknown
    });
    assert_eq!(gcs.read(|s| (s.link.reboots, s.link.board_changes)), (1, 0));
    let after: Vec<MavMessage> = fake.received().split_off(before);
    let motor_after: Vec<&MavMessage> = after
        .iter()
        .filter(|m| matches!(m, MavMessage::COMMAND_LONG(c) if c.command == MavCmd::MAV_CMD_DO_MOTOR_TEST))
        .collect();
    assert!(!motor_after.is_empty(), "nessuno STOP al ritorno");
    assert!(
        motor_after
            .iter()
            .all(|m| gc_core::calib::motors::is_stop(m)),
        "{motor_after:?}"
    );
    assert!(!fake.motor_test_active());
    fake.stop();
}

#[test]
fn gcs_disarm_does_not_stop_the_motor() {
    let (gcs, fake) = ready();
    let _alive = Alive::start(&gcs);
    motor(&gcs, hold_a());
    wait_servo(&gcs, "A a 1100", |o| o[0] == 1100);
    let id = CommandId(1);
    gcs.send(Command::Vehicle {
        id,
        cmd: VehicleCommand::Disarm,
    });
    assert!(
        wait_for(&gcs, LONG_WAIT, |s| s
            .commands
            .iter()
            .any(|r| r.id == id && r.result.is_some())),
        "disarmo senza esito"
    );
    let result = gcs.read(|s| {
        s.commands
            .iter()
            .find(|r| r.id == id)
            .and_then(|r| r.result)
    });
    assert_eq!(result, Some(CommandResult::Accepted));
    // Accettato, e il motore gira ancora: il worker lo tiene con i rinnovi.
    let after = motor_commands(&fake);
    assert!(wait_fake(LONG_WAIT, || motor_commands(&fake) > after).is_some());
    assert!(fake.motor_test_active());
    assert_eq!(fake.esc_outputs()[0], 1100);
    assert!(matches!(view(&gcs).phase, MotorPhase::Hold { .. }));
    motor(&gcs, MotorRequest::Stop);
    wait_view(&gcs, LONG_WAIT, "STOP confermato", |v| {
        v.phase == MotorPhase::Stopped(StopReason::User)
    });
}

/// La calibrazione degli ESC con la prova motori, tutta: la salita una lettera
/// alla volta, ognuna dopo aver visto la precedente al massimo, i rinnovi e la
/// discesa con lo STOP, chiesta dalla pagina.
#[test]
fn gcs_runs_the_esc_steps_on_the_fake() {
    let (gcs, fake, _alive) = ready_for_escs(bench_params());
    raise_escs(&gcs, &fake);
    // Una lettera per comando, nell'ordine (il banco: A su OUT1, B su OUT4, C
    // su OUT2, D su OUT3).
    let rise: Vec<(f32, f32)> = [1.0, 2.0, 3.0, 4.0]
        .into_iter()
        .map(|n| (n, f32::from(MAX)))
        .collect();
    assert_eq!(motor_list(&fake)[..4], rise[..]);
    // Oltre il timeout del comando (2 s): i rinnovi tengono le quattro, e
    // senza la discesa chiesta non scende niente.
    assert!(
        wait_fake(LONG_WAIT, || motor_commands(&fake) >= 7).is_some(),
        "rinnovi non arrivati"
    );
    assert_eq!(fake.esc_outputs()[..4], [MAX; 4]);
    assert!(matches!(
        view(&gcs).phase,
        MotorPhase::EscMax { at_max: true, .. }
    ));
    motor(&gcs, MotorRequest::EscDescend);
    wait_view(&gcs, LONG_WAIT, "discesa confermata", |v| {
        matches!(v.phase, MotorPhase::Stopped(_))
    });
    assert_eq!(view(&gcs).phase, MotorPhase::Stopped(StopReason::EscAtMin));
    nothing_high(&gcs, &fake);
}

/// Un comando della salita si perde in rete (quello di B): la sua uscita non
/// sale, la GCS manda lo STOP e niente resta in alto.
#[test]
fn gcs_stops_the_escs_when_an_output_does_not_rise() {
    let (gcs, fake, _alive) = ready_for_escs(bench_params());
    fake.lose_motor_commands(1, 1);
    motor(&gcs, MotorRequest::EscMax);
    wait_view(&gcs, LONG_WAIT, "salita fermata", |v| {
        matches!(v.phase, MotorPhase::Stopped(_))
    });
    assert_eq!(
        view(&gcs).phase,
        MotorPhase::Stopped(StopReason::EscNotRaised { letter: Letter::B })
    );
    nothing_high(&gcs, &fake);
    // Dopo A e B (perso) solo STOP.
    let sent = motor_list(&fake);
    assert_eq!(sent[..2], [(1.0, f32::from(MAX)), (2.0, f32::from(MAX))]);
    assert!(sent[2..].iter().all(|&(_, v)| v == 0.0), "{sent:?}");
}

/// Le prime quattro uscite di ogni cambio registrato dal finto.
fn four_history(fake: &FakeVehicle) -> Vec<[u16; 4]> {
    fake.esc_history()
        .into_iter()
        .map(|(_, [a, b, c, d, ..])| [a, b, c, d])
        .collect()
}

/// Dal primo cambio con le quattro uscite al massimo in poi, ogni cambio è
/// tutto al massimo o tutto al minimo: mai un'uscita sola al massimo con le
/// altre già al minimo (la prova che scade a pezzi).
fn never_alone_at_max(history: &[[u16; 4]]) {
    let Some(raised) = history.iter().position(|o| *o == [MAX; 4]) else {
        panic!("le quattro uscite non sono mai state al massimo: {history:?}");
    };
    for o in &history[raised..] {
        assert!(*o == [MAX; 4] || *o == [MIN; 4], "{o:?} in {history:?}");
    }
}

/// Dopo il timeout della scheda (il primo cambio a tutto minimo dopo che una
/// uscita è stata sopra il minimo) nessuna uscita torna sopra il minimo.
fn nothing_above_min_after_timeout(history: &[[u16; 4]]) {
    let high = history
        .iter()
        .position(|o| o.iter().any(|&v| v > MIN))
        .unwrap_or_else(|| panic!("nessuna uscita è salita: {history:?}"));
    let ended = history[high..]
        .iter()
        .position(|o| *o == [MIN; 4])
        .map(|i| high + i)
        .unwrap_or_else(|| panic!("la scheda non ha chiuso la prova: {history:?}"));
    for o in &history[ended..] {
        assert_eq!(
            *o, [MIN; 4],
            "uscita sopra il minimo dopo il timeout: {history:?}"
        );
    }
}

/// Due rinnovi persi in rete (rinnovi ogni 0,5 s): l'ultimo ACK ha più di 1,2 s
/// prima del terzo rinnovo, la GCS non rinnova e manda lo STOP con `AckNotSeen`,
/// prima che la scheda (timeout 2 s) scada da sola. Le quattro uscite scendono
/// tutte insieme per lo STOP e nessuna torna in alto.
#[test]
fn gcs_stops_the_escs_with_two_lost_renewals_before_the_board_times_out() {
    let (gcs, fake, _alive) = ready_for_escs(bench_params());
    fake.lose_motor_commands(4, 2);
    raise_escs(&gcs, &fake);
    wait_view(&gcs, LONG_WAIT, "salita chiusa", |v| {
        matches!(v.phase, MotorPhase::Stopped(_))
    });
    assert_eq!(
        view(&gcs).phase,
        MotorPhase::Stopped(StopReason::AckNotSeen)
    );
    // Quattro di salita, due rinnovi persi (la GCS li ha mandati), poi solo STOP
    // (valore 0): nessun rinnovo oltre i persi.
    wait_servo(&gcs, "uscite al minimo", |o| o == [MIN; 4]);
    nothing_high(&gcs, &fake);
    let sent = motor_list(&fake);
    assert!(sent.len() > 6, "{sent:?}");
    assert!(sent[6..].iter().all(|&(_, v)| v == 0.0), "{sent:?}");
    let history = four_history(&fake);
    nothing_above_min_after_timeout(&history);
    never_alone_at_max(&history);
}

/// Un solo rinnovo perso con gli ESC al massimo (il difetto di prima: la
/// prova scadeva a pezzi e un'uscita restava sola al massimo): la prova va
/// avanti, le uscite restano tutte al massimo e mai una resta sola.
#[test]
fn gcs_keeps_the_four_escs_together_with_one_lost_renewal() {
    let (gcs, fake, _alive) = ready_for_escs(bench_params());
    fake.lose_motor_commands(4, 1);
    raise_escs(&gcs, &fake);
    assert!(
        wait_fake(LONG_WAIT, || motor_commands(&fake) >= 7).is_some(),
        "rinnovi non arrivati: {:?}",
        motor_list(&fake)
    );
    assert!(fake.motor_test_active());
    assert_eq!(fake.esc_outputs()[..4], [MAX; 4]);
    assert!(matches!(
        view(&gcs).phase,
        MotorPhase::EscMax { at_max: true, .. }
    ));
    never_alone_at_max(&four_history(&fake));
    motor(&gcs, MotorRequest::Stop);
    wait_view(&gcs, LONG_WAIT, "STOP confermato", |v| {
        v.phase == MotorPhase::Stopped(StopReason::User)
    });
    nothing_high(&gcs, &fake);
    never_alone_at_max(&four_history(&fake));
}

/// Rinnovi persi in rete senza ACK per oltre 1,2 s: la GCS si ferma da sola con
/// `AckNotSeen` prima del timeout della scheda (2 s) e da quel momento nessuna
/// uscita torna sopra il minimo. Il timeout della scheda come motivo (`BoardTimedOut`)
/// non si produce più di fine a fine (gli ACK mancano già prima che scada): è
/// provato dalla macchina a stati del task 18.
#[test]
fn gcs_stops_the_escs_when_lost_renewals_leave_no_fresh_ack() {
    let (gcs, fake, _alive) = ready_for_escs(bench_params());
    fake.lose_motor_commands(4, 4);
    raise_escs(&gcs, &fake);
    wait_view(&gcs, LONG_WAIT, "salita chiusa", |v| {
        matches!(v.phase, MotorPhase::Stopped(_))
    });
    assert_eq!(
        view(&gcs).phase,
        MotorPhase::Stopped(StopReason::AckNotSeen)
    );
    nothing_high(&gcs, &fake);
    let history = four_history(&fake);
    nothing_above_min_after_timeout(&history);
    never_alone_at_max(&history);
}

/// Lo stesso con un motore tenuto: i rinnovi persi tolgono gli ACK freschi e la
/// GCS si ferma con `AckNotSeen`.
#[test]
fn gcs_stops_a_held_motor_when_lost_renewals_leave_no_fresh_ack() {
    let (gcs, fake) = ready();
    let _alive = Alive::start(&gcs);
    fake.lose_motor_commands(1, 4);
    motor(&gcs, hold_a());
    wait_view(&gcs, LONG_WAIT, "prova chiusa", |v| {
        matches!(v.phase, MotorPhase::Stopped(_))
    });
    assert_eq!(
        view(&gcs).phase,
        MotorPhase::Stopped(StopReason::AckNotSeen)
    );
    assert!(!fake.motor_test_active());
    wait_servo(&gcs, "uscite al minimo", |o| o == [MIN; 4]);
    nothing_above_min_after_timeout(&four_history(&fake));
}

/// Con `MOT_SAFE_DISARM` 1 lo STOP lascerebbe gli ESC senza impulsi invece che
/// al minimo: l'avvio è rifiutato e alla scheda non arriva niente.
#[test]
fn gcs_refuses_the_escs_with_mot_safe_disarm_set() {
    let mut params = bench_params();
    for (name, value) in &mut params {
        if name == "MOT_SAFE_DISARM" {
            *value = 1.0;
        }
    }
    let (gcs, fake, _alive) = ready_for_escs(params);
    let before = gcs.read(|s| s.calib.refusals.len());
    motor(&gcs, MotorRequest::EscMax);
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.calib.refusals.len() > before));
    assert_eq!(
        gcs.read(|s| s.calib.refusals.back().map(|r| r.error.clone())),
        Some(CalError::EscSafeDisarm)
    );
    assert!(!matches!(view(&gcs).phase, MotorPhase::EscMax { .. }));
    assert_eq!(motor_commands(&fake), 0);
    assert!(!fake.motor_test_active());
}

/// `ESC_CALIBRATION` 3 e il riavvio: la scheda entra nel ciclo bloccante e,
/// come master, non ne esce da sola (`set_esc_blind(None)`). La GCS resta
/// senza collegamento anche con gli ESC già al massimo, oltre un riavvio
/// normale; dopo lo spegnimento (la pausa finita dal test) la scheda torna
/// con il parametro a 0.
#[test]
fn gcs_reboots_into_the_esc_auto_calibration_on_the_fake() {
    let (gcs, fake) = ready();
    fake.set_esc_blind(None);
    gcs.send(Command::SetParam {
        name: "ESC_CALIBRATION".into(),
        value: 3.0,
    });
    assert!(wait_for(&gcs, LONG_WAIT, |s| s
        .params
        .get("ESC_CALIBRATION")
        .is_some_and(|p| p.value == 3.0)));
    gcs.send(Command::Calib(CalRequest::Reboot));
    // La scheda cieca: la GCS perde il collegamento, gli ESC vedono il
    // massimo, e la scheda non torna.
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.link.state == LinkState::Lost));
    assert!(wait_fake(LONG_WAIT, || fake.esc_outputs()[..4] == [MAX; 4]).is_some());
    assert!(fake.paused());
    assert!(gcs.read(|s| s.link.state == LinkState::Lost && !s.calib.reboot.back));
    fake.end_pause();
    assert!(
        wait_for(&gcs, LONG_WAIT, |s| s.calib.reboot.back),
        "la scheda non torna: {:?}",
        gcs.read(|s| s.calib.reboot.clone())
    );
    assert!(wait_for(&gcs, LONG_WAIT, |s| {
        *s.params.state() == Download::Complete
            && s.params
                .get("ESC_CALIBRATION")
                .is_some_and(|p| p.value == 0.0)
    }));
}
