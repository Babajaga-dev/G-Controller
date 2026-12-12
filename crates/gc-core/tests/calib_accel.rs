//! Accelerometri nel worker, con la scheda scritta dal test
//! (`ScriptedBoard`): controlli prima di ogni comando, richieste ed eco,
//! conferma automatica, collegamento perso, riavvio.
//!
//! Nessuna attesa conta sul tempo per dimostrare qualcosa: si aspetta un
//! evento entro `LONG_WAIT`, e che un comando non sia partito lo dice il
//! registro degli invii, già completo quando il worker pubblica il suo esito.
//! I tempi esatti (35 s, 1,5 s, 5 s, 500 ms) li provano i test di
//! `calib::accel` con istanti virtuali.

use std::thread;
use std::time::{Duration, Instant};

use gc_core::calc::pose::AccelPose;
use gc_core::calib::accel::{AccelOutcome, AccelPhase, AccelRequest, AccelView, InterruptCause};
use gc_core::calib::{CalError, CalRequest};
use gc_core::link::{Command, Gcs, LinkState, Shared};
use mavlink::dialects::ardupilotmega::{MavCmd, MavMessage, MavResult, ATTITUDE_DATA};

mod common;
use common::board::{scripted_gcs, ScriptedBoard};
use common::{wait_for, HELD_PAUSE, LONG_WAIT};

const PREFLIGHT: MavCmd = MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION;
const POS: MavCmd = MavCmd::MAV_CMD_ACCELCAL_VEHICLE_POS;
const LEVEL: [i16; 3] = [0, 0, -1000];

fn accel(gcs: &Gcs, r: AccelRequest) {
    gcs.send(Command::Calib(CalRequest::Accel(r)));
}

/// `f` sulla prima lettura dello stato condiviso in cui dà un valore, entro
/// `LONG_WAIT`.
fn first_read<T>(gcs: &Gcs, f: impl Fn(&Shared) -> Option<T>) -> Option<T> {
    let deadline = Instant::now() + LONG_WAIT;
    loop {
        if let Some(v) = gcs.read(&f) {
            return Some(v);
        }
        if Instant::now() >= deadline {
            return None;
        }
        thread::sleep(Duration::from_millis(5));
    }
}

fn refusals(gcs: &Gcs) -> usize {
    gcs.read(|s| s.calib.refusals.len())
}

/// Il rifiuto numero `n` (da 0), appena pubblicato.
fn refusal(gcs: &Gcs, n: usize) -> CalError {
    first_read(gcs, |s| s.calib.refusals.get(n).map(|r| r.error.clone()))
        .unwrap_or_else(|| panic!("nessun rifiuto numero {n}"))
}

fn view(gcs: &Gcs) -> AccelView {
    gcs.read(|s| s.calib.accel.clone())
}

fn wait_view(gcs: &Gcs, what: &str, cond: impl Fn(&AccelView) -> bool) {
    assert!(
        wait_for(gcs, LONG_WAIT, |s| cond(&s.calib.accel)),
        "{what}: {:?}",
        view(gcs)
    );
}

fn is_pose(v: &AccelView, pose: AccelPose) -> bool {
    matches!(v.phase, AccelPhase::Pose { pose: p, .. } if p == pose)
}

fn ready(v: &AccelView) -> bool {
    v.verdict.as_ref().is_some_and(|v| v.ready)
}

fn is_command(m: &MavMessage, cmd: MavCmd) -> bool {
    matches!(m, MavMessage::COMMAND_LONG(c) if c.command == cmd)
}

/// La GCS collegata alla scheda del test, con le eliche tolte confermate.
fn props_confirmed() -> (Gcs, ScriptedBoard) {
    let (gcs, board) = scripted_gcs();
    gcs.send(Command::Calib(CalRequest::PropsRemoved(true)));
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.calib.props_removed));
    (gcs, board)
}

/// Avvio, ACK ACCEPTED e richiesta ripetuta della posa in piano: la GCS in
/// `Pose { Level }`.
fn in_level_pose() -> (Gcs, ScriptedBoard) {
    let (gcs, board) = props_confirmed();
    accel(&gcs, AccelRequest::Start);
    assert!(board
        .expect(LONG_WAIT, |m| is_command(m, PREFLIGHT))
        .is_some());
    board.ack(PREFLIGHT, MavResult::MAV_RESULT_ACCEPTED);
    wait_view(&gcs, "in attesa della prima posa", |v| {
        v.phase == AccelPhase::WaitingFirstPose
    });
    board.repeat_request(Some(1.0));
    wait_view(&gcs, "posa in piano", |v| is_pose(v, AccelPose::Level));
    (gcs, board)
}

/// Conferma `pose` finché parte l'eco. Il verdetto si giudica adesso, con
/// dati arrivati negli ultimi 500 ms: se il carico ha fermato il flusso delle
/// IMU della scheda, la conferma è rifiutata (`PoseNotVerified`) e si riprova
/// quando la posa è di nuovo pronta. Ogni altro rifiuto è un errore. Torna
/// l'eco arrivato alla scheda.
fn confirm_until_echo(gcs: &Gcs, board: &ScriptedBoard, pose: AccelPose) -> MavMessage {
    let deadline = Instant::now() + LONG_WAIT;
    loop {
        wait_view(gcs, "posa pronta", ready);
        let before = refusals(gcs);
        accel(gcs, AccelRequest::Confirm(pose));
        let outcome = first_read(gcs, |s| {
            if let Some(r) = s.calib.refusals.get(before) {
                return Some(Err(r.error.clone()));
            }
            let echoed = matches!(s.calib.accel.phase,
                AccelPhase::Pose { pose: p, echoed_at: Some(_), .. } if p == pose);
            echoed.then_some(Ok(()))
        });
        match outcome {
            Some(Ok(())) => break,
            Some(Err(CalError::PoseNotVerified)) if Instant::now() < deadline => {}
            other => panic!("conferma di {pose:?}: {other:?}"),
        }
    }
    board
        .expect(LONG_WAIT, |m| is_command(m, POS))
        .expect("l'eco non arriva alla scheda")
}

#[test]
fn start_needs_props_and_disarm() {
    let (gcs, board) = scripted_gcs();
    accel(&gcs, AccelRequest::Start);
    assert_eq!(refusal(&gcs, 0), CalError::PropsNotConfirmed);
    board.set_armed(true);
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.vehicle.armed));
    gcs.send(Command::Calib(CalRequest::PropsRemoved(true)));
    accel(&gcs, AccelRequest::Start);
    assert_eq!(refusal(&gcs, 1), CalError::Armed);
    // Il livello e i giroscopi passano dagli stessi controlli.
    accel(&gcs, AccelRequest::StartGyro);
    assert_eq!(refusal(&gcs, 2), CalError::Armed);
    // I rifiuti sono pubblicati dopo i tentativi: nessun 241 è partito.
    assert!(board.commands(PREFLIGHT).is_empty());
    assert_eq!(view(&gcs).phase, AccelPhase::Idle);
}

#[test]
fn start_sends_preflight_calibration_once() {
    let (gcs, board) = props_confirmed();
    accel(&gcs, AccelRequest::Start);
    let Some(MavMessage::COMMAND_LONG(c)) = board.expect(LONG_WAIT, |m| is_command(m, PREFLIGHT))
    else {
        panic!("l'avvio non arriva alla scheda")
    };
    assert_eq!(c.param5, 1.0);
    assert_eq!(c.param1, 0.0);
    assert_eq!((c.target_system, c.target_component), (1, 1));
    wait_view(&gcs, "in attesa dell'ACK", |v| {
        matches!(v.phase, AccelPhase::Starting { .. })
    });
    // Un secondo avvio mentre si aspetta l'ACK è rifiutato.
    accel(&gcs, AccelRequest::Start);
    assert_eq!(
        refusal(&gcs, 0),
        CalError::Busy(gc_core::calib::Flow::Accel)
    );
    // Nessun secondo invio mentre il worker aspetta l'ACK: contati dopo
    // quattro suoi heartbeat partiti dopo il rifiuto, uno al secondo, cioè
    // dopo almeno 3 s di suoi giri con qualunque carico. Gli invii del worker
    // si registrano nell'ordine in cui escono.
    let beats = board.gcs_heartbeats();
    assert!(
        wait_for(&gcs, LONG_WAIT, |_| board.gcs_heartbeats() >= beats + 4),
        "gli heartbeat della GCS non partono"
    );
    assert_eq!(board.commands(PREFLIGHT).len(), 1);
}

#[test]
fn session_follows_requests_and_echoes() {
    let (gcs, board) = in_level_pose();
    board.feed_imu(Some(LEVEL));
    accel(&gcs, AccelRequest::SetLevelChecked(true));
    wait_view(&gcs, "posa in piano pronta", ready);
    let MavMessage::COMMAND_LONG(echo) = confirm_until_echo(&gcs, &board, AccelPose::Level) else {
        unreachable!()
    };
    assert_eq!(echo.param1, 1.0);
    assert_eq!((echo.target_system, echo.target_component), (1, 1));
    let before = refusals(&gcs);
    accel(&gcs, AccelRequest::Confirm(AccelPose::Level));
    assert_eq!(refusal(&gcs, before), CalError::AlreadyConfirmed);
    assert_eq!(board.commands(POS).len(), 1);
    // L'ACK dell'eco: la scheda campiona. Poi chiede la posa dopo: la prima
    // è fatta.
    board.ack(POS, MavResult::MAV_RESULT_ACCEPTED);
    wait_view(&gcs, "campionamento", |v| {
        matches!(v.phase, AccelPhase::Pose { sampling: true, .. })
    });
    board.repeat_request(Some(2.0));
    wait_view(&gcs, "fianco sinistro", |v| {
        is_pose(v, AccelPose::LeftDown) && v.done == [AccelPose::Level]
    });
    board.repeat_request(Some(16_777_215.0));
    wait_view(&gcs, "fine", |v| {
        v.phase == AccelPhase::Finished(AccelOutcome::Success)
    });
    assert_eq!(gcs.read(|s| s.calib.busy()), None);
}

#[test]
fn confirm_refused_until_pose_verified() {
    let (gcs, board) = in_level_pose();
    accel(&gcs, AccelRequest::SetLevelChecked(true));
    // Il drone è sul fianco sinistro, fermo: solo la posa è sbagliata.
    board.feed_imu(Some([0, 1000, 0]));
    wait_view(&gcs, "permanenza", |v| {
        v.verdict
            .as_ref()
            .is_some_and(|v| v.imu.iter().all(|c| c.still_ok && !c.angle_ok))
    });
    accel(&gcs, AccelRequest::Confirm(AccelPose::Level));
    assert_eq!(refusal(&gcs, 0), CalError::PoseNotVerified);
    assert!(board.commands(POS).is_empty());
    // La posa che la scheda non chiede: rifiutata prima del verdetto.
    accel(&gcs, AccelRequest::Confirm(AccelPose::LeftDown));
    assert_eq!(
        refusal(&gcs, 1),
        CalError::WrongPose {
            requested: Some(AccelPose::Level),
            got: AccelPose::LeftDown
        }
    );
    assert!(board.commands(POS).is_empty());
}

#[test]
fn auto_confirm_echoes_when_ready() {
    let (gcs, board) = in_level_pose();
    accel(&gcs, AccelRequest::SetLevelChecked(true));
    accel(&gcs, AccelRequest::SetAutoConfirm(true));
    board.feed_imu(Some(LEVEL));
    let Some(MavMessage::COMMAND_LONG(echo)) = board.expect(LONG_WAIT, |m| is_command(m, POS))
    else {
        panic!("nessun eco automatico")
    };
    assert_eq!(echo.param1, 1.0);
    assert_eq!((echo.target_system, echo.target_component), (1, 1));
    wait_view(&gcs, "eco", |v| {
        matches!(
            v.phase,
            AccelPhase::Pose {
                echoed_at: Some(_),
                ..
            }
        ) && v.auto_confirm
    });
    assert_eq!(refusals(&gcs), 0);
}

#[test]
fn auto_confirm_waits_for_the_spirit_level() {
    let (gcs, board) = in_level_pose();
    accel(&gcs, AccelRequest::SetAutoConfirm(true));
    board.feed_imu(Some(LEVEL));
    // Tutto il resto è pronto: manca solo la livella.
    wait_view(&gcs, "permanenza", |v| {
        v.verdict.as_ref().is_some_and(|v| {
            v.streams_ok && v.imu.iter().all(|c| c.still_ok && c.angle_ok) && !v.ready
        })
    });
    assert!(board.commands(POS).is_empty());
    accel(&gcs, AccelRequest::SetLevelChecked(true));
    assert!(board.expect(LONG_WAIT, |m| is_command(m, POS)).is_some());
}

#[test]
fn lost_link_keeps_the_requested_pose() {
    let (gcs, board) = in_level_pose();
    accel(&gcs, AccelRequest::SetLevelChecked(true));
    board.feed_imu(Some(LEVEL));
    // La pausa resta finché la GCS non è passata a Lost.
    board.pause_heartbeat(HELD_PAUSE);
    let at_lost = first_read(&gcs, |s| {
        (s.link.state == LinkState::Lost).then_some(s.calib.accel.phase)
    });
    assert!(
        matches!(
            at_lost,
            Some(AccelPhase::Pose {
                pose: AccelPose::Level,
                ..
            })
        ),
        "{at_lost:?}"
    );
    // Al ritorno la scheda ripete la posa in piano: la sessione è la stessa.
    board.end_pause();
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.link.state == LinkState::Connected));
    let v = view(&gcs);
    assert!(is_pose(&v, AccelPose::Level), "{v:?}");
    assert!(!v.reattached);
    // Le eliche sono cadute con il collegamento; la conferma non le chiede.
    assert!(!gcs.read(|s| s.calib.props_removed));
    let MavMessage::COMMAND_LONG(echo) = confirm_until_echo(&gcs, &board, AccelPose::Level) else {
        unreachable!()
    };
    assert_eq!(echo.param1, 1.0);
}

#[test]
fn armed_mid_session_refuses_confirm() {
    let (gcs, board) = in_level_pose();
    accel(&gcs, AccelRequest::SetLevelChecked(true));
    board.feed_imu(Some(LEVEL));
    board.set_armed(true);
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.vehicle.armed));
    wait_view(&gcs, "posa pronta", ready);
    accel(&gcs, AccelRequest::Confirm(AccelPose::Level));
    assert_eq!(refusal(&gcs, 0), CalError::Armed);
    assert!(board.commands(POS).is_empty());
}

#[test]
fn imu_messages_reach_the_monitor_in_board_ms() {
    let (gcs, board) = in_level_pose();
    // RAW_IMU porta il tempo in µs, SCALED_IMU2 in ms: 1400 ms di
    // permanenza su tutte e due.
    for t in (0..=1400).step_by(40) {
        board.imu_with_gyro(t, LEVEL, [50, 0, 0]);
    }
    wait_view(&gcs, "1400 ms su tutte e due le IMU", |v| {
        v.verdict
            .as_ref()
            .is_some_and(|v| v.imu.iter().all(|c| c.still_ms == 1400))
    });
    let verdict = view(&gcs).verdict.unwrap();
    for c in &verdict.imu {
        assert_eq!(c.mean_mg, Some([0.0, 0.0, -1000.0]));
        // 50 mrad/s sono 0,05 rad/s.
        assert!((c.gyro_rad_s.unwrap() - 0.05).abs() < 1e-9, "{c:?}");
    }
    assert_eq!(verdict.streams_gap_ms, Some(0));
}

#[test]
fn board_reboot_interrupts_the_session() {
    let (gcs, board) = in_level_pose();
    let attitude = |time_boot_ms| {
        MavMessage::ATTITUDE(ATTITUDE_DATA {
            time_boot_ms,
            ..ATTITUDE_DATA::DEFAULT
        })
    };
    // L'orologio della scheda torna indietro due volte: riavvio confermato.
    board.repeat_request(None);
    board.send(attitude(100_000));
    board.send(attitude(100));
    board.send(attitude(140));
    wait_view(&gcs, "interrotta", |v| {
        v.phase == restarted() && v.restart_epoch != 0
    });
    assert_eq!(gcs.read(|s| s.calib.busy()), None);
}

fn restarted() -> AccelPhase {
    AccelPhase::Finished(AccelOutcome::Interrupted(InterruptCause::BoardRestart))
}

#[test]
fn reboot_during_a_pose_ends_the_session_and_uses_up_the_props() {
    let (gcs, board) = in_level_pose();
    // Annulla: il riavvio passa dai controlli, eliche comprese.
    assert!(gcs.read(|s| s.calib.props_removed));
    gcs.send(Command::Calib(CalRequest::Reboot));
    assert!(board
        .expect(LONG_WAIT, |m| is_command(
            m,
            MavCmd::MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN
        ))
        .is_some());
    // La scheda riparte: il suo orologio torna indietro.
    board.repeat_request(None);
    for t in [100_000, 100, 140] {
        board.send(MavMessage::ATTITUDE(ATTITUDE_DATA {
            time_boot_ms: t,
            ..ATTITUDE_DATA::DEFAULT
        }));
    }
    let after = first_read(&gcs, |s| {
        (s.calib.accel.phase == restarted()).then_some(s.calib.props_removed)
    });
    assert_eq!(
        after,
        Some(false),
        "eliche ancora confermate dopo il riavvio"
    );
}

#[test]
fn auto_confirm_is_refused_while_armed() {
    let (gcs, board) = in_level_pose();
    board.set_armed(true);
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.vehicle.armed));
    accel(&gcs, AccelRequest::SetAutoConfirm(true));
    accel(&gcs, AccelRequest::SetLevelChecked(true));
    board.feed_imu(Some(LEVEL));
    assert_eq!(refusal(&gcs, 0), CalError::Armed);
    // Con la posa pronta, due heartbeat della GCS: il worker ha fatto almeno
    // un secondo di tick e non ha mandato niente. La posa pronta si aspetta
    // prima e dopo, invece di leggerla in un istante qualunque: il carico
    // può fermare per un momento le IMU della scheda.
    wait_view(&gcs, "posa pronta", ready);
    let beats = board.gcs_heartbeats();
    assert!(wait_for(&gcs, LONG_WAIT, |_| board.gcs_heartbeats() >= beats + 2));
    wait_view(&gcs, "posa ancora pronta", ready);
    assert_eq!(refusals(&gcs), 1);
    assert!(board.commands(POS).is_empty());
}

#[test]
fn clear_is_refused_while_running() {
    let (gcs, board) = in_level_pose();
    accel(&gcs, AccelRequest::Clear);
    assert_eq!(
        refusal(&gcs, 0),
        CalError::Busy(gc_core::calib::Flow::Accel)
    );
    board.repeat_request(Some(16_777_216.0));
    wait_view(&gcs, "fallita", |v| {
        v.phase == AccelPhase::Finished(AccelOutcome::Failed)
    });
    accel(&gcs, AccelRequest::Clear);
    wait_view(&gcs, "a riposo", |v| v.phase == AccelPhase::Idle);
}
