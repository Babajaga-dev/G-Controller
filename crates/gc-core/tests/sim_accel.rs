//! Il lato della scheda di accelerometri, livello, giroscopi e riavvio nel
//! veicolo finto, visto da un ricevitore nudo (`Bare`).
//!
//! Qui solo la sequenza dei messaggi, che vale con qualunque carico: ogni
//! attesa è di un messaggio, con una scadenza generosa. I tempi esatti (la
//! richiesta ogni 1,1 s, il campionamento, i 5 s del livello) li provano i
//! test del finto con istanti virtuali (`sim::accel::tests`).

use std::time::{Duration, Instant};

use gc_core::calc::pose::AccelPose;
use gc_core::calib::firmware::{DISARM_TO_CALIBRATE, INITIALISING, TRIM_OVER_LIMIT};
use gc_core::sim::{bench_params, with_board_streams_at_0, SimMotion};
use mavlink::dialects::ardupilotmega::{
    MavCmd, MavMessage, MavResult, COMMAND_LONG_DATA, PARAM_REQUEST_READ_DATA,
};
use mavlink::types::CharArray;
use mavlink::Message;

mod common;
use common::bare::{board_ms, Bare};
use common::{without_radio_failsafe, LONG_WAIT};

const PREFLIGHT: MavCmd = MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION;
const POS: MavCmd = MavCmd::MAV_CMD_ACCELCAL_VEHICLE_POS;
const REBOOT: MavCmd = MavCmd::MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN;
const SUCCESS: f32 = 16_777_215.0;
const FAILED: f32 = 16_777_216.0;
const ACCEPTED: MavResult = MavResult::MAV_RESULT_ACCEPTED;
const PLACE_LEVEL: &str = "Place vehicle level and press any key.";

fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}

/// Un finto con i parametri del banco e i tempi corti dei test: 200 ms di
/// giroscopi, 100 ms di campionamento, 300 ms per i giroscopi che non
/// convergono.
fn bare() -> Bare {
    bare_with(bench_params())
}

/// `bare` con i flussi della scheda a 0 (`MAV1_*`): dopo un riavvio la scheda
/// non manda niente finché non le si chiede, e si vede che i flussi chiesti
/// prima sono dimenticati.
fn bare_with_board_streams_at_0() -> Bare {
    bare_with(with_board_streams_at_0(bench_params()))
}

fn bare_with(params: Vec<(String, f32)>) -> Bare {
    Bare::with_setup(params, |f| {
        f.set_cal_timing(ms(200), ms(100));
        f.set_gyro_fail_time(ms(300));
    })
}

fn command(command: MavCmd, params: [f32; 7]) -> MavMessage {
    let [param1, param2, param3, param4, param5, param6, param7] = params;
    MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
        param1,
        param2,
        param3,
        param4,
        param5,
        param6,
        param7,
        command,
        target_system: 1,
        target_component: 1,
        ..COMMAND_LONG_DATA::DEFAULT
    })
}

fn start_accel() -> MavMessage {
    command(PREFLIGHT, [0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0])
}

fn start_level() -> MavMessage {
    command(PREFLIGHT, [0.0, 0.0, 0.0, 0.0, 2.0, 0.0, 0.0])
}

fn echo(param1: f32) -> MavMessage {
    command(POS, [param1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
}

fn text(m: &MavMessage) -> Option<String> {
    match m {
        MavMessage::STATUSTEXT(t) => {
            let len = t.text.iter().position(|&b| b == 0).unwrap_or(t.text.len());
            Some(String::from_utf8_lossy(&t.text[..len]).into_owned())
        }
        _ => None,
    }
}

/// Il `param1` di una richiesta della scheda (`MAV_CMD_ACCELCAL_VEHICLE_POS`).
fn request(m: &MavMessage) -> Option<f32> {
    match m {
        MavMessage::COMMAND_LONG(c) if c.command == POS => Some(c.param1),
        _ => None,
    }
}

fn ack(m: &MavMessage, cmd: MavCmd) -> Option<MavResult> {
    match m {
        MavMessage::COMMAND_ACK(a) if a.command == cmd => Some(a.result),
        _ => None,
    }
}

/// Riceve fino al primo messaggio per cui `f` dà un valore, entro
/// `LONG_WAIT`; restituisce quel valore e i messaggi arrivati prima.
fn until<T>(b: &Bare, f: impl Fn(&MavMessage) -> Option<T>) -> (T, Vec<MavMessage>) {
    let deadline = Instant::now() + LONG_WAIT;
    let mut before = Vec::new();
    while let Some(m) = b.next(deadline) {
        if let Some(v) = f(&m) {
            return (v, before);
        }
        before.push(m);
    }
    let names: Vec<&str> = before.iter().map(|m| m.message_name()).collect();
    panic!("messaggio atteso non arrivato; arrivati: {names:?}");
}

/// La prossima richiesta diversa da `skip` (le ripetizioni della posa appena
/// confermata possono essere già in volo), con i messaggi arrivati prima.
fn next_request(b: &Bare, skip: Option<f32>) -> (f32, Vec<MavMessage>) {
    until(b, |m| request(m).filter(|p| Some(*p) != skip))
}

/// Avvia le sei pose e aspetta l'ACK ACCEPTED.
fn started(b: &Bare) {
    b.send(start_accel());
    assert_eq!(until(b, |m| ack(m, PREFLIGHT)).0, ACCEPTED);
}

/// Porta il finto nella posa e manda l'eco: la scheda l'accetta.
fn place_and_echo(b: &Bare, pose: AccelPose) {
    b.vehicle.set_motion(SimMotion::pose(pose));
    b.send(echo(pose.param()));
    assert_eq!(until(b, |m| ack(m, POS)).0, ACCEPTED, "eco di {pose:?}");
}

/// Le sei pose, ognuna con il finto nella posa giusta, fino alla fine
/// riuscita: torna i testi arrivati fra l'ultima eco e la fine.
fn six_poses(b: &Bare) -> Vec<String> {
    started(b);
    let mut last = None;
    for pose in AccelPose::ALL {
        let (param, _) = next_request(b, last);
        assert_eq!(param, pose.param());
        place_and_echo(b, pose);
        last = Some(param);
    }
    let (end, before) = next_request(b, last);
    assert_eq!(end, SUCCESS);
    before.iter().filter_map(text).collect()
}

#[test]
fn sim_accel_cal_runs_six_poses() {
    let b = bare();
    let texts = six_poses(&b);
    assert!(
        texts.iter().any(|t| t == "Calibration successful"),
        "{texts:?}"
    );
    // Il valore finale si ripete, come la scheda vera, fino al riavvio.
    assert_eq!(next_request(&b, None).0, SUCCESS);
    b.vehicle.stop();
}

#[test]
fn sim_two_close_poses_fail() {
    let b = bare();
    started(&b);
    assert_eq!(next_request(&b, None).0, 1.0);
    place_and_echo(&b, AccelPose::Level);
    assert_eq!(next_request(&b, Some(1.0)).0, 2.0);
    // Il finto resta in piano: l'eco è accettato, il campione no.
    b.send(echo(2.0));
    assert_eq!(until(&b, |m| ack(m, POS)).0, ACCEPTED);
    let (end, before) = next_request(&b, Some(2.0));
    assert_eq!(end, FAILED);
    let texts: Vec<String> = before.iter().filter_map(text).collect();
    assert!(texts.iter().any(|t| t == "Calibration FAILED"), "{texts:?}");
    b.vehicle.stop();
}

/// Dopo una sessione fallita la scheda mette in RAM offset a 0 e scale a 1 e
/// dice di nuovo «3D Accel calibration needed» (`_acal_event_failure`); al
/// riavvio tornano i valori salvati.
#[test]
fn sim_failed_session_zeroes_the_offsets_until_the_reboot() {
    let b = bare();
    let saved = read_param(&b, "INS_ACCSCAL_X");
    started(&b);
    assert_eq!(next_request(&b, None).0, 1.0);
    place_and_echo(&b, AccelPose::Level);
    assert_eq!(next_request(&b, Some(1.0)).0, 2.0);
    b.send(echo(2.0));
    assert_eq!(next_request(&b, Some(2.0)).0, FAILED);
    assert_eq!(read_param(&b, "INS_ACCSCAL_X"), 1.0);
    assert_eq!(read_param(&b, "INS_ACCOFFS_X"), 0.0);
    let (texts, _) = prearm_texts(&b);
    assert!(texts.iter().any(|t| t.contains("3D Accel")), "{texts:?}");
    b.vehicle.reboot_board();
    resumed(&b);
    assert_eq!(read_param(&b, "INS_ACCSCAL_X"), saved);
    b.vehicle.stop();
}

#[test]
fn sim_crooked_pose_still_succeeds() {
    let b = bare();
    started(&b);
    let mut last = None;
    for pose in AccelPose::ALL {
        let (param, _) = next_request(&b, last);
        assert_eq!(param, pose.param());
        // Il fianco sinistro a 50° invece che a 90°, lontano almeno 45° da
        // ogni altra posa: il firmware non controlla la posa, l'errore
        // finisce nei numeri e la calibrazione riesce. Il controllo della
        // posa è solo quello del worker.
        if pose == AccelPose::LeftDown {
            b.vehicle.set_motion(SimMotion::Still {
                roll_deg: -50.0,
                pitch_deg: 0.0,
                yaw_deg: 0.0,
            });
            b.send(echo(param));
            assert_eq!(until(&b, |m| ack(m, POS)).0, ACCEPTED);
        } else {
            place_and_echo(&b, pose);
        }
        last = Some(param);
    }
    let (end, before) = next_request(&b, last);
    assert_eq!(end, SUCCESS);
    assert!(before
        .iter()
        .filter_map(text)
        .any(|t| t == "Calibration successful"));
    b.vehicle.stop();
}

#[test]
fn sim_command_for_another_system_is_ignored() {
    let b = bare();
    let mut other = start_accel();
    if let MavMessage::COMMAND_LONG(c) = &mut other {
        c.target_system = 2;
    }
    b.send(other);
    // Un segno dopo: il finto tratta i messaggi nell'ordine di arrivo, e
    // quando risponde al segno ha già trattato il comando. Nessun ACK prima
    // del segno, e nessuna sessione in un secondo di scheda dopo; poi lo
    // stesso comando per la scheda (sistema 1) riceve l'ACK.
    b.send(command(MavCmd::MAV_CMD_DO_SET_MODE, [0.0; 7]));
    let (_, before) = until(&b, |m| ack(m, MavCmd::MAV_CMD_DO_SET_MODE));
    assert!(
        before.iter().all(|m| ack(m, PREFLIGHT).is_none()),
        "{before:?}"
    );
    let others = b.one_board_second();
    assert!(!others.contains("COMMAND_ACK"), "{others:?}");
    assert!(!others.contains("COMMAND_LONG"), "{others:?}");
    started(&b);
    b.vehicle.stop();
}

/// La sessione è alla posa 1: le richieste arrivano.
fn at_first_pose(b: &Bare) {
    started(b);
    assert_eq!(next_request(b, None).0, 1.0);
}

/// Aspetta la fine di una pausa del finto: manda un comando qualunque finché
/// non riceve il suo ACK, che la scheda dà solo dopo la ripresa. Quello che
/// la scheda ha mandato prima della pausa arriva prima dell'ACK.
fn resumed(b: &Bare) {
    let deadline = Instant::now() + LONG_WAIT;
    let probe = || command(MavCmd::MAV_CMD_DO_SET_MODE, [0.0; 7]);
    loop {
        b.send(probe());
        let step = (Instant::now() + ms(200)).min(deadline);
        while let Some(m) = b.next(step) {
            if ack(&m, MavCmd::MAV_CMD_DO_SET_MODE).is_some() {
                return;
            }
        }
        assert!(Instant::now() < deadline, "il finto non riprende");
    }
}

#[test]
fn sim_dropped_link_keeps_the_session() {
    let b = bare();
    at_first_pose(&b);
    let (before, _) = pressure(&b);
    // Il collegamento cade e torna: la scheda è andata avanti. L'orologio e
    // i flussi continuano (SCALED_PRESSURE arriva senza chiederlo di nuovo,
    // almeno 1,5 s di scheda dopo l'ultimo di prima), e la scheda ripete la
    // posa in corso, che si conferma come prima: il riaggancio.
    b.vehicle.drop_link(ms(1500));
    resumed(&b);
    let (after, _) = until(&b, |m| {
        (m.message_name() == "SCALED_PRESSURE")
            .then(|| board_ms(m))
            .flatten()
    });
    assert!(after >= before + 1500, "{before} ms, poi {after} ms");
    assert_eq!(next_request(&b, None).0, 1.0);
    place_and_echo(&b, AccelPose::Level);
    assert_eq!(next_request(&b, Some(1.0)).0, 2.0);
    b.vehicle.stop();
}

/// Chiede SCALED_PRESSURE a 10 Hz e torna il `time_boot_ms` del primo che
/// arriva, con l'istante in cui arriva.
fn pressure(b: &Bare) -> (u64, Instant) {
    b.send(command(
        MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL,
        [29.0, 100_000.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    ));
    let (at, _) = until(b, |m| {
        (m.message_name() == "SCALED_PRESSURE")
            .then(|| board_ms(m))
            .flatten()
    });
    (at, Instant::now())
}

#[test]
fn sim_pause_heartbeat_is_a_reboot() {
    let b = bare_with_board_streams_at_0();
    at_first_pose(&b);
    pressure(&b);
    let paused = Instant::now();
    b.vehicle.pause_heartbeat(ms(1500));
    resumed(&b);
    // La scheda è ripartita: niente sessione e niente flussi in un secondo
    // di scheda dopo la ripresa.
    let after = b.one_board_second();
    assert!(!after.contains("COMMAND_LONG"), "{after:?}");
    assert!(!after.contains("SCALED_PRESSURE"), "{after:?}");
    // L'orologio riparte dalla ripresa, almeno 1,5 s dopo `paused`: il primo
    // SCALED_PRESSURE chiesto di nuovo non porta più del tempo passato da lì.
    let (at, received) = pressure(&b);
    let bound = (received - paused).saturating_sub(ms(1500)).as_millis();
    assert!(
        u128::from(at) <= bound,
        "{at} ms con {bound} ms dalla ripresa"
    );
    b.vehicle.stop();
}

#[test]
fn sim_reboot_board_ends_the_session() {
    let b = bare();
    at_first_pose(&b);
    b.vehicle.reboot_board();
    resumed(&b);
    let after = b.one_board_second();
    assert!(!after.contains("COMMAND_LONG"), "{after:?}");
    b.vehicle.stop();
}

#[test]
fn sim_fail_next_accel_cal_fails_once() {
    let b = bare();
    b.vehicle.fail_next_accel_cal();
    started(&b);
    let mut last = None;
    for pose in AccelPose::ALL {
        let (param, _) = next_request(&b, last);
        assert_eq!(param, pose.param());
        place_and_echo(&b, pose);
        last = Some(param);
    }
    let (end, before) = next_request(&b, last);
    assert_eq!(end, FAILED);
    assert!(before
        .iter()
        .filter_map(text)
        .any(|t| t == "Calibration FAILED"));
    // Il fallimento forzato vale una volta sola: la sessione dopo riesce.
    let texts = six_poses(&b);
    assert!(texts.iter().any(|t| t == "Calibration successful"));
    b.vehicle.stop();
}

#[test]
fn sim_place_vehicle_text_only_first_step() {
    let b = bare();
    started(&b);
    // Due richieste della posa 1 (la scheda le ripete ogni 1,1 s) e due
    // della posa 2: il testo arriva una volta sola, prima della prima.
    let (first, before) = next_request(&b, None);
    assert_eq!(first, 1.0);
    let mut texts: Vec<String> = before.iter().filter_map(text).collect();
    let (again, between) = next_request(&b, Some(2.0));
    assert_eq!(again, 1.0);
    texts.extend(between.iter().filter_map(text));
    place_and_echo(&b, AccelPose::Level);
    for _ in 0..2 {
        let (param, before) = next_request(&b, Some(1.0));
        assert_eq!(param, 2.0);
        texts.extend(before.iter().filter_map(text));
    }
    let place: Vec<&String> = texts.iter().filter(|t| t.starts_with("Place")).collect();
    assert_eq!(place, [PLACE_LEVEL], "{texts:?}");
    b.vehicle.stop();
}

#[test]
fn sim_echo_of_another_pose_is_refused() {
    let b = bare();
    started(&b);
    assert_eq!(next_request(&b, None).0, 1.0);
    b.send(echo(2.0));
    assert_eq!(until(&b, |m| ack(m, POS)).0, MavResult::MAV_RESULT_FAILED);
    // La sessione resta alla posa 1.
    assert_eq!(next_request(&b, None).0, 1.0);
    b.vehicle.stop();
}

#[test]
fn sim_lost_echo_ack_still_samples() {
    let b = bare();
    started(&b);
    assert_eq!(next_request(&b, None).0, 1.0);
    b.vehicle.lose_next_cal_ack();
    b.vehicle.set_motion(SimMotion::pose(AccelPose::Level));
    b.send(echo(1.0));
    // Nessun ACK dell'eco, ma la scheda campiona e chiede la posa 2.
    let (next, before) = next_request(&b, Some(1.0));
    assert_eq!(next, 2.0);
    assert!(before.iter().all(|m| ack(m, POS).is_none()), "{before:?}");
    b.vehicle.stop();
}

#[test]
fn sim_calibration_refused_while_armed() {
    // Il failsafe radio spento: il finto resta armato senza MANUAL_CONTROL.
    let b = Bare::with_setup(without_radio_failsafe(bench_params()), |f| {
        f.set_cal_timing(ms(200), ms(100))
    });
    b.vehicle.set_armed(true);
    // Come `handle_command_preflight_calibration`: FAILED e il testo.
    for m in [
        start_accel(),
        command(PREFLIGHT, [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
    ] {
        b.send(m);
        assert_eq!(
            until(&b, |m| ack(m, PREFLIGHT)).0,
            MavResult::MAV_RESULT_FAILED
        );
        let (said, _) = until(&b, |m| text(m).filter(|t| t.starts_with("Disarm")));
        assert_eq!(said, DISARM_TO_CALIBRATE);
    }
    // Nessuna sessione: un heartbeat e poi altri 1 s di scheda senza
    // richieste.
    let others = b.one_board_second();
    assert!(!others.contains("COMMAND_LONG"), "{others:?}");
    b.vehicle.stop();
}

/// Durante i giroscopi la scheda manda heartbeat, parametri, ACK, i testi e
/// AUTOPILOT_VERSION (`should_send_message_in_delay_callback`): le IMU si
/// fermano fino all'ACK e poi tornano senza chiederle di nuovo.
#[test]
fn sim_telemetry_stops_during_the_gyros() {
    // Accesa da più di 5 s: «Initialising ArduPilot» parte subito.
    let b = Bare::with_setup(bench_params(), |f| {
        f.set_cal_timing(ms(1500), ms(100));
        f.power_on_earlier(Duration::from_millis(BOOT_WINDOW_MS));
    });
    b.send(command(
        MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL,
        [27.0, 50_000.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    ));
    until(&b, |m| (m.message_name() == "RAW_IMU").then_some(()));
    b.send(start_accel());
    // Un segno trattato dopo il comando: la lettura di un parametro, che la
    // scheda serve anche mentre calibra.
    b.send(MavMessage::PARAM_REQUEST_READ(PARAM_REQUEST_READ_DATA {
        param_index: -1,
        target_system: 1,
        target_component: 1,
        param_id: CharArray::from("INS_TRIM_OPTION"),
    }));
    // Prima del segno possono arrivare RAW_IMU partiti prima del comando.
    let (_, before_marker) = until(&b, |m| {
        matches!(m, MavMessage::PARAM_VALUE(_)).then_some(())
    });
    let (result, during) = until(&b, |m| ack(m, PREFLIGHT));
    assert_eq!(result, ACCEPTED);
    // La callback del ritardo manda la coda dei testi: «Initialising
    // ArduPilot» c'è.
    let texts: Vec<String> = before_marker
        .iter()
        .chain(&during)
        .filter_map(text)
        .collect();
    assert!(texts.iter().any(|t| t == INITIALISING), "{texts:?}");
    let names: Vec<&str> = during.iter().map(|m| m.message_name()).collect();
    assert!(!names.contains(&"RAW_IMU"), "{names:?}");
    assert!(names.contains(&"HEARTBEAT"), "{names:?}");
    until(&b, |m| (m.message_name() == "RAW_IMU").then_some(()));
    b.vehicle.stop();
}

#[test]
fn sim_gyro_fails_while_tumbling() {
    let b = bare();
    b.send(command(PREFLIGHT, [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]));
    assert_eq!(until(&b, |m| ack(m, PREFLIGHT)).0, ACCEPTED);
    b.vehicle.set_motion(SimMotion::Tumble { speed: 1.0 });
    b.send(command(PREFLIGHT, [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]));
    assert_eq!(
        until(&b, |m| ack(m, PREFLIGHT)).0,
        MavResult::MAV_RESULT_FAILED
    );
    b.send(start_accel());
    assert_eq!(
        until(&b, |m| ack(m, PREFLIGHT)).0,
        MavResult::MAV_RESULT_FAILED
    );
    b.vehicle.stop();
}

fn read_param(b: &Bare, name: &str) -> f32 {
    b.send(MavMessage::PARAM_REQUEST_READ(PARAM_REQUEST_READ_DATA {
        param_index: -1,
        target_system: 1,
        target_component: 1,
        param_id: CharArray::from(name),
    }));
    until(b, |m| match m {
        MavMessage::PARAM_VALUE(v) if v.param_id.to_str().ok() == Some(name) => Some(v.param_value),
        _ => None,
    })
    .0
}

/// Il firmware rifiuta il livello nei primi 5 s dopo l'accensione
/// (`calibrate_trim`, `last_accel_cal_ms` da 0). Il finto risulta acceso da
/// 5 s in più (`power_on_earlier`), e il test lo vede dal suo orologio.
fn after_boot_window(b: &Bare) {
    b.vehicle
        .power_on_earlier(Duration::from_millis(BOOT_WINDOW_MS));
    b.send(command(
        MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL,
        [29.0, 100_000.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    ));
    until(b, |m| {
        (m.message_name() == "SCALED_PRESSURE")
            .then(|| board_ms(m))
            .flatten()
            .filter(|t| *t >= BOOT_WINDOW_MS)
    });
}

/// I 5 s dopo l'accensione in cui il livello è rifiutato.
const BOOT_WINDOW_MS: u64 = 5000;

#[test]
fn sim_level_is_refused_right_after_boot() {
    let b = bare();
    b.send(start_level());
    assert_eq!(
        until(&b, |m| ack(m, PREFLIGHT)).0,
        MavResult::MAV_RESULT_TEMPORARILY_REJECTED
    );
    after_boot_window(&b);
    b.vehicle.set_motion(SimMotion::pose(AccelPose::Level));
    b.send(start_level());
    assert_eq!(until(&b, |m| ack(m, PREFLIGHT)).0, ACCEPTED);
    b.vehicle.stop();
}

#[test]
fn sim_level_reports_trim() {
    let b = bare();
    after_boot_window(&b);
    b.vehicle.set_motion(SimMotion::Still {
        roll_deg: 1.0,
        pitch_deg: -2.0,
        yaw_deg: 0.0,
    });
    b.send(start_level());
    let (result, _) = until(&b, |m| ack(m, PREFLIGHT));
    assert_eq!(result, ACCEPTED);
    // Il testo dopo l'ACK: il testo della scheda passa da una coda.
    let (trim, _) = until(&b, |m| text(m).filter(|t| t.starts_with("Trim OK")));
    assert_eq!(trim, "Trim OK: roll=1.00 pitch=-2.00 yaw=0.00");
    assert!((read_param(&b, "AHRS_TRIM_X") - 1f32.to_radians()).abs() < 1e-5);
    assert!((read_param(&b, "AHRS_TRIM_Y") + 2f32.to_radians()).abs() < 1e-5);
    b.vehicle.stop();
}

#[test]
fn sim_level_refuses_trim_over_ten_degrees() {
    let b = bare();
    after_boot_window(&b);
    b.vehicle.set_motion(SimMotion::Still {
        roll_deg: 12.0,
        pitch_deg: 0.0,
        yaw_deg: 0.0,
    });
    b.send(start_level());
    let (result, before) = until(&b, |m| ack(m, PREFLIGHT));
    assert_eq!(result, MavResult::MAV_RESULT_FAILED);
    assert!(before
        .iter()
        .filter_map(text)
        .all(|t| !t.starts_with("Trim OK")));
    let (said, _) = until(&b, |m| text(m).filter(|t| t.starts_with("trim over")));
    assert_eq!(said, TRIM_OVER_LIMIT);
    assert_eq!(read_param(&b, "AHRS_TRIM_X"), 0.0);
    b.vehicle.stop();
}

#[test]
fn sim_late_trim_text_comes_after_the_ack() {
    let b = bare();
    after_boot_window(&b);
    b.vehicle.set_trim_text_delay(Some(ms(300)));
    b.vehicle.set_motion(SimMotion::pose(AccelPose::Level));
    b.send(start_level());
    let (result, before) = until(&b, |m| ack(m, PREFLIGHT));
    assert_eq!(result, ACCEPTED);
    assert!(before
        .iter()
        .filter_map(text)
        .all(|t| !t.starts_with("Trim OK")));
    let (trim, _) = until(&b, |m| text(m).filter(|t| t.starts_with("Trim OK")));
    assert!(trim.starts_with("Trim OK: roll=0.00 pitch=0.00"), "{trim}");
    b.vehicle.stop();
}

/// I testi di rifiuto all'armo del prossimo giro (la scheda li manda tutti
/// insieme alla prima richiesta di un flusso), chiedendo SCALED_PRESSURE a
/// 10 Hz; torna anche il `time_boot_ms` del primo SCALED_PRESSURE.
fn prearm_texts(b: &Bare) -> (Vec<String>, u64) {
    b.send(command(
        MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL,
        [29.0, 100_000.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    ));
    let (at, before) = until(b, |m| {
        (m.message_name() == "SCALED_PRESSURE")
            .then(|| board_ms(m))
            .flatten()
    });
    let mut texts: Vec<String> = before.iter().filter_map(text).collect();
    // Lo stesso giro: i testi seguono il primo messaggio del flusso.
    while texts.iter().filter(|t| t.starts_with("PreArm")).count() < 2 {
        let (t, _) = until(b, text);
        texts.push(t);
    }
    texts.retain(|t| t.starts_with("PreArm"));
    (texts, at)
}

#[test]
fn sim_reboot_pauses_and_clears_requires_reboot() {
    let b = bare_with_board_streams_at_0();
    six_poses(&b);
    let (texts, _) = prearm_texts(&b);
    assert!(
        texts.contains(&"PreArm: Accels calibrated requires reboot".to_string()),
        "{texts:?}"
    );
    assert!(!texts.iter().any(|t| t.contains("3D Accel")), "{texts:?}");

    let sent = Instant::now();
    b.send(command(REBOOT, [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]));
    assert_eq!(until(&b, |m| ack(m, REBOOT)).0, ACCEPTED);
    // Dopo l'ACK nessun messaggio fino all'heartbeat della ripresa, che parte
    // almeno 4 s dopo l'invio del comando: né i flussi né la fine ripetuta.
    let (_, silent) = until(&b, |m| (m.message_name() == "HEARTBEAT").then_some(()));
    assert!(sent.elapsed() >= Duration::from_secs(4), "pausa corta");
    assert!(silent.is_empty(), "{silent:?}");
    // I flussi vanno chiesti di nuovo, e la sessione non c'è più.
    let after = b.one_board_second();
    assert!(!after.contains("SCALED_PRESSURE"), "{after:?}");
    assert!(!after.contains("COMMAND_LONG"), "{after:?}");

    let (texts, at) = prearm_texts(&b);
    let received = sent.elapsed();
    assert!(
        texts
            .iter()
            .all(|t| !t.contains("requires reboot") && !t.contains("3D Accel")),
        "{texts:?}"
    );
    // L'orologio della scheda riparte dalla ripresa, che è almeno 4 s dopo
    // `sent`: il primo SCALED_PRESSURE non può portare più del tempo passato
    // da lì.
    let since_resume = received.saturating_sub(Duration::from_secs(4)).as_millis();
    assert!(
        u128::from(at) <= since_resume,
        "{at} ms dopo {since_resume} ms"
    );
    let others = b.one_board_second();
    assert!(!others.contains("COMMAND_LONG"), "{others:?}");
    b.vehicle.stop();
}
