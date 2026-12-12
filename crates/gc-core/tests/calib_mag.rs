//! Bussola nel worker, con la scheda scritta dal test (`ScriptedBoard`):
//! controlli prima di ogni comando, ordine dei comandi dell'avvio,
//! avanzamenti e rapporti per bussola (anche grezzi, con una rotazione che il
//! crate `mavlink` non conosce), «Accetta» e rilettura dei parametri,
//! «Annulla», blocco reciproco con gli accelerometri, scritture rifiutate,
//! riavvio e cambio di scheda.
//!
//! Nessuna attesa conta sul tempo per dimostrare qualcosa: si aspetta un
//! evento entro `LONG_WAIT`, e che un comando non sia partito lo dice il
//! registro degli invii, già completo quando il worker pubblica il suo esito.
//! Che un messaggio della scheda sia già passato dal worker lo dice un
//! segnale mandato dopo (`marker`): i messaggi della scheda arrivano in
//! ordine. I tempi esatti (5 s, 3 s) li provano i test di `calib::mag` con
//! istanti virtuali; qui `stale_progress_is_flagged` aspetta il segno, entro
//! `LONG_WAIT`.

use std::thread;
use std::time::{Duration, Instant};

use gc_core::calc::compass::MagReport;
use gc_core::calib::accel::{AccelPhase, AccelRequest};
use gc_core::calib::mag::{
    decode_mag_cal_report, AcceptState, MagOutcome, MagPhase, MagRequest, MagView,
};
use gc_core::calib::{CalError, CalRequest, Flow};
use gc_core::link::{Command, Gcs, LinkState, Shared};
use gc_core::params::WriteError;
use mavlink::dialects::ardupilotmega::{
    MagCalStatus, MavCmd, MavMessage, MavParamType, MavResult, MavSensorOrientation, ATTITUDE_DATA,
    COMMAND_LONG_DATA, MAG_CAL_PROGRESS_DATA, MAG_CAL_REPORT_DATA, PARAM_VALUE_DATA,
};
use mavlink::types::CharArray;
use mavlink::{MavlinkVersion, MessageData};

mod common;
use common::board::{scripted_gcs, version, ScriptedBoard};
use common::{wait_for, HELD_PAUSE, LONG_WAIT};

const START: MavCmd = MavCmd::MAV_CMD_DO_START_MAG_CAL;
const ACCEPT: MavCmd = MavCmd::MAV_CMD_DO_ACCEPT_MAG_CAL;
const CANCEL: MavCmd = MavCmd::MAV_CMD_DO_CANCEL_MAG_CAL;
const INTERVAL: MavCmd = MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL;
const PREFLIGHT: MavCmd = MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION;

fn mag(gcs: &Gcs, r: MagRequest) {
    gcs.send(Command::Calib(CalRequest::Mag(r)));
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

/// Il rifiuto numero `n` (da 0), appena pubblicato.
fn refusal(gcs: &Gcs, n: usize) -> CalError {
    first_read(gcs, |s| s.calib.refusals.get(n).map(|r| r.error.clone()))
        .unwrap_or_else(|| panic!("nessun rifiuto numero {n}"))
}

fn refusals(gcs: &Gcs) -> usize {
    gcs.read(|s| s.calib.refusals.len())
}

fn view(gcs: &Gcs) -> MagView {
    gcs.read(|s| s.calib.mag.clone())
}

fn wait_view(gcs: &Gcs, what: &str, cond: impl Fn(&MagView) -> bool) {
    assert!(
        wait_for(gcs, LONG_WAIT, |s| cond(&s.calib.mag)),
        "{what}: {:?}",
        view(gcs)
    );
}

/// Un ATTITUDE con rollio `roll` (e un orologio della scheda che va avanti),
/// atteso nel veicolo: quello che la scheda ha mandato prima è già passato
/// dal worker.
fn marker(gcs: &Gcs, board: &ScriptedBoard, roll: f32, time_boot_ms: u32) {
    board.send(MavMessage::ATTITUDE(ATTITUDE_DATA {
        time_boot_ms,
        roll,
        ..ATTITUDE_DATA::DEFAULT
    }));
    assert!(
        wait_for(gcs, LONG_WAIT, |s| s
            .vehicle
            .attitude
            .is_some_and(|a| a.roll == roll)),
        "il segnale non arriva"
    );
}

/// L'orologio della scheda torna indietro due volte: riavvio confermato.
fn reboot(board: &ScriptedBoard) {
    for time_boot_ms in [100_000, 100, 140] {
        board.send(MavMessage::ATTITUDE(ATTITUDE_DATA {
            time_boot_ms,
            ..ATTITUDE_DATA::DEFAULT
        }));
    }
}

/// Il COMMAND_LONG `cmd` con `param1`, se `m` lo è.
fn command(m: &MavMessage, cmd: MavCmd, param1: f32) -> Option<COMMAND_LONG_DATA> {
    match m {
        MavMessage::COMMAND_LONG(c) if c.command == cmd && c.param1 == param1 => Some(c.clone()),
        _ => None,
    }
}

/// Il prossimo COMMAND_LONG `cmd` con `param1` arrivato alla scheda; quelli
/// prima si scartano, quindi una serie di attese controlla anche l'ordine.
fn next_command(board: &ScriptedBoard, cmd: MavCmd, param1: f32) -> COMMAND_LONG_DATA {
    board
        .expect(LONG_WAIT, |m| command(m, cmd, param1).is_some())
        .and_then(|m| command(&m, cmd, param1))
        .unwrap_or_else(|| panic!("{cmd:?} con param1 {param1} non arriva alla scheda"))
}

/// Nessun comando della bussola né intervallo di 191/192 è partito.
fn no_mag_command(board: &ScriptedBoard) {
    assert!(board.commands(START).is_empty());
    assert!(board.commands(CANCEL).is_empty());
    assert!(board
        .commands(INTERVAL)
        .iter()
        .all(|c| c.param1 != 191.0 && c.param1 != 192.0));
}

/// La GCS collegata alla scheda del test, con le eliche tolte confermate.
fn props_confirmed() -> (Gcs, ScriptedBoard) {
    let (gcs, board) = scripted_gcs();
    gcs.send(Command::Calib(CalRequest::PropsRemoved(true)));
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.calib.props_removed));
    (gcs, board)
}

fn progress(compass_id: u8, cal_mask: u8, completion_pct: u8) -> MavMessage {
    MavMessage::MAG_CAL_PROGRESS(MAG_CAL_PROGRESS_DATA {
        compass_id,
        cal_mask,
        cal_status: MagCalStatus::MAG_CAL_RUNNING_STEP_ONE,
        attempt: 1,
        completion_pct,
        completion_mask: [0x0F, 0, 0, 0, 0, 0, 0, 0, 0, 0],
        ..MAG_CAL_PROGRESS_DATA::DEFAULT
    })
}

/// Un avanzamento di ogni bussola di `mask`, atteso nella vista: da lì i
/// rapporti di quelle bussole contano.
fn progress_all(gcs: &Gcs, board: &ScriptedBoard, mask: u8) {
    for id in (0..8u8).filter(|id| mask & (1 << id) != 0) {
        board.send(progress(id, mask, 1));
    }
    wait_view(gcs, "avanzamenti", |v| {
        (0..8u8)
            .filter(|id| mask & (1 << id) != 0)
            .all(|id| v.progress.contains_key(&id))
    });
}

/// Avvio con la maschera `mask`, ACK ACCEPTED e un avanzamento di ogni
/// bussola: la GCS in `Running`.
fn running(mask: u8) -> (Gcs, ScriptedBoard) {
    let (gcs, board) = props_confirmed();
    mag(&gcs, MagRequest::Start { mask });
    next_command(&board, START, f32::from(mask));
    board.ack(START, MavResult::MAV_RESULT_ACCEPTED);
    wait_view(&gcs, "in corso", |v| v.phase == MagPhase::Running);
    progress_all(&gcs, &board, mask);
    (gcs, board)
}

fn report_data(compass_id: u8, cal_status: MagCalStatus, fitness: f32) -> MAG_CAL_REPORT_DATA {
    MAG_CAL_REPORT_DATA {
        fitness,
        ofs_x: -85.0,
        ofs_y: 12.0,
        ofs_z: 30.5,
        diag_x: 1.02,
        diag_y: 0.98,
        diag_z: 1.01,
        compass_id,
        cal_mask: 1,
        cal_status,
        orientation_confidence: 6.5,
        old_orientation: MavSensorOrientation::MAV_SENSOR_ROTATION_NONE,
        new_orientation: MavSensorOrientation::MAV_SENSOR_ROTATION_NONE,
        scale_factor: 1.04,
        ..MAG_CAL_REPORT_DATA::DEFAULT
    }
}

fn report(compass_id: u8, cal_status: MagCalStatus, fitness: f32) -> MavMessage {
    MavMessage::MAG_CAL_REPORT(report_data(compass_id, cal_status, fitness))
}

/// Il payload di MAVLink 2 di `data` come lo scrive il crate, troncato degli
/// zeri finali.
fn payload_of(data: &MAG_CAL_REPORT_DATA) -> Vec<u8> {
    let mut buf = [0u8; 255];
    let n = data.ser(MavlinkVersion::V2, &mut buf);
    buf[..n].to_vec()
}

/// La GCS in `Reported` con il rapporto SUCCESS della bussola 0.
fn reported_success() -> (Gcs, ScriptedBoard) {
    let (gcs, board) = running(1);
    board.send(report(0, MagCalStatus::MAG_CAL_SUCCESS, 8.0));
    wait_view(&gcs, "rapporto", |v| v.phase == MagPhase::Reported);
    (gcs, board)
}

/// La GCS in `Accepting`, con l'«Accetta» arrivato alla scheda.
fn accepting() -> (Gcs, ScriptedBoard) {
    let (gcs, board) = reported_success();
    mag(&gcs, MagRequest::Accept);
    next_command(&board, ACCEPT, 1.0);
    wait_view(&gcs, "in attesa dell'ACK", |v| {
        matches!(v.phase, MagPhase::Accepting { .. })
    });
    (gcs, board)
}

fn param_value(name: &str, value: f32, index: u16) -> MavMessage {
    MavMessage::PARAM_VALUE(PARAM_VALUE_DATA {
        param_value: value,
        param_count: 3,
        param_index: index,
        param_id: CharArray::from(name),
        param_type: MavParamType::MAV_PARAM_TYPE_REAL32,
    })
}

#[test]
fn start_sends_intervals_cancel_then_start() {
    let (gcs, board) = props_confirmed();
    mag(&gcs, MagRequest::Start { mask: 1 });
    let progress = next_command(&board, INTERVAL, 191.0);
    assert_eq!(progress.param2, 200_000.0);
    let report = next_command(&board, INTERVAL, 192.0);
    assert_eq!(report.param2, 1_000_000.0);
    next_command(&board, CANCEL, 1.0);
    let start = next_command(&board, START, 1.0);
    assert_eq!(
        [
            start.param1,
            start.param2,
            start.param3,
            start.param4,
            start.param5
        ],
        [1.0, 0.0, 0.0, 4.0, 0.0]
    );
    assert_eq!((start.target_system, start.target_component), (1, 1));
    wait_view(&gcs, "in attesa dell'ACK", |v| {
        matches!(v.phase, MagPhase::Starting { .. }) && v.mask == 1
    });
    assert_eq!(gcs.read(|s| s.calib.busy()), Some(Flow::Mag));
}

#[test]
fn empty_mask_is_refused() {
    let (gcs, board) = props_confirmed();
    mag(&gcs, MagRequest::Start { mask: 0 });
    assert_eq!(refusal(&gcs, 0), CalError::NoCompass);
    // I rifiuti sono pubblicati dopo i tentativi: nessun comando è partito.
    no_mag_command(&board);
    assert_eq!(view(&gcs).phase, MagPhase::Idle);
}

#[test]
fn start_refused_when_armed() {
    let (gcs, board) = props_confirmed();
    board.set_armed(true);
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.vehicle.armed));
    mag(&gcs, MagRequest::Start { mask: 1 });
    assert_eq!(refusal(&gcs, 0), CalError::Armed);
    no_mag_command(&board);
    assert_eq!(view(&gcs).phase, MagPhase::Idle);
}

#[test]
fn progress_and_reports_are_kept_per_compass() {
    let (gcs, board) = running(1);
    board.send(progress(0, 1, 10));
    board.send(progress(0, 1, 20));
    wait_view(&gcs, "ultimo avanzamento", |v| {
        v.progress.get(&0).is_some_and(|p| p.completion_pct == 20)
    });
    let v = view(&gcs);
    assert_eq!(v.progress.len(), 1);
    assert_eq!(
        v.progress[&0].completion_mask,
        [0x0F, 0, 0, 0, 0, 0, 0, 0, 0, 0]
    );
    // La bussola 2 non è nella maschera: il suo avanzamento e il suo rapporto
    // si ignorano. Quello della bussola 0, mandato dopo, dice che sono già
    // passati.
    board.send(progress(2, 0b101, 5));
    board.send(report(2, MagCalStatus::MAG_CAL_SUCCESS, 5.0));
    board.send(report(0, MagCalStatus::MAG_CAL_SUCCESS, 9.0));
    wait_view(&gcs, "rapporto della bussola 0", |v| {
        v.reports.contains_key(&0)
    });
    let v = view(&gcs);
    assert_eq!(v.reports.keys().copied().collect::<Vec<_>>(), [0]);
    assert_eq!(v.progress.keys().copied().collect::<Vec<_>>(), [0]);
    assert_eq!(v.phase, MagPhase::Reported);
}

/// Un rapporto arrivato dopo l'ACK dello START ma prima di ogni avanzamento
/// della sua bussola è quello vecchio della scheda: non conta (I2).
#[test]
fn report_before_its_progress_is_ignored() {
    let (gcs, board) = props_confirmed();
    mag(&gcs, MagRequest::Start { mask: 1 });
    next_command(&board, START, 1.0);
    board.ack(START, MavResult::MAV_RESULT_ACCEPTED);
    board.send(report(0, MagCalStatus::MAG_CAL_SUCCESS, 3.0));
    marker(&gcs, &board, 0.25, 1_000);
    let v = view(&gcs);
    assert_eq!(v.phase, MagPhase::Running);
    assert!(v.reports.is_empty(), "{v:?}");
    progress_all(&gcs, &board, 1);
    board.send(report(0, MagCalStatus::MAG_CAL_SUCCESS, 4.0));
    wait_view(&gcs, "rapporto dopo l'avanzamento", |v| {
        v.phase == MagPhase::Reported
    });
}

#[test]
fn report_with_unknown_rotation_is_kept() {
    let (gcs, board) = running(1);
    // Rotazione 42 (`ROTATION_ROLL_45`), scale_factor 0 (nessuna
    // posizione): gli ultimi quattro byte sono zeri.
    let mut payload = vec![0u8; 54];
    payload[0..4].copy_from_slice(&6.0f32.to_le_bytes());
    payload[41] = 1;
    payload[42] = 4;
    payload[44..48].copy_from_slice(&3.0f32.to_le_bytes());
    payload[49] = 42;
    let expected = decode_mag_cal_report(&payload).expect("payload leggibile");
    board.send_raw_report(&payload);
    wait_view(&gcs, "rapporto grezzo", |v| {
        v.reports.get(&0) == Some(&expected)
    });
    assert_eq!(view(&gcs).reports[&0].new_orientation, 42);
    // Un altro rapporto lo sostituisce; poi lo stesso payload troncato
    // degli zeri finali si legge uguale al primo.
    board.send(report(0, MagCalStatus::MAG_CAL_SUCCESS, 99.0));
    wait_view(&gcs, "rapporto tipizzato", |v| {
        v.reports.get(&0).is_some_and(|r| r.fitness == 99.0)
    });
    board.send_raw_report(&payload[..50]);
    wait_view(&gcs, "rapporto troncato", |v| {
        v.reports.get(&0) == Some(&expected)
    });
}

#[test]
fn typed_report_reaches_the_machine() {
    let (gcs, board) = running(1);
    let data = report_data(0, MagCalStatus::MAG_CAL_FAILED_RESIDUALS_HIGH, 40.0);
    let typed = MagReport::from(&data);
    // Il grezzo dello stesso rapporto si legge uguale al tipizzato.
    assert_eq!(
        decode_mag_cal_report(&payload_of(&data)),
        Some(typed.clone())
    );
    board.send(MavMessage::MAG_CAL_REPORT(data.clone()));
    wait_view(&gcs, "rapporto tipizzato", |v| {
        v.reports.get(&0) == Some(&typed)
    });
    assert_eq!(view(&gcs).phase, MagPhase::Reported);
    board.send(report(0, MagCalStatus::MAG_CAL_FAILED_RESIDUALS_HIGH, 41.0));
    wait_view(&gcs, "un altro rapporto", |v| {
        v.reports.get(&0).is_some_and(|r| r.fitness == 41.0)
    });
    board.send_raw_report(&payload_of(&data));
    wait_view(&gcs, "lo stesso, grezzo", |v| {
        v.reports.get(&0) == Some(&typed)
    });
}

/// Con due bussole, una riuscita e una fallita, «Accetta» è rifiutato: non
/// basta che una sia riuscita (I5).
#[test]
fn accept_only_after_all_success() {
    let (gcs, board) = running(0b11);
    board.send(report(0, MagCalStatus::MAG_CAL_SUCCESS, 8.0));
    board.send(report(1, MagCalStatus::MAG_CAL_FAILED_RADIUS, 8.0));
    wait_view(&gcs, "rapporti", |v| v.phase == MagPhase::Reported);
    mag(&gcs, MagRequest::Accept);
    assert_eq!(refusal(&gcs, 0), CalError::ReportNotGood);
    assert!(board.commands(ACCEPT).is_empty());
    assert_eq!(view(&gcs).phase, MagPhase::Reported);
}

#[test]
fn accept_sends_42425_and_restores_rates() {
    let (gcs, board) = accepting();
    assert_eq!(board.commands(ACCEPT)[0].target_system, 1);
    board.ack(ACCEPT, MavResult::MAV_RESULT_ACCEPTED);
    assert_eq!(next_command(&board, INTERVAL, 191.0).param2, 0.0);
    assert_eq!(next_command(&board, INTERVAL, 192.0).param2, 0.0);
    wait_view(&gcs, "risposta ACCEPTED", |v| {
        v.phase == MagPhase::Finished(MagOutcome::Accepted)
    });
    assert_eq!(gcs.read(|s| s.calib.busy()), None);
    // Una volta sola: dopo la risposta non c'è più niente da accettare.
    mag(&gcs, MagRequest::Accept);
    assert_eq!(refusal(&gcs, 0), CalError::ReportNotGood);
    assert_eq!(board.commands(ACCEPT).len(), 1);
}

/// Dopo la risposta all'«Accetta» il worker rilegge i parametri che la
/// scheda può aver scritto (`COMPASS_DEV_ID*` compresi) e `COMPASS_LEARN`,
/// che lo START scrive; i valori arrivati dopo vanno nella vista (C1, N2,
/// N4).
#[test]
fn accept_rereads_the_compass_parameters() {
    let (gcs, board) = props_confirmed();
    board.serve_params(vec![
        ("COMPASS_OFS_X".to_string(), 0.0),
        ("COMPASS_OFS_Y".to_string(), 0.0),
        ("COMPASS_DEV_ID".to_string(), 97_539.0),
        ("COMPASS_LEARN".to_string(), 2.0),
        ("COMPASS_USE".to_string(), 1.0),
    ]);
    gcs.send(Command::RequestParams);
    assert!(wait_for(&gcs, LONG_WAIT, |s| s
        .params
        .get("COMPASS_OFS_Y")
        .is_some()));
    mag(&gcs, MagRequest::Start { mask: 1 });
    next_command(&board, START, 1.0);
    board.ack(START, MavResult::MAV_RESULT_ACCEPTED);
    progress_all(&gcs, &board, 1);
    board.send(report(0, MagCalStatus::MAG_CAL_SUCCESS, 8.0));
    wait_view(&gcs, "rapporto", |v| v.phase == MagPhase::Reported);
    mag(&gcs, MagRequest::Accept);
    next_command(&board, ACCEPT, 1.0);
    board.ack(ACCEPT, MavResult::MAV_RESULT_FAILED);
    let read = board
        .expect(LONG_WAIT, |m| {
            matches!(m, MavMessage::PARAM_REQUEST_READ(r)
                if r.param_id.to_str() == Ok("COMPASS_OFS_X"))
        })
        .is_some();
    assert!(read, "nessuna rilettura di COMPASS_OFS_X");
    for name in ["COMPASS_DEV_ID", "COMPASS_LEARN"] {
        let reread = |m: &MavMessage| matches!(m, MavMessage::PARAM_REQUEST_READ(r) if r.param_id.to_str() == Ok(name));
        assert!(board.sent_count(reread) > 0, "nessuna rilettura di {name}");
    }
    board.send(param_value("COMPASS_OFS_X", -85.0, 0));
    wait_view(&gcs, "valore riletto", |v| {
        v.params_after.get("COMPASS_OFS_X") == Some(&-85.0)
    });
    let v = view(&gcs);
    assert_eq!(
        v.phase,
        MagPhase::Finished(MagOutcome::AcceptFailed { maybe_saved: 1 })
    );
    // Solo i parametri dell'«Accetta» che la scheda ha nel suo elenco.
    assert_eq!(
        board.sent_count(|m| matches!(m, MavMessage::PARAM_REQUEST_READ(r)
            if r.param_id.to_str() == Ok("COMPASS_USE"))),
        0
    );
}

/// La scheda si arma con il rapporto che aspetta: il worker lo scarta con
/// CANCEL a tutti i calibratori (maschera 0), e l'«Accetta» dopo è
/// rifiutato: gli offset non si scrivono in un veicolo armato.
#[test]
fn armed_refuses_accept() {
    let (gcs, board) = reported_success();
    board.set_armed(true);
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.vehicle.armed));
    wait_view(&gcs, "scartato all'armamento", |v| {
        v.phase == MagPhase::Finished(MagOutcome::Armed)
    });
    let cancels = board.commands(CANCEL);
    assert_eq!(
        cancels.len(),
        2,
        "quello dell'avvio e quello dell'armamento"
    );
    assert_eq!(cancels[1].param1, 0.0);
    mag(&gcs, MagRequest::Accept);
    assert_eq!(refusal(&gcs, 0), CalError::Armed);
    assert!(board.commands(ACCEPT).is_empty());
}

#[test]
fn cancel_is_never_gated() {
    let (gcs, board) = running(1);
    board.set_armed(true);
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.vehicle.armed));
    // Anche senza eliche confermate.
    gcs.send(Command::Calib(CalRequest::PropsRemoved(false)));
    mag(&gcs, MagRequest::Cancel);
    wait_view(&gcs, "annullata", |v| {
        v.phase == MagPhase::Finished(MagOutcome::Cancelled { accept_sent: false })
    });
    let cancels = board.commands(CANCEL);
    assert_eq!(cancels.len(), 2, "quello dell'avvio e quello di adesso");
    assert_eq!(cancels[1], cancels[0]);
    assert!(gcs.read(|s| s.calib.refusals.is_empty()));
    // Le frequenze tornano quelle della scheda.
    assert_eq!(next_command(&board, INTERVAL, 191.0).param2, 0.0);
    assert_eq!(next_command(&board, INTERVAL, 192.0).param2, 0.0);
}

/// Con l'identità della scheda da dimostrare «Avvia» e «Accetta» sono
/// rifiutati, «Annulla» parte (I5).
#[test]
fn identity_gate_blocks_start_and_accept_not_cancel() {
    let (gcs, board) = props_confirmed();
    board.answer_version(false);
    reboot(&board);
    assert!(wait_for(&gcs, LONG_WAIT, |s| !s.link.identity_confirmed));
    // Il riavvio consuma le eliche: si confermano di nuovo.
    gcs.send(Command::Calib(CalRequest::PropsRemoved(true)));
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.calib.props_removed));
    mag(&gcs, MagRequest::Start { mask: 1 });
    assert_eq!(refusal(&gcs, 0), CalError::BoardUnconfirmed);
    no_mag_command(&board);
    // Una calibrazione avviata da altri si riaggancia, e arriva al rapporto.
    progress_all(&gcs, &board, 1);
    board.send(report(0, MagCalStatus::MAG_CAL_SUCCESS, 8.0));
    wait_view(&gcs, "rapporto", |v| {
        v.phase == MagPhase::Reported && v.reattached
    });
    mag(&gcs, MagRequest::Accept);
    assert_eq!(refusal(&gcs, 1), CalError::BoardUnconfirmed);
    assert!(board.commands(ACCEPT).is_empty());
    mag(&gcs, MagRequest::Cancel);
    next_command(&board, CANCEL, 1.0);
    wait_view(&gcs, "annullata", |v| {
        v.phase == MagPhase::Finished(MagOutcome::Cancelled { accept_sent: false })
    });
    assert_eq!(refusals(&gcs), 2);
}

#[test]
fn accel_start_refused_while_mag_runs() {
    let (gcs, board) = running(1);
    gcs.send(Command::Calib(CalRequest::Accel(AccelRequest::Start)));
    assert_eq!(refusal(&gcs, 0), CalError::Busy(Flow::Mag));
    gcs.send(Command::Calib(CalRequest::Accel(AccelRequest::StartGyro)));
    assert_eq!(refusal(&gcs, 1), CalError::Busy(Flow::Mag));
    assert!(board.commands(PREFLIGHT).is_empty());
    assert_eq!(gcs.read(|s| s.calib.accel.phase), AccelPhase::Idle);
}

#[test]
fn mag_start_refused_while_accel_runs() {
    let (gcs, board) = props_confirmed();
    gcs.send(Command::Calib(CalRequest::Accel(AccelRequest::Start)));
    next_command(&board, PREFLIGHT, 0.0);
    assert!(wait_for(&gcs, LONG_WAIT, |s| matches!(
        s.calib.accel.phase,
        AccelPhase::Starting { .. }
    )));
    mag(&gcs, MagRequest::Start { mask: 1 });
    assert_eq!(refusal(&gcs, 0), CalError::Busy(Flow::Accel));
    no_mag_command(&board);
    assert_eq!(view(&gcs).phase, MagPhase::Idle);
}

/// Durante la bussola ogni scrittura dei parametri è rifiutata, come per
/// gli accelerometri (I4).
#[test]
fn writes_are_refused_during_mag_cal() {
    let (gcs, board) = running(1);
    gcs.send(Command::SetParam {
        name: "COMPASS_CAL_FIT".to_string(),
        value: 8.0,
    });
    let logged = first_read(&gcs, |s| s.write_log.back().cloned());
    assert_eq!(
        logged,
        Some((
            "COMPASS_CAL_FIT".to_string(),
            Err(WriteError::CalibrationRunning)
        ))
    );
    assert_eq!(
        board.sent_count(|m| matches!(m, MavMessage::PARAM_SET(_))),
        0
    );
}

#[test]
fn board_restart_interrupts_mag_cal() {
    let (gcs, board) = running(1);
    reboot(&board);
    wait_view(&gcs, "interrotta", |v| {
        v.phase == MagPhase::Finished(MagOutcome::Interrupted { accept_sent: false })
    });
    assert_eq!(gcs.read(|s| s.calib.busy()), None);
}

/// Il silenzio della scheda oltre `LOST_AFTER` (3 s), come quando il Pi
/// riparte davvero: si aspetta Lost, poi la scheda torna con l'heartbeat (e
/// risponde di nuovo alla versione).
fn through_lost(gcs: &Gcs, board: &ScriptedBoard) {
    board.pause_heartbeat(HELD_PAUSE);
    assert!(wait_for(gcs, LONG_WAIT, |s| s.link.state == LinkState::Lost));
    board.end_pause();
    assert!(wait_for(gcs, LONG_WAIT, |s| s.link.state == LinkState::Connected));
}

/// Il riavvio più lungo di Lost: al ritorno l'orologio della scheda è
/// ripartito, e la sessione finisce interrotta dal riavvio, contato una volta.
#[test]
fn a_restart_longer_than_lost_interrupts_mag_cal() {
    let (gcs, board) = running(1);
    marker(&gcs, &board, 0.1, 100_000);
    through_lost(&gcs, &board);
    for time_boot_ms in [100, 140] {
        board.send(MavMessage::ATTITUDE(ATTITUDE_DATA {
            time_boot_ms,
            ..ATTITUDE_DATA::DEFAULT
        }));
    }
    wait_view(&gcs, "interrotta dal riavvio", |v| {
        v.phase == MagPhase::Finished(MagOutcome::Interrupted { accept_sent: false })
    });
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.link.identity_confirmed));
    marker(&gcs, &board, 0.2, 400);
    assert_eq!(gcs.read(|s| (s.link.reboots, s.link.board_changes)), (1, 0));
}

/// Il collegamento perso oltre Lost con la scheda che va avanti (l'orologio
/// continua): non è un riavvio, e la sessione continua dove era, come la
/// calibrazione nel firmware.
#[test]
fn a_link_loss_longer_than_lost_keeps_mag_cal() {
    let (gcs, board) = running(1);
    marker(&gcs, &board, 0.1, 100_000);
    through_lost(&gcs, &board);
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.link.identity_confirmed));
    marker(&gcs, &board, 0.2, 104_000);
    marker(&gcs, &board, 0.3, 104_040);
    board.send(progress(0, 1, 50));
    wait_view(&gcs, "avanzamento dopo il ritorno", |v| {
        v.phase == MagPhase::Running && v.progress.get(&0).is_some_and(|p| p.completion_pct == 50)
    });
    assert_eq!(gcs.read(|s| s.link.reboots), 0);
}

/// Riavvio con un «Accetta» in volo: interrotta con il segno, e un ACK o un
/// rapporto di prima arrivati dopo non cambiano niente (I1, I6).
#[test]
fn late_accept_ack_after_reboot_is_not_an_outcome() {
    let (gcs, board) = accepting();
    reboot(&board);
    wait_view(&gcs, "interrotta", |v| {
        v.phase == MagPhase::Finished(MagOutcome::Interrupted { accept_sent: true })
            && v.accept.is_some_and(|a| a.state == AcceptState::Unknown)
    });
    board.ack(ACCEPT, MavResult::MAV_RESULT_ACCEPTED);
    board.send(report(0, MagCalStatus::MAG_CAL_SUCCESS, 8.0));
    marker(&gcs, &board, 0.5, 1_000);
    let v = view(&gcs);
    assert_eq!(
        v.phase,
        MagPhase::Finished(MagOutcome::Interrupted { accept_sent: true })
    );
    assert_eq!(v.accept.map(|a| a.state), Some(AcceptState::Unknown));
}

/// La scheda si rivela un'altra durante l'«Accetta»: interrotta con il
/// segno, niente della scheda di prima resta, e un ACK o un rapporto di
/// prima non si applicano alla nuova (I6).
#[test]
fn board_change_interrupts_mag_cal() {
    let (gcs, board) = accepting();
    board.send(version(0xBAD_B0A2D));
    wait_view(&gcs, "interrotta", |v| {
        v.phase == MagPhase::Finished(MagOutcome::Interrupted { accept_sent: true })
    });
    let v = view(&gcs);
    assert!(v.reports.is_empty() && v.progress.is_empty() && v.accept.is_none());
    board.ack(ACCEPT, MavResult::MAV_RESULT_ACCEPTED);
    board.send(report(0, MagCalStatus::MAG_CAL_SUCCESS, 8.0));
    marker(&gcs, &board, 0.75, 1_000);
    let after = view(&gcs);
    assert_eq!(after, v);
}

/// «Scollega» con la bussola in corso: CANCEL prima di lasciare la scheda,
/// che altrimenti calibrerebbe senza fine (M3).
#[test]
fn disconnect_cancels_a_running_session() {
    let (gcs, board) = running(1);
    gcs.send(Command::Disconnect);
    next_command(&board, CANCEL, 1.0);
    assert_eq!(board.commands(CANCEL).len(), 2);
    wait_view(&gcs, "a riposo", |v| v.phase == MagPhase::Idle);
}

#[test]
fn stale_progress_is_flagged() {
    let (gcs, board) = running(1);
    // Più di 3 s senza avanzamenti a collegamento vivo.
    wait_view(&gcs, "ferma", |v| v.stale && v.phase == MagPhase::Running);
    board.send(progress(0, 1, 11));
    wait_view(&gcs, "di nuovo viva", |v| {
        !v.stale && v.progress.get(&0).is_some_and(|p| p.completion_pct == 11)
    });
}
