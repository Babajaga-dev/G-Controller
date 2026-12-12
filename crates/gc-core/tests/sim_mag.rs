//! La calibrazione della bussola nel veicolo finto, vista da un ricevitore
//! nudo (`Bare`): comandi, avanzamenti, rapporti e parametri scritti.
//!
//! Qui solo le sequenze dei messaggi, con scadenze generose: i tempi esatti
//! (il ritardo dell'avvio, i fit, lo stop differito, il retry) li provano i
//! test del finto con istanti virtuali (`sim::mag::tests`). Campioni ogni
//! 10 ms e `Tumble { speed: 10.0 }`, ritardo dell'avvio 0 dove non serve.

use std::time::{Duration, Instant};

use gc_core::calc::geodesic::covered_count;
use gc_core::sim::{bench_params, SimMotion};
use mavlink::dialects::ardupilotmega::{
    MagCalStatus, MavCmd, MavMessage, MavResult, COMMAND_LONG_DATA, MAG_CAL_PROGRESS_DATA,
    MAG_CAL_REPORT_DATA, PARAM_REQUEST_READ_DATA,
};
use mavlink::types::CharArray;
use mavlink::Message;

mod common;
use common::bare::Bare;
use common::without_radio_failsafe;

const START: MavCmd = MavCmd::MAV_CMD_DO_START_MAG_CAL;
const ACCEPT: MavCmd = MavCmd::MAV_CMD_DO_ACCEPT_MAG_CAL;
const CANCEL: MavCmd = MavCmd::MAV_CMD_DO_CANCEL_MAG_CAL;
const INTERVAL: MavCmd = MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL;
const ACCEPTED: MavResult = MavResult::MAV_RESULT_ACCEPTED;
const FAILED: MavResult = MavResult::MAV_RESULT_FAILED;
/// La scadenza di un'attesa: una calibrazione intera a 10 ms per campione
/// sta in pochi secondi; questa non conta sulla durata.
const WAIT: Duration = Duration::from_secs(60);
const TUMBLE: SimMotion = SimMotion::Tumble { speed: 10.0 };
const STILL: SimMotion = SimMotion::Still {
    roll_deg: 0.0,
    pitch_deg: 0.0,
    yaw_deg: 0.0,
};

/// I settori coperti alla fine con `TUMBLE`: il passo due chiude a 300
/// campioni distanti 6,3°, che con questo moto toccano circa 55 settori su
/// 80. La soglia lascia margine ai campioni saltati da un sistema carico.
const MIN_SECTORS: usize = 45;

fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}

/// Un finto con i parametri del banco, campioni ogni 10 ms e il movimento
/// dato.
fn bare(motion: SimMotion) -> Bare {
    Bare::with_setup(without_radio_failsafe(bench_params()), |f| {
        f.set_mag_sample_period(ms(10));
        f.set_motion(motion);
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

fn ack(m: &MavMessage, cmd: MavCmd) -> Option<MavResult> {
    match m {
        MavMessage::COMMAND_ACK(a) if a.command == cmd => Some(a.result),
        _ => None,
    }
}

fn progress(m: &MavMessage) -> Option<MAG_CAL_PROGRESS_DATA> {
    match m {
        MavMessage::MAG_CAL_PROGRESS(p) => Some(p.clone()),
        _ => None,
    }
}

fn report(m: &MavMessage) -> Option<MAG_CAL_REPORT_DATA> {
    match m {
        MavMessage::MAG_CAL_REPORT(r) => Some(r.clone()),
        _ => None,
    }
}

fn param_value(m: &MavMessage) -> Option<(String, f32)> {
    match m {
        MavMessage::PARAM_VALUE(p) => Some((p.param_id.to_str().ok()?.to_string(), p.param_value)),
        _ => None,
    }
}

fn text(m: &MavMessage) -> Option<String> {
    match m {
        MavMessage::STATUSTEXT(t) => Some(t.text.to_str().ok()?.to_string()),
        _ => None,
    }
}

/// Riceve fino al primo messaggio per cui `f` dà un valore, entro `WAIT`;
/// restituisce quel valore e i messaggi arrivati prima.
fn until<T>(b: &Bare, f: impl Fn(&MavMessage) -> Option<T>) -> (T, Vec<MavMessage>) {
    let deadline = Instant::now() + WAIT;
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

/// Manda il comando e aspetta il suo ACK: il risultato e i messaggi arrivati
/// dopo l'ACK entro `after`.
fn sent(b: &Bare, m: MavMessage, after: Duration) -> (MavResult, Vec<MavMessage>) {
    let MavMessage::COMMAND_LONG(c) = &m else {
        panic!("atteso un COMMAND_LONG");
    };
    let cmd = c.command;
    b.send(m);
    let (result, _) = until(b, |m| ack(m, cmd));
    (result, b.received(after))
}

/// START della maschera `mask`, retry 0, autosave 0, ritardo `delay_s`.
fn start(mask: f32, delay_s: f32) -> MavMessage {
    command(START, [mask, 0.0, 0.0, delay_s, 0.0, 0.0, 0.0])
}

fn accept(mask: f32) -> MavMessage {
    command(ACCEPT, [mask, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
}

fn interval(id: f32, us: f32) -> MavMessage {
    command(INTERVAL, [id, us, 0.0, 0.0, 0.0, 0.0, 0.0])
}

/// Avvia la bussola 0 senza ritardo e aspetta il primo rapporto: con gli
/// avanzamenti arrivati prima.
fn calibrate(b: &Bare) -> (MAG_CAL_REPORT_DATA, Vec<MAG_CAL_PROGRESS_DATA>) {
    let (result, _) = sent(b, start(1.0, 0.0), Duration::ZERO);
    assert_eq!(result, ACCEPTED);
    let (r, before) = until(b, report);
    (r, before.iter().filter_map(progress).collect())
}

/// Il valore di `name` riletto dalla scheda.
fn read_param(b: &Bare, name: &str) -> f32 {
    b.send(MavMessage::PARAM_REQUEST_READ(PARAM_REQUEST_READ_DATA {
        param_index: -1,
        target_system: 1,
        target_component: 1,
        param_id: CharArray::from(name),
    }));
    until(b, |m| param_value(m).filter(|(n, _)| n == name)).0 .1
}

#[test]
fn sim_mask_fills_while_rotating() {
    let b = bare(TUMBLE);
    sent(&b, interval(191.0, 50_000.0), Duration::ZERO);
    let (r, steps) = calibrate(&b);
    assert_eq!(r.cal_status, MagCalStatus::MAG_CAL_SUCCESS);
    let counts: Vec<usize> = steps
        .iter()
        .map(|p| covered_count(&p.completion_mask))
        .collect();
    let first = counts.iter().copied().find(|c| *c > 0).unwrap_or(0);
    let last = counts.last().copied().unwrap_or(0);
    assert!(last > first, "la maschera non cresce: {counts:?}");
    // La scheda finisce a 300 campioni, non a sfera piena: con questo moto
    // il finto chiude intorno ai 55 settori (vedi il rapporto del task 17).
    assert!(
        last >= MIN_SECTORS,
        "settori alla fine: {last} ({counts:?})"
    );
    // I due passi, in ordine, con il numero del tentativo.
    let statuses: Vec<MagCalStatus> = steps.iter().map(|p| p.cal_status).collect();
    let two = statuses
        .iter()
        .position(|s| *s == MagCalStatus::MAG_CAL_RUNNING_STEP_TWO)
        .expect("passo due mai visto");
    assert!(statuses[..two]
        .iter()
        .all(|s| *s != MagCalStatus::MAG_CAL_RUNNING_STEP_TWO));
    assert!(steps.iter().all(|p| p.attempt == 1 && p.cal_mask == 1));
}

#[test]
fn sim_still_vehicle_stays_in_few_sectors() {
    let b = bare(STILL);
    sent(&b, interval(191.0, 50_000.0), Duration::ZERO);
    let (result, after) = sent(&b, start(1.0, 0.0), ms(3000));
    assert_eq!(result, ACCEPTED);
    let steps: Vec<MAG_CAL_PROGRESS_DATA> = after.iter().filter_map(progress).collect();
    assert!(steps.len() >= 30, "avanzamenti: {}", steps.len());
    let last = steps.last().expect("nessun avanzamento");
    assert_eq!(last.cal_status, MagCalStatus::MAG_CAL_RUNNING_STEP_ONE);
    assert!(covered_count(&last.completion_mask) <= 2);
    // Un solo campione tenuto: 33,3 · 1 / 300 dà 0.
    assert_eq!(last.completion_pct, 0);
    assert!(after.iter().all(|m| report(m).is_none()));
}

#[test]
fn sim_report_repeats_until_accept() {
    let b = bare(TUMBLE);
    sent(&b, interval(192.0, 100_000.0), Duration::ZERO);
    let (first, _) = calibrate(&b);
    let more: Vec<MAG_CAL_REPORT_DATA> = b.received(ms(1000)).iter().filter_map(report).collect();
    assert!(more.len() >= 5, "rapporti ripetuti: {}", more.len());
    assert!(more.iter().all(|r| *r == first));
    assert_eq!(first.cal_mask, 1);
    assert_eq!(first.autosaved, 0);
    let (result, _) = sent(&b, accept(1.0), Duration::ZERO);
    assert_eq!(result, ACCEPTED);
    // Lo stop differito: al più un rapporto ancora in volo, poi niente.
    b.received(ms(200));
    assert!(b.received(ms(1000)).iter().all(|m| report(m).is_none()));
}

#[test]
fn sim_accept_writes_offsets() {
    let b = bare(TUMBLE);
    let (result, after) = sent(&b, start(1.0, 0.0), ms(200));
    assert_eq!(result, ACCEPTED);
    // `_start_calibration` salva `COMPASS_LEARN` = 0, annunciato.
    assert!(after
        .iter()
        .filter_map(param_value)
        .any(|(n, v)| n == "COMPASS_LEARN" && v == 0.0));
    let (r, _) = until(&b, report);
    assert_eq!(r.cal_status, MagCalStatus::MAG_CAL_SUCCESS);
    let (result, after) = sent(&b, accept(1.0), ms(500));
    assert_eq!(result, ACCEPTED);
    let announced: Vec<(String, f32)> = after.iter().filter_map(param_value).collect();
    for (name, value) in [
        ("COMPASS_OFS_X", r.ofs_x),
        ("COMPASS_OFS_Y", r.ofs_y),
        ("COMPASS_OFS_Z", r.ofs_z),
        ("COMPASS_DIA_X", r.diag_x),
        ("COMPASS_ODI_Z", r.offdiag_z),
        ("COMPASS_SCALE", r.scale_factor),
        ("COMPASS_DEV_ID", 658_953.0),
    ] {
        assert!(
            announced.iter().any(|(n, v)| n == name && *v == value),
            "{name} non annunciato: {announced:?}"
        );
    }
    // L'orientamento ritrovato è quello dichiarato: `set_and_save_ifchanged`
    // non scrive e non annuncia niente.
    assert!(
        !announced.iter().any(|(n, _)| n == "COMPASS_ORIENT"),
        "{announced:?}"
    );
    assert_eq!(read_param(&b, "COMPASS_OFS_X"), 62.0);
    // La seconda bussola non c'è: niente scritto per lei.
    assert_eq!(read_param(&b, "COMPASS_OFS2_X"), 0.0);
}

#[test]
fn sim_fail_next_reports_the_status() {
    let b = bare(TUMBLE);
    b.vehicle
        .fail_next_mag_cal(MagCalStatus::MAG_CAL_FAILED_RESIDUALS_HIGH);
    let (r, _) = calibrate(&b);
    assert_eq!(r.cal_status, MagCalStatus::MAG_CAL_FAILED_RESIDUALS_HIGH);
    assert_eq!(r.fitness, 22.0);
    // Il gancio vale una volta: la calibrazione dopo riesce.
    let (result, _) = sent(
        &b,
        command(CANCEL, [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
        Duration::ZERO,
    );
    assert_eq!(result, ACCEPTED);
    // Il CANCEL ferma al prossimo campione: i rapporti vecchi finiscono.
    b.received(ms(300));
    let (r, _) = calibrate(&b);
    assert_eq!(r.cal_status, MagCalStatus::MAG_CAL_SUCCESS);
}

/// L'orologio della scheda (`time_boot_ms`) di un messaggio che lo porta.
fn board_ms(m: &MavMessage) -> Option<u32> {
    match m {
        MavMessage::ATTITUDE(a) => Some(a.time_boot_ms),
        MavMessage::SCALED_IMU2(i) => Some(i.time_boot_ms),
        MavMessage::SCALED_PRESSURE(p) => Some(p.time_boot_ms),
        MavMessage::SCALED_PRESSURE2(p) => Some(p.time_boot_ms),
        MavMessage::GLOBAL_POSITION_INT(g) => Some(g.time_boot_ms),
        MavMessage::SYSTEM_TIME(t) => Some(t.time_boot_ms),
        _ => None,
    }
}

/// I MAG_CAL_PROGRESS mandati dalla scheda fra due suoi messaggi con l'orologio,
/// distanti almeno `span` sull'orologio della scheda, e la loro distanza. Si conta
/// sul tempo della scheda e nell'ordine d'invio, non su una finestra di tempo vero
/// del test: i messaggi in coda da prima o arrivati tardi (il PC carico) non cambiano
/// il conto.
fn progress_over(b: &Bare, span: Duration) -> (u64, u64) {
    let deadline = Instant::now() + WAIT;
    let next = || b.next(deadline).expect("la scheda tace");
    let t0 = loop {
        if let Some(t) = board_ms(&next()) {
            break t;
        }
    };
    let span = span.as_millis() as u32;
    let mut n = 0;
    loop {
        let m = next();
        if progress(&m).is_some() {
            n += 1;
        }
        if let Some(t) = board_ms(&m).filter(|t| t.wrapping_sub(t0) >= span) {
            return (n, u64::from(t.wrapping_sub(t0)));
        }
    }
}

#[test]
fn sim_honours_191_interval() {
    // Ritardo di 30 s: tutto il test in WAITING_TO_START, che manda avanzamenti.
    let b = bare(STILL);
    let (result, _) = sent(&b, start(1.0, 30.0), Duration::ZERO);
    assert_eq!(result, ACCEPTED);
    // L'orologio della scheda: SCALED_PRESSURE (29) ogni 50 ms.
    sent(&b, interval(29.0, 50_000.0), Duration::ZERO);
    // In `t` ms della scheda a un periodo di `p` ms partono al più `t / p + 1`
    // avanzamenti; al meno `t / p - lost`, con `lost` giri persi da una pausa del
    // finto.
    let within =
        |(n, t): (u64, u64), p: u64, lost: u64| (t / p).saturating_sub(lost) <= n && n <= t / p + 1;
    // Di default il flusso EXTRA3 del banco: 2 Hz.
    let got = progress_over(&b, ms(2000));
    assert!(within(got, 500, 1), "a 2 Hz: {got:?}");
    sent(&b, interval(191.0, 100_000.0), Duration::ZERO);
    let got = progress_over(&b, ms(2000));
    assert!(within(got, 100, 5), "a 10 Hz: {got:?}");
    sent(&b, interval(191.0, -1.0), Duration::ZERO);
    assert_eq!(progress_over(&b, ms(1000)).0, 0, "spento");
    sent(&b, interval(191.0, 0.0), Duration::ZERO);
    let got = progress_over(&b, ms(2000));
    assert!(within(got, 500, 1), "di nuovo a 2 Hz: {got:?}");
}

#[test]
fn sim_accept_failed_stops_the_calibrator() {
    let b = bare(TUMBLE);
    b.vehicle
        .fail_next_mag_cal(MagCalStatus::MAG_CAL_FAILED_OFFSETS);
    let (r, _) = calibrate(&b);
    assert_eq!(r.cal_status, MagCalStatus::MAG_CAL_FAILED_OFFSETS);
    let (result, after) = sent(&b, accept(1.0), ms(200));
    assert_eq!(result, FAILED);
    assert!(after.iter().all(|m| param_value(m).is_none()));
    // Fermo: niente più rapporti né avanzamenti.
    assert!(b
        .received(ms(1500))
        .iter()
        .all(|m| report(m).is_none() && progress(m).is_none()));
    assert_eq!(read_param(&b, "COMPASS_OFS_X"), 0.0);
    // Un altro «Accetta» trova il calibratore fermo: ACCEPTED, senza scrivere.
    let (result, after) = sent(&b, accept(1.0), ms(200));
    assert_eq!(result, ACCEPTED);
    assert!(after.iter().all(|m| param_value(m).is_none()));
}

#[test]
fn sim_second_accept_is_accepted_without_saving() {
    let b = bare(TUMBLE);
    let (r, _) = calibrate(&b);
    assert_eq!(r.cal_status, MagCalStatus::MAG_CAL_SUCCESS);
    let (result, after) = sent(&b, accept(1.0), ms(300));
    assert_eq!(result, ACCEPTED);
    assert!(after.iter().any(|m| param_value(m).is_some()));
    // Subito dopo (salvato, lo stop forse non ancora applicato) e più tardi
    // (fermo): ACCEPTED senza nessuna scrittura.
    for wait in [ms(0), ms(500)] {
        b.received(wait);
        let (result, after) = sent(&b, accept(1.0), ms(300));
        assert_eq!(result, ACCEPTED);
        assert!(after.iter().all(|m| param_value(m).is_none()), "{after:?}");
    }
}

#[test]
fn sim_start_needs_a_compass_of_the_mask_and_a_disarmed_board() {
    let b = bare(STILL);
    // La priorità 1 non ha bussola: tutta la maschera è annullata.
    let (result, after) = sent(&b, start(3.0, 0.0), ms(300));
    assert_eq!(result, FAILED);
    assert!(after
        .iter()
        .filter_map(text)
        .any(|t| t == "Compass calibration failed to start"));
    assert!(b.received(ms(1000)).iter().all(|m| progress(m).is_none()));
    b.vehicle.set_armed(true);
    let (result, after) = sent(&b, start(1.0, 0.0), ms(300));
    assert_eq!(result, FAILED);
    let texts: Vec<String> = after.iter().filter_map(text).collect();
    assert!(texts.contains(&"Disarm to allow compass calibration".to_string()));
    // `handle_mag_cal_command` esce prima del testo «failed to start».
    assert!(!texts.contains(&"Compass calibration failed to start".to_string()));
}

#[test]
fn sim_arming_is_refused_while_calibrating() {
    let b = bare(STILL);
    let (result, _) = sent(&b, start(1.0, 10.0), ms(100));
    assert_eq!(result, ACCEPTED);
    let arm = command(
        MavCmd::MAV_CMD_COMPONENT_ARM_DISARM,
        [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    );
    b.send(arm);
    let (refused, before) = until(&b, |m| ack(m, MavCmd::MAV_CMD_COMPONENT_ARM_DISARM));
    assert_ne!(refused, ACCEPTED);
    let texts: Vec<String> = before.iter().filter_map(text).collect();
    assert!(
        texts
            .iter()
            .any(|t| t == "Arm: Compass calibration running"),
        "{texts:?}"
    );
    assert!(!texts.iter().any(|t| t.contains("Compass not calibrated")));
}
