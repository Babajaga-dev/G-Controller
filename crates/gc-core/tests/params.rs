use std::thread;
use std::time::{Duration, Instant};

use gc_core::link::{Command, Gcs, LinkState, Shared};
use gc_core::params::{Download, WriteError, WriteOutcome};
use gc_core::sim::{baseline_params, FakeVehicle};
use mavlink::dialects::ardupilotmega::{MavMessage, MavParamError, MavParamType};

mod common;
use common::{
    count, first_seen, first_seen_within, first_value, listening_gcs, sent_until, set_capacity,
    until_valid, wait_for, without_radio_failsafe, ShortReboot, Silence, HEARTBEAT_FRESH,
    HELD_PAUSE, LONG_WAIT,
};

fn is_connected(s: &Shared) -> bool {
    s.link.state == LinkState::Connected
}

fn complete(s: &Shared) -> bool {
    *s.params.state() == Download::Complete
}

/// Le scritture valgono dal primo heartbeat della scheda dopo la sua risposta
/// alla versione (`uid_proven` nel collegamento): si aspetta la versione, poi
/// un heartbeat trattato dopo averla vista. L'età dell'heartbeat pubblicata
/// cresce fino al prossimo: quando scende, la GCS ne ha trattato uno nuovo,
/// dopo la versione.
fn identity_proven(gcs: &Gcs) {
    assert!(
        wait_for(gcs, LONG_WAIT, |s| s.vehicle.firmware.is_some()),
        "la versione non arriva"
    );
    let mut last = gcs.read(|s| s.link.heartbeat_age);
    let deadline = Instant::now() + LONG_WAIT;
    loop {
        let age = gcs.read(|s| s.link.heartbeat_age);
        if age.is_some_and(|a| last.is_some_and(|l| a < l)) {
            return;
        }
        last = age;
        assert!(
            Instant::now() < deadline,
            "nessun heartbeat dopo la versione"
        );
        thread::sleep(Duration::from_millis(5));
    }
}

/// Il tetto di uno scaricamento, comunque vada avanti. Misurato con 24 cicli a
/// vuoto su 22 processori logici (100 scaricamenti di mille parametri, la
/// rinuncia ai mancanti compresa): mediana 1,8 s, 95% entro 6,3 s, il più
/// lungo 6,45 s; con altre compilazioni in corso nello stesso momento, oltre
/// 10 s.
/// 60 s sono circa 9 volte il più lungo misurato.
const DOWNLOAD_CAP: Duration = Duration::from_secs(60);

/// Aspetta che lo scaricamento finisca con tutto (`Complete`); vedi `finished`.
fn downloaded(gcs: &Gcs, quiet: Duration) -> Result<(), String> {
    match finished(gcs, quiet)? {
        Download::Complete => Ok(()),
        other => Err(format!("scaricamento finito incompleto: {other:?}")),
    }
}

/// Aspetta che lo scaricamento finisca (`Complete` o `Incomplete`, che
/// restituisce), finché va avanti: la scadenza riparte a ogni valore in più. Mille parametri su un sistema carico
/// possono metterci più di `LONG_WAIT`, senza che niente sia fermo. `Err` se
/// per `quiet` più `LONG_WAIT` non arriva niente di nuovo (`quiet` è il
/// silenzio che lo scaricamento fa di suo, per esempio i giri di recupero), o
/// se non finisce entro `DOWNLOAD_CAP` anche andando avanti a goccia.
fn finished(gcs: &Gcs, quiet: Duration) -> Result<Download, String> {
    let start = Instant::now();
    let mut seen = None;
    let mut deadline = start + quiet + LONG_WAIT;
    loop {
        let download = gcs.read(|s| s.params.state().clone());
        if matches!(download, Download::Complete | Download::Incomplete { .. }) {
            return Ok(download);
        }
        if start.elapsed() >= DOWNLOAD_CAP {
            return Err(format!(
                "scaricamento non finito in {DOWNLOAD_CAP:?}: {download:?}"
            ));
        }
        let received = match download {
            Download::Running { received, .. } => Some(received),
            _ => None,
        };
        if received > seen {
            seen = received;
            deadline = Instant::now() + quiet + LONG_WAIT;
        }
        if Instant::now() >= deadline {
            return Err(format!("scaricamento fermo: {download:?}"));
        }
        thread::sleep(Duration::from_millis(5));
    }
}

fn connect(drop_every: usize) -> (Gcs, FakeVehicle) {
    connect_with(drop_every, baseline_params())
}

/// Come `connect(0)`, con il failsafe radio spento: per i test che armano il
/// finto senza MANUAL_CONTROL (`set_armed`, `Silence`, `ShortReboot`).
fn connect_armable() -> (Gcs, FakeVehicle) {
    connect_with(0, without_radio_failsafe(baseline_params()))
}

fn connect_with(drop_every: usize, params: Vec<(String, f32)>) -> (Gcs, FakeVehicle) {
    let (gcs, listen) = listening_gcs();
    // I salti valgono già per la prima richiesta dell'elenco.
    let vehicle = FakeVehicle::with_setup(listen, params, |v| v.drop_every_nth_param(drop_every));
    (gcs, vehicle)
}

#[test]
fn baseline_file_has_1000_params() {
    let params = baseline_params();
    assert_eq!(params.len(), 1000);
    assert!(params.iter().any(|(n, v)| n == "FRAME_CLASS" && *v == 1.0));
}

#[test]
fn downloads_baseline_over_udp() {
    let (gcs, vehicle) = connect(37);
    downloaded(&gcs, Duration::ZERO).unwrap();
    gcs.read(|s| {
        assert_eq!(s.params.iter().count(), 1000);
        assert_eq!(s.params.get("FRAME_CLASS").unwrap().value, 1.0);
    });
    // I mancanti sono stati chiesti uno per uno per indice.
    let reads = vehicle
        .received()
        .iter()
        .filter(|m| matches!(m, MavMessage::PARAM_REQUEST_READ(_)))
        .count();
    assert!(reads >= 1000 / 37, "{reads} richieste per indice");
    vehicle.stop();
}

#[test]
fn stale_after_reboot() {
    let (gcs, vehicle) = connect(0);
    downloaded(&gcs, Duration::ZERO).unwrap();

    // Come un riavvio della scheda, tenuto finché la GCS non è in Lost.
    vehicle.pause_heartbeat(HELD_PAUSE);
    assert!(wait_for(&gcs, LONG_WAIT, |s| {
        s.link.state == LinkState::Lost && *s.params.state() == Download::Stale
    }));
    gcs.read(|s| assert_eq!(s.params.iter().count(), 1000, "i valori restano"));
    vehicle.end_pause();
    assert!(wait_for(&gcs, LONG_WAIT, is_connected));
    downloaded(&gcs, Duration::ZERO).unwrap();
    vehicle.stop();
}

#[test]
fn short_reboot_without_lost_restarts_the_download() {
    // Un riavvio tra 2 e 3 s non porta a Lost. L'heartbeat che torna fa solo
    // chiedere di nuovo i flussi; li manda la scheda ripartita, con il
    // `time_boot_ms` tornato indietro: è il riavvio confermato che fa
    // riscaricare i parametri, una volta sola. Una prova in cui la GCS può
    // essere passata da Lost non dice niente (vedi `ShortReboot`) e si ripete.
    until_valid(short_reboot_restarts_the_download_once);
}

/// Una prova di `short_reboot_without_lost_restarts_the_download`; `Err` con il
/// motivo se non dice niente. Dalla pausa in poi ogni condizione si aspetta al
/// più fino alla scadenza del riavvio (`ShortReboot::remaining`): dopo, la
/// prova non direbbe più niente.
fn short_reboot_restarts_the_download_once() -> Result<(), String> {
    let (gcs, vehicle) = connect_armable();
    downloaded(&gcs, Duration::ZERO).unwrap();
    let lists = || {
        vehicle
            .received()
            .iter()
            .filter(|m| matches!(m, MavMessage::PARAM_REQUEST_LIST(_)))
            .count()
    };
    // Le richieste dell'elenco ripetute (dopo 1,5 s senza valori) partono
    // prima del primo valore, e il finto le registra prima di rispondere:
    // a scaricamento finito il conto è esatto. Più di una vuol dire una
    // scheda zitta per 1,5 s, cioè il carico.
    let initial = lists();
    if initial != 1 {
        return Err(format!(
            "primo scaricamento con {initial} richieste dell'elenco"
        ));
    }

    let reboot = ShortReboot::start(&gcs, &vehicle)?;
    let resumed = first_seen_within(&gcs, reboot.remaining(), |s| s.link.resumed_after_gap == 1)
        .ok_or_else(|| {
            let counts = gcs.read(|s| (s.link.resumed_after_gap, s.link.reboots));
            format!("ripresa non vista entro la scadenza: ripresa e riavvii {counts:?}")
        })?;
    reboot.resumed_in_time(resumed)?;
    let confirmed = wait_for(&gcs, reboot.remaining(), |s| s.link.reboots >= 1);
    let restarted = wait_for(&gcs, reboot.remaining(), |_| lists() >= 2);
    let completed = first_seen_within(&gcs, reboot.remaining(), complete);
    let total = lists();
    reboot.without_lost(resumed, Instant::now()).map_err(|e| {
        format!(
            "{e}; riavvio {confirmed}, ripartito {restarted}, completo {}, elenchi {total}",
            completed.is_some()
        )
    })?;
    // Il secondo scaricamento parte quando la scheda è tornata
    // (`ShortReboot::back`): finito entro 1,5 s da lì, non ha potuto ripetere
    // la richiesta dell'elenco. Più tardi, un'altra richiesta può venire dal
    // carico.
    if total != 2 && completed.is_none_or(|c| c - reboot.back() >= LIST_RETRY) {
        return Err(format!("{total} richieste dell'elenco, scaricamento lento"));
    }
    // Un altro buco di heartbeat dopo la ripresa (il carico) conta come una
    // ripresa in più, a ragione.
    let (resumed_now, reboots) = gcs.read(|s| (s.link.resumed_after_gap, s.link.reboots));
    if resumed_now != 1 {
        return Err(format!("riprese dopo un buco {resumed_now}"));
    }
    assert!(confirmed, "riavvio non confermato");
    assert_eq!(reboots, 1, "riavvii");
    assert!(
        restarted && completed.is_some(),
        "scaricamento: {:?}",
        gcs.read(|s| s.params.state().clone())
    );
    assert_eq!(total, 2);
    vehicle.stop();
    Ok(())
}

#[test]
fn request_params_restarts_on_demand() {
    let (gcs, vehicle) = connect(0);
    downloaded(&gcs, Duration::ZERO).unwrap();
    gcs.send(Command::RequestParams);
    assert!(wait_for(&gcs, LONG_WAIT, |_| {
        vehicle
            .received()
            .iter()
            .filter(|m| matches!(m, MavMessage::PARAM_REQUEST_LIST(_)))
            .count()
            >= 2
    }));
    downloaded(&gcs, Duration::ZERO).unwrap();
    vehicle.stop();
}

/// Il silenzio dopo cui lo scaricamento chiede di nuovo l'elenco o gli indici
/// mancanti (`SILENCE` nei parametri).
const LIST_RETRY: Duration = Duration::from_millis(1500);

/// Quanto si arrende da solo lo scaricamento che non riceve i mancanti: 3 giri
/// e un ultimo silenzio di `LIST_RETRY`.
const GIVE_UP: Duration = Duration::from_millis(4 * 1500);

#[test]
fn gives_up_and_publishes_incomplete_when_reads_are_ignored() {
    // Il finto perde i recuperi: lo scaricamento si arrende e chiude con
    // quello che ha, da incompleto, con il numero dei mancanti. Un ritorno da Lost (il carico) lo fa ricominciare da
    // capo: una prova in cui è successo non dice niente e si ripete (vedi
    // `until_valid`).
    until_valid(gives_up);
}

/// Una prova di `gives_up_and_publishes_incomplete_when_reads_are_ignored`;
/// `Err` con il motivo se non dice niente.
fn gives_up() -> Result<(), String> {
    let (gcs, vehicle) = connect(37);
    vehicle.ignore_param_reads(true);
    assert!(wait_for(&gcs, LONG_WAIT, |s| {
        matches!(s.params.state(), Download::Running { received, .. } if *received > 0)
    }));
    // Dai primi valori: 3 giri da 1,5 s e un ultimo silenzio, circa 6 s, e
    // oltre quelli l'attesa di ogni condizione.
    let ended = finished(&gcs, GIVE_UP);
    let lists = count(&vehicle.received(), is_param_list);
    if lists > 1 {
        return Err(format!("scaricamento ricominciato ({lists} elenchi)"));
    }
    let download = match ended {
        Ok(download) => download,
        Err(e) => panic!("lo scaricamento non si arrende: {e}"),
    };
    let (params, missing) = gcs.read(|s| (s.params.iter().count(), s.params.missing()));
    assert!((900..1000).contains(&params), "{params} parametri");
    assert_eq!(
        download,
        Download::Incomplete {
            received: params,
            total: 1000
        }
    );
    assert_eq!(missing, Some(1000 - params));
    vehicle.stop();
    Ok(())
}

fn wrote(s: &Shared, name: &str, f: impl Fn(&Result<WriteOutcome, WriteError>) -> bool) -> bool {
    s.write_log.iter().any(|(n, r)| n == name && f(r))
}

fn is_param_set(m: &MavMessage) -> bool {
    matches!(m, MavMessage::PARAM_SET(_))
}

fn is_param_list(m: &MavMessage) -> bool {
    matches!(m, MavMessage::PARAM_REQUEST_LIST(_))
}

/// Attesa della rilettura prima di rimandare `PARAM_SET` (`WRITE_WAIT` nei
/// parametri); una scrittura congelata dall'armato la aspetta dall'ultimo
/// invio, poi chiude con `Interrupted`.
const WRITE_WAIT: Duration = Duration::from_secs(1);

/// Quante voci di `name` ha il registro delle scritture.
fn logged(s: &Shared, name: &str) -> usize {
    s.write_log.iter().filter(|(n, _)| n == name).count()
}

/// La voce numero `index` di `name` nel registro, se c'è.
fn entry(s: &Shared, name: &str, index: usize) -> Option<Result<WriteOutcome, WriteError>> {
    s.write_log
        .iter()
        .filter(|(n, _)| n == name)
        .nth(index)
        .map(|(_, r)| *r)
}

/// Una scrittura che la GCS ha trattato (vedi `send_write`).
struct Write {
    name: String,
    /// Preso prima dell'invio buono.
    asked: Instant,
    /// Le voci di `name` nel registro prima dell'invio buono: il suo esito è
    /// la voce dopo.
    logged: usize,
}

/// Lo stato della GCS letto insieme all'esito di una scrittura, quando lo si
/// vede la prima volta.
struct Outcome {
    seen: Instant,
    result: Result<WriteOutcome, WriteError>,
    state: LinkState,
    download: Download,
}

/// Manda la scrittura di `name` e aspetta che la GCS la tratti: in attesa
/// della rilettura o con un esito nel registro. Un rifiuto per l'heartbeat
/// vecchio (`NoFreshHeartbeat`) non dice niente sulla scrittura: il finto
/// manda un heartbeat al secondo, e la GCS lo trova più vecchio di 1,5 s solo
/// se il carico l'ha ritardato. Allora la scrittura si rimanda, al più 5
/// volte; i rifiuti restano nel registro. Gli altri esiti sono della prova.
fn send_write(gcs: &Gcs, name: &str, value: f32) -> Write {
    let mut refused = Vec::new();
    for _ in 0..5 {
        let before = gcs.read(|s| logged(s, name));
        let asked = Instant::now();
        gcs.send(Command::SetParam {
            name: name.into(),
            value,
        });
        let (seen, result) = first_value(gcs, |s| {
            let pending = s.params.pending().any(|n| n == name);
            let result = entry(s, name, before);
            (pending || result.is_some()).then_some(result)
        })
        .expect("la scrittura non parte e non ha esito");
        if result != Some(Err(WriteError::NoFreshHeartbeat)) {
            return Write {
                name: name.into(),
                asked,
                logged: before,
            };
        }
        refused.push(format!(
            "heartbeat vecchio, visto {:?} dopo l'invio",
            seen - asked
        ));
    }
    panic!("scrittura rifiutata 5 volte: {refused:?}");
}

impl Write {
    /// L'esito, aspettato al più `LONG_WAIT`.
    fn outcome(&self, gcs: &Gcs) -> Outcome {
        let (seen, (result, state, download)) = first_value(gcs, |s| {
            entry(s, &self.name, self.logged)
                .map(|r| (r, s.link.state.clone(), s.params.state().clone()))
        })
        .expect("la scrittura non ha esito");
        Outcome {
            seen,
            result,
            state,
            download,
        }
    }
}

/// Nessun PARAM_SET è partito fino all'esito di una scrittura rifiutata: un
/// PARAM_SET mandato insieme al rifiuto partirebbe prima che il rifiuto si
/// veda, e `sent_until` li conta tutti.
fn nothing_sent(vehicle: &FakeVehicle, outcome: &Outcome) {
    let sets = count(&sent_until(vehicle, outcome.seen), is_param_set);
    assert_eq!(sets, 0, "PARAM_SET mandati con il rifiuto");
}

#[test]
fn write_confirmed() {
    let (gcs, vehicle) = connect(0);
    downloaded(&gcs, Duration::ZERO).unwrap();
    identity_proven(&gcs);
    let write = send_write(&gcs, "BATT_CAPACITY", 5000.0);
    assert_eq!(
        write.outcome(&gcs).result,
        Ok(WriteOutcome::Confirmed(5000.0))
    );
    gcs.read(|s| {
        assert_eq!(s.params.get("BATT_CAPACITY").unwrap().value, 5000.0);
        assert_eq!(s.params.pending().count(), 0);
    });
    vehicle.stop();
}

#[test]
fn write_mismatch_reports_readback() {
    let (gcs, vehicle) = connect(0);
    vehicle.clamp_param("BATT_CAPACITY", 4000.0);
    downloaded(&gcs, Duration::ZERO).unwrap();
    identity_proven(&gcs);
    let write = send_write(&gcs, "BATT_CAPACITY", 5000.0);
    assert_eq!(
        write.outcome(&gcs).result,
        Ok(WriteOutcome::Mismatch {
            wanted: 5000.0,
            got: 4000.0,
        })
    );
    gcs.read(|s| assert_eq!(s.params.get("BATT_CAPACITY").unwrap().value, 4000.0));
    vehicle.stop();
}

#[test]
fn write_refused_when_armed() {
    let (gcs, vehicle) = connect_armable();
    downloaded(&gcs, Duration::ZERO).unwrap();
    identity_proven(&gcs);
    vehicle.set_armed(true);
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.vehicle.armed));
    let outcome = send_write(&gcs, "BATT_CAPACITY", 5000.0).outcome(&gcs);
    assert_eq!(outcome.result, Err(WriteError::Armed));
    nothing_sent(&vehicle, &outcome);
    gcs.read(|s| assert_eq!(s.params.get("BATT_CAPACITY").unwrap().value, 3300.0));
    vehicle.stop();
}

#[test]
fn write_timeout_after_three_retries() {
    // Quattro invii senza risposta, poi Timeout. Un buco di heartbeat di più
    // di 3 s (il carico) farebbe passare da Lost, che chiude la scrittura
    // prima: una prova in cui è successo non dice niente e si ripete (vedi
    // `until_valid`).
    until_valid(timed_out_after_four_sends);
}

/// Una prova di `write_timeout_after_three_retries`; `Err` con il motivo se
/// non dice niente.
fn timed_out_after_four_sends() -> Result<(), String> {
    let (gcs, vehicle) = connect(0);
    downloaded(&gcs, Duration::ZERO).unwrap();
    identity_proven(&gcs);
    vehicle.ignore_param_sets(true);
    let outcome = send_write(&gcs, "BATT_CAPACITY", 5000.0).outcome(&gcs);
    let sent = sent_until(&vehicle, outcome.seen);
    passed_without_lost(&outcome, &sent)?;
    assert_eq!(outcome.result, Ok(WriteOutcome::Timeout));
    assert_eq!(count(&sent, is_param_set), 4);
    vehicle.stop();
    Ok(())
}

/// `Ok` se la GCS non è passata da Lost fino all'esito: collegata quando lo
/// si vede, e senza un altro scaricamento (la GCS riscarica i parametri quando
/// torna Connected dopo Lost). `Err` con il motivo, se no.
fn passed_without_lost(outcome: &Outcome, sent: &[MavMessage]) -> Result<(), String> {
    let lists = count(sent, is_param_list);
    if outcome.state == LinkState::Connected && lists == 1 {
        Ok(())
    } else {
        Err(format!(
            "Lost possibile prima dell'esito: {:?}, elenchi {lists}, esito {:?}",
            outcome.state, outcome.result
        ))
    }
}

#[test]
fn unknown_param_is_logged_and_nothing_is_sent() {
    let (gcs, vehicle) = connect(0);
    downloaded(&gcs, Duration::ZERO).unwrap();
    identity_proven(&gcs);
    let outcome = send_write(&gcs, "NO_SUCH_PARAM", 1.0).outcome(&gcs);
    assert_eq!(outcome.result, Err(WriteError::UnknownParam));
    nothing_sent(&vehicle, &outcome);
    vehicle.stop();
}

/// Master (4.8.0-dev, `GCS_Param.cpp` `handle_param_set`): un parametro di
/// sola lettura (`MAV1_DEVID`) riceve «Param write denied», PARAM_ERROR
/// `PERMISSION_DENIED` e il valore che resta. L'esito è «rifiutato dalla
/// scheda» con il motivo e il valore, subito: non un valore diverso né la
/// scadenza dopo quattro invii.
#[test]
fn a_read_only_parameter_is_refused_by_the_board_with_the_reason() {
    let (gcs, vehicle) = connect(0);
    downloaded(&gcs, Duration::ZERO).unwrap();
    identity_proven(&gcs);
    let kept = gcs.read(|s| s.params.get("MAV1_DEVID").map(|p| p.value));
    let kept = kept.expect("MAV1_DEVID è nella baseline");
    let write = send_write(&gcs, "MAV1_DEVID", kept + 1.0);
    let outcome = write.outcome(&gcs);
    assert_eq!(
        outcome.result,
        Ok(WriteOutcome::Refused {
            error: MavParamError::MAV_PARAM_ERROR_PERMISSION_DENIED,
            kept: Some(kept),
        })
    );
    let sets = count(&sent_until(&vehicle, outcome.seen), is_param_set);
    assert_eq!(sets, 1, "una scrittura rifiutata non si rimanda");
    gcs.read(|s| {
        assert_eq!(s.params.get("MAV1_DEVID").map(|p| p.value), Some(kept));
        assert!(!s.params.unsettled("MAV1_DEVID"));
    });
    vehicle.stop();
}

#[test]
fn nan_value_rejected_nothing_sent() {
    let (gcs, vehicle) = connect(0);
    downloaded(&gcs, Duration::ZERO).unwrap();
    identity_proven(&gcs);
    let outcome = send_write(&gcs, "BATT_CAPACITY", f32::NAN).outcome(&gcs);
    assert_eq!(outcome.result, Err(WriteError::InvalidValue));
    nothing_sent(&vehicle, &outcome);
    vehicle.stop();
}

#[test]
fn set_param_while_disconnected_reports_not_connected() {
    let gcs = Gcs::start(Box::new(|| {}));
    gcs.send(set_capacity(5000.0));
    assert!(wait_for(&gcs, LONG_WAIT, |s| {
        wrote(s, "BATT_CAPACITY", |r| *r == Err(WriteError::NotConnected))
    }));
}

#[test]
fn arming_with_a_write_in_flight_ends_interrupted_without_resend() {
    // La scheda si arma con la scrittura in volo: niente reinvii, e dopo 1 s
    // Interrupted. Se la GCS vede l'armato solo dopo il primo reinvio (il
    // carico), quel reinvio è giusto: la prova non dice niente e si ripete
    // (vedi `until_valid`).
    until_valid(interrupted_without_resend);
}

/// Una prova di `arming_with_a_write_in_flight_ends_interrupted_without_resend`;
/// `Err` con il motivo se non dice niente.
fn interrupted_without_resend() -> Result<(), String> {
    let (gcs, vehicle) = connect_armable();
    downloaded(&gcs, Duration::ZERO).unwrap();
    identity_proven(&gcs);
    vehicle.ignore_param_sets(true);
    let write = send_write(&gcs, "BATT_CAPACITY", 5000.0);
    vehicle.set_armed(true);
    let armed = first_seen(&gcs, |s| s.vehicle.armed).expect("l'heartbeat dell'armo non arriva");
    // Il primo reinvio parte almeno 1 s dopo l'invio, che viene dopo `asked`:
    // l'armato visto prima è arrivato prima di lui.
    let armed_after = armed - write.asked;
    if armed_after >= WRITE_WAIT {
        return Err(format!(
            "armato visto {armed_after:?} dopo l'invio: un reinvio può essere partito prima"
        ));
    }
    let outcome = write.outcome(&gcs);
    let sent = sent_until(&vehicle, outcome.seen);
    // Lost (un buco di heartbeat oltre 3 s, il carico) chiude la scrittura a
    // modo suo: la prova non direbbe niente.
    passed_without_lost(&outcome, &sent)?;
    assert_eq!(outcome.result, Ok(WriteOutcome::Interrupted));
    assert_eq!(count(&sent, is_param_set), 1, "PARAM_SET dopo l'armato");
    gcs.read(|s| {
        assert!(!wrote(s, "BATT_CAPACITY", |r| *r == Err(WriteError::Armed)));
    });
    vehicle.stop();
    Ok(())
}

#[test]
fn readback_after_arming_still_confirms() {
    // La rilettura parte solo quando il test la lascia andare, dopo aver visto
    // l'armato: l'ordine non dipende dai tempi. Resta il limite della GCS: una
    // scrittura congelata aspetta la rilettura per 1 s dall'ultimo invio. Una
    // prova in cui la rilettura si vede dopo non dice niente e si ripete (vedi
    // `until_valid`).
    until_valid(confirmed_after_arming);
}

/// Una prova di `readback_after_arming_still_confirms`; `Err` con il motivo se
/// non dice niente.
fn confirmed_after_arming() -> Result<(), String> {
    let (gcs, vehicle) = connect_armable();
    downloaded(&gcs, Duration::ZERO).unwrap();
    identity_proven(&gcs);
    vehicle.hold_param_set_replies(true);
    let write = send_write(&gcs, "BATT_CAPACITY", 5000.0);
    vehicle.set_armed(true);
    let (_, before_readback) = first_value(&gcs, |s| {
        s.vehicle
            .armed
            .then(|| (s.params.pending().count(), logged(s, "BATT_CAPACITY")))
    })
    .expect("l'heartbeat dell'armo non arriva");
    // La liberazione sveglia subito il finto.
    vehicle.hold_param_set_replies(false);
    let outcome = write.outcome(&gcs);
    // L'invio viene dopo `asked`, e la GCS aspetta la rilettura almeno 1 s
    // da lì: tutto quello che si vede prima viene prima di un reinvio e
    // dell'attesa scaduta.
    let took = outcome.seen - write.asked;
    if took >= WRITE_WAIT {
        return Err(format!(
            "rilettura vista {took:?} dopo l'invio: l'attesa può essere scaduta"
        ));
    }
    assert_eq!(
        before_readback,
        (1, write.logged),
        "in attesa e senza esito prima della rilettura"
    );
    assert_eq!(outcome.result, Ok(WriteOutcome::Confirmed(5000.0)));
    vehicle.stop();
    Ok(())
}

/// Il primo stato pubblicato con l'esito della scrittura di BATT_CAPACITY,
/// se c'è.
fn capacity_outcome(s: &Shared) -> Option<Result<WriteOutcome, WriteError>> {
    entry(s, "BATT_CAPACITY", 0)
}

/// I PARAM_SET della scrittura di `write_before_silence`, tutti, contati fino
/// a `closed`, quando la si vede chiusa (`sent_until`): il primo invio e, se
/// l'heartbeat era ancora fresco 1 s dopo, un reinvio. Il secondo reinvio
/// verrebbe almeno 2 s dopo l'ultimo heartbeat, con i reinvii già sospesi
/// (`HEARTBEAT_FRESH`).
fn sent_only_while_fresh(vehicle: &FakeVehicle, closed: Instant) {
    let sets = count(&sent_until(vehicle, closed), is_param_set);
    assert!(
        (1..=2).contains(&sets),
        "{sets} PARAM_SET: reinvii con l'heartbeat vecchio"
    );
}

#[test]
fn write_refused_without_fresh_heartbeat() {
    // La scheda tace e la GCS mostra l'ultimo heartbeat più vecchio di 1,5 s:
    // la scrittura è rifiutata. Una prova in cui la GCS può essere già passata
    // a Lost (allora la rifiuta perché non è collegata) non dice niente e si
    // ripete (vedi `until_valid`).
    until_valid(refused_without_fresh_heartbeat);
}

/// Una prova di `write_refused_without_fresh_heartbeat`; `Err` con il motivo
/// se non dice niente.
fn refused_without_fresh_heartbeat() -> Result<(), String> {
    let (gcs, vehicle) = connect_armable();
    downloaded(&gcs, Duration::ZERO).unwrap();
    identity_proven(&gcs);
    let silence = Silence::start(&gcs, &vehicle);
    // L'età la pubblica la GCS stessa: la scrittura, mandata dopo, trova
    // l'heartbeat almeno così vecchio.
    assert!(wait_for(&gcs, LONG_WAIT, |s| s
        .link
        .heartbeat_age
        .is_some_and(|a| a > HEARTBEAT_FRESH)));
    gcs.send(set_capacity(5000.0));
    let (seen, result) = first_value(&gcs, capacity_outcome).expect("nessun esito");
    silence
        .connected_at(seen)
        .map_err(|e| format!("{e}; esito {result:?}"))?;
    assert_eq!(result, Err(WriteError::NoFreshHeartbeat));
    let sets = count(&sent_until(&vehicle, seen), is_param_set);
    assert_eq!(sets, 0, "PARAM_SET con l'heartbeat vecchio");
    vehicle.stop();
    Ok(())
}

/// La GCS collegata al finto, che non risponde alle scritture, e una
/// scrittura partita all'inizio di un silenzio dell'heartbeat (vedi
/// `Silence`), con l'heartbeat ancora fresco. `Err` con il motivo se la GCS
/// può averla trattata con l'heartbeat già vecchio: la prova non dice niente.
fn write_before_silence() -> Result<(Gcs, FakeVehicle), String> {
    let (gcs, vehicle) = connect_armable();
    downloaded(&gcs, Duration::ZERO).unwrap();
    identity_proven(&gcs);
    vehicle.ignore_param_sets(true);
    let silence = Silence::start(&gcs, &vehicle);
    gcs.send(set_capacity(5000.0));
    let (seen, (pending, outcome)) = first_value(&gcs, |s| {
        let pending = s.params.pending().count();
        let outcome = capacity_outcome(s);
        (pending > 0 || outcome.is_some()).then_some((pending, outcome))
    })
    .expect("la scrittura non parte e non è rifiutata");
    silence
        .fresh_at(seen)
        .map_err(|e| format!("{e}; in attesa {pending}, esito {outcome:?}"))?;
    assert_eq!((pending, outcome), (1, None), "scrittura non partita");
    Ok((gcs, vehicle))
}

/// L'età dell'heartbeat a cui si guarda la scrittura sospesa. Senza la
/// sospensione, il secondo reinvio sarebbe già partito, poco dopo i 2 s
/// dall'ultimo heartbeat; Lost arriva solo dopo 3 s.
const HELD_AT: Duration = Duration::from_millis(2500);

#[test]
fn retries_are_held_while_heartbeat_is_old() {
    // La scrittura parte con l'heartbeat fresco, poi la scheda tace. Con
    // l'heartbeat più vecchio di 1,5 s i reinvii sono sospesi: la scrittura
    // resta in attesa, senza esito, finché il collegamento è vivo. Una prova
    // in cui la GCS passa a Lost prima di farsi vedere con l'heartbeat vecchio
    // non dice niente e si ripete (vedi `until_valid`).
    until_valid(retries_held);
}

/// Una prova di `retries_are_held_while_heartbeat_is_old`; `Err` con il
/// motivo se non dice niente.
fn retries_held() -> Result<(), String> {
    let (gcs, vehicle) = write_before_silence()?;
    // Il primo stato pubblicato con l'heartbeat vecchio di `HELD_AT`, o già
    // senza collegamento: stato, scritture in attesa ed esito letti insieme.
    let (_, (state, pending, outcome)) = first_value(&gcs, |s| {
        let old = s.link.heartbeat_age.is_some_and(|a| a >= HELD_AT);
        (old || s.link.state != LinkState::Connected).then(|| {
            (
                s.link.state.clone(),
                s.params.pending().count(),
                capacity_outcome(s),
            )
        })
    })
    .expect("l'heartbeat non invecchia");
    if state != LinkState::Connected {
        return Err(format!(
            "{state:?} prima che l'heartbeat avesse {HELD_AT:?}: in attesa {pending}, \
             esito {outcome:?}"
        ));
    }
    assert_eq!((pending, outcome), (1, None), "scrittura chiusa");
    // Nessun heartbeat per un minuto: Lost chiude la scrittura. Fino ad
    // allora, nessun reinvio con l'heartbeat vecchio.
    let closed =
        first_seen(&gcs, |s| capacity_outcome(s).is_some()).expect("la scrittura non chiude");
    sent_only_while_fresh(&vehicle, closed);
    vehicle.stop();
    Ok(())
}

#[test]
fn disconnect_closes_the_pending_write_in_the_log() {
    let (gcs, vehicle) = connect(0);
    downloaded(&gcs, Duration::ZERO).unwrap();
    identity_proven(&gcs);
    vehicle.ignore_param_sets(true);
    send_write(&gcs, "BATT_CAPACITY", 5000.0);
    // La scrittura è in volo: Disconnect non la butta senza esito.
    gcs.send(Command::Disconnect);
    assert!(wait_for(&gcs, LONG_WAIT, |s| {
        s.link.state == LinkState::Disconnected
            && wrote(s, "BATT_CAPACITY", |r| *r == Ok(WriteOutcome::Timeout))
    }));
    vehicle.stop();
}

#[test]
fn lost_link_closes_the_write_with_timeout() {
    // La scrittura parte con l'heartbeat fresco, poi la scheda tace: Lost dopo
    // 3 s la chiude con Timeout, insieme, prima dei 4 invii (i reinvii sono
    // sospesi da 1,5 s). Una prova in cui la scrittura può essere partita con
    // l'heartbeat già vecchio non dice niente e si ripete (vedi `until_valid`).
    until_valid(closed_by_lost);
}

/// Una prova di `lost_link_closes_the_write_with_timeout`; `Err` con il
/// motivo se non dice niente.
fn closed_by_lost() -> Result<(), String> {
    let (gcs, vehicle) = write_before_silence()?;
    // Nessun heartbeat per un minuto: Lost arriva. Il primo stato pubblicato
    // con l'esito della scrittura è già Lost.
    let (closed, (state, outcome)) = first_value(&gcs, |s| {
        capacity_outcome(s).map(|outcome| (s.link.state.clone(), outcome))
    })
    .expect("la scrittura non chiude");
    assert_eq!(outcome, Ok(WriteOutcome::Timeout));
    assert_eq!(state, LinkState::Lost, "chiusa prima di Lost");
    sent_only_while_fresh(&vehicle, closed);
    vehicle.stop();
    Ok(())
}

#[test]
fn write_refused_while_downloading() {
    // Un parametro ogni 37 manca e i recuperi restano senza risposta: lo
    // scaricamento resta in corso per circa 6 s, e una scrittura è rifiutata.
    // Una prova in cui la scrittura arriva solo a scaricamento finito (il
    // carico) non dice niente e si ripete (vedi `until_valid`).
    until_valid(refused_while_downloading);
}

/// Una prova di `write_refused_while_downloading`; `Err` con il motivo se non
/// dice niente.
fn refused_while_downloading() -> Result<(), String> {
    let (gcs, vehicle) = connect(37);
    vehicle.ignore_param_reads(true);
    assert!(wait_for(&gcs, LONG_WAIT, |s| {
        s.link.state == LinkState::Connected
            && matches!(s.params.state(), Download::Running { received, .. } if *received > 0)
    }));
    // L'identità confermata, perché il rifiuto sia quello dello scaricamento;
    // lo scaricamento, con le richieste per indice senza risposta, è ancora
    // in corso (se no la prova non dice niente, vedi sotto).
    identity_proven(&gcs);
    let outcome = send_write(&gcs, "BATT_CAPACITY", 5000.0).outcome(&gcs);
    // Ancora in corso quando si vede l'esito, con un solo scaricamento: lo
    // era anche quando la GCS ha trattato la scrittura.
    let running = matches!(outcome.download, Download::Running { .. });
    let lists = count(&sent_until(&vehicle, outcome.seen), is_param_list);
    if !running || lists != 1 {
        return Err(format!(
            "esito {:?} con lo scaricamento {:?}, elenchi {lists}",
            outcome.result, outcome.download
        ));
    }
    assert_eq!(outcome.result, Err(WriteError::Busy));
    nothing_sent(&vehicle, &outcome);
    vehicle.stop();
    Ok(())
}

#[test]
fn integer_param_write_end_to_end() {
    let (gcs, listen) = listening_gcs();
    let vehicle = FakeVehicle::with_setup(listen, baseline_params(), |v| {
        v.set_param_type("FRAME_CLASS", MavParamType::MAV_PARAM_TYPE_INT8);
    });
    downloaded(&gcs, Duration::ZERO).unwrap();
    identity_proven(&gcs);
    gcs.read(|s| {
        let p = s.params.get("FRAME_CLASS").unwrap();
        assert_eq!((p.value, p.kind), (1.0, MavParamType::MAV_PARAM_TYPE_INT8));
    });
    // Un valore non intero per un parametro intero non parte: ArduPilot lo
    // troncherebbe.
    let outcome = send_write(&gcs, "FRAME_CLASS", 2.6).outcome(&gcs);
    assert_eq!(outcome.result, Err(WriteError::InvalidValue));
    nothing_sent(&vehicle, &outcome);
    let outcome = send_write(&gcs, "FRAME_CLASS", 2.0).outcome(&gcs);
    assert_eq!(outcome.result, Ok(WriteOutcome::Confirmed(2.0)));
    // La conferma è la risposta al PARAM_SET: il finto l'ha già ricevuto.
    let set = vehicle.received().into_iter().find_map(|m| match m {
        MavMessage::PARAM_SET(p) => Some(p),
        _ => None,
    });
    let set = set.expect("nessun PARAM_SET");
    assert_eq!(
        (set.param_value, set.param_type),
        (2.0, MavParamType::MAV_PARAM_TYPE_INT8)
    );
    gcs.read(|s| assert_eq!(s.params.get("FRAME_CLASS").unwrap().value, 2.0));
    vehicle.stop();
}

/// Il ritardo della risposta a PARAM_SET in `late_readback_is_logged`: dopo i
/// 4 invii e il Timeout (circa 4 s).
const LATE_REPLY: Duration = Duration::from_millis(4500);

#[test]
fn late_readback_is_logged() {
    // La risposta arriva dopo il Timeout. Una prova in cui il Timeout si vede
    // solo dopo che la prima risposta può essere arrivata, o in cui la GCS può
    // essere passata da Lost (il carico), non dice niente e si ripete (vedi
    // `until_valid`).
    until_valid(late_readback);
}

/// Una prova di `late_readback_is_logged`; `Err` con il motivo se non dice
/// niente.
fn late_readback() -> Result<(), String> {
    let (gcs, vehicle) = connect(0);
    downloaded(&gcs, Duration::ZERO).unwrap();
    identity_proven(&gcs);
    vehicle.delay_param_set_reply(LATE_REPLY);
    let write = send_write(&gcs, "BATT_CAPACITY", 5000.0);
    let outcome = write.outcome(&gcs);
    // La prima risposta parte `LATE_REPLY` dopo che il finto ha ricevuto il
    // primo invio, che viene dopo `asked`: un esito visto prima viene prima
    // di lei.
    let took = outcome.seen - write.asked;
    if took >= LATE_REPLY {
        return Err(format!(
            "esito {:?} visto {took:?} dopo l'invio: la risposta può essere già arrivata",
            outcome.result
        ));
    }
    passed_without_lost(&outcome, &sent_until(&vehicle, outcome.seen))?;
    assert_eq!(outcome.result, Ok(WriteOutcome::Timeout));
    // Un ritorno da Lost riscarica i parametri e dimentica le scritture
    // chiuse: anche dopo il Timeout, la rilettura tardiva vale solo senza.
    let late = first_seen(&gcs, |s| {
        wrote(s, "BATT_CAPACITY", |r| {
            *r == Ok(WriteOutcome::LateReadback(5000.0))
        })
    });
    let lists = count(
        &sent_until(&vehicle, late.unwrap_or_else(Instant::now)),
        is_param_list,
    );
    if lists != 1 {
        return Err(format!(
            "Lost possibile dopo il Timeout: elenchi {lists}, rilettura tardiva {}",
            late.is_some()
        ));
    }
    assert!(late.is_some(), "nessuna rilettura tardiva");
    gcs.read(|s| assert_eq!(s.params.get("BATT_CAPACITY").unwrap().value, 5000.0));
    vehicle.stop();
    Ok(())
}

fn set_esc_calibration(value: f32) -> Command {
    Command::SetParam {
        name: "ESC_CALIBRATION".into(),
        value,
    }
}

/// La scrittura di ESC_CALIBRATION = `v` è confermata e il valore è noto.
fn write_and_settle(gcs: &Gcs, v: f32) {
    gcs.send(set_esc_calibration(v));
    assert!(
        wait_for(gcs, LONG_WAIT, |s| {
            wrote(s, "ESC_CALIBRATION", |r| {
                *r == Ok(WriteOutcome::Confirmed(v))
            }) && s.params.settled("ESC_CALIBRATION") == Some(v)
        }),
        "scrittura di {v} non confermata"
    );
}

/// Dopo la copia in ritardo di `copy`: incerto, l'elenco tiene `kept`, e uno
/// scaricamento chiesto lo rende di nuovo noto.
fn uncertain_until_a_download(gcs: &Gcs, copy: f32, kept: f32) {
    assert!(wait_for(gcs, LONG_WAIT, |s| {
        wrote(s, "ESC_CALIBRATION", |r| {
            *r == Ok(WriteOutcome::Uncertain(copy))
        })
    }));
    gcs.read(|s| {
        assert!(s.params.unsettled("ESC_CALIBRATION"));
        assert_eq!(s.params.settled("ESC_CALIBRATION"), None);
        assert_eq!(s.params.get("ESC_CALIBRATION").unwrap().value, kept);
    });
    gcs.send(Command::RequestParams);
    assert!(wait_for(gcs, LONG_WAIT, |s| {
        s.params.settled("ESC_CALIBRATION") == Some(kept)
    }));
}

#[test]
fn a_late_list_copy_through_the_worker_makes_the_value_uncertain() {
    let (gcs, vehicle) = connect(0);
    assert!(wait_for(&gcs, LONG_WAIT, complete));
    // Le scritture partono solo con l'identità della scheda dimostrata.
    identity_proven(&gcs);
    write_and_settle(&gcs, 3.0);
    // Una copia dell'elenco di prima (0) arriva fuori da uno scaricamento.
    vehicle.replay_param_value("ESC_CALIBRATION", 0.0, true);
    uncertain_until_a_download(&gcs, 0.0, 3.0);
    vehicle.stop();
}

#[test]
fn a_late_copy_of_a_confirmed_reply_through_the_worker_is_uncertain() {
    let (gcs, vehicle) = connect(0);
    assert!(wait_for(&gcs, LONG_WAIT, complete));
    // Le scritture partono solo con l'identità della scheda dimostrata.
    identity_proven(&gcs);
    write_and_settle(&gcs, 1.0);
    write_and_settle(&gcs, 3.0);
    // Una copia della risposta a 1 arriva dopo la conferma di 3.
    vehicle.replay_param_value("ESC_CALIBRATION", 1.0, false);
    uncertain_until_a_download(&gcs, 1.0, 3.0);
    vehicle.stop();
}
