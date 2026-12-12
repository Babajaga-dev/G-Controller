//! Il veicolo finto visto dalle pagine di configurazione (task 8 del piano
//! «Configurazione»): la batteria «vera» del banco, che il finto legge con i
//! moltiplicatori della scheda come il firmware (`AP_BattMonitor_Analog`), e il
//! filtro notch, i cui parametri compaiono alla rilettura o solo dopo il riavvio
//! (i due modi del banco).
//!
//! Ogni attesa è di una condizione con una scadenza larga; i tempi della
//! scheda (la media di 5 s) sono quelli veri del finto, senza finestre
//! strette. Le formule e le regole pure le provano le prove di `sim::battery`
//! e di `sim::notch`.

use std::collections::BTreeSet;
use std::time::{Duration, Instant};

use gc_core::calc::battery::{amp_scale, volt_mult, Averager, Mean, MIN_SAMPLES, WINDOW};
use gc_core::link::{Command, Gcs, LinkState, Shared};
use gc_core::params::meta::MetaDb;
use gc_core::params::{Download, WriteError, WriteOutcome};
use gc_core::sim::{
    bench_params, FakeVehicle, PIN_NOISE_CA, PIN_NOISE_MV, TRUE_AMPS, TRUE_AMP_PERVLT, TRUE_VOLT,
    TRUE_VOLT_MULT,
};

mod common;
use common::{first_value_within, listening_gcs, wait_for, LONG_WAIT};

/// Il tetto dello scaricamento dei mille parametri del finto, comunque vada
/// avanti (come `REBOOT_DUE_READY` di `tests/link.rs`).
const READY: Duration = Duration::from_secs(60);
/// Dal riavvio al nuovo scaricamento completo.
const REBOOTED: Duration = Duration::from_secs(60);

/// La GCS collegata a un finto con i parametri del banco e la batteria vera di
/// `volt` e `amps`, con lo scaricamento finito e l'identità confermata.
fn bench_with(volt: f32, amps: f32, params: Vec<(String, f32)>) -> (Gcs, FakeVehicle) {
    let (gcs, listen) = listening_gcs();
    let vehicle = FakeVehicle::with_setup(listen, params, |v| v.set_true_battery(volt, amps));
    assert!(
        wait_for(&gcs, READY, |s| {
            s.link.state == LinkState::Connected
                && *s.params.state() == Download::Complete
                && s.link.identity_confirmed
        }),
        "il finto non è pronto: {:?}",
        gcs.read(|s| (s.link.state.clone(), s.params.state().clone()))
    );
    (gcs, vehicle)
}

/// Il finto del banco con la batteria vera di partenza (12,0 V, 0,5 A).
fn bench() -> (Gcs, FakeVehicle) {
    bench_with(TRUE_VOLT, TRUE_AMPS, bench_params())
}

/// Manda la scrittura di `name` e ne aspetta l'esito nel registro; un rifiuto
/// per l'heartbeat vecchio (il carico) si rimanda, al più 5 volte.
fn write(gcs: &Gcs, name: &str, value: f32) -> Result<WriteOutcome, WriteError> {
    for _ in 0..5 {
        let before = gcs.read(|s| s.write_count);
        gcs.send(Command::SetParam {
            name: name.into(),
            value,
        });
        let (_, result) = first_value_within(gcs, Duration::from_secs(30), |s| {
            let new = usize::try_from(s.write_count - before).unwrap_or(usize::MAX);
            s.write_log
                .iter()
                .rev()
                .take(new)
                .find(|(n, _)| n == name)
                .map(|(_, r)| *r)
        })
        .expect("la scrittura non ha esito");
        if result != Err(WriteError::NoFreshHeartbeat) {
            return result;
        }
    }
    panic!("scrittura di {name} rifiutata 5 volte per l'heartbeat vecchio");
}

/// La scrittura è confermata dalla scheda.
fn written(gcs: &Gcs, name: &str, value: f32) {
    match write(gcs, name, value) {
        Ok(WriteOutcome::Confirmed(_)) => {}
        other => panic!("{name} {value} non confermato: {other:?}"),
    }
}

/// La tensione letta dalla scheda è `volt` (±0,01), con un campione della
/// scheda dopo la scrittura.
fn volt_is(gcs: &Gcs, volt: f32) -> bool {
    wait_for(gcs, LONG_WAIT, |s| {
        s.vehicle
            .battery
            .is_some_and(|b| (b.volt - volt).abs() <= 0.01)
    })
}

/// La corrente letta dalla scheda è `amps` (±0,01 A).
fn current_is(gcs: &Gcs, amps: f32) -> bool {
    wait_for(gcs, LONG_WAIT, |s| {
        s.vehicle
            .battery
            .and_then(|b| b.current_a)
            .is_some_and(|a| (a - amps).abs() <= 0.01)
    })
}

#[test]
fn battery_reading_follows_the_multiplier() {
    let (gcs, _vehicle) = bench();
    // Con il 15,7 della scheda la lettura è sbagliata di circa l'1,3 %.
    let wrong = TRUE_VOLT * 15.7 / TRUE_VOLT_MULT;
    assert!(
        volt_is(&gcs, wrong),
        "{:?}",
        gcs.read(|s| s.vehicle.battery)
    );
    // Il moltiplicatore vero dà la tensione vera.
    written(&gcs, "BATT_VOLT_MULT", TRUE_VOLT_MULT);
    assert!(
        volt_is(&gcs, TRUE_VOLT),
        "{:?}",
        gcs.read(|s| s.vehicle.battery)
    );
}

#[test]
fn current_reading_follows_the_pervolt_and_the_offset() {
    let (gcs, vehicle) = bench_with(TRUE_VOLT, 2.5, bench_params());
    // 27,32 della scheda contro i 28,0 veri: 2,5 A vengono letti 2,439 A.
    assert!(current_is(&gcs, 2.5 * 27.32 / TRUE_AMP_PERVLT));
    written(&gcs, "BATT_AMP_PERVLT", TRUE_AMP_PERVLT);
    assert!(current_is(&gcs, 2.5));
    // Un offset sul pin si toglie dalla tensione del pin prima del
    // moltiplicatore: (2,5 / 28 − 0,02) × 28 = 1,94 A.
    written(&gcs, "BATT_AMP_OFFSET", 0.02);
    assert!(current_is(&gcs, 2.5 - 0.02 * TRUE_AMP_PERVLT));
    // Il carico vero cambia la lettura, il resto no.
    vehicle.set_true_battery(TRUE_VOLT, 0.5);
    assert!(current_is(&gcs, 0.5 - 0.02 * TRUE_AMP_PERVLT));
}

/// La corrente vera della prova di taratura, A (ben sopra il rumore).
const CAL_AMPS: f32 = 8.0;

/// La deviazione standard di un campione con rumore uniforme di ampiezza `amp`
/// (`PIN_NOISE_*`) e arrotondato all'unità: `amp²/3 + 1/12`.
fn sample_sigma(amp: f32) -> f32 {
    (amp * amp / 3.0 + 1.0 / 12.0).sqrt()
}

/// L'errore massimo della media di `n` campioni: 3 sigma della media.
fn mean_error(amp: f32, n: usize) -> f32 {
    3.0 * sample_sigma(amp) / (n as f32).sqrt()
}

#[test]
fn calibration_round_trip() {
    let (gcs, _vehicle) = bench_with(TRUE_VOLT, CAL_AMPS, bench_params());
    let mut volts = Averager::new(WINDOW, MIN_SAMPLES);
    let mut amps = Averager::new(WINDOW, MIN_SAMPLES);
    // La media di 5 s di tensione e corrente, come la pagina: un campione per
    // messaggio della scheda.
    let deadline = Instant::now() + Duration::from_secs(90);
    let (volt, amp): (Mean, Mean) = loop {
        let (v, a) = gcs
            .read(|s| {
                s.vehicle
                    .battery
                    .map(|b| (b.volt_sample(), b.current_sample()))
            })
            .unwrap_or(((Instant::now(), f32::NAN), None));
        volts.push(Some(v));
        amps.push(a);
        let now = Instant::now();
        if let (Ok(v), Ok(a)) = (volts.mean(now), amps.mean(now)) {
            break (v, a);
        }
        assert!(now < deadline, "la media di 5 s non arriva");
        std::thread::sleep(Duration::from_millis(20));
    };
    // I dati non sono costanti: la tensione ha il rumore dell'ADC.
    assert!(volt.spread > 0.0, "{volt:?}");
    // La tolleranza è quella di 0,01 della taratura (quantizzazione di 1 mV e
    // 0,01 A) più 3 sigma della media di `samples` campioni: il rumore uniforme
    // di ampiezza `PIN_NOISE_*` e l'arrotondamento danno sigma = sqrt(amp²/3 +
    // 1/12) in mV e cA, e l'errore relativo della media vale quello della taratura.
    let board_mv = TRUE_VOLT * 15.7 / TRUE_VOLT_MULT * 1000.0;
    let board_ca = CAL_AMPS * 27.32 / TRUE_AMP_PERVLT * 100.0;
    let mult_tol = 0.01 + TRUE_VOLT_MULT * mean_error(PIN_NOISE_MV, volt.samples) / board_mv;
    let pervlt_tol = 0.01 + TRUE_AMP_PERVLT * mean_error(PIN_NOISE_CA, amp.samples) / board_ca;
    let new_mult = volt_mult(15.7, volt.value, TRUE_VOLT).expect("tensione");
    assert!(
        (new_mult - TRUE_VOLT_MULT).abs() <= mult_tol,
        "{new_mult} da {volt:?}, tolleranza {mult_tol}"
    );
    let new_pervlt = amp_scale(27.32, 0.0, amp.value, CAL_AMPS).expect("corrente");
    assert!(
        (new_pervlt - TRUE_AMP_PERVLT).abs() <= pervlt_tol,
        "{new_pervlt} da {amp:?}, tolleranza {pervlt_tol}"
    );
    // Scritti i valori calcolati la scheda legge il vero, entro l'errore della
    // taratura (l'effetto sulla lettura) e il rumore.
    written(&gcs, "BATT_VOLT_MULT", new_mult);
    written(&gcs, "BATT_AMP_PERVLT", new_pervlt);
    let volt_tol = 0.01 + TRUE_VOLT * mult_tol / TRUE_VOLT_MULT;
    let amp_tol = 0.01 + CAL_AMPS * pervlt_tol / TRUE_AMP_PERVLT + 0.01;
    assert!(
        reads_within(&gcs, TRUE_VOLT, volt_tol, CAL_AMPS, amp_tol),
        "{:?}",
        gcs.read(|s| s.vehicle.battery)
    );
}

/// La scheda legge `volt` (± `volt_tol`) e `amps` (± `amp_tol`) in un campione
/// solo, con il rumore delle letture: per le prove che dichiarano la tolleranza.
fn reads_within(gcs: &Gcs, volt: f32, volt_tol: f32, amps: f32, amp_tol: f32) -> bool {
    wait_for(gcs, LONG_WAIT, |s| {
        s.vehicle.battery.is_some_and(|b| {
            (b.volt - volt).abs() <= volt_tol
                && b.current_a.is_some_and(|a| (a - amps).abs() <= amp_tol)
        })
    })
}

#[test]
fn the_monitor_type_in_use_changes_only_after_the_reboot() {
    let (gcs, vehicle) = bench();
    assert!(current_is(&gcs, 0.5 * 27.32 / TRUE_AMP_PERVLT));
    // BATT_MONITOR 3: solo la tensione. Scritto, la scheda usa ancora il
    // driver di prima: la corrente resta.
    written(&gcs, "BATT_MONITOR", 3.0);
    let after_write = Instant::now();
    let fresh = first_value_within(&gcs, LONG_WAIT, |s| {
        s.vehicle
            .battery
            .filter(|b| b.current_at.is_some_and(|at| at > after_write))
    });
    assert!(
        fresh.is_some_and(|(_, b)| b
            .current_a
            .is_some_and(|a| (a - 0.5 * 27.32 / TRUE_AMP_PERVLT).abs() <= 0.01)),
        "{fresh:?}"
    );
    // Dopo il riavvio la corrente non è nota (−1 in BATTERY_STATUS): né
    // corrente, né consumo, né carica; la tensione c'è.
    vehicle.reboot_board();
    assert!(
        wait_for(&gcs, REBOOTED, |s| {
            s.link.reboots >= 1
                && s.vehicle.battery.is_some_and(|b| {
                    b.current_a.is_none() && b.consumed_mah.is_none() && b.remaining_pct.is_none()
                })
        }),
        "{:?}",
        gcs.read(|s| (s.link.reboots, s.vehicle.battery))
    );
    assert!(volt_is(&gcs, TRUE_VOLT * 15.7 / TRUE_VOLT_MULT));
}

/// `INS_HNTCH_MODE` nell'elenco della scheda, se c'è.
fn notch_mode(s: &Shared) -> Option<f32> {
    s.params.get("INS_HNTCH_MODE").map(|p| p.value)
}

#[test]
fn notch_params_appear_after_enable_and_reboot_by_default() {
    let (gcs, vehicle) = bench();
    // Con `INS_HNTCH_ENABLE` 0 la scheda non elenca gli altri.
    assert!(gcs.read(|s| s.params.get("INS_HNTCH_ENABLE").is_some()));
    assert_eq!(gcs.read(notch_mode), None);
    // Acceso, ancora niente: l'elenco cambia con l'avvio.
    written(&gcs, "INS_HNTCH_ENABLE", 1.0);
    assert_eq!(gcs.read(notch_mode), None);
    // `reboot_due` dipende dai metadati: se dicono `RebootRequired` il nome
    // aspetta il riavvio, altrimenti l'insieme è vuoto.
    let needs_reboot = MetaDb::embedded()
        .get("INS_HNTCH_ENABLE")
        .is_some_and(|m| m.reboot_required);
    let due = gcs.read(|s| s.reboot_due.clone());
    let expected: BTreeSet<String> = needs_reboot
        .then(|| "INS_HNTCH_ENABLE".to_string())
        .into_iter()
        .collect();
    assert_eq!(due, expected);
    // Dopo il riavvio e lo scaricamento ci sono, con i valori di fabbrica.
    vehicle.reboot_board();
    assert!(
        wait_for(&gcs, REBOOTED, |s| {
            s.link.reboots >= 1
                && s.link.identity_confirmed
                && *s.params.state() == Download::Complete
                && notch_mode(s).is_some()
        }),
        "{:?}",
        gcs.read(|s| (s.link.reboots, s.params.state().clone(), notch_mode(s)))
    );
    for (name, value) in [
        ("INS_HNTCH_MODE", 1.0),
        ("INS_HNTCH_FREQ", 80.0),
        ("INS_HNTCH_BW", 40.0),
        ("INS_HNTCH_ATT", 40.0),
        ("INS_HNTCH_HMNCS", 3.0),
        ("INS_HNTCH_REF", 0.0),
        ("INS_HNTCH_OPTS", 0.0),
        ("INS_HNTCH_FM_RAT", 1.0),
        ("INS_HNTCH_ESCMSK", 0.0),
    ] {
        assert_eq!(
            gcs.read(|s| s.params.get(name).map(|p| p.value)),
            Some(value),
            "{name}"
        );
    }
    assert!(gcs.read(|s| s.reboot_due.is_empty()));
}

/// Un parametro del banco che la prova cambia a bordo come segno della
/// rilettura (`reread`).
const MARK: &str = "BATT_CAPACITY";

/// Rilegge l'elenco dei parametri: la scheda cambia da sé `MARK`, e la rilettura
/// è finita quando la GCS lo vede e lo scaricamento è completo.
fn reread(gcs: &Gcs, vehicle: &FakeVehicle, mark: f32) {
    vehicle.set_board_param(MARK, mark);
    gcs.send(Command::RequestParams);
    assert!(
        wait_for(gcs, READY, |s| {
            s.params.get(MARK).is_some_and(|p| p.value == mark)
                && *s.params.state() == Download::Complete
        }),
        "{:?}",
        gcs.read(|s| s.params.state().clone())
    );
}

#[test]
fn by_default_the_notch_params_are_hidden_and_not_writable_before_the_reboot() {
    let (gcs, vehicle) = bench();
    written(&gcs, "INS_HNTCH_ENABLE", 1.0);
    reread(&gcs, &vehicle, 1111.0);
    assert_eq!(gcs.read(notch_mode), None);
    // Il nome non è nell'elenco: la scrittura non parte.
    assert_eq!(
        write(&gcs, "INS_HNTCH_FREQ", 100.0),
        Err(WriteError::UnknownParam)
    );
}

#[test]
fn with_the_switch_the_notch_params_appear_on_reread_and_are_writable() {
    let (gcs, vehicle) = bench();
    vehicle.notch_visible_at_once(true);
    assert_eq!(gcs.read(notch_mode), None);
    written(&gcs, "INS_HNTCH_ENABLE", 1.0);
    reread(&gcs, &vehicle, 2222.0);
    assert_eq!(gcs.read(notch_mode), Some(1.0));
    // Si scrivono per nome, senza riavvio.
    written(&gcs, "INS_HNTCH_FREQ", 100.0);
    assert_eq!(
        gcs.read(|s| s.params.get("INS_HNTCH_FREQ").map(|p| p.value)),
        Some(100.0)
    );
    // Spento di nuovo, alla rilettura sono nascosti.
    written(&gcs, "INS_HNTCH_ENABLE", 0.0);
    reread(&gcs, &vehicle, 3333.0);
    assert_eq!(gcs.read(notch_mode), None);
}
