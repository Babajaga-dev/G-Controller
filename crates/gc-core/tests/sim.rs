//! La telemetria del veicolo finto, vista dalla GCS vera e da un ricevitore nudo.
//!
//! Qui solo quello che vale con qualunque carico del sistema: i messaggi
//! partono dopo la richiesta, si fermano dopo lo stop, non sono mai più
//! veloci del chiesto (sull'orologio della scheda, su tutta la serie: vedi
//! `not_faster`). Ogni attesa è di una condizione, con una scadenza generosa;
//! l'unico limite verso l'alto, per il periodo nuovo dell'heartbeat, vale solo
//! quando lo stesso ciclo del finto non è fermo (vedi il test). Il ritmo
//! esatto lo provano i test del finto con istanti virtuali (`sim::tests`).
// REQUEST_DATA_STREAM è superato nel dialetto, ma è proprio quello che si prova.
#![allow(deprecated)]

use std::collections::{BTreeMap, BTreeSet};
use std::thread;
use std::time::{Duration, Instant, SystemTime};

use gc_core::link::{Gcs, Shared};
use gc_core::sim::{bench_params, simulator_params, FakeVehicle, SimMotion};
use gc_core::vehicle::{FirmwareKind, StatusText};
use mavlink::dialects::ardupilotmega::{
    MavCmd, MavDataStream, MavMessage, MavParamType, COMMAND_LONG_DATA, PARAM_SET_DATA,
    REQUEST_DATA_STREAM_DATA,
};
use mavlink::types::CharArray;
use mavlink::Message;

mod common;
use common::bare::{board_ms, median_step, not_faster, not_faster_times, Bare};
use common::{
    first_value, free_udp_addr, listening_gcs, until_valid, wait_for, HELD_PAUSE, LONG_WAIT,
};
use gc_core::sim::with_board_streams_at_0;

/// La GCS vera collegata a un finto, avviato quando la GCS ascolta già, come
/// una scheda già allineata (fix, posizione, casa: i valori del banco).
fn gcs_with_fake() -> (Gcs, FakeVehicle) {
    let (gcs, listen) = listening_gcs();
    let vehicle = FakeVehicle::with_setup(listen, Vec::new(), FakeVehicle::start_aligned);
    (gcs, vehicle)
}

fn command(command: MavCmd, param1: f32, param2: f32) -> MavMessage {
    MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
        param1,
        param2,
        command,
        target_system: 1,
        target_component: 1,
        ..COMMAND_LONG_DATA::DEFAULT
    })
}

fn interval(id: f32, interval_us: f32) -> MavMessage {
    command(MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL, id, interval_us)
}

fn legacy(start_stop: u8, rate: u16) -> MavMessage {
    MavMessage::REQUEST_DATA_STREAM(REQUEST_DATA_STREAM_DATA {
        req_message_rate: rate,
        target_system: 1,
        target_component: 1,
        req_stream_id: MavDataStream::MAV_DATA_STREAM_ALL,
        start_stop,
    })
}

fn is_ack(m: &MavMessage, cmd: MavCmd) -> bool {
    matches!(m, MavMessage::COMMAND_ACK(a) if a.command == cmd)
}

#[test]
fn sim_shorter_heartbeat_period_applies_before_the_scheduled_beat() {
    // Il limite in alto vale solo con il ciclo del finto che gira: una prova
    // con il ciclo fermo dal carico non dice niente e si ripete (vedi
    // `until_valid`).
    until_valid(shorter_heartbeat_period);
}

/// Una prova di `sim_shorter_heartbeat_period_applies_before_the_scheduled_beat`;
/// `Err` con il motivo se non dice niente.
fn shorter_heartbeat_period() -> Result<(), String> {
    // Un heartbeat al minuto e nessun flusso: dopo il primo, il prossimo in
    // programma è fra 60 s, ben oltre `LONG_WAIT`, e niente sveglia il finto.
    let bare = Bare::with_setup(Vec::new(), |v| {
        v.set_heartbeat_period(Duration::from_secs(60))
    });
    // Il periodo più corto vale senza aspettare l'heartbeat in programma:
    // `set_heartbeat_period` sveglia il finto, che lo anticipa. Senza il
    // risveglio, o con il periodo nuovo contato da quello in programma, il
    // prossimo arriverebbe dopo 60 s.
    bare.vehicle.set_heartbeat_period(Duration::from_millis(50));
    assert!(
        bare.wait_message("HEARTBEAT", LONG_WAIT),
        "il periodo nuovo aspetta l'heartbeat in programma"
    );
    // Il ritmo, sull'orologio della scheda, con ATTITUDE ogni 10 ms a fare da
    // orologio. Lo si chiede solo adesso: un flusso sveglia il finto a ogni
    // invio e nasconderebbe un risveglio mancato.
    bare.send(interval(30.0, 10_000.0));
    let clocked = bare.heartbeats_on_the_clock(11, LONG_WAIT);
    assert!(
        clocked.heartbeats.len() >= 11,
        "HEARTBEAT: {}",
        clocked.heartbeats.len()
    );
    // Mai più veloce: gli heartbeat fra il primo e l'ultimo orologio sono
    // partiti fra i loro istanti, e ne stanno al più `span / 50 + 2` (vedi
    // `not_faster`), per quanto in ritardo siano gli invii.
    let (first, last) = (clocked.clock[0], clocked.clock[clocked.clock.len() - 1]);
    let span = last - first;
    // Ogni heartbeat raccolto sta fra il primo orologio e quello che gli dà
    // l'istante, al più l'ultimo.
    let between = clocked.heartbeats.len() as u64;
    assert!(
        between <= (span + 1) / 50 + 2,
        "{between} heartbeat in {span} ms, chiesti uno ogni 50"
    );
    // Il periodo nuovo vale: al più metà del secondo predefinito, lontano anche
    // dai 60 s di prima. Un ciclo del finto fermo dal carico allunga ogni
    // intervallo, e allora l'orologio, chiesto ogni 10 ms dallo stesso ciclo,
    // si allunga con lui: con il suo intervallo mediano oltre 100 ms la misura
    // non dice niente. Il ritmo esatto lo provano
    // `sim::tests::heartbeat_period_change_and_arming` e
    // `sim::tests::the_third_heartbeat_after_any_instant_is_a_period_later`.
    let clock_every = median_step(&clocked.clock);
    let every = median_step(&clocked.heartbeats);
    if clock_every > 100 {
        return Err(format!(
            "ciclo del finto fermo: orologio ogni {clock_every} ms, heartbeat ogni {every}"
        ));
    }
    assert!(every <= 500, "un heartbeat ogni {every} ms, chiesti 50");
    bare.vehicle.stop();
    Ok(())
}

#[test]
fn sim_released_param_set_reply_does_not_wait_for_the_next_heartbeat() {
    // Un heartbeat al minuto e nessun flusso: dopo il primo heartbeat il
    // finto non ha niente in programma, e solo il risveglio della liberazione
    // può far partire la risposta prima del prossimo.
    let bare = Bare::with_setup(vec![("BATT_CAPACITY".to_string(), 3300.0)], |v| {
        v.set_heartbeat_period(Duration::from_secs(60))
    });
    bare.vehicle.hold_param_set_replies(true);
    bare.send(MavMessage::PARAM_SET(PARAM_SET_DATA {
        param_value: 5000.0,
        target_system: 1,
        target_component: 1,
        param_id: CharArray::from("BATT_CAPACITY"),
        param_type: MavParamType::MAV_PARAM_TYPE_REAL32,
    }));
    // Il finto ha ricevuto la scrittura (la registra dopo averla trattata) e
    // ha trattenuto la risposta.
    let deadline = Instant::now() + LONG_WAIT;
    while !bare
        .vehicle
        .received()
        .iter()
        .any(|m| matches!(m, MavMessage::PARAM_SET(_)))
    {
        assert!(Instant::now() < deadline, "PARAM_SET non ricevuta");
        thread::sleep(Duration::from_millis(5));
    }
    let early: Vec<&str> = bare.incoming.try_iter().map(|m| m.message_name()).collect();
    assert!(!early.contains(&"PARAM_VALUE"), "trattenuta: {early:?}");

    bare.vehicle.hold_param_set_replies(false);
    assert!(
        bare.wait_message("PARAM_VALUE", Duration::from_secs(10)),
        "la risposta aspetta il prossimo heartbeat"
    );
    bare.vehicle.stop();
}

#[test]
#[should_panic(expected = "periodo dell'heartbeat sotto il microsecondo")]
fn sim_heartbeat_period_below_a_microsecond_is_refused() {
    let vehicle = FakeVehicle::spawn_udp(free_udp_addr());
    // In µs interi varrebbe 0: il ciclo del finto non ne uscirebbe più.
    vehicle.set_heartbeat_period(Duration::from_nanos(500));
}

#[test]
fn sim_sends_requested_streams() {
    let (gcs, vehicle) = gcs_with_fake();

    assert!(wait_for(&gcs, LONG_WAIT, |s| {
        s.vehicle.attitude.is_some()
            && s.vehicle.gps.is_some_and(|g| g.fix == 3)
            && s.vehicle
                .battery
                .is_some_and(|b| (b.volt - 11.82).abs() < 0.02)
            && s.vehicle
                .imu
                .iter()
                .all(|i| i.is_some_and(|i| i.temp_c.is_some()))
            && s.vehicle.baro.iter().all(Option::is_some)
    }));
    // Mai più veloci del chiesto: i due barometri, chiesti a 5 Hz, con
    // l'orologio della scheda (vedi `not_faster`). Un campione che la GCS non
    // fa vedere, sotto carico, toglie un messaggio dal conto: fra il primo e
    // l'ultimo visto ce ne sono almeno tanti quanti se ne contano.
    let mut times: [Vec<u64>; 2] = Default::default();
    let deadline = Instant::now() + LONG_WAIT;
    while times.iter().any(|t| t.len() < 8) && Instant::now() < deadline {
        let baro = gcs.read(|s| s.vehicle.baro.map(|b| b.map(|b| b.at_ms)));
        for (seen, at) in times.iter_mut().zip(baro) {
            if let Some(at) = at.filter(|at| seen.last() != Some(at)) {
                seen.push(at);
            }
        }
        thread::sleep(Duration::from_millis(5));
    }
    for (i, seen) in times.iter().enumerate() {
        assert!(seen.len() >= 8, "barometro {i}: {} campioni", seen.len());
        not_faster_times(seen, 200);
    }
    vehicle.stop();
}

#[test]
fn sim_silent_without_requests() {
    let bare = Bare::start();
    // Almeno 1 s di scheda dopo il primo heartbeat: un flusso o un testo in
    // programma sarebbero partiti.
    let others = bare.one_board_second();
    assert!(others.is_empty(), "oltre all'heartbeat: {others:?}");
    bare.vehicle.stop();
}

/// I motivi PreArm arrivati, senza limite di tempo.
fn all_prearm(s: &Shared) -> Vec<&StatusText> {
    s.vehicle.prearm_messages(SystemTime::now(), Duration::MAX)
}

#[test]
fn sim_prearm_texts() {
    // I parametri del banco: con la lista vuota non ci sono bussole e «Compass
    // not calibrated» non si dice.
    let (gcs, listen) = listening_gcs();
    let vehicle = FakeVehicle::with_setup(listen, bench_params(), |_| {});

    // Senza override e con FS_THR_ENABLE di fabbrica la radio manca: «RC not
    // found» al posto di «RC not calibrated» (vedi `sim_pilot.rs`).
    assert!(wait_for(&gcs, LONG_WAIT, |s| all_prearm(s)
        .iter()
        .any(|t| t.text == "PreArm: RC not found")));
    let all = gcs.read(|s| {
        all_prearm(s)
            .iter()
            .map(|t| t.text.clone())
            .collect::<Vec<_>>()
    });
    assert!(all.contains(&"PreArm: 3D Accel calibration needed".to_string()));
    assert!(all.contains(&"PreArm: Compass not calibrated".to_string()));
    assert_eq!(gcs.read(|s| s.vehicle.prearm_ok()), Some(false));
    vehicle.stop();
}

#[test]
fn sim_interval_command_starts_and_stops_a_message() {
    let bare = Bare::start();
    // ATTITUDE a 20 Hz, e SCALED_PRESSURE che fa da orologio quando ATTITUDE
    // tace; tutto il resto resta spento.
    bare.send(interval(30.0, 50_000.0));
    bare.send(interval(29.0, 50_000.0));
    let (attitude, others) = bare.take("ATTITUDE", 21, LONG_WAIT);
    assert_eq!(attitude.len(), 21, "ATTITUDE");
    not_faster(&attitude, 50);
    let allowed = BTreeSet::from(["COMMAND_ACK", "HEARTBEAT", "SCALED_PRESSURE", "STATUSTEXT"]);
    assert!(others.is_subset(&allowed), "{others:?}");

    bare.send(interval(30.0, -1.0));
    assert!(
        bare.stops("ATTITUDE", 1500, LONG_WAIT),
        "ATTITUDE non si ferma"
    );
    bare.vehicle.stop();
}

/// Disarmato e a terra il drone finto sta fermo: l'orizzonte artificiale non
/// si muove. Lo stesso armato (motori al minimo, ancora a terra).
#[test]
fn sim_on_the_ground_holds_a_still_attitude() {
    for armed in [false, true] {
        let bare = Bare::with_setup(bench_params(), |f| f.set_armed(armed));
        bare.send(interval(30.0, 50_000.0));
        let (attitude, _) = bare.take("ATTITUDE", 21, LONG_WAIT);
        assert_eq!(attitude.len(), 21, "armato {armed}");
        let angles: Vec<[f32; 6]> = attitude
            .iter()
            .filter_map(|m| match m {
                MavMessage::ATTITUDE(a) => Some([
                    a.roll,
                    a.pitch,
                    a.yaw,
                    a.rollspeed,
                    a.pitchspeed,
                    a.yawspeed,
                ]),
                _ => None,
            })
            .collect();
        assert_eq!(angles.len(), 21);
        for a in &angles {
            assert_eq!(*a, angles[0], "armato {armed}");
            assert_eq!((a[0], a[1], a[3], a[4], a[5]), (0.0, 0.0, 0.0, 0.0, 0.0));
        }
        bare.vehicle.stop();
    }
}

/// I gruppi di dati che muovono figurini e strumenti, nell'ordine in cui la
/// prova li guarda: ATTITUDE, le due IMU (accelerometri e giroscopi), le due
/// bussole, posizione con quota e velocità, i due barometri, VFR_HUD.
const GROUPS: [&str; 9] = [
    "attitude", "imu1", "imu2", "mag1", "mag2", "position", "baro1", "baro2", "hud",
];

/// I gruppi che hanno il rumore dei sensori (gli altri sono pura dinamica).
const NOISY: [&str; 7] = ["imu1", "imu2", "mag1", "mag2", "position", "baro1", "baro2"];

/// Quali `GROUPS` cambiano valore nei messaggi arrivati in `window`; un gruppo
/// mai arrivato fa fallire la prova.
fn moving_groups(bare: &Bare, window: Duration) -> Vec<&'static str> {
    let mut ranges: BTreeMap<&'static str, Vec<(f64, f64)>> = BTreeMap::new();
    let mut note = |group: &'static str, values: &[f64]| {
        let r = ranges
            .entry(group)
            .or_insert_with(|| values.iter().map(|v| (*v, *v)).collect());
        for (e, v) in r.iter_mut().zip(values) {
            e.0 = e.0.min(*v);
            e.1 = e.1.max(*v);
        }
    };
    for m in bare.received(window) {
        match m {
            MavMessage::ATTITUDE(a) => {
                let all = [
                    a.roll,
                    a.pitch,
                    a.yaw,
                    a.rollspeed,
                    a.pitchspeed,
                    a.yawspeed,
                ];
                note("attitude", &all.map(f64::from));
            }
            MavMessage::RAW_IMU(i) => {
                note(
                    "imu1",
                    &[i.xacc, i.yacc, i.zacc, i.xgyro, i.ygyro, i.zgyro].map(f64::from),
                );
                note("mag1", &[i.xmag, i.ymag, i.zmag].map(f64::from));
            }
            MavMessage::SCALED_IMU2(i) => {
                note(
                    "imu2",
                    &[i.xacc, i.yacc, i.zacc, i.xgyro, i.ygyro, i.zgyro].map(f64::from),
                );
                note("mag2", &[i.xmag, i.ymag, i.zmag].map(f64::from));
            }
            MavMessage::GLOBAL_POSITION_INT(g) => {
                let all = [
                    g.lat,
                    g.lon,
                    g.alt,
                    g.relative_alt,
                    g.vx.into(),
                    g.vy.into(),
                ];
                let mut all = all.map(f64::from).to_vec();
                all.extend([f64::from(g.vz), f64::from(g.hdg)]);
                note("position", &all);
            }
            MavMessage::SCALED_PRESSURE(p) => note("baro1", &[f64::from(p.press_abs)]),
            MavMessage::SCALED_PRESSURE2(p) => note("baro2", &[f64::from(p.press_abs)]),
            MavMessage::VFR_HUD(v) => {
                note("hud", &[v.alt, v.climb, v.groundspeed].map(f64::from));
            }
            _ => {}
        }
    }
    for g in GROUPS {
        assert!(ranges.contains_key(g), "manca il gruppo {g}");
    }
    GROUPS
        .into_iter()
        .filter(|g| ranges[g].iter().any(|(lo, hi)| lo != hi))
        .collect()
}

/// Il finto con la scheda nuova del simulatore (`simulator_params`, di fabbrica; quello
/// dell'app parte configurato, `simulator_board`), con tutti i flussi a 30 Hz.
/// Senza il failsafe della radio, che a terra disarmerebbe un drone armato.
fn app_simulator() -> Bare {
    let mut params = simulator_params();
    for (name, value) in &mut params {
        if name == "FS_THR_ENABLE" {
            *value = 0.0;
        }
    }
    let bare = Bare::with_params(params);
    bare.send(legacy(1, 30));
    bare
}

/// Disarmato, a terra e fermo, come il finto dell'app: per alcuni secondi
/// niente di quello che muove figurini e strumenti cambia (assetto, velocità
/// angolari, accelerometri, giroscopi, bussole, posizione, quota, velocità,
/// prua, i due barometri). Il rumore dei sensori si riaccende con l'armo, con
/// un moto comandato (`Tumble`) e con la prova motori, e si rispegne al
/// disarmo.
#[test]
fn the_app_simulator_disarmed_shows_nothing_moving() {
    let bare = app_simulator();
    let window = Duration::from_secs(2);
    assert_eq!(
        moving_groups(&bare, window),
        Vec::<&str>::new(),
        "disarmato"
    );

    // Armato, a terra: tutto il rumore c'è, gruppo per gruppo.
    bare.vehicle.set_armed(true);
    bare.received(Duration::from_millis(500));
    let armed = moving_groups(&bare, window);
    for g in NOISY {
        assert!(armed.contains(&g), "armato: {g} non si muove, {armed:?}");
    }

    // Di nuovo disarmato: si rispegne.
    bare.vehicle.set_armed(false);
    bare.received(Duration::from_millis(500));
    assert_eq!(
        moving_groups(&bare, window),
        Vec::<&str>::new(),
        "disarmato di nuovo"
    );

    // Un moto comandato, come i giri della bussola, anche disarmato.
    bare.vehicle.set_motion(SimMotion::Tumble { speed: 1.0 });
    bare.received(Duration::from_millis(500));
    let tumbling = moving_groups(&bare, window);
    for g in NOISY {
        assert!(
            tumbling.contains(&g),
            "Tumble: {g} non si muove, {tumbling:?}"
        );
    }
    bare.vehicle.set_motion(SimMotion::default());
    bare.received(Duration::from_millis(500));
    assert_eq!(
        moving_groups(&bare, window),
        Vec::<&str>::new(),
        "dopo il Tumble"
    );

    // La prova motori (motore 1, 10 %, 10 s) arma i motori: il rumore c'è.
    bare.send(MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
        param1: 1.0,
        param3: 10.0,
        param4: 10.0,
        param5: 1.0,
        param6: 1.0,
        command: MavCmd::MAV_CMD_DO_MOTOR_TEST,
        target_system: 1,
        target_component: 1,
        ..COMMAND_LONG_DATA::DEFAULT
    }));
    let deadline = Instant::now() + LONG_WAIT;
    while !bare.vehicle.motor_test_active() {
        assert!(Instant::now() < deadline, "la prova motori non parte");
        thread::sleep(Duration::from_millis(10));
    }
    bare.received(Duration::from_millis(300));
    let testing = moving_groups(&bare, window);
    for g in NOISY {
        assert!(
            testing.contains(&g),
            "prova motori: {g} non si muove, {testing:?}"
        );
    }
    bare.vehicle.stop();
}

#[test]
fn sim_interval_zero_means_one_hertz() {
    let bare = Bare::start();
    bare.send(interval(24.0, 0.0));
    // Sei, perché `not_faster` veda anche un finto più veloce di un quarto.
    let (gps, _) = bare.take("GPS_RAW_INT", 6, LONG_WAIT);
    assert_eq!(gps.len(), 6, "GPS_RAW_INT");
    not_faster(&gps, 1000);
    bare.vehicle.stop();
}

#[test]
fn sim_legacy_stream_request_sends_everything_at_4_hz() {
    let bare = Bare::start();
    bare.send(legacy(1, 4));
    let names = [
        "SYS_STATUS",
        "ATTITUDE",
        "GPS_RAW_INT",
        "RAW_IMU",
        "SCALED_IMU2",
        "SCALED_PRESSURE",
        "SCALED_PRESSURE2",
        "BATTERY_STATUS",
        "VFR_HUD",
        "RC_CHANNELS",
        "SERVO_OUTPUT_RAW",
        "GLOBAL_POSITION_INT",
        "EKF_STATUS_REPORT",
    ];
    // Sei per nome, perché `not_faster` veda anche un finto più veloce di un
    // quarto.
    let taken = bare.take_each(&names, 6, LONG_WAIT);
    for name in names {
        let messages = taken.get(name).map(Vec::as_slice).unwrap_or_default();
        assert!(messages.len() >= 6, "{name}: {} messaggi", messages.len());
        // SYS_STATUS, BATTERY_STATUS, VFR_HUD ed EKF_STATUS_REPORT non
        // portano l'orologio.
        if board_ms(&messages[0]).is_some() {
            not_faster(messages, 250);
        }
    }
    bare.vehicle.stop();
}

#[test]
fn sim_answers_autopilot_version_request() {
    let bare = Bare::start();
    bare.send(command(MavCmd::MAV_CMD_REQUEST_MESSAGE, 148.0, 0.0));
    assert!(bare.wait_message("AUTOPILOT_VERSION", LONG_WAIT));
    // Una sola: in almeno 1 s di scheda dopo non ne arriva un'altra.
    let others = bare.one_board_second();
    assert!(!others.contains("AUTOPILOT_VERSION"), "{others:?}");
    bare.vehicle.stop();
}

#[test]
fn sim_values_match_the_bench_board() {
    let (gcs, vehicle) = gcs_with_fake();

    // I valori si prendono nella stessa lettura che li vede tutti: una
    // seconda lettura, dopo, potrebbe trovarne uno già scaduto.
    let (_, v) = first_value(&gcs, |s| {
        let v = &s.vehicle;
        (v.firmware.is_some()
            && v.attitude.is_some()
            && v.gps.is_some()
            && v.imu.iter().all(Option::is_some)
            && v.baro.iter().all(Option::is_some)
            && v.mag_mgauss.is_some()
            && v.battery.is_some()
            && v.rc.is_some()
            && v.servo.is_some()
            && v.prearm_ok().is_some()
            && v.home.is_some()
            && v.flight.position.is_some()
            && v.flight.ekf.is_some()
            && v.flight.power.is_some()
            && v.flight.attitude[1].is_some())
        .then(|| v.clone())
    })
    .expect("valori del veicolo finto incompleti");
    {
        let fw = v.firmware.unwrap();
        assert_eq!((fw.major, fw.minor, fw.patch), (4, 7, 0));
        assert_eq!(fw.kind, FirmwareKind::Official);
        let a = v.attitude.unwrap();
        assert!(a.roll.abs() < 0.06 && a.pitch.abs() < 0.04, "{a:?}");
        let gps = v.gps.unwrap();
        assert_eq!((gps.sats, gps.hdop), (Some(12), Some(0.9)));
        let (imu1, imu2) = (v.imu[0].unwrap(), v.imu[1].unwrap());
        assert!((imu1.acc_g[2] + 1.0).abs() < 0.05 && (imu2.acc_g[2] + 1.0).abs() < 0.05);
        assert_eq!((imu1.temp_c, imu2.temp_c), (Some(38.62), Some(37.10)));
        let (b1, b2) = (v.baro[0].unwrap(), v.baro[1].unwrap());
        assert!((b1.press_hpa - 1005.92).abs() < 0.02 && (b2.press_hpa - 1005.03).abs() < 0.01);
        assert_eq!((b1.temp_c, b2.temp_c), (46.60, 35.50));
        let mag = v.mag_mgauss.unwrap();
        let norm = mag.iter().map(|m| m * m).sum::<f32>().sqrt();
        // Il campo del WMM2025 al banco (45,4384 N, 10,9916 E, 98 m) al 2026,0.
        let model = gc_core::calc::wmm::expected_field(45.4384, 10.9916, 0.098, 2026.0)
            .expect("il banco sta dentro il modello")
            .total_mgauss() as f32;
        assert!(
            (norm - model).abs() < 10.0,
            "campo {norm} mG, modello {model}"
        );
        // Da BATTERY_STATUS è esatta; da SYS_STATUS, se arriva prima, ha
        // qualche mV di rumore.
        let volt = v.battery.unwrap().volt;
        assert!((volt - 11.82).abs() < 0.01, "{volt} V");
        assert_eq!(v.rc.unwrap().count, 0);
        assert_eq!(v.servo, Some([0; 8]));
        assert_eq!(v.prearm_ok(), Some(false));
        // Il drone fermo al banco: casa e posizione sul GPS, posizione
        // garantita dall'EKF, fermo e a quota di casa entro pochi cm.
        let home = v.home.unwrap();
        assert_eq!(
            (home.lat_e7, home.lon_e7, home.alt_mm),
            (454_384_000, 109_916_000, 98_000)
        );
        let (lat, lon) = v.flight.proven_position().expect("posizione garantita");
        assert!((lat - 454_384_000).abs() <= 3 && (lon - 109_916_000).abs() <= 3);
        let p = v.flight.position.unwrap();
        assert!(p.relative_alt_mm.abs() <= 60, "{p:?}");
        assert!(p.vx_cms.abs() <= 3 && p.vy_cms.abs() <= 3 && p.vz_cms.abs() <= 2);
        let ekf = v.flight.ekf.unwrap();
        assert_eq!(ekf.flags, 831);
        assert!(ekf.velocity_var < 0.1 && ekf.compass_var < 0.1, "{ekf:?}");
        let power = v.flight.power.unwrap();
        assert_eq!(
            (power.current_a, power.consumed_mah, power.remaining_pct),
            (Some(0.31), Some(0.0), Some(100))
        );
        assert!(v.flight.attitude[1].unwrap().roll.abs() < 0.06);
    }
    vehicle.stop();
}

/// Con i gruppi di flussi della scheda a 0 (i valori di fabbrica di Copter).
fn bare_without_board_streams() -> Bare {
    Bare::with_setup(with_board_streams_at_0(bench_params()), |_| {})
}

#[test]
fn sim_pause_silences_the_board_until_requested_again() {
    let bare = bare_without_board_streams();
    bare.send(interval(30.0, 50_000.0));
    assert_eq!(bare.take("ATTITUDE", 3, LONG_WAIT).0.len(), 3);

    // La pausa resta finché il finto non ha ricevuto la richiesta qui sotto
    // (la registra anche in pausa): la riceve in pausa, e non la sente.
    bare.vehicle.pause_heartbeat(HELD_PAUSE);
    let request = command(MavCmd::MAV_CMD_REQUEST_MESSAGE, 148.0, 0.0);
    bare.send(request.clone());
    let deadline = Instant::now() + LONG_WAIT;
    while !bare.vehicle.received().contains(&request) {
        assert!(
            Instant::now() < deadline,
            "la richiesta non arriva al finto"
        );
        thread::sleep(Duration::from_millis(5));
    }
    bare.vehicle.end_pause();

    // Un comando nuovo, mandato finché non risponde: la sua conferma arriva
    // solo dopo la pausa. Prima arrivano i messaggi già in volo e, di solito,
    // l'heartbeat della ripresa; niente in risposta alla richiesta della pausa.
    let deadline = Instant::now() + LONG_WAIT;
    let mut before = BTreeSet::new();
    let resumed = loop {
        bare.send(command(MavCmd::MAV_CMD_DO_SET_MODE, 0.0, 0.0));
        match bare.incoming.recv_timeout(
            Duration::from_millis(200).min(deadline.saturating_duration_since(Instant::now())),
        ) {
            Ok(m) if is_ack(&m, MavCmd::MAV_CMD_DO_SET_MODE) => break true,
            Ok(m) => {
                assert!(!is_ack(&m, MavCmd::MAV_CMD_REQUEST_MESSAGE), "ACK in pausa");
                before.insert(m.message_name());
            }
            Err(_) if Instant::now() < deadline => {}
            Err(_) => break false,
        }
    };
    assert!(resumed, "il finto non risponde dopo la pausa");
    assert!(!before.contains("AUTOPILOT_VERSION"), "{before:?}");

    // Dopo la pausa torna l'heartbeat, ma i flussi no: in almeno 1 s di scheda
    // dopo la conferma nessun ATTITUDE. Vanno chiesti di nuovo.
    let after = bare.one_board_second();
    assert!(!after.contains("ATTITUDE"), "{after:?}");
    assert!(!after.contains("AUTOPILOT_VERSION"), "{after:?}");
    bare.send(interval(30.0, 50_000.0));
    assert_eq!(bare.take("ATTITUDE", 3, LONG_WAIT).0.len(), 3);
    bare.vehicle.stop();
}

#[test]
fn sim_pause_ended_at_once_still_reboots_the_board() {
    // Una pausa chiusa subito, magari prima che il finto ne faccia un giro:
    // il riavvio vale lo stesso, e i flussi vanno chiesti di nuovo.
    let bare = bare_without_board_streams();
    bare.send(interval(30.0, 50_000.0));
    assert_eq!(bare.take("ATTITUDE", 3, LONG_WAIT).0.len(), 3);
    bare.vehicle.pause_heartbeat(HELD_PAUSE);
    bare.vehicle.end_pause();
    // Un comando mandato finché non risponde: dopo la sua conferma, in
    // almeno 1 s di scheda, nessun ATTITUDE.
    let deadline = Instant::now() + LONG_WAIT;
    loop {
        bare.send(command(MavCmd::MAV_CMD_DO_SET_MODE, 0.0, 0.0));
        if bare.wait_message("COMMAND_ACK", Duration::from_millis(200)) {
            break;
        }
        assert!(Instant::now() < deadline, "il finto non risponde");
    }
    let after = bare.one_board_second();
    assert!(!after.contains("ATTITUDE"), "{after:?}");
    bare.vehicle.stop();
}

/// Con i parametri del banco (`MAV1_EXTRA1` 4, `MAV1_RAW_SENS` 2) dopo il
/// riavvio la scheda manda da sé quei gruppi, senza richieste: ATTITUDE a
/// 4 Hz con l'orologio ripartito, e niente di quello chiesto prima (20 Hz).
#[test]
fn sim_after_a_reboot_the_board_streams_its_mav1_groups() {
    let bare = Bare::start();
    // L'orologio di prima oltre 30 s: i valori del nuovo avvio si
    // riconoscono.
    bare.vehicle.power_on_earlier(Duration::from_secs(30));
    bare.send(interval(30.0, 50_000.0));
    assert_eq!(bare.take("ATTITUDE", 3, LONG_WAIT).0.len(), 3);
    bare.vehicle.pause_heartbeat(HELD_PAUSE);
    bare.vehicle.end_pause();
    // Il primo ATTITUDE del nuovo avvio, poi sei, mai più fitti di 4 Hz.
    let deadline = Instant::now() + LONG_WAIT;
    loop {
        let (first, _) = bare.take("ATTITUDE", 1, LONG_WAIT);
        if first.first().and_then(board_ms).is_some_and(|t| t < 1000) {
            break;
        }
        assert!(
            Instant::now() < deadline,
            "ATTITUDE del nuovo avvio non arriva"
        );
    }
    let (six, _) = bare.take("ATTITUDE", 6, LONG_WAIT);
    assert_eq!(six.len(), 6);
    not_faster(&six, 250);
    bare.vehicle.stop();
}

#[test]
fn sim_legacy_stop_keeps_interval_streams() {
    let bare = Bare::start();
    bare.send(interval(30.0, 50_000.0));
    bare.send(legacy(1, 10));
    let both = bare.take_each(&["ATTITUDE", "RAW_IMU"], 6, LONG_WAIT);
    let attitude = both.get("ATTITUDE").map(Vec::as_slice).unwrap_or_default();
    let raw_imu = both.get("RAW_IMU").map(Vec::as_slice).unwrap_or_default();
    assert!(attitude.len() >= 6 && raw_imu.len() >= 6, "{both:?}");
    not_faster(attitude, 50);
    not_faster(raw_imu, 100);

    // Lo stop del metodo vecchio ferma solo quello che ha avviato.
    bare.send(legacy(0, 2));
    assert!(
        bare.stops("RAW_IMU", 1500, LONG_WAIT),
        "RAW_IMU non si ferma"
    );
    let (attitude, others) = bare.take("ATTITUDE", 11, LONG_WAIT);
    assert_eq!(attitude.len(), 11, "ATTITUDE dopo lo stop");
    not_faster(&attitude, 50);
    assert!(!others.contains("RAW_IMU"), "{others:?}");
    bare.vehicle.stop();
}

#[test]
fn sim_unknown_or_off_requests_start_no_texts() {
    let bare = Bare::start();
    bare.send(interval(999.0, 100_000.0));
    bare.send(interval(30.0, -1.0));
    // Le due conferme dicono che il finto le ha trattate; i testi partirebbero
    // nello stesso giro, subito dopo: si guarda per almeno 1 s di scheda.
    let (acks, before) = bare.take("COMMAND_ACK", 2, LONG_WAIT);
    assert_eq!(acks.len(), 2);
    let after = bare.one_board_second();
    assert!(
        !before.contains("STATUSTEXT") && !after.contains("STATUSTEXT"),
        "{before:?} {after:?}"
    );
    bare.vehicle.stop();
}
