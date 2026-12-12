//! Il volo del veicolo finto visto dalla GCS vera (task 9 del piano):
//! accensione, armamento, decollo, casa, traccia, GPS perso, failsafe della
//! radio, ritorno e atterraggio. Il volo finto va con l'orologio vero: ogni
//! attesa è di una condizione, con una scadenza con il nome, lunga quanto il
//! volo ne ha bisogno e non di più. La forma del volo, i tempi esatti, i
//! `flags` dopo 7 e 15 s di GPS perso, i failsafe dell'EKF e della batteria
//! li provano le prove pure di `sim::flight` e di `sim::copter`, senza attese.

use std::time::{Duration, Instant};

use gc_core::link::Gcs;
use gc_core::sim::{baseline_params, FakeVehicle};
use gc_core::vehicle::Vehicle;

mod common;
use common::{first_value_within, listening_gcs, until_valid, wait_for, LONG_WAIT};

/// Dal comando di volo alla quota sopra 20 m (il finto ci arriva a 8 s dal
/// decollo, a 2,5 m/s).
const CLIMB_WAIT: Duration = Duration::from_secs(12);
/// Dal comando di volo alla traccia con più di 5 punti: il finto lascia la
/// verticale di casa a 10 s, accelera per 2 s e poi fa 2 m (un punto) ogni
/// 0,4 s; ci arriva verso i 13 s. Il resto è margine per il carico.
const TRACK_WAIT: Duration = Duration::from_secs(25);
/// Dal comando di ritorno al disarmo: frenata (2 s), ritorno su casa a
/// 10 m/s (al più 10 s), 5 s fermo su casa (`RTL_LOIT_TIME`), discesa da
/// 25 m circa (31 s), 1 s a terra prima del disarmo: circa 50 s. Il resto è
/// margine.
const LANDING_WAIT: Duration = Duration::from_secs(90);
/// I secondi dopo la perdita del GPS in cui la scheda tiene ancora i `flags`
/// 831 sono 7 (`posRetryTimeNoVel_ms`): una lettura dopo questi 6 s non dice
/// più niente sui primi secondi.
const GPS_HOLD: Duration = Duration::from_secs(6);
/// Il tempo della scheda dopo il comando entro cui un failsafe della radio
/// sarebbe già scattato: `RC_FS_TIMEOUT` (1 s) più un secondo.
const RADIO_SETTLE_MS: u32 = 2000;
/// Il fix della scheda appena accesa arriva dopo 30 s (`COLD_FIX_S`): le
/// letture dell'accensione vanno fatte prima.
const COLD_FIX: Duration = Duration::from_secs(30);

/// `GPS_FIX_TYPE_NO_FIX` e `GPS_FIX_TYPE_3D_FIX`.
const NO_FIX: u8 = 1;
const FIX_3D: u8 = 3;
/// MAV_STATE: STANDBY, ACTIVE, CRITICAL.
const STANDBY: u8 = 3;
const ACTIVE: u8 = 4;
const CRITICAL: u8 = 5;
/// MAV_SEVERITY_WARNING, la gravità dei testi del failsafe della radio.
const WARNING: u8 = 4;
/// I flags dell'EKF3 sano con il GPS, e senza origine (`AID_NONE`).
const EKF_HEALTHY: u16 = 831;
const EKF_NO_ORIGIN: u16 = 165;
/// La casa del finto (gradi × 10⁷).
const HOME_E7: (i32, i32) = (454_384_000, 109_916_000);

/// La GCS vera collegata a un finto già allineato, avviato quando la GCS
/// ascolta già.
fn gcs_with_fake() -> (Gcs, FakeVehicle) {
    let (gcs, listen) = listening_gcs();
    let vehicle = FakeVehicle::with_setup(listen, Vec::new(), FakeVehicle::start_aligned);
    (gcs, vehicle)
}

/// Il veicolo del core alla prima lettura in cui `cond` è vera, entro
/// `timeout`; i valori sono tutti della stessa lettura.
fn seen(gcs: &Gcs, timeout: Duration, cond: impl Fn(&Vehicle) -> bool) -> Option<Vehicle> {
    first_value_within(gcs, timeout, |s| {
        cond(&s.vehicle).then(|| s.vehicle.clone())
    })
    .map(|(_, v)| v)
}

/// A terra, collegati, con la posizione garantita e la casa.
fn parked(gcs: &Gcs) -> Vehicle {
    seen(gcs, LONG_WAIT, |v| {
        v.flight.proven_position().is_some() && v.home.is_some() && v.system_status.is_some()
    })
    .expect("il finto a terra non arriva al core")
}

/// L'orologio della scheda (`time_boot_ms` dell'ultimo ATTITUDE).
fn board_ms(v: &Vehicle) -> Option<u32> {
    v.flight.attitude[1].map(|a| a.boot_ms)
}

/// Il veicolo quando l'orologio della scheda è andato oltre `from` di
/// almeno `ms`: tutto quello che la scheda doveva fare in quel tempo è fatto.
fn after_board_ms(gcs: &Gcs, from: &Vehicle, ms: u32) -> Vehicle {
    let start = board_ms(from).expect("orologio della scheda");
    seen(gcs, LONG_WAIT, |v| {
        board_ms(v).is_some_and(|now| now >= start.saturating_add(ms))
    })
    .expect("l'orologio della scheda non va avanti")
}

/// La velocità al suolo nel core, m/s.
fn ground_speed(v: &Vehicle) -> Option<f64> {
    v.flight
        .position
        .map(|p| f64::from(p.vx_cms).hypot(f64::from(p.vy_cms)) / 100.0)
}

/// Un testo della scheda con la gravità `severity` è arrivato.
fn has_text(v: &Vehicle, text: &str, severity: u8) -> bool {
    v.texts
        .iter()
        .any(|t| t.text == text && t.severity == severity)
}

#[test]
fn a_cold_board_has_no_position_and_no_home() {
    let (gcs, listen) = listening_gcs();
    let started = Instant::now();
    let vehicle = FakeVehicle::spawn_udp(listen);
    let v = seen(&gcs, LONG_WAIT, |v| {
        v.flight.ekf.is_some()
            && v.gps.is_some()
            && v.flight.position.is_some()
            && board_ms(v).is_some()
    })
    .expect("la scheda appena accesa non arriva al core");
    assert!(started.elapsed() < COLD_FIX, "letto dopo il fix");
    assert_eq!(v.flight.ekf.map(|e| e.flags), Some(EKF_NO_ORIGIN));
    assert_eq!(v.gps.map(|g| g.fix), Some(NO_FIX));
    assert_eq!(v.home, None);
    assert_eq!(v.flight.proven_position(), None);
    let p = v.flight.position.expect("posizione");
    assert_eq!((p.lat_e7, p.lon_e7), (0, 0));
    // Senza posizione il volo non parte.
    vehicle.fly(true);
    let later = after_board_ms(&gcs, &v, RADIO_SETTLE_MS);
    assert!(started.elapsed() < COLD_FIX, "letto dopo il fix");
    assert!(!later.armed);
    assert_eq!(later.home, None);
    vehicle.stop();
}

#[test]
fn a_flight_reaches_the_core() {
    let (gcs, vehicle) = gcs_with_fake();
    let ground = parked(&gcs);
    assert!(!ground.armed);
    assert_eq!(ground.system_status, Some(STANDBY));

    let ordered = Instant::now();
    vehicle.fly(true);
    let high = seen(&gcs, CLIMB_WAIT, |v| {
        v.armed
            && v.flight
                .position
                .is_some_and(|p| p.relative_alt_mm > 20_000)
    });
    assert!(
        high.is_some(),
        "sopra 20 m non arriva entro {CLIMB_WAIT:?} ({:?} dal comando)",
        ordered.elapsed()
    );

    let v = seen(&gcs, TRACK_WAIT, |v| v.session.track.len() > 5)
        .expect("la traccia del volo non arriva al core");
    assert!(v.armed);
    assert!(v.home.is_some());
    assert_eq!(v.session.arm_events, 1);
    // L'orologio della scheda è coerente fra ATTITUDE e GLOBAL_POSITION_INT:
    // il tempo da armato c'è.
    assert!(v.session.armed_since.is_some());
    assert_eq!(v.mode, Some("Loiter"));
    assert_eq!(v.system_status, Some(ACTIVE));
    vehicle.stop();
}

#[test]
fn gps_loss_reaches_the_core() {
    let (gcs, vehicle) = gcs_with_fake();
    parked(&gcs);
    vehicle.fly(true);
    // In viaggio verso il giro, oltre 3 m/s: una posizione ferma la dice solo
    // la perdita del GPS.
    seen(&gcs, TRACK_WAIT, |v| {
        v.flight.proven_position().is_some() && ground_speed(v).is_some_and(|s| s > 3.0)
    })
    .expect("il finto non parte");

    until_valid(|| {
        vehicle.set_gps_lost(true);
        let lost = Instant::now();
        let fresh = |v: &Vehicle| v.gps.is_some_and(|g| g.fix == NO_FIX);
        let no_fix = seen(&gcs, LONG_WAIT, fresh).expect("il fix perso non arriva al core");
        // Una posizione arrivata dopo il fix perso, e un'altra almeno 1 s dopo.
        let after = Instant::now();
        let first = seen(&gcs, LONG_WAIT, |v| {
            fresh(v) && v.flight.position.is_some_and(|p| p.at > after)
        })
        .expect("la posizione dopo la perdita non arriva");
        let first_at = first.flight.position.map(|p| p.at);
        let second = seen(&gcs, LONG_WAIT, |v| {
            fresh(v)
                && v.flight
                    .position
                    .is_some_and(|p| first_at.is_some_and(|at| p.at > at + Duration::from_secs(1)))
        })
        .expect("la seconda posizione dopo la perdita non arriva");
        let read = lost.elapsed();
        // Perso per meno di 7 s: il GPS che torna vale subito.
        vehicle.set_gps_lost(false);
        assert!(
            wait_for(&gcs, LONG_WAIT, |s| {
                s.vehicle.gps.is_some_and(|g| g.fix == FIX_3D)
                    && s.vehicle.flight.ekf.is_some_and(|e| e.flags == EKF_HEALTHY)
            }),
            "il GPS che torna non arriva al core"
        );
        if read > GPS_HOLD {
            return Err(format!(
                "letto {read:?} dopo la perdita: oltre i primi secondi"
            ));
        }
        for v in [&no_fix, &first, &second] {
            // Nei primi 7 s la scheda tiene la posizione garantita.
            assert_eq!(v.flight.ekf.map(|e| e.flags), Some(EKF_HEALTHY));
            assert!(v.flight.proven_position().is_some());
        }
        let a = first.flight.proven_position().expect("posizione garantita");
        let b = second
            .flight
            .proven_position()
            .expect("posizione garantita");
        // Ferma all'ultimo punto mentre il drone vola a 5 m/s, e mai a zero.
        assert_eq!(a, b);
        assert!(a.0 != 0 && a.1 != 0, "{a:?}");
        Ok(())
    });
    vehicle.stop();
}

#[test]
fn the_radio_failsafe_in_flight_shows_as_critical_and_returns() {
    let (gcs, vehicle) = gcs_with_fake();
    parked(&gcs);
    vehicle.fly(true);
    seen(&gcs, CLIMB_WAIT, |v| {
        v.armed && v.flight.position.is_some_and(|p| p.relative_alt_mm > 3000)
    })
    .expect("il finto non decolla");
    vehicle.set_failsafe(true);
    let v = seen(&gcs, LONG_WAIT, |v| {
        v.system_status == Some(CRITICAL)
            && v.mode == Some("RTL")
            && has_text(v, "Radio Failsafe", WARNING)
    });
    assert!(
        v.is_some_and(|v| v.armed),
        "il failsafe in volo non arriva al core"
    );
    vehicle.set_failsafe(false);
    let v = seen(&gcs, LONG_WAIT, |v| {
        v.system_status == Some(ACTIVE) && has_text(v, "Radio Failsafe Cleared", WARNING)
    });
    // Il modo resta RTL.
    assert!(
        v.is_some_and(|v| v.mode == Some("RTL")),
        "la fine del failsafe non arriva al core"
    );
    vehicle.stop();
}

#[test]
fn a_board_that_never_saw_the_radio_has_no_radio_failsafe() {
    let (gcs, vehicle) = gcs_with_fake();
    let ground = parked(&gcs);
    vehicle.set_failsafe(true);
    let later = after_board_ms(&gcs, &ground, RADIO_SETTLE_MS);
    assert_eq!(later.system_status, Some(STANDBY));
    assert!(!later.texts.iter().any(|t| t.text.starts_with("Radio")));
    vehicle.stop();
}

#[test]
fn landing_disarms_and_keeps_the_track() {
    let (gcs, vehicle) = gcs_with_fake();
    let ground = parked(&gcs);
    assert!(ground.session.track.is_empty());
    assert_eq!(ground.session.arm_events, 0);

    vehicle.fly(true);
    let flying = seen(&gcs, TRACK_WAIT, |v| v.armed && v.session.track.len() > 5)
        .expect("la traccia del volo non arriva al core");
    vehicle.fly(false);
    let returning = seen(&gcs, LONG_WAIT, |v| v.mode == Some("RTL"));
    assert!(
        returning.is_some_and(|v| v.armed),
        "il ritorno non arriva al core"
    );
    let landed = seen(&gcs, LANDING_WAIT, |v| {
        !v.armed && v.flight.proven_position().is_some()
    })
    .expect("il disarmo dopo l'atterraggio non arriva al core");
    assert!(landed.session.track.len() >= flying.session.track.len());
    assert_eq!(landed.session.arm_events, 1);
    assert_eq!(landed.system_status, Some(STANDBY));
    // A terra su casa, alla quota di casa.
    let (lat, lon) = landed
        .flight
        .proven_position()
        .expect("posizione garantita");
    assert!(
        (lat - HOME_E7.0).abs() <= 3 && (lon - HOME_E7.1).abs() <= 3,
        "{lat} {lon}"
    );
    let p = landed.flight.position.expect("posizione");
    assert!(p.relative_alt_mm.abs() <= 60, "{p:?}");
    // Dopo l'atterraggio l'orizzonte sta fermo come prima del decollo: in
    // piano e con la stessa prua fra due campioni, anche dopo qualche secondo.
    let later = after_board_ms(&gcs, &landed, 3000);
    let [Some(before), Some(now)] = later.flight.attitude else {
        panic!("assetto a terra assente");
    };
    assert_eq!((now.roll, now.pitch), (0.0, 0.0));
    assert_eq!((before.roll, before.pitch), (0.0, 0.0));
    assert_eq!(before.yaw, now.yaw);
    vehicle.stop();
}

#[test]
fn a_reboot_disarms_the_board() {
    // Giro 3, M1: dopo un riavvio la scheda è disarmata, anche se l'armo era
    // del volo.
    let (gcs, vehicle) = gcs_with_fake();
    parked(&gcs);
    vehicle.fly(true);
    seen(&gcs, CLIMB_WAIT, |v| v.armed).expect("il finto non si arma");
    vehicle.reboot_board();
    let rebooted = seen(&gcs, LANDING_WAIT, |v| {
        !v.armed && v.mode == Some("Stabilize") && v.system_status == Some(STANDBY)
    });
    assert!(
        rebooted.is_some(),
        "dopo il riavvio la scheda non è disarmata"
    );
    assert!(!vehicle.copter().armed);
    vehicle.stop();
}

#[test]
fn a_dropped_link_keeps_the_flight() {
    // Giro 3, M2: il collegamento che cade non è un riavvio: il drone vola
    // ancora, armato, in Loiter, alla quota del giro.
    let (gcs, vehicle) = gcs_with_fake();
    parked(&gcs);
    vehicle.fly(true);
    seen(&gcs, CLIMB_WAIT, |v| {
        v.armed
            && v.flight
                .position
                .is_some_and(|p| p.relative_alt_mm > 20_000)
    })
    .expect("il finto non sale");
    vehicle.drop_link(Duration::from_secs(3));
    let c = vehicle.copter();
    assert!(c.armed && c.flying && c.mode == 5, "{c:?}");
    let after = Instant::now() + Duration::from_secs(3);
    let back = seen(&gcs, LONG_WAIT + Duration::from_secs(3), |v| {
        v.flight
            .position
            .is_some_and(|p| p.at > after && p.relative_alt_mm > 20_000)
    });
    assert!(
        back.is_some_and(|v| v.armed && v.mode == Some("Loiter")),
        "il volo non continua dopo il collegamento caduto"
    );
    vehicle.stop();
}

#[test]
fn extreme_motion_parameters_keep_the_fake_alive() {
    // Giro 3, I1: con una discesa minuscola e un ritorno altissimo il finto
    // continua a mandare heartbeat e telemetria dopo il comando di ritorno
    // (prima girava senza fine).
    let mut params = baseline_params();
    for (name, value) in [
        ("LAND_SPD_MS", 1e-30_f32),
        ("RTL_ALT_M", 1e9),
        ("RTL_CONE_SLOPE", 0.0),
        ("RTL_CLIMB_MIN_M", 1e9),
    ] {
        if let Some(entry) = params.iter_mut().find(|(n, _)| n == name) {
            entry.1 = value;
        }
    }
    let (gcs, listen) = listening_gcs();
    let vehicle = FakeVehicle::with_setup(listen, params, FakeVehicle::start_aligned);
    parked(&gcs);
    vehicle.fly(true);
    let flying = seen(&gcs, CLIMB_WAIT, |v| v.armed).expect("il finto non si arma");
    vehicle.fly(false);
    let back = seen(&gcs, LONG_WAIT, |v| v.mode == Some("RTL")).expect("il ritorno non parte");
    // L'orologio della scheda va avanti: la telemetria continua.
    let later = after_board_ms(&gcs, &back, 3000);
    assert!(later.armed && later.mode == Some("RTL"));
    assert!(board_ms(&later) > board_ms(&flying));
    vehicle.stop();
}
