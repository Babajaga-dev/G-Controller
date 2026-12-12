//! Le condizioni della fascia dei messaggi (task 6 del piano; spec §7). Testi, icone e
//! colori li dà il task 16 (`pages/volo/alerts.rs`); qui solo quali avvisi valgono e in
//! che ordine.
//!
//! Un dato non noto non accende un avviso come se fosse una lettura cattiva e non lo
//! spegne come se fosse buona: dove la condizione dipende da un dato che manca, c'è
//! l'avviso del dato che manca (`AttitudeMissing`, `BatteryThresholdsUnread`,
//! `BatteryUnknown`, `EkfMissing`, `NoFix { fix: None }`). Fanno eccezione, per la spec
//! §3.1 («nessun avviso» senza dato), `system_status` e i bit di salute di SYS_STATUS. Da
//! non collegati `flight_data` non porta dati dal vivo: la fascia dice solo lo stato del
//! collegamento (mai vuota mentre il collegamento non funziona, salvo la prima apertura) e
//! i messaggi della scheda.

use std::collections::VecDeque;
use std::time::{Duration, SystemTime};

use super::telemetry::Variance;
use super::view::{valid, Att, EkfVerdict, FlightData, FlightParams, LinkPhase};
use crate::vehicle::StatusText;

/// I messaggi della scheda di gravità 0-3 sono avvisi per 30 s dall'arrivo (spec §7;
/// scelta del programma, scritta in `DESIGN.md`).
pub const TEXT_WINDOW: Duration = Duration::from_secs(30);

/// MAV_STATE_CRITICAL: failsafe attivo.
const MAV_STATE_CRITICAL: u8 = 5;
/// MAV_STATE_EMERGENCY.
const MAV_STATE_EMERGENCY: u8 = 6;
/// La gravità più bassa (in numero: la più lieve) che fa un avviso: MAV_SEVERITY_ERROR.
const SEVERE: u8 = 3;
/// Quanti messaggi della scheda al massimo.
const TEXT_ROWS: usize = 2;

/// Un avviso della fascia, nell'ordine della tabella della spec §7 (le righe fra
/// parentesi). Consumatori: lo stato della pagina e la fascia (task 16).
#[derive(Debug, Clone, PartialEq)]
pub enum Alert {
    /// (1) Nessun collegamento aperto. Grigio.
    NoLink,
    /// (2) Collegamento perso da `secs` secondi; `None` quando non si sa da quando (dopo una
    /// riapertura del TCP): testo senza durata, «Collegamento perso: nessun dato dal drone.
    /// I valori scaduti sono segnati con —.».
    LinkLost { secs: Option<u32> },
    /// (2) Il collegamento non si è potuto aprire o il worker si è fermato
    /// (`LinkPhase::Failed`, anche il primo TCP che non si apre). Testo «Collegamento non riuscito: nessun dato dal drone.»;
    /// nome breve «Collegamento non riuscito».
    LinkFailed,
    /// (3) `system_status` 6 con l'heartbeat fresco.
    Emergency,
    /// (4) `system_status` 5 con l'heartbeat fresco.
    Failsafe,
    /// (5) Da collegati, l'ultimo campione d'assetto ha `age` (oltre `ATTITUDE_FRESH`).
    AttitudeStale { age: Duration },
    /// (5) Da collegati, nessun assetto da disegnare: nessun campione (mai arrivato o
    /// scaduto nel core) o l'ultimo con un angolo non finito. Testo: «Assetto non
    /// disponibile.», come nell'HUD (task 12); nome breve quello della riga 5.
    AttitudeMissing,
    /// (6) Ricevitore RC presente, abilitato e non sano.
    RcUnhealthy,
    /// (7) Una varianza non finita: guasto del filtro.
    EkfFault { which: Variance },
    /// (7) La varianza più alta raggiunge `FS_EKF_THRESH`.
    EkfOver {
        which: Variance,
        value: f32,
        threshold: f32,
    },
    /// (8) Tensione sotto `BATT_CRT_VOLT`.
    BatteryCritical { volt: f32, threshold: f32 },
    /// (9) Batteria presente, abilitata e non sana.
    BatteryUnhealthy,
    /// (10) Un messaggio della scheda di gravità 0-3 degli ultimi `TEXT_WINDOW`.
    BoardText {
        at: SystemTime,
        severity: u8,
        text: String,
    },
    /// (11) Tensione sotto `BATT_LOW_VOLT` e non sotto la critica. Ambra.
    BatteryLow { volt: f32, threshold: f32 },
    /// (11) Da collegati, le soglie della batteria non sono lette (scaricamento in corso,
    /// dopo ogni collegamento, riapertura o riavvio; o finito incompleto senza di loro,
    /// `FlightParams::battery_read`): bassa e critica non si possono giudicare. Ambra.
    /// Testo «Soglie della batteria non ancora lette: tensione NN,NN V non giudicata.»,
    /// con la tensione non nota «Soglie della batteria non ancora lette: tensione non
    /// nota.»; nome breve «Soglie batteria».
    BatteryThresholdsUnread { volt: Option<f32> },
    /// (11) Da collegati, con le soglie della batteria lette e almeno una valida,
    /// la tensione non è nota (i flussi tacciono con l'heartbeat vivo). `low` e `critical`
    /// dicono quali soglie valgono. Ambra. Testo «Tensione della batteria non nota:
    /// soglie bassa e critica non controllate.», con una sola «… soglia bassa non
    /// controllata.» o «… soglia critica non controllata.»; nome breve «Batteria».
    BatteryUnknown { low: bool, critical: bool },
    /// (12) Da collegati, nessun EKF_STATUS_REPORT valido. Ambra.
    EkfMissing,
    /// (13) L'EKF segnala dati GPS difettosi. Ambra.
    GpsGlitch,
    /// (14) Da armati, fix sotto il 3D; `None` se GPS_RAW_INT non è noto (testo «Stato del
    /// GPS non ricevuto.»). Ambra.
    NoFix { fix: Option<u8> },
}

impl Alert {
    /// Rosso con la croce; falso per `NoLink` (grigio) e per gli avvisi in ambra
    /// (`BatteryLow`, `BatteryThresholdsUnread`, `BatteryUnknown`, `EkfMissing`,
    /// `GpsGlitch`, `NoFix`).
    pub fn is_bad(&self) -> bool {
        match self {
            Alert::LinkLost { .. }
            | Alert::LinkFailed
            | Alert::Emergency
            | Alert::Failsafe
            | Alert::AttitudeStale { .. }
            | Alert::AttitudeMissing
            | Alert::RcUnhealthy
            | Alert::EkfFault { .. }
            | Alert::EkfOver { .. }
            | Alert::BatteryCritical { .. }
            | Alert::BatteryUnhealthy
            | Alert::BoardText { .. } => true,
            Alert::NoLink
            | Alert::BatteryLow { .. }
            | Alert::BatteryThresholdsUnread { .. }
            | Alert::BatteryUnknown { .. }
            | Alert::EkfMissing
            | Alert::GpsGlitch
            | Alert::NoFix { .. } => false,
        }
    }
}

/// La soglia, se giudica: finita e positiva (anche in uno `FlightParams` costruito a
/// mano, non solo da `FlightParams::read`).
fn usable(threshold: Option<f32>) -> Option<f32> {
    threshold.and_then(valid)
}

/// La tensione e la soglia, se la tensione è nota e sotto la soglia che giudica.
fn below(volt: Option<f32>, threshold: Option<f32>) -> Option<(f32, f32)> {
    let (volt, threshold) = (volt?, usable(threshold)?);
    (volt < threshold).then_some((volt, threshold))
}

/// Il messaggio è di `wall` meno `TEXT_WINDOW` o dopo. Con l'orologio di sistema tornato
/// indietro (un `at` nel futuro) è recente, come per i testi del veicolo.
fn recent(at: SystemTime, wall: SystemTime) -> bool {
    wall.duration_since(at)
        .map_or(true, |age| age <= TEXT_WINDOW)
}

/// Gli avvisi validi, nell'ordine della spec §7. `texts` sono i messaggi della scheda
/// (`Vehicle::texts`, in ordine d'arrivo), `wall` l'ora di sistema di adesso.
pub fn alerts(
    d: &FlightData,
    p: &FlightParams,
    texts: &VecDeque<StatusText>,
    wall: SystemTime,
) -> Vec<Alert> {
    let mut out = Vec::new();
    let connected = d.link == LinkPhase::Connected;
    match d.link {
        LinkPhase::Closed => out.push(Alert::NoLink),
        LinkPhase::Lost { secs } => out.push(Alert::LinkLost { secs }),
        LinkPhase::Failed => out.push(Alert::LinkFailed),
        LinkPhase::Opening | LinkPhase::Connected => {}
    }
    // `system_status` c'è solo con l'heartbeat fresco (`flight_data`).
    match d.system_status {
        Some(MAV_STATE_EMERGENCY) => out.push(Alert::Emergency),
        Some(MAV_STATE_CRITICAL) => out.push(Alert::Failsafe),
        _ => {}
    }
    if connected {
        match d.attitude {
            Att::Stale { age } => out.push(Alert::AttitudeStale { age }),
            Att::Missing => out.push(Alert::AttitudeMissing),
            Att::Fresh { .. } => {}
        }
    }
    if d.rc_unhealthy {
        out.push(Alert::RcUnhealthy);
    }
    match d.ekf {
        EkfVerdict::Fault { which } => out.push(Alert::EkfFault { which }),
        EkfVerdict::Over {
            which,
            value,
            threshold,
        } => out.push(Alert::EkfOver {
            which,
            value,
            threshold,
        }),
        EkfVerdict::Ok | EkfVerdict::NoVerdict { .. } | EkfVerdict::Missing => {}
    }
    let critical = below(d.volt, p.batt_crt_volt);
    if let Some((volt, threshold)) = critical {
        out.push(Alert::BatteryCritical { volt, threshold });
    }
    if d.battery_unhealthy {
        out.push(Alert::BatteryUnhealthy);
    }
    // I più recenti sono in fondo (`Vehicle::texts`, in ordine d'arrivo).
    out.extend(
        texts
            .iter()
            .rev()
            .filter(|t| t.severity <= SEVERE && recent(t.at, wall))
            .take(TEXT_ROWS)
            .map(|t| Alert::BoardText {
                at: t.at,
                severity: t.severity,
                text: t.text.clone(),
            }),
    );
    if critical.is_none() {
        if let Some((volt, threshold)) = below(d.volt, p.batt_low_volt) {
            out.push(Alert::BatteryLow { volt, threshold });
        }
    }
    // Le soglie non lette non si giudicano e non si ricordano: lo si dice.
    if connected && !p.battery_read {
        out.push(Alert::BatteryThresholdsUnread { volt: d.volt });
    }
    let low = usable(p.batt_low_volt).is_some();
    let critical_on = usable(p.batt_crt_volt).is_some();
    if connected && p.battery_read && d.volt.is_none() && (low || critical_on) {
        out.push(Alert::BatteryUnknown {
            low,
            critical: critical_on,
        });
    }
    if connected && d.ekf == EkfVerdict::Missing {
        out.push(Alert::EkfMissing);
    }
    if d.gps_glitch {
        out.push(Alert::GpsGlitch);
    }
    if d.armed == Some(true) {
        match d.gps {
            Some((fix, _)) if fix >= 3 => {}
            gps => out.push(Alert::NoFix {
                fix: gps.map(|(fix, _)| fix),
            }),
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::flight::telemetry::EKF_GPS_GLITCHING;
    use crate::flight::view::tests::{
        attitude, battery, connected, data_at, ekf, heartbeat, put, t, vehicle, wall, ALL_BITS,
    };
    use crate::flight::view::{flight_data, Fix, FlightData, Remaining};
    use crate::link::{LinkState, LinkStats};
    use crate::transport::LinkError;
    use crate::vehicle::{Attitude, Vehicle};
    use mavlink::dialects::ardupilotmega::{
        GpsFixType, MavMessage, MavState, MavSysStatusSensor, GPS_RAW_INT_DATA, SYS_STATUS_DATA,
    };

    fn thresholds() -> FlightParams {
        FlightParams {
            battery_read: true,
            batt_low_volt: Some(10.5),
            batt_crt_volt: Some(9.9),
            ..FlightParams::default()
        }
    }

    /// Un veicolo collegato, disarmato, con l'EKF valido, l'assetto fresco e la tensione
    /// `mv`, guardato a 100 ms.
    fn with_volt(mv: u16) -> (Vehicle, FlightData) {
        let mut v = vehicle();
        put(&mut v, &ekf(ALL_BITS, [0.1; 4]), 0);
        put(&mut v, &battery(mv, 1000, 100, 50), 0);
        put(&mut v, &attitude(100, 0.0), 100);
        let d = data_at(&v, &thresholds(), 100);
        (v, d)
    }

    fn text(at_ms: u64, severity: u8, text: &str) -> StatusText {
        StatusText {
            at: wall(at_ms),
            first_at: wall(at_ms),
            count: 1,
            severity,
            text: text.to_owned(),
            arrived: t(at_ms),
            board_ms: None,
        }
    }

    fn none() -> VecDeque<StatusText> {
        VecDeque::new()
    }

    /// Dati costruiti a mano, da collegati, senza nessuna condizione d'avviso.
    fn calm() -> FlightData {
        let level = Attitude {
            roll: 0.0,
            pitch: 0.0,
            yaw: 0.0,
        };
        FlightData {
            link: LinkPhase::Connected,
            copter: Some(true),
            custom_mode: Some(5),
            armed: Some(false),
            system_status: Some(4),
            armed_for: None,
            attitude: Att::Fresh {
                newest: level,
                drawn: level,
            },
            heading_deg: Some(0.0),
            ground_speed: Some(0.0),
            rel_alt: Some(0.0),
            climb: Some(0.0),
            fix: Fix::None,
            home: None,
            home_distance_m: None,
            home_bearing_deg: None,
            gps: Some((3, Some(12))),
            gps_glitch: false,
            loss_percent: Some(0.0),
            volt: Some(12.0),
            current_a: Some(1.0),
            consumed_mah: Some(10.0),
            remaining: Remaining::Unknown,
            battery_unhealthy: false,
            rc_unhealthy: false,
            servo: None,
            ekf: EkfVerdict::Ok,
        }
    }

    /// Due messaggi gravi della scheda, recenti a 100 s.
    fn texts() -> VecDeque<StatusText> {
        [text(95_000, 2, "primo"), text(98_000, 0, "secondo")].into()
    }

    /// Gli avvisi di `texts`, il più recente prima.
    fn board_texts() -> [Alert; 2] {
        [
            Alert::BoardText {
                at: wall(98_000),
                severity: 0,
                text: "secondo".to_owned(),
            },
            Alert::BoardText {
                at: wall(95_000),
                severity: 2,
                text: "primo".to_owned(),
            },
        ]
    }

    #[test]
    fn alerts_come_in_the_spec_order() {
        let mut v = vehicle();
        put(&mut v, &heartbeat(false, MavState::MAV_STATE_CRITICAL), 0);
        put(&mut v, &ekf(ALL_BITS, [0.1; 4]), 0);
        put(&mut v, &battery(10_400, 1000, 100, 50), 0);
        put(&mut v, &attitude(100, 0.0), 100);
        let mut d = data_at(&v, &thresholds(), 100);
        let low = Alert::BatteryLow {
            volt: 10.4,
            threshold: 10.5,
        };
        assert_eq!(
            alerts(&d, &thresholds(), &none(), wall(100)),
            vec![Alert::Failsafe, low.clone()]
        );
        // Da `flight_data` un collegamento perso non ha dati dal vivo: qui si prova solo
        // l'ordine, con il collegamento cambiato a mano.
        d.link = LinkPhase::Lost { secs: Some(4) };
        assert_eq!(
            alerts(&d, &thresholds(), &none(), wall(100)),
            vec![Alert::LinkLost { secs: Some(4) }, Alert::Failsafe, low]
        );
    }

    #[test]
    fn every_alert_in_the_spec_order() {
        let p = thresholds();
        let now = wall(100_000);
        let [newer, older] = board_texts();
        // Da collegati, armati: emergenza, assetto vecchio, EKF oltre, batteria critica.
        let d = FlightData {
            system_status: Some(6),
            armed: Some(true),
            attitude: Att::Stale {
                age: Duration::from_millis(1500),
            },
            rc_unhealthy: true,
            ekf: EkfVerdict::Over {
                which: Variance::Compass,
                value: 0.9,
                threshold: 0.8,
            },
            volt: Some(9.5),
            battery_unhealthy: true,
            gps_glitch: true,
            gps: Some((2, Some(5))),
            ..calm()
        };
        assert_eq!(
            alerts(&d, &p, &texts(), now),
            vec![
                Alert::Emergency,
                Alert::AttitudeStale {
                    age: Duration::from_millis(1500)
                },
                Alert::RcUnhealthy,
                Alert::EkfOver {
                    which: Variance::Compass,
                    value: 0.9,
                    threshold: 0.8
                },
                Alert::BatteryCritical {
                    volt: 9.5,
                    threshold: 9.9
                },
                Alert::BatteryUnhealthy,
                newer.clone(),
                older.clone(),
                Alert::GpsGlitch,
                Alert::NoFix { fix: Some(2) },
            ]
        );
        // Failsafe, assetto mancante, guasto del filtro, batteria bassa.
        let d = FlightData {
            system_status: Some(5),
            armed: Some(true),
            attitude: Att::Missing,
            rc_unhealthy: true,
            ekf: EkfVerdict::Fault {
                which: Variance::PosHoriz,
            },
            volt: Some(10.0),
            battery_unhealthy: true,
            gps_glitch: true,
            gps: None,
            ..calm()
        };
        assert_eq!(
            alerts(&d, &p, &texts(), now),
            vec![
                Alert::Failsafe,
                Alert::AttitudeMissing,
                Alert::RcUnhealthy,
                Alert::EkfFault {
                    which: Variance::PosHoriz
                },
                Alert::BatteryUnhealthy,
                newer.clone(),
                older.clone(),
                Alert::BatteryLow {
                    volt: 10.0,
                    threshold: 10.5
                },
                Alert::GpsGlitch,
                Alert::NoFix { fix: None },
            ]
        );
        // Parametri non letti, EKF mancante.
        let d = FlightData {
            battery_unhealthy: true,
            ekf: EkfVerdict::Missing,
            gps_glitch: true,
            ..calm()
        };
        assert_eq!(
            alerts(&d, &FlightParams::default(), &texts(), now),
            vec![
                Alert::BatteryUnhealthy,
                newer.clone(),
                older.clone(),
                Alert::BatteryThresholdsUnread { volt: Some(12.0) },
                Alert::EkfMissing,
                Alert::GpsGlitch,
            ]
        );
        // Parametri letti, tensione non nota.
        let d = FlightData {
            volt: None,
            ekf: EkfVerdict::Missing,
            ..calm()
        };
        assert_eq!(
            alerts(&d, &p, &texts(), now),
            vec![
                newer.clone(),
                older.clone(),
                Alert::BatteryUnknown {
                    low: true,
                    critical: true
                },
                Alert::EkfMissing,
            ]
        );
        // Collegamento perso, non riuscito, chiuso: prima di tutto il resto.
        for (link, first) in [
            (
                LinkPhase::Lost { secs: None },
                Alert::LinkLost { secs: None },
            ),
            (LinkPhase::Failed, Alert::LinkFailed),
            (LinkPhase::Closed, Alert::NoLink),
        ] {
            let d = FlightData {
                link,
                system_status: Some(5),
                ..calm()
            };
            assert_eq!(
                alerts(&d, &p, &texts(), now),
                vec![first, Alert::Failsafe, newer.clone(), older.clone()],
                "{link:?}"
            );
        }
    }

    #[test]
    fn low_and_critical_battery_do_not_show_together() {
        let (_, d) = with_volt(9_800);
        assert_eq!(
            alerts(&d, &thresholds(), &none(), wall(100)),
            vec![Alert::BatteryCritical {
                volt: 9.8,
                threshold: 9.9
            }]
        );
        let (_, d) = with_volt(10_000);
        assert_eq!(
            alerts(&d, &thresholds(), &none(), wall(100)),
            vec![Alert::BatteryLow {
                volt: 10.0,
                threshold: 10.5
            }]
        );
        // Alla soglia esatta non si è sotto.
        let (_, d) = with_volt(10_500);
        assert_eq!(alerts(&d, &thresholds(), &none(), wall(100)), vec![]);
        let at_critical = FlightData {
            volt: Some(9.9),
            ..calm()
        };
        assert_eq!(
            alerts(&at_critical, &thresholds(), &none(), wall(100)),
            vec![Alert::BatteryLow {
                volt: 9.9,
                threshold: 10.5
            }]
        );
        // Sopra tutte e due, nessun avviso; con la critica spenta vale la bassa.
        let (_, d) = with_volt(11_000);
        assert_eq!(alerts(&d, &thresholds(), &none(), wall(100)), vec![]);
        let low_only = FlightParams {
            batt_crt_volt: None,
            ..thresholds()
        };
        let (_, d) = with_volt(9_800);
        assert_eq!(
            alerts(&d, &low_only, &none(), wall(100)),
            vec![Alert::BatteryLow {
                volt: 9.8,
                threshold: 10.5
            }]
        );
    }

    #[test]
    fn battery_thresholds_not_read_are_an_alert() {
        // Tensione nota, parametri in scaricamento: non si giudica, e lo si dice.
        let (v, _) = with_volt(9_800);
        let unread = FlightParams::default();
        let d = data_at(&v, &unread, 100);
        assert_eq!(
            alerts(&d, &unread, &none(), wall(100)),
            vec![Alert::BatteryThresholdsUnread { volt: Some(9.8) }]
        );
        // Tensione non nota e parametri non letti.
        let d = FlightData {
            volt: None,
            ..calm()
        };
        assert_eq!(
            alerts(&d, &unread, &none(), wall(100)),
            vec![Alert::BatteryThresholdsUnread { volt: None }]
        );
        // Letti e spenti sulla scheda (o assenti, con `BATT_MONITOR` 0): niente.
        let off = FlightParams {
            battery_read: true,
            ..FlightParams::default()
        };
        let d = data_at(&v, &off, 100);
        assert_eq!(alerts(&d, &off, &none(), wall(100)), vec![]);
        let d = FlightData {
            volt: None,
            ..calm()
        };
        assert_eq!(alerts(&d, &off, &none(), wall(100)), vec![]);
        // Letti e validi: la regola di sempre.
        let d = data_at(&v, &thresholds(), 100);
        assert_eq!(
            alerts(&d, &thresholds(), &none(), wall(100)),
            vec![Alert::BatteryCritical {
                volt: 9.8,
                threshold: 9.9
            }]
        );
    }

    #[test]
    fn only_recent_severe_texts_are_alerts() {
        let (_, d) = with_volt(11_000);
        let p = thresholds();
        let now = wall(40_000);
        let mild: VecDeque<_> = [text(39_000, 4, "avviso")].into();
        assert_eq!(alerts(&d, &p, &mild, now), vec![]);
        let old: VecDeque<_> = [text(9_000, 2, "vecchio")].into();
        assert_eq!(alerts(&d, &p, &old, now), vec![]);
        // Gravità 3 (errore) sì, e a 30 s esatti ancora.
        let edge: VecDeque<_> = [text(10_000, 3, "errore")].into();
        assert_eq!(
            alerts(&d, &p, &edge, now),
            vec![Alert::BoardText {
                at: wall(10_000),
                severity: 3,
                text: "errore".to_owned()
            }]
        );
        let three: VecDeque<_> = [
            text(20_000, 2, "primo"),
            text(30_000, 2, "secondo"),
            text(35_000, 4, "lieve"),
            text(38_000, 2, "terzo"),
        ]
        .into();
        assert_eq!(
            alerts(&d, &p, &three, now),
            vec![
                Alert::BoardText {
                    at: wall(38_000),
                    severity: 2,
                    text: "terzo".to_owned()
                },
                Alert::BoardText {
                    at: wall(30_000),
                    severity: 2,
                    text: "secondo".to_owned()
                },
            ]
        );
    }

    #[test]
    fn only_link_and_amber_alerts_are_not_bad() {
        let calm = [
            Alert::NoLink,
            Alert::BatteryLow {
                volt: 10.0,
                threshold: 10.5,
            },
            Alert::BatteryThresholdsUnread { volt: None },
            Alert::BatteryUnknown {
                low: true,
                critical: false,
            },
            Alert::EkfMissing,
            Alert::GpsGlitch,
            Alert::NoFix { fix: Some(2) },
        ];
        assert!(calm.iter().all(|a| !a.is_bad()));
        let bad = [
            Alert::LinkLost { secs: None },
            Alert::LinkFailed,
            Alert::Emergency,
            Alert::Failsafe,
            Alert::AttitudeStale {
                age: Duration::from_millis(1100),
            },
            Alert::AttitudeMissing,
            Alert::RcUnhealthy,
            Alert::EkfFault {
                which: Variance::Compass,
            },
            Alert::EkfOver {
                which: Variance::Compass,
                value: 0.9,
                threshold: 0.8,
            },
            Alert::BatteryCritical {
                volt: 9.8,
                threshold: 9.9,
            },
            Alert::BatteryUnhealthy,
            Alert::BoardText {
                at: wall(0),
                severity: 2,
                text: "x".to_owned(),
            },
        ];
        assert!(bad.iter().all(Alert::is_bad));
    }

    #[test]
    fn missing_data_while_connected_is_an_alert_not_silence() {
        // Collegati, senza assetto, EKF né tensione, con le soglie lette.
        let d = data_at(&vehicle(), &thresholds(), 100);
        let both = Alert::BatteryUnknown {
            low: true,
            critical: true,
        };
        assert_eq!(
            alerts(&d, &thresholds(), &none(), wall(100)),
            vec![Alert::AttitudeMissing, both, Alert::EkfMissing]
        );
        // Solo la bassa valida (la critica a 0, il default della scheda).
        let low_only = FlightParams {
            batt_crt_volt: None,
            ..thresholds()
        };
        assert_eq!(
            alerts(&d, &low_only, &none(), wall(100)),
            vec![
                Alert::AttitudeMissing,
                Alert::BatteryUnknown {
                    low: true,
                    critical: false
                },
                Alert::EkfMissing
            ]
        );
        // Letti, ma nessuna soglia della batteria: niente da giudicare.
        let off = FlightParams {
            battery_read: true,
            ..FlightParams::default()
        };
        assert_eq!(
            alerts(&d, &off, &none(), wall(100)),
            vec![Alert::AttitudeMissing, Alert::EkfMissing]
        );
        // Un assetto vecchio dice l'età.
        let (mut v, _) = with_volt(11_000);
        put(&mut v, &ekf(ALL_BITS, [0.1; 4]), 1200);
        let d = data_at(&v, &thresholds(), 1200);
        assert_eq!(
            alerts(&d, &thresholds(), &none(), wall(1200)),
            vec![Alert::AttitudeStale {
                age: Duration::from_millis(1100)
            }]
        );
    }

    #[test]
    fn a_link_that_is_not_working_is_never_silent() {
        // Parametri non letti: da non collegati la riga 11b non c'è (solo il collegamento).
        let p = FlightParams::default();
        let at = |link: &LinkStats| {
            let d = flight_data(link, &vehicle(), &p, None, t(100));
            alerts(&d, &p, &none(), wall(100))
        };
        let lost = |age: Option<u64>| LinkStats {
            state: LinkState::Lost,
            heartbeat_age: age.map(Duration::from_millis),
            last_heartbeat_at: Some(wall(0)),
            ..LinkStats::default()
        };
        assert_eq!(
            at(&lost(Some(12_400))),
            vec![Alert::LinkLost { secs: Some(12) }]
        );
        // Dopo una riapertura l'età non c'è: perso, senza durata.
        assert_eq!(at(&lost(None)), vec![Alert::LinkLost { secs: None }]);
        for state in [LinkState::Connecting, LinkState::WaitingForVehicle] {
            // In apertura dopo aver già sentito la scheda: è ancora perso.
            let reopening = LinkStats {
                state: state.clone(),
                last_heartbeat_at: Some(wall(0)),
                ..LinkStats::default()
            };
            assert_eq!(
                at(&reopening),
                vec![Alert::LinkLost { secs: None }],
                "{state:?}"
            );
            // Al primo collegamento non si è perso niente.
            let first = LinkStats {
                state,
                ..LinkStats::default()
            };
            assert_eq!(at(&first), vec![]);
        }
        let failed = LinkStats {
            state: LinkState::Failed(LinkError::PortInUse(14550)),
            ..LinkStats::default()
        };
        assert_eq!(at(&failed), vec![Alert::LinkFailed]);
        // Il primo TCP che non si apre (`Lost` senza la scheda mai sentita): non si è
        // perso niente, il collegamento non è riuscito.
        let never_heard = LinkStats {
            state: LinkState::Lost,
            ..LinkStats::default()
        };
        assert_eq!(at(&never_heard), vec![Alert::LinkFailed]);
        assert_eq!(at(&LinkStats::default()), vec![Alert::NoLink]);
    }

    #[test]
    fn a_lost_link_raises_no_data_alert() {
        // Guasto del filtro, failsafe, batteria critica, armata senza fix: da perso la
        // fascia dice solo il collegamento (e la riga di stato «EKF —»).
        let mut v = Vehicle::default();
        put(&mut v, &heartbeat(true, MavState::MAV_STATE_CRITICAL), 0);
        put(&mut v, &ekf(ALL_BITS, [0.1, f32::NAN, 0.1, 0.1]), 0);
        put(&mut v, &battery(9_000, 1000, 100, 50), 0);
        let lost = LinkStats {
            state: LinkState::Lost,
            heartbeat_age: Some(Duration::from_millis(3100)),
            last_heartbeat_at: Some(wall(0)),
            ..LinkStats::default()
        };
        let d = flight_data(&lost, &v, &thresholds(), None, t(3100));
        assert_eq!(
            alerts(&d, &thresholds(), &none(), wall(3100)),
            vec![Alert::LinkLost { secs: Some(3) }]
        );
    }

    /// SYS_STATUS con i bit RC_RECEIVER e BATTERY presenti, abilitati e sani come detto.
    fn sys_status(present: bool, enabled: bool, healthy: bool) -> MavMessage {
        let bits = MavSysStatusSensor::MAV_SYS_STATUS_SENSOR_RC_RECEIVER
            | MavSysStatusSensor::MAV_SYS_STATUS_SENSOR_BATTERY;
        let pick = |on: bool| {
            if on {
                bits
            } else {
                MavSysStatusSensor::empty()
            }
        };
        MavMessage::SYS_STATUS(SYS_STATUS_DATA {
            onboard_control_sensors_present: pick(present),
            onboard_control_sensors_enabled: pick(enabled),
            onboard_control_sensors_health: pick(healthy),
            voltage_battery: u16::MAX,
            ..SYS_STATUS_DATA::DEFAULT
        })
    }

    #[test]
    fn health_bits_need_present_enabled_and_unhealthy() {
        let (v, _) = with_volt(11_000);
        let at = |m: Option<MavMessage>| {
            let mut v = v.clone();
            if let Some(m) = m {
                put(&mut v, &m, 100);
            }
            let d = data_at(&v, &thresholds(), 100);
            alerts(&d, &thresholds(), &none(), wall(100))
        };
        assert_eq!(
            at(Some(sys_status(true, true, false))),
            vec![Alert::RcUnhealthy, Alert::BatteryUnhealthy]
        );
        // Non presenti, non abilitati, sani, o senza SYS_STATUS: niente.
        assert_eq!(at(Some(sys_status(false, true, false))), vec![]);
        assert_eq!(at(Some(sys_status(true, false, false))), vec![]);
        assert_eq!(at(Some(sys_status(true, true, true))), vec![]);
        assert_eq!(at(None), vec![]);
    }

    #[test]
    fn ok_and_no_verdict_raise_no_alert() {
        for ekf in [EkfVerdict::Ok, EkfVerdict::NoVerdict { worst: 5.0 }] {
            let d = FlightData { ekf, ..calm() };
            assert_eq!(
                alerts(&d, &thresholds(), &none(), wall(100)),
                vec![],
                "{ekf:?}"
            );
        }
    }

    #[test]
    fn an_emergency_heartbeat_is_an_alert() {
        let mut v = vehicle();
        put(&mut v, &heartbeat(false, MavState::MAV_STATE_EMERGENCY), 0);
        put(&mut v, &ekf(ALL_BITS, [0.1; 4]), 0);
        put(&mut v, &battery(11_000, 1000, 100, 50), 0);
        put(&mut v, &attitude(100, 0.0), 100);
        let d = data_at(&v, &thresholds(), 100);
        assert_eq!(
            alerts(&d, &thresholds(), &none(), wall(100)),
            vec![Alert::Emergency]
        );
    }

    #[test]
    fn an_ekf_over_the_threshold_and_a_gps_glitch_are_alerts() {
        let (mut v, _) = with_volt(11_000);
        put(
            &mut v,
            &ekf(ALL_BITS | EKF_GPS_GLITCHING, [0.1, 0.1, 0.1, 0.9]),
            100,
        );
        let p = FlightParams {
            fs_ekf_thresh: Some(0.8),
            ..thresholds()
        };
        let d = flight_data(&connected(0, 100), &v, &p, None, t(100));
        assert_eq!(
            alerts(&d, &p, &none(), wall(100)),
            vec![
                Alert::EkfOver {
                    which: Variance::Compass,
                    value: 0.9,
                    threshold: 0.8
                },
                Alert::GpsGlitch
            ]
        );
    }

    #[test]
    fn an_armed_drone_without_a_3d_fix_is_an_alert() {
        let (mut v, _) = with_volt(11_000);
        put(&mut v, &heartbeat(true, MavState::MAV_STATE_ACTIVE), 100);
        // GPS non noto: l'avviso c'è, con il fix non noto.
        let d = data_at(&v, &thresholds(), 100);
        assert_eq!(
            alerts(&d, &thresholds(), &none(), wall(100)),
            vec![Alert::NoFix { fix: None }]
        );
        let gps = |fix| {
            MavMessage::GPS_RAW_INT(GPS_RAW_INT_DATA {
                fix_type: fix,
                satellites_visible: 9,
                ..GPS_RAW_INT_DATA::DEFAULT
            })
        };
        put(&mut v, &gps(GpsFixType::GPS_FIX_TYPE_2D_FIX), 100);
        let d = data_at(&v, &thresholds(), 100);
        assert_eq!(
            alerts(&d, &thresholds(), &none(), wall(100)),
            vec![Alert::NoFix { fix: Some(2) }]
        );
        put(&mut v, &gps(GpsFixType::GPS_FIX_TYPE_3D_FIX), 100);
        let d = data_at(&v, &thresholds(), 100);
        assert_eq!(alerts(&d, &thresholds(), &none(), wall(100)), vec![]);
        // Da disarmati, mai.
        put(&mut v, &heartbeat(false, MavState::MAV_STATE_STANDBY), 100);
        put(&mut v, &gps(GpsFixType::GPS_FIX_TYPE_NO_FIX), 100);
        let d = data_at(&v, &thresholds(), 100);
        assert_eq!(alerts(&d, &thresholds(), &none(), wall(100)), vec![]);
    }
}
