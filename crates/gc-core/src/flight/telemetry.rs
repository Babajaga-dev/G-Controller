//! La telemetria della schermata di volo, com'è arrivata dalla scheda, con
//! l'istante d'arrivo di ogni voce (orologio monotono, quello che il worker
//! passa a `Vehicle::apply`).
//!
//! Le fonti, verificate su ArduPilot master (4.8.0-dev, la versione della
//! scheda), `libraries/GCS_MAVLink/GCS_Common.cpp` salvo dove detto; Copter
//! non ridefinisce nessuno di questi messaggi (`ArduCopter/GCS_MAVLink_Copter.cpp`
//! tratta da sé solo WIND e ADSB_VEHICLE):
//! - GLOBAL_POSITION_INT (33, `send_global_position_int`): `lat`, `lon` in
//!   gradi × 10⁷ dalla posizione salvata, mandata anche quando l'AHRS non ne
//!   ha una nuova («we send stale data»: zero, o l'ultima nota); `relative_alt`
//!   in mm sopra casa, positiva in alto, senza controllo di validità; `vx`,
//!   `vy`, `vz` in cm/s (nord, est, basso), messe a zero quando
//!   `get_velocity_NED` fallisce. Nessun valore sentinella: che cosa vale lo
//!   dice solo l'EKF, quindi qui si tiene com'è e `proven_position` chiede il
//!   bit dell'EKF (spec §3.3). `hdg` non si legge: la prua viene da ATTITUDE.
//! - EKF_STATUS_REPORT (193, `AP_AHRS::send_ekf_status_report` in
//!   `libraries/AP_AHRS/AP_AHRS.cpp`): non parte affatto se stato del filtro o
//!   varianze non sono validi; `flags` dai bit di `nav_filter_status`
//!   (`horiz_vel` → EKF_VELOCITY_HORIZ, `vert_vel` → EKF_VELOCITY_VERT,
//!   `horiz_pos_abs` → EKF_POS_HORIZ_ABS, `vert_pos` → EKF_POS_VERT_ABS,
//!   `gps_glitching` → bit 15); le varianze sono rapporti di prova normalizzati
//!   (radice del test ratio dell'innovazione), numeri puri; per la bussola il
//!   massimo dei tre assi. Nessun valore sentinella.
//! - BATTERY_STATUS (147, `send_battery_status(instance)`): `id` è l'istanza
//!   della batteria; `current_battery` in cA, −1 se la corrente non è nota;
//!   `current_consumed` in mAh, −1 se non nota; `battery_remaining` in %,
//!   −1 se la capacità non è nota (limitata a −1…100).
//! - ATTITUDE (30, `send_attitude`): `time_boot_ms` da `AP_HAL::millis()`,
//!   `roll`, `pitch`, `yaw` in radianti, senza casi di errore.
//!
//! Ogni voce scade come il resto della telemetria (`streams::valid_for` del
//! suo messaggio, vedi `vehicle`): una voce scaduta è `None`, mai un valore
//! ricordato.

use std::time::Instant;

use mavlink::dialects::ardupilotmega::{EkfStatusFlags, MavMessage};

use crate::streams;

/// Id dei messaggi, le chiavi delle frequenze in `streams::STREAMS`.
const ATTITUDE_ID: u32 = 30;
const GLOBAL_POSITION_INT_ID: u32 = 33;
const BATTERY_STATUS_ID: u32 = 147;
const EKF_STATUS_REPORT_ID: u32 = 193;

/// Bit di EKF_STATUS_REPORT.flags (EKF_STATUS_FLAGS di MAVLink).
pub const EKF_VELOCITY_HORIZ: u16 = EkfStatusFlags::EKF_VELOCITY_HORIZ.bits();
pub const EKF_VELOCITY_VERT: u16 = EkfStatusFlags::EKF_VELOCITY_VERT.bits();
pub const EKF_POS_HORIZ_ABS: u16 = EkfStatusFlags::EKF_POS_HORIZ_ABS.bits();
pub const EKF_POS_VERT_ABS: u16 = EkfStatusFlags::EKF_POS_VERT_ABS.bits();
pub const EKF_GPS_GLITCHING: u16 = EkfStatusFlags::EKF_GPS_GLITCHING.bits();

/// GLOBAL_POSITION_INT nelle unità del messaggio. Da sola non garantisce
/// niente (vedi il commento del modulo): la posizione si legge con
/// `FlightTelemetry::proven_position`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Position {
    /// Gradi × 10⁷.
    pub lat_e7: i32,
    /// Gradi × 10⁷.
    pub lon_e7: i32,
    /// mm sopra casa, positiva in alto.
    pub relative_alt_mm: i32,
    /// cm/s verso nord.
    pub vx_cms: i16,
    /// cm/s verso est.
    pub vy_cms: i16,
    /// cm/s verso il basso.
    pub vz_cms: i16,
    /// L'arrivo del messaggio.
    pub at: Instant,
}

/// EKF_STATUS_REPORT: i bit e le varianze (numeri puri), com'erano nel
/// messaggio.
///
/// Una varianza non finita (NaN o infinita) è un guasto del filtro, non un
/// valore non noto: MAVLink non ha una sentinella per questi campi. Chi giudica
/// le varianze la mostra come guasto del filtro (task 6, `EkfVerdict::Fault`),
/// non come un valore oltre la soglia, non noto o «Ok»; `Ekf::over` la
/// restituisce comunque come `Some`, con qualunque soglia. Il giudizio passa da
/// `Ekf::worst` e `Ekf::over`, e mai da un confronto diretto (con un NaN ogni
/// confronto è falso e il verdetto sarebbe «Ok»).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Ekf {
    /// EKF_STATUS_FLAGS: vedi le costanti `EKF_*`.
    pub flags: u16,
    pub velocity_var: f32,
    pub pos_horiz_var: f32,
    pub pos_vert_var: f32,
    pub compass_var: f32,
    /// L'arrivo del messaggio.
    pub at: Instant,
}

/// Quale delle quattro varianze di EKF_STATUS_REPORT.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Variance {
    Velocity,
    PosHoriz,
    PosVert,
    Compass,
}

/// La chiave d'ordine di una varianza: un valore non finito (guasto del
/// filtro) viene dopo ogni numero.
fn severity(value: f32) -> f32 {
    if value.is_finite() {
        value
    } else {
        f32::INFINITY
    }
}

impl Ekf {
    /// Le quattro varianze, nell'ordine di `Variance`. Solo per `worst`: chi
    /// giudica passa da `worst` e `over`.
    fn variances(&self) -> [(Variance, f32); 4] {
        [
            (Variance::Velocity, self.velocity_var),
            (Variance::PosHoriz, self.pos_horiz_var),
            (Variance::PosVert, self.pos_vert_var),
            (Variance::Compass, self.compass_var),
        ]
    }

    /// La varianza peggiore, con il valore com'è arrivato: un valore non
    /// finito è peggiore di ogni numero; a pari merito vale la prima
    /// nell'ordine di `Variance`.
    pub fn worst(&self) -> (Variance, f32) {
        let [first, rest @ ..] = self.variances();
        rest.into_iter().fold(first, |worst, v| {
            if severity(v.1) > severity(worst.1) {
                v
            } else {
                worst
            }
        })
    }

    /// La varianza peggiore se è oltre: non finita (un guasto del filtro, con
    /// qualunque soglia), oppure finita e almeno `threshold`.
    ///
    /// `threshold` è `FS_EKF_THRESH`, finito e positivo (lo garantisce
    /// `FlightParams::read`, task 6). Con una soglia non finita, 0 o negativa
    /// un numero non si può giudicare: `None`, che allora **non** vuol dire
    /// «Ok» (con un NaN ogni confronto è falso). Con una soglia valida `None`
    /// vuol dire che tutte e quattro stanno sotto.
    pub fn over(&self, threshold: f32) -> Option<(Variance, f32)> {
        let (which, value) = self.worst();
        if !value.is_finite() {
            return Some((which, value));
        }
        let judgeable = threshold.is_finite() && threshold > 0.0;
        (judgeable && value >= threshold).then_some((which, value))
    }
}

/// BATTERY_STATUS della batteria 0, senza la tensione (che è in
/// `Vehicle::battery`, con il ripiego su SYS_STATUS). Ogni campo è `None` se
/// la scheda lo segna non noto.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Power {
    /// Ampere.
    pub current_a: Option<f32>,
    /// mAh.
    pub consumed_mah: Option<f32>,
    /// Carica rimasta, 0-100 %.
    pub remaining_pct: Option<u8>,
    /// L'arrivo del messaggio.
    pub at: Instant,
}

/// Un campione di ATTITUDE: angoli in radianti, l'orologio della scheda in ms.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AttSample {
    pub roll: f32,
    pub pitch: f32,
    pub yaw: f32,
    /// `time_boot_ms` del messaggio.
    pub boot_ms: u32,
    /// L'arrivo del messaggio.
    pub at: Instant,
}

/// La telemetria della schermata di volo. Il NAV_CONTROLLER_OUTPUT
/// (`alt_error`) e il suo flusso non ci sono: arrivano con l'obiettivo di
/// quota (task 20 del piano), dopo la verifica al banco del segno, che su
/// master è cambiato rispetto alla 4.7.
#[derive(Debug, Default, Clone, PartialEq)]
pub struct FlightTelemetry {
    pub position: Option<Position>,
    pub ekf: Option<Ekf>,
    pub power: Option<Power>,
    /// Gli ultimi due campioni d'assetto: `attitude[1]` è il più nuovo,
    /// `attitude[0]` quello arrivato subito prima, con un `boot_ms` minore.
    pub attitude: [Option<AttSample>; 2],
}

/// `at` è più vecchio, a `now`, di quanto vale il messaggio `id`.
fn expired(at: Instant, now: Instant, id: u32) -> bool {
    now.saturating_duration_since(at) > streams::valid_for(id)
}

/// Toglie `slot` se `at` del suo valore è scaduto; `true` se l'ha tolto.
fn drop_expired<T>(
    slot: &mut Option<T>,
    at: impl Fn(&T) -> Instant,
    now: Instant,
    id: u32,
) -> bool {
    let gone = slot.as_ref().is_some_and(|v| expired(at(v), now, id));
    if gone {
        *slot = None;
    }
    gone
}

impl FlightTelemetry {
    /// Legge `msg`, arrivato a `now`. La chiama `Vehicle::apply`.
    pub(crate) fn apply(&mut self, msg: &MavMessage, now: Instant) {
        match msg {
            MavMessage::GLOBAL_POSITION_INT(p) => {
                self.position = Some(Position {
                    lat_e7: p.lat,
                    lon_e7: p.lon,
                    relative_alt_mm: p.relative_alt,
                    vx_cms: p.vx,
                    vy_cms: p.vy,
                    vz_cms: p.vz,
                    at: now,
                });
            }
            MavMessage::EKF_STATUS_REPORT(e) => {
                self.ekf = Some(Ekf {
                    flags: e.flags.bits(),
                    velocity_var: e.velocity_variance,
                    pos_horiz_var: e.pos_horiz_variance,
                    pos_vert_var: e.pos_vert_variance,
                    compass_var: e.compass_variance,
                    at: now,
                });
            }
            // Solo la batteria 0, come la tensione in `Vehicle`.
            MavMessage::BATTERY_STATUS(b) if b.id == 0 => {
                self.power = Some(Power {
                    // −1 = non nota. Una corrente vera di −0,01 A non si
                    // distingue: il messaggio non lo permette.
                    current_a: (b.current_battery != -1)
                        .then(|| f32::from(b.current_battery) / 100.0),
                    // −1 = non nota. Altri valori negativi sono veri (la
                    // somma della corrente con lo scarto del sensore).
                    consumed_mah: (b.current_consumed != -1).then_some(b.current_consumed as f32),
                    remaining_pct: u8::try_from(b.battery_remaining).ok().filter(|&p| p <= 100),
                    at: now,
                });
            }
            MavMessage::ATTITUDE(a) => {
                let sample = AttSample {
                    roll: a.roll,
                    pitch: a.pitch,
                    yaw: a.yaw,
                    boot_ms: a.time_boot_ms,
                    at: now,
                };
                // Un orologio che non va avanti (riavvio, o lo stesso
                // campione ripetuto) non dà una coppia da far scorrere.
                let previous = self.attitude[1].filter(|p| sample.boot_ms > p.boot_ms);
                self.attitude = [previous, Some(sample)];
            }
            _ => {}
        }
    }

    /// Toglie le voci scadute a `now`; `true` se ne ha tolta una. L'assetto
    /// scade tutto insieme, con il campione più nuovo.
    pub(crate) fn expire(&mut self, now: Instant) -> bool {
        let position = drop_expired(&mut self.position, |p| p.at, now, GLOBAL_POSITION_INT_ID);
        let ekf = drop_expired(&mut self.ekf, |e| e.at, now, EKF_STATUS_REPORT_ID);
        let power = drop_expired(&mut self.power, |p| p.at, now, BATTERY_STATUS_ID);
        let attitude = self.attitude[1].is_some_and(|a| expired(a.at, now, ATTITUDE_ID));
        if attitude {
            self.attitude = [None, None];
        }
        position || ekf || power || attitude
    }

    /// La posizione garantita: messaggio non scaduto, bit EKF_POS_HORIZ_ABS, latitudine e longitudine non entrambe zero.
    ///
    /// La garanzia viene dal bit: dopo una perdita del GPS master continua a
    /// mandare latitudine e longitudine diverse da zero (la stima dell'EKF, poi
    /// l'ultima posizione nota: `NavEKF3_core::getLLH`), e solo il bit le
    /// distingue da una posizione vera. Il controllo di (0, 0) è in più, per
    /// la scheda appena accesa, prima dell'origine dell'EKF.
    pub fn proven_position(&self) -> Option<(i32, i32)> {
        let ekf = self.ekf?;
        let p = self.position?;
        (ekf.flags & EKF_POS_HORIZ_ABS != 0 && (p.lat_e7, p.lon_e7) != (0, 0))
            .then_some((p.lat_e7, p.lon_e7))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mavlink::dialects::ardupilotmega::{
        ATTITUDE_DATA, BATTERY_STATUS_DATA, EKF_STATUS_REPORT_DATA, GLOBAL_POSITION_INT_DATA,
    };
    use std::sync::OnceLock;
    use std::time::Duration;

    /// L'origine dell'orologio monotono dei test: `t(ms)` è `ms` dopo.
    fn t(ms: u64) -> Instant {
        static ORIGIN: OnceLock<Instant> = OnceLock::new();
        *ORIGIN.get_or_init(Instant::now) + Duration::from_millis(ms)
    }

    fn position(lat: i32, lon: i32) -> MavMessage {
        MavMessage::GLOBAL_POSITION_INT(GLOBAL_POSITION_INT_DATA {
            lat,
            lon,
            relative_alt: 25_300,
            vx: 300,
            vy: -400,
            vz: -50,
            ..GLOBAL_POSITION_INT_DATA::DEFAULT
        })
    }

    fn ekf(flags: u16) -> MavMessage {
        MavMessage::EKF_STATUS_REPORT(EKF_STATUS_REPORT_DATA {
            flags: EkfStatusFlags::from_bits_truncate(flags),
            velocity_variance: 0.1,
            pos_horiz_variance: 0.2,
            pos_vert_variance: 0.3,
            compass_variance: 0.4,
            ..EKF_STATUS_REPORT_DATA::DEFAULT
        })
    }

    fn battery(id: u8, current: i16, consumed: i32, remaining: i8) -> MavMessage {
        MavMessage::BATTERY_STATUS(BATTERY_STATUS_DATA {
            id,
            current_battery: current,
            current_consumed: consumed,
            battery_remaining: remaining,
            ..BATTERY_STATUS_DATA::DEFAULT
        })
    }

    fn attitude(boot_ms: u32) -> MavMessage {
        MavMessage::ATTITUDE(ATTITUDE_DATA {
            time_boot_ms: boot_ms,
            roll: 0.1,
            pitch: -0.2,
            yaw: 3.0,
            ..ATTITUDE_DATA::DEFAULT
        })
    }

    fn boot_ms(f: &FlightTelemetry) -> [Option<u32>; 2] {
        f.attitude.map(|a| a.map(|a| a.boot_ms))
    }

    #[test]
    fn global_position_fills_position() {
        let mut f = FlightTelemetry::default();
        f.apply(&position(454_384_000, 109_916_000), t(0));
        assert_eq!(
            f.position,
            Some(Position {
                lat_e7: 454_384_000,
                lon_e7: 109_916_000,
                relative_alt_mm: 25_300,
                vx_cms: 300,
                vy_cms: -400,
                vz_cms: -50,
                at: t(0),
            })
        );
    }

    #[test]
    fn ekf_status_fills_ekf() {
        let mut f = FlightTelemetry::default();
        f.apply(&ekf(EKF_POS_HORIZ_ABS | EKF_GPS_GLITCHING), t(0));
        assert_eq!(
            f.ekf,
            Some(Ekf {
                flags: 16 | 32768,
                velocity_var: 0.1,
                pos_horiz_var: 0.2,
                pos_vert_var: 0.3,
                compass_var: 0.4,
                at: t(0),
            })
        );
    }

    #[test]
    fn ekf_bits_are_the_mavlink_ones() {
        assert_eq!(
            [
                EKF_VELOCITY_HORIZ,
                EKF_VELOCITY_VERT,
                EKF_POS_HORIZ_ABS,
                EKF_POS_VERT_ABS,
                EKF_GPS_GLITCHING
            ],
            [2, 4, 16, 32, 32768]
        );
    }

    #[test]
    fn minus_one_is_unknown() {
        let mut f = FlightTelemetry::default();
        f.apply(&battery(0, -1, -1, -1), t(0));
        let p = f.power.expect("energia");
        assert_eq!(
            (p.current_a, p.consumed_mah, p.remaining_pct),
            (None, None, None)
        );
        f.apply(&battery(0, 1610, 1850, 62), t(0));
        let p = f.power.expect("energia");
        assert_eq!(
            (p.current_a, p.consumed_mah, p.remaining_pct),
            (Some(16.1), Some(1850.0), Some(62))
        );
    }

    #[test]
    fn remaining_outside_0_100_is_unknown() {
        let mut f = FlightTelemetry::default();
        for (pct, seen) in [(0, Some(0)), (100, Some(100)), (101, None), (-5, None)] {
            f.apply(&battery(0, 0, 0, pct), t(0));
            assert_eq!(f.power.and_then(|p| p.remaining_pct), seen, "{pct}");
        }
    }

    #[test]
    fn battery_of_another_id_is_ignored() {
        let mut f = FlightTelemetry::default();
        f.apply(&battery(1, 1610, 1850, 62), t(0));
        assert_eq!(f.power, None);
        // E non sostituisce quella della batteria 0.
        f.apply(&battery(0, 100, 10, 90), t(0));
        f.apply(&battery(1, 1610, 1850, 62), t(0));
        assert_eq!(f.power.and_then(|p| p.remaining_pct), Some(90));
    }

    #[test]
    fn position_needs_the_ekf_bit() {
        let mut f = FlightTelemetry::default();
        f.apply(&position(454_384_000, 109_916_000), t(0));
        // Senza EKF_STATUS_REPORT nessuna garanzia.
        assert_eq!(f.proven_position(), None);
        f.apply(&ekf(1 + 4 + 32), t(0));
        assert_eq!(f.proven_position(), None);
        f.apply(&ekf(63), t(0));
        assert_eq!(f.proven_position(), Some((454_384_000, 109_916_000)));
        // Conta proprio il bit 16: tutti gli altri bassi senza di lui no, lui
        // da solo sì.
        f.apply(&ekf(63 & !EKF_POS_HORIZ_ABS), t(0));
        assert_eq!(f.proven_position(), None);
        f.apply(&ekf(EKF_POS_HORIZ_ABS), t(0));
        assert_eq!(f.proven_position(), Some((454_384_000, 109_916_000)));
    }

    /// Un `Ekf` con le quattro varianze date, nell'ordine di `Variance`.
    fn variances(v: [f32; 4]) -> Ekf {
        Ekf {
            flags: 0,
            velocity_var: v[0],
            pos_horiz_var: v[1],
            pos_vert_var: v[2],
            compass_var: v[3],
            at: t(0),
        }
    }

    #[test]
    fn the_worst_variance_is_the_highest() {
        assert_eq!(
            variances([0.1, 0.4, 0.3, 0.2]).worst(),
            (Variance::PosHoriz, 0.4)
        );
        // A pari merito la prima.
        assert_eq!(
            variances([0.5, 0.1, 0.5, 0.1]).worst(),
            (Variance::Velocity, 0.5)
        );
    }

    #[test]
    fn a_non_finite_variance_is_the_worst() {
        for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            let (which, value) = variances([0.9, 0.1, bad, 0.2]).worst();
            assert_eq!(which, Variance::PosVert, "{bad}");
            assert!(!value.is_finite(), "{bad}: il valore resta com'è");
        }
        // Anche al primo posto non si fa scavalcare da un numero.
        assert_eq!(
            variances([f32::NAN, 0.9, 0.1, 0.1]).worst().0,
            Variance::Velocity
        );
    }

    #[test]
    fn a_non_finite_variance_is_over_the_threshold() {
        // Con il NaN ogni confronto è falso: un `>=` diretto direbbe «Ok».
        let e = variances([0.1, 0.1, f32::NAN, 0.1]);
        assert!(e
            .over(0.8)
            .is_some_and(|(w, v)| w == Variance::PosVert && v.is_nan()));
        assert!(variances([0.1, f32::INFINITY, 0.1, 0.1])
            .over(0.8)
            .is_some());
    }

    #[test]
    fn a_threshold_that_cannot_judge_gives_no_verdict() {
        let high = variances([0.1, 5.0, 0.2, 0.3]);
        for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY, 0.0, -0.5] {
            assert_eq!(high.over(bad), None, "{bad}");
        }
        // Il guasto del filtro resta tale con qualunque soglia.
        let broken = variances([0.1, 0.1, f32::NAN, 0.1]);
        for bad in [f32::NAN, f32::INFINITY, 0.0] {
            assert!(
                broken
                    .over(bad)
                    .is_some_and(|(w, v)| w == Variance::PosVert && v.is_nan()),
                "{bad}"
            );
        }
    }

    #[test]
    fn over_means_reaching_the_threshold() {
        assert_eq!(variances([0.1, 0.7, 0.2, 0.3]).over(0.8), None);
        assert_eq!(
            variances([0.1, 0.8, 0.2, 0.3]).over(0.8),
            Some((Variance::PosHoriz, 0.8))
        );
        assert_eq!(
            variances([0.1, 0.9, 0.2, 1.2]).over(0.8),
            Some((Variance::Compass, 1.2))
        );
    }

    #[test]
    fn null_island_is_not_a_position() {
        let mut f = FlightTelemetry::default();
        f.apply(&position(0, 0), t(0));
        f.apply(&ekf(63), t(0));
        assert_eq!(f.proven_position(), None);
        // Una sola delle due a zero è un posto vero.
        f.apply(&position(0, 109_916_000), t(0));
        assert_eq!(f.proven_position(), Some((0, 109_916_000)));
    }

    #[test]
    fn attitude_keeps_the_last_two_samples() {
        let mut f = FlightTelemetry::default();
        f.apply(&attitude(100), t(0));
        assert_eq!(boot_ms(&f), [None, Some(100)]);
        f.apply(&attitude(150), t(50));
        f.apply(&attitude(200), t(100));
        assert_eq!(boot_ms(&f), [Some(150), Some(200)]);
        let newest = f.attitude[1].expect("assetto");
        assert_eq!(
            (newest.roll, newest.pitch, newest.yaw, newest.at),
            (0.1, -0.2, 3.0, t(100))
        );
    }

    #[test]
    fn attitude_going_back_in_time_drops_the_older_sample() {
        let mut f = FlightTelemetry::default();
        f.apply(&attitude(150), t(0));
        f.apply(&attitude(200), t(50));
        f.apply(&attitude(50), t(100));
        assert_eq!(boot_ms(&f), [None, Some(50)]);
        // Lo stesso campione ripetuto non fa una coppia.
        f.apply(&attitude(50), t(150));
        assert_eq!(boot_ms(&f), [None, Some(50)]);
    }

    #[test]
    fn values_expire_with_their_stream() {
        let mut f = FlightTelemetry::default();
        f.apply(&position(454_384_000, 109_916_000), t(0));
        f.apply(&ekf(63), t(0));
        f.apply(&battery(0, 1610, 1850, 62), t(0));
        f.apply(&attitude(100), t(0));
        f.apply(&attitude(150), t(0));
        assert!(!f.expire(t(3000)), "niente scade prima di 3 s");
        assert!(f.position.is_some());
        // Posizione e assetto (5 e 20 Hz): 3 s.
        assert!(f.expire(t(3100)));
        assert_eq!((f.position, f.attitude), (None, [None, None]));
        assert_eq!(f.proven_position(), None);
        // EKF ed energia (2 Hz): 6 s.
        assert!(!f.expire(t(5900)));
        assert!(f.ekf.is_some() && f.power.is_some());
        assert!(f.expire(t(6100)));
        assert_eq!((f.ekf, f.power), (None, None));
        assert!(!f.expire(t(6200)), "niente più da togliere");
    }

    #[test]
    fn a_new_message_confirms_its_value_again() {
        let mut f = FlightTelemetry::default();
        f.apply(&position(1, 2), t(0));
        f.apply(&position(1, 2), t(2000));
        assert!(!f.expire(t(4900)));
        assert!(f.position.is_some());
        // L'assetto scade con il campione più nuovo, non con il vecchio.
        f.apply(&attitude(100), t(0));
        f.apply(&attitude(150), t(2000));
        assert!(!f.expire(t(4900)));
        assert_eq!(boot_ms(&f), [Some(100), Some(150)]);
    }
}
