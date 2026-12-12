//! I dati della schermata pronti da disegnare, con le regole di freschezza (task 6 del piano;
//! spec §3, §6.6).
//!
//! Una fotografia per quadro: `flight_data` legge il collegamento, il veicolo e i parametri
//! e dice, per ogni valore, se c'è, se è scaduto o se non è noto. Tre stati che non si
//! confondono mai: un valore non noto è `None` (o la variante `Missing`/`Unknown` del suo
//! tipo), uno scaduto ha la sua variante con l'età (`Att::Stale`, `Fix::Last`), e un dato
//! vero è il numero. Niente disegno qui: lo fanno i task 12, 13, 15 e 16 di `gc-app`.

use std::time::{Duration, Instant, SystemTime};

use mavlink::dialects::ardupilotmega::MavSysStatusSensor;

use super::geo::{bearing_deg, distance_m, LatLon};
use super::smooth::attitude_at;
use super::telemetry::{
    Ekf, FlightTelemetry, Power, Variance, EKF_GPS_GLITCHING, EKF_POS_VERT_ABS, EKF_VELOCITY_HORIZ,
    EKF_VELOCITY_VERT,
};
use crate::link::{LinkState, LinkStats};
use crate::params::{Download, ParamStore};
use crate::vehicle::{Attitude, Vehicle};

/// Assetto e prua valgono fino a 1,0 s dall'ultimo campione (spec §3.2; scelta del
/// programma, scritta in `DESIGN.md`).
pub const ATTITUDE_FRESH: Duration = Duration::from_millis(1000);
/// Posizione, velocità, quota e velocità verticale valgono fino a 2,0 s dall'ultimo
/// GLOBAL_POSITION_INT (spec §3.2; scelta del programma, scritta in `DESIGN.md`).
pub const POSITION_FRESH: Duration = Duration::from_millis(2000);
/// `system_status` vale solo con un heartbeat arrivato da non più di 3 s (spec §7).
pub const HEARTBEAT_FRESH: Duration = Duration::from_secs(3);

/// Le soglie lette dalla scheda (spec §3.1). Senza una lettura finita ogni soglia è `None`
/// perché **non letta**. Per le soglie della batteria `battery_read` dice quale dei due
/// `None` è: falso, **non lette** (scaricamento in corso, oppure finito incompleto senza
/// `BATT_LOW_VOLT` o `BATT_CRT_VOLT` e senza `BATT_MONITOR` letto a 0); vero, una soglia
/// `None` è **spenta o assente sulla scheda**: `BATT_MONITOR` 0 nasconde i `BATT_*`, o il
/// valore non è finito, è 0 o è sotto (una soglia a 0 vuol dire «spenta», spec §6; una
/// non finita non giudica niente). Le soglie di una lettura di prima non si ricordano:
/// dopo un collegamento perso, una riapertura o un riavvio i parametri si riscaricano e
/// fino alla fine sono non letti. Consumatori: `flight_data` e `alerts` qui, lo stato
/// della pagina (task 11c), gli strumenti (task 13).
#[derive(Default, Debug, Clone, Copy, PartialEq)]
pub struct FlightParams {
    /// Le soglie della batteria sono lette: lettura completa; o incompleta con il totale
    /// noto e `BATT_LOW_VOLT` e `BATT_CRT_VOLT` arrivati, oppure `BATT_MONITOR` arrivato a 0.
    pub battery_read: bool,
    /// `BATT_LOW_VOLT`, in V.
    pub batt_low_volt: Option<f32>,
    /// `BATT_CRT_VOLT`, in V.
    pub batt_crt_volt: Option<f32>,
    /// `BATT_CAPACITY`, in mAh.
    pub batt_capacity: Option<f32>,
    /// `FS_EKF_THRESH`, numero puro.
    pub fs_ekf_thresh: Option<f32>,
    /// `LOIT_SPEED_MS`, in m/s (sulla 4.8.0-dev il vecchio `LOIT_SPEED` in cm/s non c'è più).
    pub loiter_speed_ms: Option<f32>,
    /// `MOT_PWM_MIN`, in µs.
    pub mot_pwm_min: Option<f32>,
    /// `MOT_PWM_MAX`, in µs.
    pub mot_pwm_max: Option<f32>,
}

/// Una soglia vale solo finita e positiva. `v <= 0.0` non basterebbe: con un NaN ogni
/// confronto è falso, e la soglia NaN passerebbe senza giudicare niente.
pub(crate) fn valid(v: f32) -> Option<f32> {
    (v.is_finite() && v > 0.0).then_some(v)
}

impl FlightParams {
    /// Le soglie di `params`, solo dopo una lettura finita: completa, o incompleta con il
    /// totale noto (spec §3.1). Durante uno scaricamento, prima del primo o con i valori
    /// forse di un'altra scheda (`Stale`) sono tutte `None`.
    pub fn read(params: &ParamStore) -> FlightParams {
        let (finished, complete) = match params.state() {
            Download::Complete => (true, true),
            Download::Incomplete { total, .. } => (*total > 0, false),
            Download::Idle | Download::Running { .. } | Download::Stale => (false, false),
        };
        if !finished {
            return FlightParams::default();
        }
        let value = |name: &str| params.get(name).map(|p| p.value);
        let threshold = |name: &str| value(name).and_then(valid);
        // In una lettura incompleta un `BATT_*` che manca può essere fra gli indici mai
        // arrivati: è non letto, mai «spento». Solo `BATT_MONITOR` letto a 0 dice che
        // mancano davvero (il flag ENABLE del monitor li nasconde).
        let no_monitor = value("BATT_MONITOR").is_some_and(|m| m == 0.0);
        let both_arrived = value("BATT_LOW_VOLT").is_some() && value("BATT_CRT_VOLT").is_some();
        let battery_read = complete || no_monitor || both_arrived;
        let battery = |name: &str| threshold(name).filter(|_| battery_read);
        let loiter_speed_ms = threshold("LOIT_SPEED_MS");
        FlightParams {
            battery_read,
            batt_low_volt: battery("BATT_LOW_VOLT"),
            batt_crt_volt: battery("BATT_CRT_VOLT"),
            batt_capacity: threshold("BATT_CAPACITY"),
            fs_ekf_thresh: threshold("FS_EKF_THRESH"),
            loiter_speed_ms,
            mot_pwm_min: threshold("MOT_PWM_MIN"),
            mot_pwm_max: threshold("MOT_PWM_MAX"),
        }
    }
}

/// Lo stato del collegamento come lo dice la schermata. Solo `Connected` porta dati dal
/// vivo (`flight_data`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LinkPhase {
    /// Nessun collegamento aperto (`LinkState::Disconnected`).
    Closed,
    /// Primo collegamento in apertura o in attesa del veicolo (`Connecting`,
    /// `WaitingForVehicle`), senza nessun heartbeat da quando è stato chiesto: non si è
    /// ancora perso niente.
    Opening,
    Connected,
    /// Collegamento perso: `LinkState::Lost`, oppure `Connecting` / `WaitingForVehicle`
    /// dopo aver già sentito la scheda in questo collegamento (una riapertura). `secs` sono
    /// i secondi interi dall'ultimo heartbeat; `None` quando non si sa da quando (la
    /// riapertura del TCP azzera l'età), mai «da 0 s».
    Lost {
        secs: Option<u32>,
    },
    /// Il collegamento non si è potuto aprire o il worker si è fermato
    /// (`LinkState::Failed`); anche il primo TCP che non si apre (`Lost` con la scheda mai
    /// sentita).
    Failed,
}

/// L'assetto da disegnare (spec §3.2, §4).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Att {
    /// L'ultimo campione è di non più di `ATTITUDE_FRESH` fa: `newest` è l'ultimo
    /// campione com'è arrivato, `drawn` l'assetto che scorre fra gli ultimi due
    /// (`flight::smooth::attitude_at`), che non va mai oltre `newest`.
    Fresh { newest: Attitude, drawn: Attitude },
    /// L'ultimo campione è più vecchio di `ATTITUDE_FRESH`: niente orizzonte, prua «—»,
    /// e l'età nel testo.
    Stale { age: Duration },
    /// Nessun campione, o l'ultimo con un angolo non finito: niente da disegnare.
    Missing,
}

/// La posizione del drone (spec §3.3, §2.5).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Fix {
    /// Posizione garantita dall'EKF, di non più di `POSITION_FRESH` fa.
    Live(LatLon),
    /// Nessuna posizione attuale: l'ultima garantita, con la sua ora di sistema (`wall`,
    /// da scrivere) e l'età a `now`. Mai mostrata come attuale.
    Last {
        at: LatLon,
        wall: SystemTime,
        age: Duration,
    },
    /// Nessuna posizione garantita in questa sessione.
    None,
}

/// La carica rimasta (spec §6.6).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Remaining {
    /// La percentuale della scheda, con la corrente misurata e `BATT_CAPACITY` uguale a
    /// quella del profilo.
    Percent(u8),
    /// La scheda manda la percentuale, ma `BATT_CAPACITY` è diverso dalla batteria del
    /// profilo: «% non mostrata» e sotto la fonte «BATT_CAPACITY N ≠ profilo M mAh».
    CapacityMismatch { board_mah: f32, profile_mah: f32 },
    /// La percentuale o la corrente non sono note, o una delle due capacità non è nota.
    Unknown,
}

/// Il verdetto dell'EKF (spec §3.3). Cinque casi distinti fino allo schermo.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum EkfVerdict {
    /// Soglia valida e tutte e quattro le varianze sotto.
    Ok,
    /// Una varianza non finita: guasto del filtro, con la soglia o senza. Mai «non noto»,
    /// mai un numero.
    Fault { which: Variance },
    /// La varianza più alta raggiunge la soglia. `value` e `threshold` sono finiti.
    Over {
        which: Variance,
        value: f32,
        threshold: f32,
    },
    /// Soglia non letta o non valida: la varianza più alta, finita, senza verdetto. Mai
    /// un «Ok».
    NoVerdict { worst: f32 },
    /// Nessun EKF_STATUS_REPORT valido (mai arrivato o scaduto).
    Missing,
}

/// La fotografia della schermata a un istante. Da non collegati non porta niente che
/// sembri dal vivo: solo `link`, `copter`, `fix` (l'ultima posizione nota, con l'età) e
/// `home` finché il core la tiene (senza età: sparisce quando scade o alla prima
/// riapertura del TCP); ogni altro valore è non noto. Consumatori: lo stato della pagina
/// (task 11c), HUD (task 12), strumenti (task 13), mappa (task 15), avvisi (`alerts` qui e
/// task 16).
#[derive(Debug, Clone, PartialEq)]
pub struct FlightData {
    pub link: LinkPhase,
    /// `Vehicle::is_copter`: `None` finché l'heartbeat non dice il tipo.
    pub copter: Option<bool>,
    /// Il modo come numero; `None` finché l'heartbeat non dice il tipo, e da non collegati.
    pub custom_mode: Option<u32>,
    /// L'armamento dell'heartbeat; `None` finché l'heartbeat non dice il tipo, e da non
    /// collegati. Chi disegna il tempo da armato guarda prima questo: `Some(false)` è
    /// «Disarmato: nessun volo in corso», `Some(true)` con `armed_for` `None` è «—»
    /// (armamento non visto), `None` è «—».
    pub armed: Option<bool>,
    /// MAV_STATE dell'heartbeat, solo con un heartbeat di non più di `HEARTBEAT_FRESH` fa
    /// e da collegati.
    pub system_status: Option<u8>,
    /// Il tempo da armato: solo da armati e con l'inizio visto da G-Controller nello
    /// stesso avvio della scheda (`FlightSession::armed_since`).
    pub armed_for: Option<Duration>,
    pub attitude: Att,
    /// La prua in gradi, 0 compreso e 360 escluso: solo con `Att::Fresh`, dal suo `newest`.
    pub heading_deg: Option<f32>,
    /// m/s: posizione fresca e bit EKF_VELOCITY_HORIZ.
    pub ground_speed: Option<f32>,
    /// m sopra casa: posizione fresca e bit EKF_POS_VERT_ABS.
    pub rel_alt: Option<f32>,
    /// m/s, positiva in salita: posizione fresca e bit EKF_VELOCITY_VERT.
    pub climb: Option<f32>,
    pub fix: Fix,
    /// HOME_POSITION, se sulla Terra.
    pub home: Option<LatLon>,
    /// Solo con `Fix::Live` e `home`.
    pub home_distance_m: Option<f32>,
    /// Da drone a casa, 0 = nord: solo con `Fix::Live` e `home`, e `None` quando la rotta
    /// non esiste (drone sopra casa) anche se la distanza c'è.
    pub home_bearing_deg: Option<f32>,
    /// Fix di GPS_RAW_INT e satelliti (`None` se la scheda non li sa).
    pub gps: Option<(u8, Option<u8>)>,
    /// L'ultimo EKF_STATUS_REPORT valido accende EKF_GPS_GLITCHING.
    pub gps_glitch: bool,
    /// Pacchetti persi in %, solo da collegati.
    pub loss_percent: Option<f32>,
    /// V.
    pub volt: Option<f32>,
    /// A.
    pub current_a: Option<f32>,
    /// mAh.
    pub consumed_mah: Option<f32>,
    pub remaining: Remaining,
    /// SYS_STATUS valido, bit BATTERY presente, abilitato e non sano.
    pub battery_unhealthy: bool,
    /// SYS_STATUS valido, bit RC_RECEIVER presente, abilitato e non sano.
    pub rc_unhealthy: bool,
    /// SERVO_OUTPUT_RAW 1-4, in µs.
    pub servo: Option<[u16; 4]>,
    /// Il verdetto della spec §3.3; `Missing` anche da non collegati («EKF —»).
    pub ekf: EkfVerdict,
}

/// La fotografia della schermata a `now`.
///
/// `p` sono le soglie (`FlightParams::read`); `profile_capacity_mah` la capacità della
/// batteria consigliata dal profilo (`BATT_CAPACITY`), `None` se il profilo non la dice.
/// La telemetria del volo si guarda a `now` con le sue scadenze del core, anche se il
/// worker non le ha ancora applicate; posizione e assetto hanno in più le soglie della
/// schermata (`POSITION_FRESH`, `ATTITUDE_FRESH`).
pub fn flight_data(
    link: &LinkStats,
    v: &Vehicle,
    p: &FlightParams,
    profile_capacity_mah: Option<f32>,
    now: Instant,
) -> FlightData {
    let phase = link_phase(link);
    let home = v.home.and_then(|h| LatLon::from_e7(h.lat_e7, h.lon_e7));
    if phase != LinkPhase::Connected {
        return unlinked(phase, v, home, now);
    }
    // Le scadenze del core a `now`, anche fra un giro del worker e l'altro.
    let mut f = v.flight.clone();
    f.expire(now);

    let armed = v.mav_type.map(|_| v.armed);
    let heartbeat_fresh = link.heartbeat_age.is_some_and(|age| age <= HEARTBEAT_FRESH);
    let attitude = attitude(&f, now);
    let heading_deg = match attitude {
        Att::Fresh { newest, .. } => heading(newest.yaw),
        Att::Stale { .. } | Att::Missing => None,
    };

    let position = f
        .position
        .filter(|pos| now.saturating_duration_since(pos.at) <= POSITION_FRESH);
    let flags = f.ekf.map(|e| e.flags);
    let has = |bit: u16| flags.is_some_and(|fl| fl & bit != 0);
    let with_bit = |bit: u16| position.filter(|_| has(bit));
    let live = position
        .and(f.proven_position())
        .and_then(|(lat, lon)| LatLon::from_e7(lat, lon));
    let fix = live.map_or_else(|| last_fix(v, now), Fix::Live);
    let route = live.zip(home);

    FlightData {
        link: phase,
        copter: v.is_copter(),
        custom_mode: v.mav_type.and(v.custom_mode),
        armed,
        system_status: v.system_status.filter(|_| heartbeat_fresh),
        armed_for: v
            .session
            .armed_since
            .filter(|_| armed == Some(true))
            .map(|since| now.saturating_duration_since(since)),
        attitude,
        heading_deg,
        ground_speed: with_bit(EKF_VELOCITY_HORIZ)
            .map(|pos| f32::from(pos.vx_cms).hypot(f32::from(pos.vy_cms)) / 100.0),
        rel_alt: with_bit(EKF_POS_VERT_ABS).map(|pos| pos.relative_alt_mm as f32 / 1000.0),
        climb: with_bit(EKF_VELOCITY_VERT).map(|pos| -f32::from(pos.vz_cms) / 100.0),
        fix,
        home,
        home_distance_m: route.map(|(drone, h)| distance_m(drone, h) as f32),
        home_bearing_deg: route
            .and_then(|(drone, h)| bearing_deg(drone, h))
            .map(|b| b as f32),
        gps: v.gps.map(|g| (g.fix, g.sats)),
        gps_glitch: has(EKF_GPS_GLITCHING),
        loss_percent: Some(link.loss_percent),
        volt: v.battery.map(|b| b.volt),
        current_a: f.power.and_then(|pw| pw.current_a),
        consumed_mah: f.power.and_then(|pw| pw.consumed_mah),
        remaining: remaining(f.power, p.batt_capacity, profile_capacity_mah),
        battery_unhealthy: unhealthy(v, MavSysStatusSensor::MAV_SYS_STATUS_SENSOR_BATTERY.bits()),
        rc_unhealthy: unhealthy(
            v,
            MavSysStatusSensor::MAV_SYS_STATUS_SENSOR_RC_RECEIVER.bits(),
        ),
        servo: v.servo.map(|[m1, m2, m3, m4, ..]| [m1, m2, m3, m4]),
        ekf: f
            .ekf
            .map_or(EkfVerdict::Missing, |e| verdict(&e, p.fs_ekf_thresh)),
    }
}

/// La fotografia da non collegati: niente che sembri dal vivo (spec §2.5). Restano solo il
/// tipo del veicolo, l'ultima posizione nota con la sua età e la casa, un punto fissato
/// senza età che c'è finché il core la tiene: scade con HOME_POSITION e si dimentica alla
/// prima riapertura del TCP (`Vehicle::keep_history`). Ogni altro valore è non noto, e il
/// verdetto dell'EKF è `Missing` («EKF —», spec §3.3).
fn unlinked(phase: LinkPhase, v: &Vehicle, home: Option<LatLon>, now: Instant) -> FlightData {
    FlightData {
        link: phase,
        copter: v.is_copter(),
        custom_mode: None,
        armed: None,
        system_status: None,
        armed_for: None,
        attitude: Att::Missing,
        heading_deg: None,
        ground_speed: None,
        rel_alt: None,
        climb: None,
        fix: last_fix(v, now),
        home,
        home_distance_m: None,
        home_bearing_deg: None,
        gps: None,
        gps_glitch: false,
        loss_percent: None,
        volt: None,
        current_a: None,
        consumed_mah: None,
        remaining: Remaining::Unknown,
        battery_unhealthy: false,
        rc_unhealthy: false,
        servo: None,
        ekf: EkfVerdict::Missing,
    }
}

/// L'ultima posizione garantita della sessione, con la sua età a `now`.
fn last_fix(v: &Vehicle, now: Instant) -> Fix {
    v.session.last_fix.map_or(Fix::None, |last| Fix::Last {
        at: last.at,
        wall: last.wall,
        age: now.saturating_duration_since(last.seen),
    })
}

/// `LinkState` come lo dice la schermata. Con la scheda già sentita in questo collegamento
/// (`last_heartbeat_at`, che solo un `Connect` nuovo azzera) `Lost` e l'apertura sono un
/// collegamento perso; senza l'età dell'heartbeat (la riapertura del TCP la azzera) non si
/// sa da quando: `secs` `None`, mai «da 0 s». Con la scheda mai sentita l'apertura è
/// `Opening` e un `Lost` (il primo TCP che non si apre) è `Failed`: non si è perso niente.
fn link_phase(link: &LinkStats) -> LinkPhase {
    let lost = || LinkPhase::Lost {
        secs: link
            .heartbeat_age
            .map(|age| u32::try_from(age.as_secs()).unwrap_or(u32::MAX)),
    };
    match link.state {
        LinkState::Disconnected => LinkPhase::Closed,
        LinkState::Connecting | LinkState::WaitingForVehicle => {
            if link.last_heartbeat_at.is_some() {
                lost()
            } else {
                LinkPhase::Opening
            }
        }
        LinkState::Connected => LinkPhase::Connected,
        LinkState::Lost => {
            if link.last_heartbeat_at.is_some() {
                lost()
            } else {
                LinkPhase::Failed
            }
        }
        LinkState::Failed(_) => LinkPhase::Failed,
    }
}

/// L'assetto a `now` da `attitude_at`: `newest` è l'ultimo campione com'è arrivato, che
/// `attitude_at` garantisce finito quando dà `Some`.
fn attitude(f: &FlightTelemetry, now: Instant) -> Att {
    let [_, newest] = f.attitude;
    match (attitude_at(&f.attitude, now), newest) {
        (Some((_, age)), _) if age > ATTITUDE_FRESH => Att::Stale { age },
        (Some((drawn, _)), Some(n)) => Att::Fresh {
            newest: Attitude {
                roll: n.roll,
                pitch: n.pitch,
                yaw: n.yaw,
            },
            drawn,
        },
        // `attitude_at` dà `Some` solo con un ultimo campione: il secondo caso non c'è.
        (Some(_), None) | (None, _) => Att::Missing,
    }
}

/// La prua in gradi da 0 compreso a 360 escluso, dalla `yaw` in radianti; `None` se non
/// è finita.
fn heading(yaw: f32) -> Option<f32> {
    let deg = yaw.to_degrees().rem_euclid(360.0);
    // rem_euclid di un negativo minuscolo dà 360 per arrotondamento, e di −0 dà −0:
    // `+ 0.0` lo porta a +0.
    deg.is_finite()
        .then_some(if deg >= 360.0 { 0.0 } else { deg + 0.0 })
}

/// La percentuale della batteria con la regola della spec §6.6.
fn remaining(power: Option<Power>, board_mah: Option<f32>, profile_mah: Option<f32>) -> Remaining {
    let Some(pct) = power
        .filter(|pw| pw.current_a.is_some())
        .and_then(|pw| pw.remaining_pct)
    else {
        return Remaining::Unknown;
    };
    match (board_mah.and_then(valid), profile_mah.and_then(valid)) {
        (Some(board_mah), Some(profile_mah)) if board_mah == profile_mah => Remaining::Percent(pct),
        (Some(board_mah), Some(profile_mah)) => Remaining::CapacityMismatch {
            board_mah,
            profile_mah,
        },
        _ => Remaining::Unknown,
    }
}

/// Il sensore `bit` di SYS_STATUS è presente, abilitato e non sano, con un SYS_STATUS
/// valido. Senza SYS_STATUS non si sa: falso (spec §3.1, «nessun avviso»).
fn unhealthy(v: &Vehicle, bit: u32) -> bool {
    let s = v.sensors;
    v.sensors_seen && s.present & bit != 0 && s.enabled & bit != 0 && s.healthy & bit == 0
}

/// Il verdetto della spec §3.3, solo da `Ekf::worst` ed `Ekf::over`: con un NaN un
/// confronto diretto sarebbe falso, cioè un «Ok» falso.
fn verdict(e: &Ekf, threshold: Option<f32>) -> EkfVerdict {
    let (which, worst) = e.worst();
    if !worst.is_finite() {
        return EkfVerdict::Fault { which };
    }
    // Anche uno `FlightParams` costruito a mano: una soglia che non giudica non dà «Ok».
    match threshold.and_then(valid) {
        Some(threshold) => match e.over(threshold) {
            Some((which, value)) => EkfVerdict::Over {
                which,
                value,
                threshold,
            },
            None => EkfVerdict::Ok,
        },
        None => EkfVerdict::NoVerdict { worst },
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::flight::telemetry::EKF_POS_HORIZ_ABS;
    use mavlink::dialects::ardupilotmega::{
        EkfStatusFlags, MavMessage, MavModeFlag, MavParamType, MavState, MavType, ATTITUDE_DATA,
        BATTERY_STATUS_DATA, EKF_STATUS_REPORT_DATA, GLOBAL_POSITION_INT_DATA, HEARTBEAT_DATA,
        HOME_POSITION_DATA, PARAM_VALUE_DATA,
    };
    use mavlink::types::CharArray;
    use std::sync::OnceLock;

    /// I metri di un grado di latitudine sulla sfera di `distance_m`.
    const M_PER_DEG: f64 = 6_371_008.8 * std::f64::consts::PI / 180.0;
    /// Casa delle prove, in gradi × 10⁷.
    const HOME_LAT_E7: i32 = 454_384_000;
    const HOME_LON_E7: i32 = 109_916_000;
    /// Tutti i bit dell'EKF che garantiscono posizione, velocità e quote.
    pub(crate) const ALL_BITS: u16 =
        EKF_VELOCITY_HORIZ | EKF_VELOCITY_VERT | EKF_POS_HORIZ_ABS | EKF_POS_VERT_ABS;

    /// L'origine dell'orologio monotono delle prove: `t(ms)` è `ms` dopo.
    pub(crate) fn t(ms: u64) -> Instant {
        static ORIGIN: OnceLock<Instant> = OnceLock::new();
        *ORIGIN.get_or_init(Instant::now) + Duration::from_millis(ms)
    }

    /// L'ora di sistema delle prove: `wall(ms)` è `ms` dopo l'epoca.
    pub(crate) fn wall(ms: u64) -> SystemTime {
        SystemTime::UNIX_EPOCH + Duration::from_millis(ms)
    }

    pub(crate) fn put(v: &mut Vehicle, m: &MavMessage, ms: u64) {
        v.apply(m, t(ms), wall(ms));
    }

    pub(crate) fn heartbeat(armed: bool, status: MavState) -> MavMessage {
        let base_mode = if armed {
            MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED
        } else {
            MavModeFlag::empty()
        };
        MavMessage::HEARTBEAT(HEARTBEAT_DATA {
            mavtype: MavType::MAV_TYPE_QUADROTOR,
            base_mode,
            custom_mode: 5,
            system_status: status,
            ..HEARTBEAT_DATA::DEFAULT
        })
    }

    pub(crate) fn attitude(boot_ms: u32, yaw: f32) -> MavMessage {
        MavMessage::ATTITUDE(ATTITUDE_DATA {
            time_boot_ms: boot_ms,
            roll: 0.1,
            pitch: -0.2,
            yaw,
            ..ATTITUDE_DATA::DEFAULT
        })
    }

    /// GLOBAL_POSITION_INT `north_m` metri a nord di casa, a 25,3 m sopra casa, con
    /// 3 m/s a nord, 4 m/s a est e 0,5 m/s in salita.
    pub(crate) fn position(north_m: f64) -> MavMessage {
        let lat = (f64::from(HOME_LAT_E7) + north_m / M_PER_DEG * 1e7).round() as i32;
        MavMessage::GLOBAL_POSITION_INT(GLOBAL_POSITION_INT_DATA {
            lat,
            lon: HOME_LON_E7,
            relative_alt: 25_300,
            vx: 300,
            vy: 400,
            vz: -50,
            ..GLOBAL_POSITION_INT_DATA::DEFAULT
        })
    }

    pub(crate) fn ekf(flags: u16, var: [f32; 4]) -> MavMessage {
        MavMessage::EKF_STATUS_REPORT(EKF_STATUS_REPORT_DATA {
            flags: EkfStatusFlags::from_bits_truncate(flags),
            velocity_variance: var[0],
            pos_horiz_variance: var[1],
            pos_vert_variance: var[2],
            compass_variance: var[3],
            ..EKF_STATUS_REPORT_DATA::DEFAULT
        })
    }

    /// BATTERY_STATUS della batteria 0 con la tensione in mV.
    pub(crate) fn battery(mv: u16, current_ca: i16, consumed: i32, remaining: i8) -> MavMessage {
        let mut voltages = [u16::MAX; 10];
        voltages[0] = mv;
        MavMessage::BATTERY_STATUS(BATTERY_STATUS_DATA {
            id: 0,
            voltages,
            current_battery: current_ca,
            current_consumed: consumed,
            battery_remaining: remaining,
            ..BATTERY_STATUS_DATA::DEFAULT
        })
    }

    fn home() -> MavMessage {
        MavMessage::HOME_POSITION(HOME_POSITION_DATA {
            latitude: HOME_LAT_E7,
            longitude: HOME_LON_E7,
            ..HOME_POSITION_DATA::DEFAULT
        })
    }

    pub(crate) fn connected(heartbeat_ms: u64, now_ms: u64) -> LinkStats {
        LinkStats {
            state: LinkState::Connected,
            heartbeat_age: Some(Duration::from_millis(now_ms - heartbeat_ms)),
            loss_percent: 1.5,
            ..LinkStats::default()
        }
    }

    /// Un veicolo disarmato e collegato, con l'heartbeat a 0 ms.
    pub(crate) fn vehicle() -> Vehicle {
        let mut v = Vehicle::default();
        put(&mut v, &heartbeat(false, MavState::MAV_STATE_STANDBY), 0);
        v
    }

    pub(crate) fn data_at(v: &Vehicle, p: &FlightParams, now_ms: u64) -> FlightData {
        flight_data(&connected(0, now_ms), v, p, Some(5000.0), t(now_ms))
    }

    fn store(values: &[(&str, f32)], finish: bool) -> ParamStore {
        let mut s = ParamStore::new();
        s.set_target((1, 1));
        s.start_download(t(0));
        // Un valore in più nel totale: senza l'ultimo lo scaricamento resta in corso.
        let count = values.len() as u16 + 1;
        let all = values
            .iter()
            .copied()
            .chain(finish.then_some(("ZZ_LAST", 1.0)));
        for (index, (name, value)) in all.enumerate() {
            s.on_param_value(
                &PARAM_VALUE_DATA {
                    param_value: value,
                    param_count: count,
                    param_index: index as u16,
                    param_id: CharArray::from(name),
                    param_type: MavParamType::MAV_PARAM_TYPE_REAL32,
                },
                t(0),
            );
        }
        s
    }

    /// Uno scaricamento finito con l'ultimo indice mai arrivato: `Incomplete` con il totale
    /// noto (tre giri di recupero, poi la resa).
    fn incomplete(values: &[(&str, f32)]) -> ParamStore {
        let mut s = store(values, false);
        for round in 1..=4 {
            s.poll(t(round * 1600));
        }
        assert!(
            matches!(s.state(), Download::Incomplete { total, .. } if *total > 0),
            "{:?}",
            s.state()
        );
        s
    }

    #[test]
    fn battery_thresholds_count_as_read_only_when_they_arrived() {
        let both = [
            ("BATT_MONITOR", 4.0),
            ("BATT_LOW_VOLT", 10.5),
            ("BATT_CRT_VOLT", 9.9),
        ];
        let read = |s: &ParamStore| {
            let p = FlightParams::read(s);
            (p.battery_read, p.batt_low_volt, p.batt_crt_volt)
        };
        // Incompleto con tutte e due arrivate: lette.
        assert_eq!(read(&incomplete(&both)), (true, Some(10.5), Some(9.9)));
        // Incompleto con una soglia mai arrivata e il monitor acceso: non lette, e la
        // soglia arrivata non si usa da sola.
        let one = [("BATT_MONITOR", 4.0), ("BATT_LOW_VOLT", 10.5)];
        assert_eq!(read(&incomplete(&one)), (false, None, None));
        // Incompleto, monitor letto a 0: le soglie sono nascoste davvero (spente).
        assert_eq!(
            read(&incomplete(&[("BATT_MONITOR", 0.0)])),
            (true, None, None)
        );
        // Incompleto, nemmeno `BATT_MONITOR` arrivato: non lette.
        assert_eq!(
            read(&incomplete(&[("FS_EKF_THRESH", 0.8)])),
            (false, None, None)
        );
        // Completo, monitor a 0 e niente `BATT_*`: lette e spente.
        assert_eq!(
            read(&store(&[("BATT_MONITOR", 0.0)], true)),
            (true, None, None)
        );
        // Completo con le soglie: lette.
        assert_eq!(read(&store(&both, true)), (true, Some(10.5), Some(9.9)));
        // Gli altri parametri valgono con l'incompleto come prima.
        let p = FlightParams::read(&incomplete(&[("FS_EKF_THRESH", 0.8)]));
        assert_eq!(p.fs_ekf_thresh, Some(0.8));
    }

    #[test]
    fn stale_attitude_is_not_drawable() {
        let mut v = vehicle();
        put(&mut v, &attitude(1000, -0.5), 1000);
        let d = data_at(&v, &FlightParams::default(), 2100);
        assert_eq!(
            d.attitude,
            Att::Stale {
                age: Duration::from_millis(1100)
            }
        );
        assert_eq!(d.heading_deg, None);

        let d = data_at(&v, &FlightParams::default(), 1900);
        let shown = Attitude {
            roll: 0.1,
            pitch: -0.2,
            yaw: -0.5,
        };
        assert_eq!(
            d.attitude,
            Att::Fresh {
                newest: shown,
                drawn: shown
            }
        );
        // A 1000 ms esatti è ancora fresco.
        assert!(matches!(
            data_at(&v, &FlightParams::default(), 2000).attitude,
            Att::Fresh { .. }
        ));
        // −0,5 rad portati a 0-360°.
        let heading = d.heading_deg.expect("prua");
        assert!(
            (heading - (360.0 - 0.5f32.to_degrees())).abs() < 1e-3,
            "{heading}"
        );
    }

    #[test]
    fn a_non_finite_attitude_is_missing() {
        let mut v = vehicle();
        put(&mut v, &attitude(1000, 1.0), 1000);
        put(&mut v, &attitude(1050, f32::NAN), 1050);
        let d = data_at(&v, &FlightParams::default(), 1100);
        assert_eq!(d.attitude, Att::Missing);
        assert_eq!(d.heading_deg, None);
    }

    #[test]
    fn speed_and_altitude_need_their_ekf_bits() {
        let mut v = vehicle();
        put(&mut v, &position(0.0), 100);
        // Senza EKF_STATUS_REPORT niente.
        let d = data_at(&v, &FlightParams::default(), 200);
        assert_eq!((d.ground_speed, d.rel_alt, d.climb), (None, None, None));
        // Senza il bit 2 la velocità al suolo no; la quota (bit 32) e la salita (bit 4) sì.
        put(&mut v, &ekf(ALL_BITS & !EKF_VELOCITY_HORIZ, [0.1; 4]), 150);
        let d = data_at(&v, &FlightParams::default(), 200);
        assert_eq!(
            (d.ground_speed, d.rel_alt, d.climb),
            (None, Some(25.3), Some(0.5))
        );
        put(&mut v, &ekf(ALL_BITS, [0.1; 4]), 160);
        let d = data_at(&v, &FlightParams::default(), 200);
        assert_eq!(d.ground_speed, Some(5.0));
        // Senza il bit 32 la quota no.
        put(&mut v, &ekf(ALL_BITS & !EKF_POS_VERT_ABS, [0.1; 4]), 170);
        let d = data_at(&v, &FlightParams::default(), 200);
        assert_eq!((d.ground_speed, d.rel_alt), (Some(5.0), None));
    }

    #[test]
    fn a_position_older_than_two_seconds_becomes_the_last_known_one() {
        let mut v = vehicle();
        put(&mut v, &ekf(ALL_BITS, [0.1; 4]), 0);
        put(&mut v, &position(0.0), 1000);
        let here = LatLon::from_e7(HOME_LAT_E7, HOME_LON_E7).expect("punto");
        // A 2000 ms esatti è ancora dal vivo.
        let d = data_at(&v, &FlightParams::default(), 3000);
        assert_eq!(d.fix, Fix::Live(here));
        assert_eq!(d.ground_speed, Some(5.0));
        let d = data_at(&v, &FlightParams::default(), 3500);
        assert_eq!(
            d.fix,
            Fix::Last {
                at: here,
                wall: wall(1000),
                age: Duration::from_millis(2500)
            }
        );
        assert_eq!((d.ground_speed, d.rel_alt, d.climb), (None, None, None));
        // Senza nessuna posizione garantita, niente.
        let d = data_at(&vehicle(), &FlightParams::default(), 3500);
        assert_eq!(d.fix, Fix::None);
    }

    #[test]
    fn home_distance_needs_a_live_fix_and_a_home() {
        let mut v = vehicle();
        put(&mut v, &ekf(ALL_BITS, [0.1; 4]), 0);
        put(&mut v, &position(100.0), 0);
        // Senza casa nessuna distanza.
        let d = data_at(&v, &FlightParams::default(), 100);
        assert_eq!(
            (d.home, d.home_distance_m, d.home_bearing_deg),
            (None, None, None)
        );
        put(&mut v, &home(), 50);
        let d = data_at(&v, &FlightParams::default(), 100);
        assert_eq!(d.home, LatLon::from_e7(HOME_LAT_E7, HOME_LON_E7));
        let m = d.home_distance_m.expect("distanza");
        assert!((m - 100.0).abs() <= 0.5, "{m}");
        let b = d.home_bearing_deg.expect("direzione");
        assert!((b - 180.0).abs() < 1e-3, "{b}");
        // Sopra casa: la distanza c'è, la direzione no.
        put(&mut v, &position(0.0), 100);
        let d = data_at(&v, &FlightParams::default(), 150);
        assert_eq!((d.home_distance_m, d.home_bearing_deg), (Some(0.0), None));
        // Con la posizione scaduta, casa resta e distanza e direzione no.
        let d = data_at(&v, &FlightParams::default(), 2200);
        assert!(matches!(d.fix, Fix::Last { .. }));
        assert!(d.home.is_some());
        assert_eq!((d.home_distance_m, d.home_bearing_deg), (None, None));
    }

    #[test]
    fn remaining_is_hidden_on_a_capacity_mismatch() {
        let mut v = vehicle();
        put(&mut v, &battery(11_100, 1610, 1850, 62), 0);
        let p = |capacity| FlightParams {
            batt_capacity: Some(capacity),
            ..FlightParams::default()
        };
        let at = |p: &FlightParams, v: &Vehicle| {
            flight_data(&connected(0, 100), v, p, Some(5000.0), t(100)).remaining
        };
        assert_eq!(
            at(&p(3300.0), &v),
            Remaining::CapacityMismatch {
                board_mah: 3300.0,
                profile_mah: 5000.0
            }
        );
        assert_eq!(at(&p(5000.0), &v), Remaining::Percent(62));
        // Senza BATT_CAPACITY letto non si può confrontare.
        assert_eq!(at(&FlightParams::default(), &v), Remaining::Unknown);
        // Corrente non nota.
        put(&mut v, &battery(11_100, -1, 1850, 62), 50);
        assert_eq!(at(&p(5000.0), &v), Remaining::Unknown);
        // Percentuale non nota.
        put(&mut v, &battery(11_100, 1610, 1850, -1), 60);
        assert_eq!(at(&p(5000.0), &v), Remaining::Unknown);
        let d = flight_data(&connected(0, 100), &v, &p(5000.0), Some(5000.0), t(100));
        assert_eq!(
            (d.volt, d.current_a, d.consumed_mah),
            (Some(11.1), Some(16.1), Some(1850.0))
        );
    }

    #[test]
    fn a_non_finite_variance_is_a_filter_fault() {
        for bad in [f32::NAN, f32::INFINITY] {
            let mut v = vehicle();
            put(&mut v, &ekf(ALL_BITS, [0.1, bad, 0.1, 0.1]), 0);
            put(&mut v, &attitude(100, 0.0), 100);
            for thresh in [Some(0.8), None] {
                let p = FlightParams {
                    battery_read: true,
                    fs_ekf_thresh: thresh,
                    ..FlightParams::default()
                };
                let d = data_at(&v, &p, 100);
                assert_eq!(
                    d.ekf,
                    EkfVerdict::Fault {
                        which: Variance::PosHoriz
                    },
                    "{bad} {thresh:?}"
                );
                assert_eq!(
                    crate::flight::alerts::alerts(&d, &p, &Default::default(), wall(100)),
                    vec![crate::flight::alerts::Alert::EkfFault {
                        which: Variance::PosHoriz
                    }],
                    "{bad} {thresh:?}"
                );
            }
        }
    }

    #[test]
    fn the_ekf_verdict_uses_the_board_threshold() {
        let verdict = |var: [f32; 4], thresh: Option<f32>| {
            let mut v = vehicle();
            put(&mut v, &ekf(ALL_BITS, var), 0);
            let p = FlightParams {
                fs_ekf_thresh: thresh,
                ..FlightParams::default()
            };
            data_at(&v, &p, 100).ekf
        };
        assert_eq!(verdict([0.3; 4], Some(0.8)), EkfVerdict::Ok);
        assert_eq!(
            verdict([0.3, 0.3, 0.3, 0.9], Some(0.8)),
            EkfVerdict::Over {
                which: Variance::Compass,
                value: 0.9,
                threshold: 0.8
            }
        );
        assert_eq!(
            verdict([0.3, 0.3, 0.3, 0.9], None),
            EkfVerdict::NoVerdict { worst: 0.9 }
        );
        for bad in [f32::NAN, f32::INFINITY, 0.0] {
            assert_eq!(
                verdict([0.3; 4], Some(bad)),
                EkfVerdict::NoVerdict { worst: 0.3 },
                "{bad}"
            );
        }
        // Senza messaggio, nessun verdetto.
        assert_eq!(
            data_at(&vehicle(), &FlightParams::default(), 100).ekf,
            EkfVerdict::Missing
        );
    }

    #[test]
    fn params_count_only_after_a_finished_read() {
        let values = [
            ("BATT_LOW_VOLT", 10.5),
            ("BATT_CRT_VOLT", 0.0),
            ("BATT_CAPACITY", 3300.0),
            ("FS_EKF_THRESH", 0.8),
            ("LOIT_SPEED_MS", 12.5),
            ("MOT_PWM_MIN", 1000.0),
            ("MOT_PWM_MAX", 2000.0),
        ];
        // Durante lo scaricamento: non letti, e nessuna soglia.
        let p = FlightParams::read(&store(&values, false));
        assert_eq!(p, FlightParams::default());
        assert!(!p.battery_read);
        assert_eq!(
            FlightParams::read(&store(&values, true)),
            FlightParams {
                battery_read: true,
                batt_low_volt: Some(10.5),
                batt_crt_volt: None,
                batt_capacity: Some(3300.0),
                fs_ekf_thresh: Some(0.8),
                loiter_speed_ms: Some(12.5),
                mot_pwm_min: Some(1000.0),
                mot_pwm_max: Some(2000.0),
            }
        );
        let bad = [
            ("BATT_LOW_VOLT", f32::INFINITY),
            ("FS_EKF_THRESH", f32::NAN),
            ("LOIT_SPEED_MS", 8.0),
        ];
        let p = FlightParams::read(&store(&bad, true));
        assert_eq!(
            (p.batt_low_volt, p.fs_ekf_thresh, p.loiter_speed_ms),
            (None, None, Some(8.0))
        );
        // Il vecchio nome in cm/s non è della scheda: non è una soglia.
        let old = FlightParams::read(&store(&[("LOIT_SPEED", 1250.0)], true));
        assert_eq!(old.loiter_speed_ms, None);
    }

    #[test]
    fn system_status_needs_a_fresh_heartbeat() {
        let mut v = Vehicle::default();
        put(&mut v, &heartbeat(true, MavState::MAV_STATE_CRITICAL), 0);
        let p = FlightParams::default();
        let at = |link: &LinkStats, ms| flight_data(link, &v, &p, None, t(ms));
        assert_eq!(at(&connected(0, 3000), 3000).system_status, Some(5));
        assert_eq!(at(&connected(0, 3001), 3001).system_status, None);
        let lost = LinkStats {
            state: LinkState::Lost,
            heartbeat_age: Some(Duration::from_millis(1000)),
            last_heartbeat_at: Some(wall(0)),
            ..LinkStats::default()
        };
        let d = at(&lost, 1000);
        assert_eq!(d.link, LinkPhase::Lost { secs: Some(1) });
        assert_eq!(
            (d.system_status, d.armed, d.custom_mode),
            (None, None, None)
        );
        // Un `Lost` senza heartbeat dopo l'ultima riapertura non sa da quando.
        let reopened = LinkStats {
            state: LinkState::Lost,
            heartbeat_age: None,
            ..LinkStats::default()
        };
        assert_eq!(at(&reopened, 1000).link, LinkPhase::Failed);
        // Con la scheda già sentita in questo collegamento, invece, è perso.
        let heard = LinkStats {
            last_heartbeat_at: Some(wall(0)),
            ..reopened
        };
        assert_eq!(at(&heard, 1000).link, LinkPhase::Lost { secs: None });
    }

    #[test]
    fn the_heading_is_never_minus_zero_or_360() {
        for yaw in [-0.0f32, -1e-9, 0.0] {
            let mut v = vehicle();
            put(&mut v, &attitude(1000, yaw), 1000);
            let heading = data_at(&v, &FlightParams::default(), 1000).heading_deg;
            assert!(
                heading.is_some_and(|h| h == 0.0 && h.is_sign_positive()),
                "{yaw}: {heading:?}"
            );
        }
    }

    #[test]
    fn a_lost_link_shows_nothing_live() {
        // Un veicolo collegato con ogni dato, armato davanti a G-Controller.
        let mut v = vehicle();
        put(&mut v, &home(), 0);
        for ms in (1000..=3000).step_by(1000) {
            put(&mut v, &heartbeat(true, MavState::MAV_STATE_CRITICAL), ms);
        }
        put(
            &mut v,
            &ekf(ALL_BITS | EKF_GPS_GLITCHING, [0.1, f32::NAN, 0.1, 0.1]),
            3000,
        );
        put(&mut v, &position(100.0), 3000);
        put(&mut v, &attitude(3000, 1.0), 3000);
        put(&mut v, &battery(11_100, 1610, 1850, 62), 3000);
        let p = FlightParams {
            battery_read: true,
            batt_capacity: Some(5000.0),
            ..FlightParams::default()
        };
        let live = flight_data(&connected(3000, 3100), &v, &p, Some(5000.0), t(3100));
        assert!(matches!(live.attitude, Att::Fresh { .. }));
        assert!(matches!(live.fix, Fix::Live(_)));
        assert_eq!(
            live.ekf,
            EkfVerdict::Fault {
                which: Variance::PosHoriz
            }
        );
        // Lo stesso istante, con il collegamento perso (per esempio mancano solo gli
        // heartbeat): niente sembra dal vivo.
        let lost = LinkStats {
            state: LinkState::Lost,
            heartbeat_age: Some(Duration::from_millis(3100)),
            last_heartbeat_at: Some(wall(3000)),
            ..LinkStats::default()
        };
        let d = flight_data(&lost, &v, &p, Some(5000.0), t(3100));
        let here = live_point(&live);
        assert_eq!(
            d,
            FlightData {
                link: LinkPhase::Lost { secs: Some(3) },
                copter: Some(true),
                custom_mode: None,
                armed: None,
                system_status: None,
                armed_for: None,
                attitude: Att::Missing,
                heading_deg: None,
                ground_speed: None,
                rel_alt: None,
                climb: None,
                fix: Fix::Last {
                    at: here,
                    wall: wall(3000),
                    age: Duration::from_millis(100),
                },
                home: live.home,
                home_distance_m: None,
                home_bearing_deg: None,
                gps: None,
                gps_glitch: false,
                loss_percent: None,
                volt: None,
                current_a: None,
                consumed_mah: None,
                remaining: Remaining::Unknown,
                battery_unhealthy: false,
                rc_unhealthy: false,
                servo: None,
                ekf: EkfVerdict::Missing,
            }
        );
    }

    /// Il punto di un `Fix::Live`.
    fn live_point(d: &FlightData) -> LatLon {
        match d.fix {
            Fix::Live(p) => p,
            Fix::Last { .. } | Fix::None => panic!("nessun punto dal vivo"),
        }
    }

    #[test]
    fn armed_without_a_seen_start_is_a_dash_not_disarmed() {
        let p = FlightParams::default();
        // Già armata al collegamento.
        let mut v = Vehicle::default();
        put(&mut v, &heartbeat(true, MavState::MAV_STATE_ACTIVE), 0);
        let d = data_at(&v, &p, 100);
        assert_eq!((d.armed, d.armed_for), (Some(true), None));
        // Disarmata.
        let d = data_at(&vehicle(), &p, 100);
        assert_eq!((d.armed, d.armed_for), (Some(false), None));
        // Armata davanti a G-Controller 65 s fa.
        let mut v = vehicle();
        // Un heartbeat al secondo: un silenzio chiederebbe di nuovo la prova dell'avvio.
        for ms in (1000..=66_000).step_by(1000) {
            put(&mut v, &heartbeat(true, MavState::MAV_STATE_ACTIVE), ms);
        }
        let d = flight_data(&connected(66_000, 66_000), &v, &p, None, t(66_000));
        assert_eq!(
            (d.armed, d.armed_for),
            (Some(true), Some(Duration::from_secs(65)))
        );
        assert_eq!((d.copter, d.custom_mode), (Some(true), Some(5)));
        // Prima dell'heartbeat non si sa niente.
        let d = data_at(&Vehicle::default(), &p, 100);
        assert_eq!((d.armed, d.armed_for, d.copter), (None, None, None));
    }
}
