//! La telemetria del veicolo finto: i flussi che la GCS può chiedere, il
//! rumore e le due IMU. I valori sono dati inventati, esistono solo nel
//! simulatore. Il movimento, i motivi di rifiuto all'armo e le uscite dei
//! motori vengono dallo stato della scheda (`SimState`); in volo assetto,
//! posizione, motori ed energia, e sempre GPS, EKF, casa e batteria, dal
//! volo del modello (`CopterModel::snapshot`, vedi `sim::flight`).

use std::sync::OnceLock;
use std::time::{Duration, Instant};

use mavlink::dialects::ardupilotmega::{
    EkfStatusFlags, MavBatteryFunction, MavBatteryType, MavCmd, MavMessage, MavSeverity,
    MavSysStatusSensor, ATTITUDE_DATA, AUTOPILOT_VERSION_DATA, BATTERY_STATUS_DATA,
    EKF_STATUS_REPORT_DATA, GLOBAL_POSITION_INT_DATA, HOME_POSITION_DATA, RAW_IMU_DATA,
    RC_CHANNELS_DATA, SCALED_IMU2_DATA, SCALED_PRESSURE2_DATA, SCALED_PRESSURE_DATA,
    SERVO_OUTPUT_RAW_DATA, STATUSTEXT_DATA, SYS_STATUS_DATA, VFR_HUD_DATA,
};
use mavlink::types::CharArray;

use super::battery::{Readout, PIN_NOISE_CA, PIN_NOISE_MV};
use super::flight::{self, FlightState, Snapshot};
use super::motion::{pose_at, SimMotion};
use super::{fixed_step, SimState};
use crate::calc::wmm::{expected_field, MagneticField};

/// Un messaggio di telemetria che la GCS può chiedere; l'id è quello MAVLink.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Stream {
    SysStatus,
    Attitude,
    GpsRawInt,
    RawImu,
    ScaledImu2,
    ScaledPressure,
    ScaledPressure2,
    BatteryStatus,
    VfrHud,
    RcChannels,
    ServoOutputRaw,
    GlobalPositionInt,
    EkfStatusReport,
    HomePosition,
}

impl Stream {
    /// I messaggi che il metodo vecchio (REQUEST_DATA_STREAM) avvia. HOME_POSITION
    /// non è fra questi: ArduCopter non la mette in nessun gruppo di flussi
    /// (master, `GCS_MAVLink_Copter.cpp`), si chiede con il suo intervallo.
    const LEGACY: [Stream; 13] = [
        Stream::SysStatus,
        Stream::Attitude,
        Stream::GpsRawInt,
        Stream::RawImu,
        Stream::ScaledImu2,
        Stream::ScaledPressure,
        Stream::ScaledPressure2,
        Stream::BatteryStatus,
        Stream::VfrHud,
        Stream::RcChannels,
        Stream::ServoOutputRaw,
        Stream::GlobalPositionInt,
        Stream::EkfStatusReport,
    ];

    fn id(self) -> u32 {
        match self {
            Stream::SysStatus => 1,
            Stream::Attitude => 30,
            Stream::GpsRawInt => 24,
            Stream::RawImu => 27,
            Stream::ScaledImu2 => 116,
            Stream::ScaledPressure => 29,
            Stream::ScaledPressure2 => 137,
            Stream::BatteryStatus => 147,
            Stream::VfrHud => 74,
            Stream::RcChannels => 65,
            Stream::ServoOutputRaw => 36,
            Stream::GlobalPositionInt => 33,
            Stream::EkfStatusReport => 193,
            Stream::HomePosition => 242,
        }
    }

    fn from_id(id: f32) -> Option<Stream> {
        Stream::LEGACY
            .into_iter()
            .chain([Stream::HomePosition])
            .find(|s| s.id() as f32 == id)
    }
}

/// I gruppi di flussi del canale MAVLink 1 della scheda, con i messaggi del
/// finto che ciascuno manda: il parametro della frequenza (Hz, 0 spento) e i
/// messaggi. Dopo un riavvio la scheda manda solo questi, ai ritmi dei
/// parametri (`GCS_MAVLINK::initialise_message_intervals_from_streamrates`,
/// al primo `update_send`; i gruppi in `GCS_MAVLink_Parameters.cpp`, master):
/// gli intervalli chiesti prima stavano solo in RAM. Per Copter i valori di
/// fabbrica sono 0: restano gli heartbeat. HOME_POSITION non è in nessun
/// gruppo.
const BOOT_GROUPS: [(&str, &[Stream]); 7] = [
    (
        "MAV1_RAW_SENS",
        &[
            Stream::RawImu,
            Stream::ScaledImu2,
            Stream::ScaledPressure,
            Stream::ScaledPressure2,
        ],
    ),
    ("MAV1_EXT_STAT", &[Stream::SysStatus, Stream::GpsRawInt]),
    (
        "MAV1_RC_CHAN",
        &[Stream::ServoOutputRaw, Stream::RcChannels],
    ),
    ("MAV1_POSITION", &[Stream::GlobalPositionInt]),
    ("MAV1_EXTRA1", &[Stream::Attitude]),
    ("MAV1_EXTRA2", &[Stream::VfrHud]),
    (
        "MAV1_EXTRA3",
        &[Stream::BatteryStatus, Stream::EkfStatusReport],
    ),
];

/// I nomi dei parametri dei gruppi di flussi (`BOOT_GROUPS`).
pub(super) fn boot_group_names() -> impl Iterator<Item = &'static str> {
    BOOT_GROUPS.iter().map(|(name, _)| *name)
}

/// Frequenza di un messaggio con intervallo 0 (quella di default della scheda).
const DEFAULT_INTERVAL: Duration = Duration::from_secs(1);
/// Ogni quanto la scheda ripete i motivi per cui non si può armare.
const TEXT_PERIOD: Duration = Duration::from_secs(30);
/// Id del messaggio AUTOPILOT_VERSION per MAV_CMD_REQUEST_MESSAGE.
const AUTOPILOT_VERSION_ID: f32 = 148.0;
/// Versione 4.7.0, tipo 255 (official): major, minor, patch e tipo, un byte l'uno.
const FIRMWARE_VERSION: u32 = 0x0407_00FF;

/// Dove sta il finto: latitudine e longitudine in 1e-7 gradi, quota in mm.
pub(super) const BENCH_LAT: i32 = 454_384_000;
pub(super) const BENCH_LON: i32 = 109_916_000;
pub(super) const BENCH_ALT_MM: i32 = 98_000;
/// La data (anno decimale) per cui il finto prende il campo magnetico dal
/// WMM2025. Fissa, dentro la finestra 2025,0-2030,0 del modello: le prove non
/// devono cambiare con il calendario.
const MAG_YEAR: f64 = 2026.0;

/// Il campo terrestre (nord, est, giù, in mG) nel punto del banco: quello che
/// il WMM2025 dà a `BENCH_LAT`, `BENCH_LON`, `BENCH_ALT_MM` alla data
/// `MAG_YEAR`, come lo misurerebbe una scheda vera lì. Il nord è quello
/// geografico, quindi l'est non è zero (declinazione). Calcolato una volta
/// sola; se il modello non rispondesse (le prove lo escludono) il campo è
/// zero e le prove del compasso lo vedono subito.
pub(super) fn bench_field() -> Option<MagneticField> {
    static FIELD: OnceLock<Option<MagneticField>> = OnceLock::new();
    *FIELD.get_or_init(|| {
        expected_field(
            f64::from(BENCH_LAT) / 1e7,
            f64::from(BENCH_LON) / 1e7,
            f64::from(BENCH_ALT_MM) / 1e6,
            MAG_YEAR,
        )
        .ok()
    })
}

/// L'intensità del campo del banco in mG (0 se il modello non rispondesse).
pub(super) fn bench_field_mgauss() -> f64 {
    bench_field().map_or(0.0, |f| f.total_mgauss())
}
/// La batteria a riposo al banco: tensione (mV) e corrente (cA).
pub(super) const BATTERY_MV: u16 = 11_820;
pub(super) const BATTERY_CA: i16 = 31;
/// I bit dell'EKF di un drone fermo con il fix 3D: assetto, velocità,
/// posizione relativa e assoluta, quota, e le due previsioni; senza quota dal
/// suolo (nessun sensore di distanza) né modo a posizione costante.
pub(super) const BENCH_EKF_FLAGS: EkfStatusFlags = EkfStatusFlags::from_bits_truncate(
    EkfStatusFlags::EKF_ATTITUDE.bits()
        | EkfStatusFlags::EKF_VELOCITY_HORIZ.bits()
        | EkfStatusFlags::EKF_VELOCITY_VERT.bits()
        | EkfStatusFlags::EKF_POS_HORIZ_REL.bits()
        | EkfStatusFlags::EKF_POS_HORIZ_ABS.bits()
        | EkfStatusFlags::EKF_POS_VERT_ABS.bits()
        | EkfStatusFlags::EKF_PRED_POS_HORIZ_REL.bits()
        | EkfStatusFlags::EKF_PRED_POS_HORIZ_ABS.bits(),
);
/// I sensori presenti, abilitati e sani al banco (senza il controllo pre-volo).
const SENSORS_OK: MavSysStatusSensor = MavSysStatusSensor::from_bits_truncate(
    MavSysStatusSensor::MAV_SYS_STATUS_SENSOR_3D_GYRO.bits()
        | MavSysStatusSensor::MAV_SYS_STATUS_SENSOR_3D_ACCEL.bits()
        | MavSysStatusSensor::MAV_SYS_STATUS_SENSOR_3D_MAG.bits()
        | MavSysStatusSensor::MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE.bits()
        | MavSysStatusSensor::MAV_SYS_STATUS_SENSOR_GPS.bits()
        | MavSysStatusSensor::MAV_SYS_STATUS_AHRS.bits()
        | MavSysStatusSensor::MAV_SYS_STATUS_SENSOR_BATTERY.bits(),
);

struct Scheduled {
    stream: Stream,
    /// Avviato da REQUEST_DATA_STREAM invece che da un intervallo.
    legacy: bool,
    period: Duration,
    next: Instant,
}

/// Rumore ripetibile in [-1, 1): niente dipendenze, solo un xorshift.
struct Noise(u32);

impl Noise {
    fn unit(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 17;
        self.0 ^= self.0 << 5;
        f64::from(self.0 >> 8) / f64::from(1u32 << 23) - 1.0
    }

    /// `value` più un rumore di ampiezza `amp`, arrotondato.
    fn i16(&mut self, value: f64, amp: f64) -> i16 {
        (value + amp * self.unit()).round() as i16
    }
}

/// Se i sensori del drone finto hanno il loro rumore.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Shake {
    /// Il drone sta posato (a terra, disarmato, senza moto comandato): i
    /// sensori danno il valore esatto, così niente si muove sullo schermo.
    Still,
    /// Armato, in volo o con un moto comandato: il rumore dei sensori c'è.
    Noisy,
}

impl Shake {
    /// L'ampiezza `amp` del rumore di un sensore: 0 da posato. Gli scarti fissi
    /// dei sensori non passano di qui.
    fn amp(self, amp: f64) -> f64 {
        match self {
            Shake::Still => 0.0,
            Shake::Noisy => amp,
        }
    }
}

/// Assetto simulato in radianti, con le velocità angolari del corpo (rad/s).
pub(crate) struct Pose {
    pub(crate) roll: f64,
    pub(crate) pitch: f64,
    pub(crate) yaw: f64,
    pub(crate) rates: [f64; 3],
}

impl Pose {
    /// Forza specifica in mG nel sistema del corpo (z in basso): a riposo e
    /// in piano dà z = -1000, come la scheda vera.
    pub(crate) fn accel_mg(&self) -> [f64; 3] {
        let (sr, cr) = self.roll.sin_cos();
        let (sp, cp) = self.pitch.sin_cos();
        [1000.0 * sp, -1000.0 * sr * cp, -1000.0 * cr * cp]
    }

    /// Il campo magnetico terrestre del banco (nord, est, basso: `bench_field`)
    /// nel sistema del corpo; l'imbardata è riferita al nord geografico.
    pub(crate) fn mag_mgauss(&self) -> [f64; 3] {
        let [n, e, d] = bench_field().map_or([0.0; 3], |f| f.ned_mgauss());
        let (sr, cr) = self.roll.sin_cos();
        let (sp, cp) = self.pitch.sin_cos();
        let (sy, cy) = self.yaw.sin_cos();
        [
            cp * cy * n + cp * sy * e - sp * d,
            (sr * sp * cy - cr * sy) * n + (sr * sp * sy + cr * cy) * e + sr * cp * d,
            (cr * sp * cy + sr * sy) * n + (cr * sp * sy - sr * cy) * e + cr * cp * d,
        ]
    }
}

/// Le misure di una IMU: accelerazioni in mG, giroscopi in mrad/s, campo in mG.
struct ImuSample {
    acc: [i16; 3],
    gyro: [i16; 3],
    mag: [i16; 3],
}

/// Cosa distingue una IMU dall'altra: scarti fissi e ampiezza del rumore.
struct ImuProfile {
    acc_offset_mg: [f64; 3],
    gyro_offset_mrad_s: [f64; 3],
    acc_noise_mg: f64,
    gyro_noise_mrad_s: f64,
}

const IMU1: ImuProfile = ImuProfile {
    acc_offset_mg: [-12.0, 8.0, -3.0],
    gyro_offset_mrad_s: [1.0, -2.0, 1.0],
    acc_noise_mg: 4.0,
    gyro_noise_mrad_s: 3.0,
};
const IMU2: ImuProfile = ImuProfile {
    acc_offset_mg: [6.0, -9.0, 5.0],
    gyro_offset_mrad_s: [-1.0, 1.0, 2.0],
    acc_noise_mg: 1.5,
    gyro_noise_mrad_s: 1.5,
};

/// La telemetria che il finto manda: parte solo dopo le richieste della GCS,
/// ogni messaggio alla sua frequenza, con valori plausibili per la FC_RPi3 al
/// banco. Sono dati inventati, esistono solo nel simulatore.
pub(super) struct Telemetry {
    start: Instant,
    scheduled: Vec<Scheduled>,
    /// Quando la scheda manda i prossimi motivi di rifiuto all'armo; parte alla
    /// prima messa in programma di un messaggio noto, cioè quando c'è una GCS
    /// collegata.
    next_text: Option<Instant>,
    noise: Noise,
    /// Il rumore dell'ADC di BATTERY_STATUS letto dai pin (seme fisso): una
    /// sequenza sua, per non spostare quella degli altri messaggi.
    pin_noise: Noise,
}

impl Telemetry {
    /// L'orologio della scheda (`time_boot_ms`) parte da `start`.
    pub(super) fn new(start: Instant) -> Telemetry {
        Telemetry {
            start,
            scheduled: Vec::new(),
            next_text: None,
            noise: Noise(0x2545_f491),
            pin_noise: Noise(0x9e37_79b9),
        }
    }

    /// L'orologio della scheda a `now`, in secondi dall'accensione.
    pub(super) fn board_time(&self, now: Instant) -> f64 {
        now.saturating_duration_since(self.start).as_secs_f64()
    }

    /// L'accensione `d` prima: l'orologio della scheda salta avanti di `d`.
    /// Se l'orologio del sistema non arriva così indietro, l'accensione resta
    /// dov'era (un gancio dei test, con pochi secondi).
    pub(super) fn power_on_earlier(&mut self, d: Duration) {
        if let Some(start) = self.start.checked_sub(d) {
            self.start = start;
        }
    }

    /// Dimentica le richieste e fa ripartire l'orologio da `start`, come una
    /// scheda dopo il riavvio.
    pub(super) fn reset(&mut self, start: Instant) {
        self.start = start;
        self.scheduled.clear();
        self.next_text = None;
    }

    /// Le frequenze dei gruppi di flussi dai parametri `params` della scheda
    /// (`BOOT_GROUPS`), a `now`: quello che la scheda appena avviata manda
    /// senza richieste. Un gruppo senza parametro o a 0 non manda niente. Sono
    /// le frequenze dei gruppi, come quelle di REQUEST_DATA_STREAM: quel
    /// comando le cambia, un intervallo chiesto per un messaggio le scavalca.
    pub(super) fn boot_streams(&mut self, params: &[(String, f32)], now: Instant) {
        for (name, streams) in BOOT_GROUPS {
            let Some(hz) = params
                .iter()
                .find(|(n, _)| n == name)
                .map(|&(_, v)| v)
                .filter(|v| v.is_finite() && *v > 0.0)
            else {
                continue;
            };
            let period = Duration::from_secs_f32(1.0 / hz);
            for &stream in streams {
                self.scheduled.retain(|s| s.stream != stream);
                self.schedule(stream, period, true, now);
            }
        }
    }

    /// Dimentica i flussi in programma senza riavvio: un gancio dei test, come
    /// gli intervalli azzerati da un'altra stazione sullo stesso canale.
    pub(super) fn forget_streams(&mut self) {
        self.scheduled.clear();
    }

    /// Quando c'è da mandare il prossimo messaggio in programma o i testi.
    pub(super) fn next_due(&self) -> Option<Instant> {
        self.scheduled
            .iter()
            .map(|s| s.next)
            .chain(self.next_text)
            .min()
    }

    /// Registra una richiesta di flussi e dà le risposte immediate. Il dialetto
    /// dà REQUEST_DATA_STREAM per superato: il finto deve capirlo lo stesso.
    /// `req_stream_id` è ignorato: ogni richiesta vale per tutti i messaggi,
    /// come se fosse MAV_DATA_STREAM_ALL.
    #[allow(deprecated)]
    pub(super) fn handle(&mut self, m: &MavMessage, now: Instant) -> Vec<MavMessage> {
        match m {
            MavMessage::COMMAND_LONG(c) => match c.command {
                MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL => {
                    if let Some(stream) = Stream::from_id(c.param1) {
                        self.set_interval(stream, c.param2, now);
                    }
                    Vec::new()
                }
                MavCmd::MAV_CMD_REQUEST_MESSAGE if c.param1 == AUTOPILOT_VERSION_ID => {
                    vec![autopilot_version()]
                }
                _ => Vec::new(),
            },
            // Il metodo vecchio: `start_stop` 1 manda tutti i messaggi a
            // `req_message_rate` Hz (senza toccare quelli con un intervallo
            // proprio), 0 ferma solo quello che questo metodo ha avviato.
            MavMessage::REQUEST_DATA_STREAM(r) => {
                self.scheduled.retain(|s| !s.legacy);
                if r.start_stop != 0 && r.req_message_rate > 0 {
                    let period = Duration::from_secs(1) / u32::from(r.req_message_rate);
                    for stream in Stream::LEGACY {
                        if self.scheduled.iter().all(|s| s.stream != stream) {
                            self.schedule(stream, period, true, now);
                        }
                    }
                }
                Vec::new()
            }
            _ => Vec::new(),
        }
    }

    /// Mette un messaggio in programma e, se è il primo, fa partire i testi
    /// di rifiuto all'armo: c'è una GCS che ascolta.
    fn schedule(&mut self, stream: Stream, period: Duration, legacy: bool, now: Instant) {
        self.next_text.get_or_insert(now);
        self.scheduled.push(Scheduled {
            stream,
            legacy,
            period,
            next: now,
        });
    }

    /// `interval_us`: negativo spegne il messaggio, 0 lo porta a 1 Hz.
    fn set_interval(&mut self, stream: Stream, interval_us: f32, now: Instant) {
        self.scheduled.retain(|s| s.stream != stream);
        if interval_us < 0.0 {
            return;
        }
        let period = match interval_us as u64 {
            0 => DEFAULT_INTERVAL,
            us => Duration::from_micros(us),
        };
        self.schedule(stream, period, false, now);
    }

    /// I messaggi da mandare adesso, con lo stato della scheda `s` e il volo
    /// del modello a `now`.
    pub(super) fn due(&mut self, s: &SimState, now: Instant) -> Vec<MavMessage> {
        let snap = s.pilot.lock().snapshot(now);
        let due: Vec<Stream> = self
            .scheduled
            .iter_mut()
            .filter(|s| now >= s.next)
            .map(|s| {
                s.next = fixed_step(s.next, s.period, now);
                s.stream
            })
            .collect();
        let t = self.board_time(now);
        let mut out: Vec<MavMessage> = due
            .into_iter()
            .filter_map(|stream| self.message(stream, t, s, &snap))
            .collect();
        if self.next_text.is_some_and(|at| now >= at) {
            self.next_text = Some(now + TEXT_PERIOD);
            // Da armata la scheda non manda i motivi di rifiuto all'armo.
            if !snap.armed {
                out.extend(s.prearm_texts().into_iter().map(prearm_text));
            }
        }
        out
    }

    /// Il messaggio `stream` a `t`; `None` se la scheda non ha niente da dire
    /// (HOME_POSITION senza la home). In volo (`snap.air`) assetto, posizione,
    /// motori e quota vengono dal volo.
    fn message(
        &mut self,
        stream: Stream,
        t: f64,
        s: &SimState,
        snap: &Snapshot,
    ) -> Option<MavMessage> {
        let air = snap.air.as_ref();
        let pose = air.map_or_else(
            || snap.ground_pose(pose_at(&s.motion, t)),
            FlightState::pose,
        );
        let alt_m = air.map_or(0.0, |a| a.alt_m);
        // Disarmato, a terra e senza un moto comandato il drone sta posato: i
        // sensori che muovono i figurini e gli strumenti (accelerometri,
        // giroscopi, bussola, barometri, posizione, quota e velocità) non hanno
        // rumore.
        // Il rumore resta da armato (vibrazioni dei motori), in volo e con un
        // moto comandato (una calibrazione che gira o inclina il drone).
        let shake =
            if air.is_none() && !s.soft_armed() && matches!(s.motion, SimMotion::Still { .. }) {
                Shake::Still
            } else {
                Shake::Noisy
            };
        let time_boot_ms = (t * 1000.0) as u32;
        if let Some(a) = air {
            match stream {
                Stream::GlobalPositionInt => {
                    return Some(flight::global_position_int(a, time_boot_ms, &snap.gps))
                }
                Stream::VfrHud => return Some(flight::vfr_hud(a)),
                // Il contatore a 32 bit della scheda riparte da 0 al giro. Con la prova
                // motori in corso le uscite sono sue (`SimState::servo`, scritte solo da
                // `MotorSim`), anche in volo: master, `ArduCopter/motors.cpp`
                // `Copter::motors_output`, con `ap.motor_test` chiama solo
                // `motor_test_output` (gli altri rami sono `else`).
                Stream::ServoOutputRaw if !s.test_armed => {
                    return Some(flight::servo_output_raw(a, (t * 1e6) as u64 as u32))
                }
                _ => {}
            }
        }
        Some(match stream {
            Stream::SysStatus => self.sys_status(s, snap),
            Stream::Attitude => MavMessage::ATTITUDE(ATTITUDE_DATA {
                time_boot_ms,
                roll: pose.roll as f32,
                pitch: pose.pitch as f32,
                yaw: pose.yaw as f32,
                rollspeed: pose.rates[0] as f32,
                pitchspeed: pose.rates[1] as f32,
                yawspeed: pose.rates[2] as f32,
            }),
            Stream::GpsRawInt => flight::gps_raw_int(snap, (t * 1e6) as u64),
            Stream::RawImu => {
                let s = self.imu_sample(&pose, &IMU1, shake);
                MavMessage::RAW_IMU(RAW_IMU_DATA {
                    time_usec: (t * 1e6) as u64,
                    xacc: s.acc[0],
                    yacc: s.acc[1],
                    zacc: s.acc[2],
                    xgyro: s.gyro[0],
                    ygyro: s.gyro[1],
                    zgyro: s.gyro[2],
                    xmag: s.mag[0],
                    ymag: s.mag[1],
                    zmag: s.mag[2],
                    id: 0,
                    temperature: 3862,
                })
            }
            Stream::ScaledImu2 => {
                let s = self.imu_sample(&pose, &IMU2, shake);
                MavMessage::SCALED_IMU2(SCALED_IMU2_DATA {
                    time_boot_ms,
                    xacc: s.acc[0],
                    yacc: s.acc[1],
                    zacc: s.acc[2],
                    xgyro: s.gyro[0],
                    ygyro: s.gyro[1],
                    zgyro: s.gyro[2],
                    xmag: s.mag[0],
                    ymag: s.mag[1],
                    zmag: s.mag[2],
                    temperature: 3710,
                })
            }
            Stream::ScaledPressure => MavMessage::SCALED_PRESSURE(SCALED_PRESSURE_DATA {
                time_boot_ms,
                press_abs: (1005.92 - flight::HPA_PER_M * alt_m
                    + shake.amp(0.01) * self.noise.unit()) as f32,
                temperature: 4660,
                ..SCALED_PRESSURE_DATA::DEFAULT
            }),
            Stream::ScaledPressure2 => MavMessage::SCALED_PRESSURE2(SCALED_PRESSURE2_DATA {
                time_boot_ms,
                press_abs: (1005.03 - flight::HPA_PER_M * alt_m
                    + shake.amp(0.002) * self.noise.unit()) as f32,
                temperature: 3550,
                ..SCALED_PRESSURE2_DATA::DEFAULT
            }),
            Stream::BatteryStatus => {
                let mut reading = Readout::of(s, &snap.energy);
                if reading.pins {
                    reading.mv = (f64::from(reading.mv)
                        + f64::from(PIN_NOISE_MV) * self.pin_noise.unit())
                    .round()
                    .clamp(0.0, f64::from(u16::MAX - 1)) as u16;
                    if reading.ca != -1 {
                        reading.ca = self
                            .pin_noise
                            .i16(f64::from(reading.ca), f64::from(PIN_NOISE_CA));
                    }
                }
                let mut voltages = [u16::MAX; 10];
                voltages[0] = reading.mv;
                MavMessage::BATTERY_STATUS(BATTERY_STATUS_DATA {
                    current_consumed: reading.mah,
                    energy_consumed: 0,
                    temperature: i16::MAX,
                    voltages,
                    current_battery: reading.ca,
                    id: 0,
                    battery_function: MavBatteryFunction::MAV_BATTERY_FUNCTION_ALL,
                    mavtype: MavBatteryType::MAV_BATTERY_TYPE_LIPO,
                    battery_remaining: reading.pct,
                    ..BATTERY_STATUS_DATA::DEFAULT
                })
            }
            Stream::VfrHud => MavMessage::VFR_HUD(VFR_HUD_DATA {
                alt: 98.0,
                heading: pose.yaw.to_degrees().rem_euclid(360.0) as i16,
                ..VFR_HUD_DATA::DEFAULT
            }),
            // Al banco senza radio: nessun canale fino al primo override, poi
            // i quattro di MANUAL_CONTROL (`radio_in` del modello).
            Stream::RcChannels => {
                let [chan1_raw, chan2_raw, chan3_raw, chan4_raw] = s.copter.channels;
                MavMessage::RC_CHANNELS(RC_CHANNELS_DATA {
                    time_boot_ms,
                    chancount: if s.copter.rc_seen { 4 } else { 0 },
                    chan1_raw,
                    chan2_raw,
                    chan3_raw,
                    chan4_raw,
                    rssi: u8::MAX,
                    ..RC_CHANNELS_DATA::DEFAULT
                })
            }
            // Fermo a terra (sul banco, o dove è atterrato): disarmato e senza
            // moto comandato è immobile (`Shake::Still`); da armato la posizione
            // oscilla di pochi cm, la quota sopra casa di qualche cm con il
            // barometro, le velocità di pochi cm/s. La prua è quella
            // dell'assetto. Quando l'EKF non usa il GPS latitudine e
            // longitudine sono le sue (0 senza origine, l'ultimo punto).
            Stream::GlobalPositionInt => {
                let relative_alt = i32::from(self.noise.i16(0.0, shake.amp(60.0)));
                let (parked_lat, parked_lon) = snap.parked_e7;
                let lat = parked_lat.saturating_add(i32::from(self.noise.i16(0.0, shake.amp(3.0))));
                let lon = parked_lon.saturating_add(i32::from(self.noise.i16(0.0, shake.amp(3.0))));
                // Senza origine l'EKF non ha mai dato una posizione: tutto 0.
                let (lat, lon, alt) = match snap.gps.frozen {
                    Some((0, 0)) => (0, 0, 0),
                    Some((lat, lon)) => (lat, lon, BENCH_ALT_MM + relative_alt),
                    None => (lat, lon, BENCH_ALT_MM + relative_alt),
                };
                MavMessage::GLOBAL_POSITION_INT(GLOBAL_POSITION_INT_DATA {
                    time_boot_ms,
                    lat,
                    lon,
                    alt,
                    relative_alt,
                    vx: self.noise.i16(0.0, shake.amp(3.0)),
                    vy: self.noise.i16(0.0, shake.amp(3.0)),
                    vz: self.noise.i16(0.0, shake.amp(2.0)),
                    hdg: (pose.yaw.to_degrees().rem_euclid(360.0) * 100.0) as u16 % 36_000,
                })
            }
            // Varianze basse e stabili, come un EKF sano a riposo; i `flags`
            // e la varianza della bussola (`set_ekf_variance`) dal volo.
            Stream::EkfStatusReport => MavMessage::EKF_STATUS_REPORT(EKF_STATUS_REPORT_DATA {
                velocity_variance: (0.04 + 0.01 * self.noise.unit()) as f32,
                pos_horiz_variance: (0.03 + 0.01 * self.noise.unit()) as f32,
                pos_vert_variance: (0.07 + 0.02 * self.noise.unit()) as f32,
                compass_variance: snap
                    .compass_variance
                    .unwrap_or((0.05 + 0.01 * self.noise.unit()) as f32),
                terrain_alt_variance: 0.0,
                flags: EkfStatusFlags::from_bits_truncate(snap.gps.flags),
                airspeed_variance: 0.0,
            }),
            // La home è sul banco, fissata quando l'EKF si allinea, all'origine
            // dell'EKF (il vettore dall'origine è nullo).
            Stream::HomePosition if snap.home_set => {
                MavMessage::HOME_POSITION(HOME_POSITION_DATA {
                    latitude: BENCH_LAT,
                    longitude: BENCH_LON,
                    altitude: BENCH_ALT_MM,
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                    // Come master: assetto e avvicinamento non dati.
                    q: [f32::NAN; 4],
                    time_usec: (t * 1e6) as u64,
                    ..HOME_POSITION_DATA::DEFAULT
                })
            }
            Stream::HomePosition => return None,
            Stream::ServoOutputRaw => {
                let [a, b, c, d, e, f, g, h] = s.servo;
                MavMessage::SERVO_OUTPUT_RAW(SERVO_OUTPUT_RAW_DATA {
                    // Il contatore a 32 bit della scheda riparte da 0 al giro.
                    time_usec: (t * 1e6) as u64 as u32,
                    servo1_raw: a,
                    servo2_raw: b,
                    servo3_raw: c,
                    servo4_raw: d,
                    servo5_raw: e,
                    servo6_raw: f,
                    servo7_raw: g,
                    servo8_raw: h,
                    ..SERVO_OUTPUT_RAW_DATA::DEFAULT
                })
            }
        })
    }

    /// Come master (`GCS::update_sensor_status_flags`): il controllo
    /// pre-volo c'è ed è abilitato, e da disarmata non passa; il ricevitore
    /// della radio c'è da quando la scheda l'ha visto, sano senza failsafe; la
    /// batteria non è sana dopo il suo failsafe.
    fn sys_status(&mut self, s: &SimState, snap: &Snapshot) -> MavMessage {
        let reading = Readout::of(s, &snap.energy);
        let prearm = MavSysStatusSensor::MAV_SYS_STATUS_PREARM_CHECK;
        let rc = MavSysStatusSensor::MAV_SYS_STATUS_SENSOR_RC_RECEIVER;
        let battery = MavSysStatusSensor::MAV_SYS_STATUS_SENSOR_BATTERY;
        let mut present = SENSORS_OK | prearm;
        let mut health = SENSORS_OK;
        if snap.armed {
            health |= prearm;
        }
        if let Some(healthy) = snap.rc_receiver {
            present |= rc;
            if healthy {
                health |= rc;
            }
        }
        if snap.battery_failsafe {
            health &= !battery;
        }
        let mv = i32::from(reading.mv) + i32::from(self.noise.i16(0.0, 5.0));
        MavMessage::SYS_STATUS(SYS_STATUS_DATA {
            onboard_control_sensors_present: present,
            onboard_control_sensors_enabled: present,
            onboard_control_sensors_health: health,
            load: 28,
            voltage_battery: mv.clamp(0, i32::from(u16::MAX)) as u16,
            current_battery: reading.ca,
            battery_remaining: reading.pct,
            ..SYS_STATUS_DATA::DEFAULT
        })
    }

    /// Un campione dell'IMU `p`; `shake` dà o toglie solo il rumore, non gli scarti
    /// fissi del profilo.
    fn imu_sample(&mut self, pose: &Pose, p: &ImuProfile, shake: Shake) -> ImuSample {
        let acc = pose.accel_mg();
        let mag = pose.mag_mgauss();
        let gyro = pose.rates.map(|r| r * 1000.0);
        ImuSample {
            acc: [0, 1, 2].map(|i| {
                self.noise
                    .i16(acc[i] + p.acc_offset_mg[i], shake.amp(p.acc_noise_mg))
            }),
            gyro: [0, 1, 2].map(|i| {
                self.noise.i16(
                    gyro[i] + p.gyro_offset_mrad_s[i],
                    shake.amp(p.gyro_noise_mrad_s),
                )
            }),
            mag: [0, 1, 2].map(|i| self.noise.i16(mag[i], shake.amp(2.0))),
        }
    }
}

fn prearm_text(text: &str) -> MavMessage {
    MavMessage::STATUSTEXT(STATUSTEXT_DATA {
        severity: MavSeverity::MAV_SEVERITY_WARNING,
        text: CharArray::from(text),
        ..STATUSTEXT_DATA::DEFAULT
    })
}

/// ArduCopter, versione `FIRMWARE_VERSION`.
fn autopilot_version() -> MavMessage {
    MavMessage::AUTOPILOT_VERSION(AUTOPILOT_VERSION_DATA {
        flight_sw_version: FIRMWARE_VERSION,
        ..AUTOPILOT_VERSION_DATA::DEFAULT
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A riposo, in piano e con la prua al nord geografico, il corpo vede il
    /// campo del WMM2025 al banco: intensità, inclinazione e declinazione.
    #[test]
    fn the_field_at_rest_is_the_models_at_the_bench() {
        let model = expected_field(
            f64::from(BENCH_LAT) / 1e7,
            f64::from(BENCH_LON) / 1e7,
            f64::from(BENCH_ALT_MM) / 1e6,
            MAG_YEAR,
        )
        .expect("il banco sta dentro il modello");
        let rest = Pose {
            roll: 0.0,
            pitch: 0.0,
            yaw: 0.0,
            rates: [0.0; 3],
        };
        let [x, y, z] = rest.mag_mgauss();
        let f = (x * x + y * y + z * z).sqrt();
        assert!((f - model.total_mgauss()).abs() < 1.0, "F {f}");
        let inclination = z.atan2(x.hypot(y)).to_degrees();
        assert!((inclination - model.inclination_deg).abs() < 0.1);
        let declination = y.atan2(x).to_degrees();
        assert!((declination - model.declination_deg).abs() < 0.1);
        // La declinazione del banco non è zero: il finto non la azzera.
        assert!(declination.abs() > 1.0);
    }

    /// Con la prua a est il corpo vede il nord a sinistra: x = est del campo.
    #[test]
    fn the_heading_turns_the_field_with_the_geographic_north() {
        let model = bench_field().expect("modello");
        let [n, e, _] = model.ned_mgauss();
        let east = Pose {
            roll: 0.0,
            pitch: 0.0,
            yaw: std::f64::consts::FRAC_PI_2,
            rates: [0.0; 3],
        };
        let [x, y, _] = east.mag_mgauss();
        assert!((x - e).abs() < 1e-9 && (y + n).abs() < 1e-9);
    }
}
