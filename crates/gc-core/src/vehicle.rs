//! Stato del veicolo aggiornato dai messaggi MAVLink, già nelle unità finali.
//! Un valore che il messaggio non porta (o segna come assente) resta `None`;
//! per la batteria resta l'ultima tensione confermata da non più di 6 s (vedi
//! `BatteryReadings`).
//!
//! La telemetria scade: un valore che nessun messaggio conferma da più di
//! dodici periodi del suo flusso, e almeno da 3 s (`streams::valid_for`, che
//! dice anche perché), torna `None`, come se non fosse mai arrivato. Vale per
//! i bit di SYS_STATUS (6 s), l'assetto, il GPS, le due IMU, la bussola, i due
//! barometri, i canali radio e le uscite (3 s), la batteria (6 s), la casa
//! (24 s) e la telemetria del volo (`flight::telemetry`: posizione e assetto
//! 3 s, EKF ed energia 6 s). Scade anche `system_status` dell'heartbeat (3 s):
//! chi lo usa per un controllo non deve vedere quello di un heartbeat vecchio.
//! Non scadono quelli che non vengono da un flusso: gli altri campi
//! dell'heartbeat (la sua assenza è `Lost`), la versione del firmware, i testi
//! e la sessione di volo (`flight::session`: l'ultima posizione nota porta la
//! sua età).
//!
//! Le scadenze si misurano con l'orologio monotono (`Instant`): un orologio
//! di sistema che torna indietro, o salta avanti, non le sposta. L'ora di
//! sistema (`SystemTime`) serve solo per le ore dei testi e dell'ultima
//! posizione nota.

use std::collections::{BTreeMap, VecDeque};
use std::time::{Duration, Instant, SystemTime};

use mavlink::dialects::ardupilotmega::{MavMessage, MavModeFlag, MavSysStatusSensor, MavType};
use mavlink::Message;

use crate::flight::geo::LatLon;
use crate::flight::session::FlightSession;
use crate::flight::telemetry::FlightTelemetry;
use crate::modes::copter_mode_name;
use crate::streams;

/// Righe di STATUSTEXT conservate: oltre, esce la più vecchia. La pagina
/// Messaggi lo scrive accanto alla storia.
pub const MAX_TEXTS: usize = 200;
/// Lunghezza del campo testo di STATUSTEXT: un pezzo più corto è l'ultimo.
const TEXT_CHUNK_LEN: usize = 50;
/// Un testo a pezzi senza il pezzo successivo dopo questo tempo si chiude com'è.
const CHUNK_TIMEOUT: Duration = Duration::from_secs(1);
/// Quanto vale l'orologio della scheda senza un `time_boot_ms` nuovo. La
/// telemetria che lo porta arriva a 1 Hz o più: dopo 2 s senza un valore il
/// flusso si è fermato, e un orologio vecchio su un testo nuovo direbbe un
/// tempo di avvio che non è più quello.
const BOARD_CLOCK_VALID: Duration = Duration::from_secs(2);
/// Id del messaggio BATTERY_STATUS.
const BATTERY_STATUS_ID: u32 = 147;
/// mrad/s in gradi al secondo.
const MRAD_S_TO_DPS: f32 = 0.057_295_8;

/// La versione del firmware da AUTOPILOT_VERSION (`flight_sw_version`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Firmware {
    pub major: u8,
    pub minor: u8,
    pub patch: u8,
    pub kind: FirmwareKind,
}

/// Il tipo di rilascio, l'ultimo byte di `flight_sw_version`
/// (FIRMWARE_VERSION_TYPE di MAVLink). ArduPilot numera i pre-rilasci
/// sommando uno scarto alla base del tipo (beta2 = 128 + 1 = 129; da
/// verificare al banco): il byte si legge per intervalli e lo scarto resta,
/// com'è arrivato. Il numero da mostrare lo dà `prerelease`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FirmwareKind {
    /// 0–63: versione di sviluppo, con lo scarto (0–63).
    Dev(u8),
    /// 64–127: alpha, con lo scarto (0–63).
    Alpha(u8),
    /// 128–191: beta, con lo scarto (0–63).
    Beta(u8),
    /// 192–254: candidata al rilascio, con lo scarto (0–62).
    Rc(u8),
    /// 255: rilascio ufficiale.
    Official,
}

impl FirmwareKind {
    /// Il numero del pre-rilascio secondo ArduPilot, solo per beta e rc, i
    /// tipi che ArduPilot numera: lo scarto `n` dalla base è il pre-rilascio
    /// `n + 1` (beta2 = 129). Con lo scarto 0 il byte non dice se è il primo
    /// o un pre-rilascio senza numero: `None`. `None` anche per dev e alpha
    /// (lo scarto resta in `FirmwareKind`, ma nessuna convenzione lo fa
    /// diventare un numero) e per il rilascio ufficiale.
    pub fn prerelease(self) -> Option<u8> {
        match self {
            // Lo scarto arriva al più a 63: il numero ci sta sempre.
            FirmwareKind::Beta(n) | FirmwareKind::Rc(n) => (n > 0).then(|| n.saturating_add(1)),
            FirmwareKind::Dev(_) | FirmwareKind::Alpha(_) | FirmwareKind::Official => None,
        }
    }

    fn from_byte(b: u8) -> FirmwareKind {
        match b {
            0..=63 => FirmwareKind::Dev(b),
            64..=127 => FirmwareKind::Alpha(b - 64),
            128..=191 => FirmwareKind::Beta(b - 128),
            192..=254 => FirmwareKind::Rc(b - 192),
            255 => FirmwareKind::Official,
        }
    }
}

/// I tipi di veicolo che il firmware ArduCopter dichiara nell'heartbeat (tutti
/// i telai multirotore e l'elicottero): per loro valgono i nomi dei modi di
/// ArduCopter. MAV_TYPE_GENERIC non c'è: non dice che firmware sia.
fn is_copter_type(t: MavType) -> bool {
    use MavType::*;
    matches!(
        t,
        MAV_TYPE_TRICOPTER
            | MAV_TYPE_QUADROTOR
            | MAV_TYPE_HEXAROTOR
            | MAV_TYPE_OCTOROTOR
            | MAV_TYPE_COAXIAL
            | MAV_TYPE_HELICOPTER
            | MAV_TYPE_DECAROTOR
            | MAV_TYPE_DODECAROTOR
    )
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct SensorBits {
    pub present: u32,
    pub enabled: u32,
    pub healthy: u32,
}

/// Che cosa dicono i bit di SYS_STATUS di un sensore.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SensorState {
    /// Non è ancora arrivato nessun SYS_STATUS: non si sa niente.
    Unknown,
    /// La scheda non ha il bit tra i sensori presenti.
    NotPresent,
    /// Presente ma non abilitato.
    Disabled,
    /// Presente, abilitato e sano (come per `Vehicle::prearm_ok`).
    Healthy,
    /// Presente e abilitato, ma non sano.
    Unhealthy,
}

/// Il verdetto di SYS_STATUS su un sensore del profilo.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SensorHealth {
    pub state: SensorState,
    /// Il bit vale per più sensori del profilo (tutte le IMU, tutti i barometri).
    pub shared: bool,
    /// I bit di SYS_STATUS da cui viene il verdetto: due sensori con gli stessi bit
    /// sono un solo controllo.
    pub bits: u32,
}

/// Angoli in radianti.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Attitude {
    pub roll: f32,
    pub pitch: f32,
    pub yaw: f32,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Gps {
    pub fix: u8,
    /// Satelliti in vista; `None` quando la scheda manda 255 (non noto).
    pub sats: Option<u8>,
    pub hdop: Option<f32>,
}

/// La posizione da GPS_RAW_INT, solo con il fix 3D o migliore. Serve solo al
/// calcolo del WMM2025 (task 23, verifica della bussola dopo il riavvio): non
/// si mostra e non si scrive in nessun registro (vincoli globali del piano
/// delle calibrazioni).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GpsPosition {
    /// Gradi, da `lat` (gradi × 10⁷).
    pub lat_deg: f64,
    /// Gradi, da `lon` (gradi × 10⁷).
    pub lon_deg: f64,
    /// Metri sul livello del mare, da `alt` (mm).
    pub alt_msl_m: f32,
}

/// La rotta e la velocità al suolo di GPS_RAW_INT, con l'istante del
/// campione: la prua contro la rotta della verifica della bussola dopo il
/// riavvio (task 23).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GpsCourse {
    /// `time_usec` in ms: riconosce un campione nuovo.
    pub at_ms: u64,
    /// Gradi, da `cog` (centesimi di grado); `None` con 65535 (non nota).
    pub cog_deg: Option<f32>,
    /// m/s, da `vel` (cm/s); `None` con 65535 (non nota).
    pub speed_m_s: Option<f32>,
}

/// Posizione di casa, da HOME_POSITION, nelle unità del messaggio.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Home {
    /// Gradi × 10⁷.
    pub lat_e7: i32,
    /// Gradi × 10⁷.
    pub lon_e7: i32,
    /// Millimetri sul livello del mare.
    pub alt_mm: i32,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Imu {
    /// Istante del campione sulla scheda, in ms: serve a riconoscere un campione nuovo.
    pub at_ms: u64,
    pub acc_g: [f32; 3],
    pub gyro_dps: [f32; 3],
    pub temp_c: Option<f32>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Baro {
    /// Istante del campione sulla scheda, in ms: serve a riconoscere un campione nuovo.
    pub at_ms: u64,
    pub press_hpa: f32,
    pub temp_c: f32,
}

/// La batteria 0. Corrente, consumo e carica vengono solo da BATTERY_STATUS
/// (−1 del firmware = non noto); con SYS_STATUS come ripiego c'è solo la
/// tensione. Sulla scheda il sensore di corrente non vede il ramo degli ESC
/// (Report_Prove, 01/12): corrente e mAh non sono il consumo dei motori.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Battery {
    pub volt: f32,
    /// Ampere; da `current_battery` in cA.
    pub current_a: Option<f32>,
    /// mAh consumati dall'accensione.
    pub consumed_mah: Option<f32>,
    /// Carica rimasta in %, da 0 a 100.
    pub remaining_pct: Option<u8>,
    /// L'istante del messaggio che ha portato `volt`. Chi fa una media deve
    /// contare un messaggio una volta sola (`volt_sample`).
    pub volt_at: Instant,
    /// L'istante del BATTERY_STATUS che ha portato `current_a`; c'è solo se
    /// c'è `current_a` (`current_sample`).
    pub current_at: Option<Instant>,
}

impl Battery {
    /// La tensione con l'istante del suo messaggio, per `Averager::push`.
    pub fn volt_sample(&self) -> (Instant, f32) {
        (self.volt_at, self.volt)
    }

    /// La corrente con l'istante del suo messaggio, per `Averager::push`.
    pub fn current_sample(&self) -> Option<(Instant, f32)> {
        self.current_at.zip(self.current_a)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Rc {
    pub count: u8,
    pub channels: [u16; 18],
    /// La potenza del segnale radio di RC_CHANNELS, com'è arrivata (255 = non
    /// nota).
    pub rssi: u8,
}

/// Un testo di STATUSTEXT nella storia. Lo stesso testo con la stessa
/// gravità, arrivato di nuovo, non fa una riga nuova: aggiorna `at` e `count`
/// della sua riga, che passa in fondo.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct StatusText {
    /// L'ultima volta che è arrivato.
    pub at: SystemTime,
    /// La prima volta che è arrivato; uguale ad `at` se è arrivato una volta.
    pub first_at: SystemTime,
    /// Quante volte è arrivato.
    pub count: u32,
    pub severity: u8,
    pub text: String,
    /// L'ultimo arrivo sull'orologio monotono: decide quali righe restano
    /// quando il veicolo riparte (`Vehicle::restart`) e da che parte di un
    /// silenzio sta la riga (`LinkGap`). `at` serve solo da mostrare: se
    /// l'orologio di sistema torna indietro o salta avanti, le scelte non
    /// cambiano.
    pub arrived: Instant,
    /// L'orologio della scheda (`time_boot_ms`, in ms) all'ultimo arrivo: il
    /// più recente che il veicolo aveva da ATTITUDE, SCALED_IMU2,
    /// SCALED_PRESSURE o SCALED_PRESSURE2 di questo avvio (lo STATUSTEXT non lo
    /// porta). `None` se in questo avvio non ne era ancora arrivato nessuno.
    pub board_ms: Option<u64>,
}

/// Un'interruzione degli heartbeat della scheda seguita dopo la quale è
/// tornata, senza che si sia potuto dire che è un'altra o che è ripartita: i
/// testi di prima restano (`Vehicle::resume`, `Vehicle::mark_gap`), e questo
/// dice dove sta il buco fra loro. Un testo arrivato l'ultima volta prima di
/// `back_seen` sta prima del buco. Fra `lost_seen` e `back_seen` non arriva
/// mai un heartbeat.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LinkGap {
    /// L'ultimo heartbeat prima dell'interruzione, in ora di sistema (da
    /// mostrare) e sull'orologio monotono.
    pub lost_at: SystemTime,
    pub lost_seen: Instant,
    /// Il primo messaggio della scheda dopo un silenzio di tutti i messaggi,
    /// o l'heartbeat che torna quando mancavano solo gli heartbeat, nei due
    /// orologi.
    pub back_at: SystemTime,
    pub back_seen: Instant,
    pub kind: GapKind,
    /// Dopo il ritorno la scheda ha riconfermato la sua identità
    /// (`Vehicle::confirm_gaps`). Per `GapKind::Short` i testi di prima
    /// tornano attuali; per ogni tipo vuol dire che quelli di prima sono della
    /// stessa scheda.
    pub confirmed: bool,
}

/// Che interruzione è, e che cosa dice dei testi di prima
/// (`Vehicle::current_from`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GapKind {
    /// Mancavano solo gli heartbeat: gli altri messaggi arrivavano, con meno di
    /// 2 s di silenzio di tutti i messaggi, anche se nel frattempo il
    /// collegamento è stato dichiarato `Lost`. Con i messaggi che arrivano un
    /// riavvio si vede dall'orologio della scheda; uno scambio di schede con
    /// meno di 2 s di silenzio no (il limite di `link::BoardIdentity`). I testi
    /// di prima restano attuali.
    HeartbeatsOnly,
    /// Un silenzio di tutti i messaggi più corto di `Lost` (2-3 s): l'orologio
    /// della scheda resta seguito, quindi un riavvio si riconosce, quando la
    /// versione conferma che è la stessa scheda. I testi di prima non sono
    /// attuali solo finché l'identità non è riconfermata.
    Short,
    /// Dopo `Lost` o una riapertura del TCP con un silenzio di tutti i messaggi
    /// (se gli altri messaggi non si sono mai fermati per più di 2 s è
    /// `HeartbeatsOnly`): un riavvio nel silenzio si riconosce solo dopo, dal
    /// `time_boot_ms` tornato indietro e dalla versione della stessa scheda, e
    /// intanto i testi di prima non sono più attuali.
    Long,
}

/// STATUSTEXT lungo in arrivo a pezzi con lo stesso `id`.
#[derive(Clone)]
struct PendingText {
    id: u16,
    severity: u8,
    /// L'ora del primo pezzo: l'ora del testo.
    first_at: SystemTime,
    /// Il primo pezzo, sull'orologio monotono: l'arrivo del testo, che
    /// decide se resta quando il veicolo riparte (`Vehicle::restart`).
    first_seen: Instant,
    /// L'orologio della scheda al primo pezzo (`StatusText::board_ms`).
    board_ms: Option<u64>,
    /// L'ultimo pezzo, sull'orologio monotono: la chiusura dopo 1 s.
    last_at: Instant,
    /// Il `chunk_seq` dell'ultimo pezzo arrivato.
    last_seq: u8,
    /// I byte di ogni pezzo: si decodificano tutti insieme alla chiusura, così
    /// un carattere a cavallo di due pezzi resta intero.
    chunks: BTreeMap<u8, Vec<u8>>,
}

/// Un valore con l'istante dell'ultimo messaggio che l'ha confermato.
#[derive(Clone, Copy)]
struct Confirmed<T> {
    value: T,
    at: Instant,
}

/// La tensione della batteria con la sua conferma: `Vehicle::battery` ne è la
/// vista. La fonte preferita è BATTERY_STATUS della batteria 0; SYS_STATUS
/// vale solo se BATTERY_STATUS tace da più di 6 s. La tensione vale al
/// massimo 6 s dopo l'ultima conferma: un messaggio che la segna assente non
/// la conferma. Il valore viene da una fonte sola: quando BATTERY_STATUS
/// riprende, quello di SYS_STATUS si butta; quando SYS_STATUS subentra,
/// quello di BATTERY_STATUS è già scaduto. Corrente, consumo e carica sono
/// quelli dell'ultimo BATTERY_STATUS e scadono con lui.
#[derive(Clone, Default)]
struct BatteryReadings {
    /// L'ultimo BATTERY_STATUS della batteria 0.
    status_at: Option<Instant>,
    volt: Option<Confirmed<f32>>,
    extras: Extras,
}

/// Quello che BATTERY_STATUS porta oltre la tensione.
#[derive(Clone, Copy, Default)]
struct Extras {
    current_a: Option<f32>,
    consumed_mah: Option<f32>,
    remaining_pct: Option<u8>,
}

impl Extras {
    /// Su master `send_battery_status` (GCS_Common.cpp) manda −1 per ciò che
    /// non sa: corrente in cA (anche negativa, senza limiti in
    /// `AP_BattMonitor_Analog::read`), consumo in mAh, carica in % da −1 a 100.
    /// Limite noto del protocollo: −1 cA (−0,01 A) e «non nota» sono lo stesso
    /// valore sul filo, e si legge il più prudente, «non nota».
    fn from_status(current_ca: i16, consumed_mah: i32, remaining: i8) -> Extras {
        Extras {
            current_a: (current_ca != -1).then(|| f32::from(current_ca) / 100.0),
            consumed_mah: (consumed_mah != -1).then_some(consumed_mah as f32),
            remaining_pct: u8::try_from(remaining).ok().filter(|p| *p <= 100),
        }
    }
}

/// `at` è più vecchio di `limit` a `now`.
fn older_than(at: Instant, now: Instant, limit: Duration) -> bool {
    now.saturating_duration_since(at) > limit
}

/// L'ora di sistema `at` è più vecchia di `limit` a `now`. Con l'orologio
/// tornato indietro non è vecchia.
fn wall_older_than(at: SystemTime, now: SystemTime, limit: Duration) -> bool {
    now.duration_since(at).is_ok_and(|age| age > limit)
}

/// La tensione vale al massimo questo tempo senza conferme (6 s a 2 Hz); ed è
/// il silenzio di BATTERY_STATUS oltre il quale vale SYS_STATUS.
fn battery_valid() -> Duration {
    streams::valid_for(BATTERY_STATUS_ID)
}

impl BatteryReadings {
    /// La tensione portata da un messaggio; se è assente (`None`) resta
    /// com'era.
    fn confirm(&mut self, now: Instant, volt: Option<f32>) {
        if let Some(value) = volt {
            self.volt = Some(Confirmed { value, at: now });
        }
    }

    /// SYS_STATUS conta solo se BATTERY_STATUS tace da più di 6 s.
    fn sys_status_counts(&self, now: Instant) -> bool {
        self.status_at
            .is_none_or(|at| older_than(at, now, battery_valid()))
    }

    fn expire(&mut self, now: Instant) {
        if self
            .volt
            .is_some_and(|c| older_than(c.at, now, battery_valid()))
        {
            self.volt = None;
        }
        if self.sys_status_counts(now) {
            self.extras = Extras::default();
        }
    }

    /// La batteria esiste solo se si conosce la tensione.
    fn view(&self) -> Option<Battery> {
        self.volt.map(|c| Battery {
            volt: c.value,
            current_a: self.extras.current_a,
            consumed_mah: self.extras.consumed_mah,
            remaining_pct: self.extras.remaining_pct,
            volt_at: c.at,
            current_at: self.extras.current_a.and(self.status_at),
        })
    }
}

/// Le parti della telemetria che scadono (vedi il commento del modulo), con
/// il messaggio che le porta.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Group {
    Sensors,
    Attitude,
    Gps,
    Imu0,
    Imu1,
    Baro0,
    Baro1,
    Mag,
    Rc,
    Servo,
    Home,
    SystemStatus,
}

/// I gruppi nell'ordine della dichiarazione: `Group::index` è la posizione.
const GROUPS: [Group; 12] = [
    Group::Sensors,
    Group::Attitude,
    Group::Gps,
    Group::Imu0,
    Group::Imu1,
    Group::Baro0,
    Group::Baro1,
    Group::Mag,
    Group::Rc,
    Group::Servo,
    Group::Home,
    Group::SystemStatus,
];

impl Group {
    /// L'id del messaggio che porta il gruppo, la chiave della sua frequenza
    /// in `streams::STREAMS`.
    fn message_id(self) -> u32 {
        match self {
            Group::Sensors => 1,
            Group::Attitude => 30,
            Group::Gps => 24,
            Group::Imu0 | Group::Mag => 27,
            Group::Imu1 => 116,
            Group::Baro0 => 29,
            Group::Baro1 => 137,
            Group::Rc => 65,
            Group::Servo => 36,
            Group::Home => 242,
            // HEARTBEAT: `streams::valid_for` gli dà il minimo (3 s).
            Group::SystemStatus => 0,
        }
    }

    /// La posizione del gruppo in `GROUPS`, che li elenca nell'ordine della
    /// dichiarazione.
    fn index(self) -> usize {
        self as usize
    }

    /// Toglie dal veicolo i valori del gruppo.
    fn clear(self, v: &mut Vehicle) {
        match self {
            Group::Sensors => {
                v.sensors = SensorBits::default();
                v.sensors_seen = false;
            }
            Group::Attitude => {
                v.attitude = None;
                v.attitude_rates = None;
            }
            Group::Gps => {
                v.gps = None;
                v.gps_position = None;
                v.gps_course = None;
            }
            Group::Imu0 => v.imu[0] = None,
            Group::Imu1 => {
                v.imu[1] = None;
                v.mag2_mgauss = None;
            }
            Group::Baro0 => v.baro[0] = None,
            Group::Baro1 => v.baro[1] = None,
            Group::Mag => v.mag_mgauss = None,
            Group::Rc => {
                v.rc = None;
                v.rc_at = None;
            }
            Group::Servo => {
                v.servo = None;
                v.servo_at = None;
            }
            Group::Home => v.home = None,
            Group::SystemStatus => v.system_status = None,
        }
    }
}

/// Quanti HEARTBEAT e quanti RC_CHANNELS tiene `Arrivals`: a 5 Hz, quasi 13 s di
/// RC_CHANNELS. Chi legge più di rado perde i più vecchi senza un segno qui: il conto
/// dice quanti ne sono arrivati, non quali. Il pilota legge a ogni giro (20 ms) e li
/// perde solo con un giro fermo per più di 12 s, che la sua cronologia segna già come
/// giri saltati (`BenchObs::LateTick`).
pub const ARRIVALS_KEPT: usize = 64;

/// Un HEARTBEAT dell'autopilota com'è arrivato.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BeatArrival {
    /// L'istante della ricezione, sull'orologio monotono.
    pub at: Instant,
    pub armed: bool,
    /// `custom_mode`.
    pub mode: u32,
    /// `system_status` (MAV_STATE).
    pub system_status: u8,
}

/// Un RC_CHANNELS com'è arrivato: i primi quattro canali.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EchoArrival {
    /// L'istante della ricezione, sull'orologio monotono.
    pub at: Instant,
    pub ch: [u16; 4],
}

/// Gli ultimi HEARTBEAT e RC_CHANNELS arrivati, in ordine, con il conto di tutti
/// quelli arrivati dall'avvio del worker: chi li registra uno per uno (la cronologia
/// della prova al banco del pilota) prende quelli dopo il suo conto, anche se fra due
/// sue letture ne sono arrivati più d'uno. Restano a ogni ripresa, riavvio, cambio di
/// scheda e riapertura del collegamento: sono la storia degli arrivi, non lo stato
/// della scheda.
#[derive(Debug, Default, Clone)]
pub struct Arrivals {
    /// Al più `ARRIVALS_KEPT`, dal più vecchio.
    pub beats: VecDeque<BeatArrival>,
    /// Gli HEARTBEAT arrivati in tutto.
    pub beat_count: u64,
    /// Al più `ARRIVALS_KEPT`, dal più vecchio.
    pub echoes: VecDeque<EchoArrival>,
    /// Gli RC_CHANNELS arrivati in tutto.
    pub echo_count: u64,
}

impl Arrivals {
    fn push<T>(log: &mut VecDeque<T>, count: &mut u64, item: T) {
        if log.len() == ARRIVALS_KEPT {
            log.pop_front();
        }
        log.push_back(item);
        *count += 1;
    }

    /// Gli HEARTBEAT arrivati dopo i primi `seen`, ancora tenuti.
    pub fn beats_after(&self, seen: u64) -> impl Iterator<Item = &BeatArrival> {
        Self::after(&self.beats, self.beat_count, seen)
    }

    /// Gli RC_CHANNELS arrivati dopo i primi `seen`, ancora tenuti.
    pub fn echoes_after(&self, seen: u64) -> impl Iterator<Item = &EchoArrival> {
        Self::after(&self.echoes, self.echo_count, seen)
    }

    fn after<T>(log: &VecDeque<T>, count: u64, seen: u64) -> impl Iterator<Item = &T> {
        let new = usize::try_from(count.saturating_sub(seen)).unwrap_or(usize::MAX);
        log.iter().skip(log.len().saturating_sub(new))
    }
}

#[derive(Default, Clone)]
pub struct Vehicle {
    pub armed: bool,
    /// Il tipo di veicolo dichiarato dall'heartbeat; `None` prima del primo.
    pub mav_type: Option<MavType>,
    /// Il modo di volo come numero (`custom_mode` dell'heartbeat).
    pub custom_mode: Option<u32>,
    /// Il nome del modo, solo se `mav_type` è un tipo di ArduCopter (vedi
    /// `is_copter`) e il numero è un modo di ArduCopter; per gli altri veicoli
    /// vale solo `custom_mode`.
    pub mode: Option<&'static str>,
    /// `None` finché non arriva AUTOPILOT_VERSION.
    pub firmware: Option<Firmware>,
    pub sensors: SensorBits,
    /// C'è un SYS_STATUS valido (non scaduto): senza, i bit di `sensors` sono
    /// tutti zero e non dicono niente.
    pub sensors_seen: bool,
    pub attitude: Option<Attitude>,
    pub gps: Option<Gps>,
    /// Le velocità angolari di ATTITUDE (`rollspeed`, `pitchspeed`,
    /// `yawspeed`), in rad/s: la barra del ritmo della pagina Bussola (task
    /// 21). Scadono con l'assetto.
    pub attitude_rates: Option<[f32; 3]>,
    /// La posizione di GPS_RAW_INT con il fix 3D o migliore; `None` con un
    /// fix peggiore. Scade con il GPS. Vedi `GpsPosition`.
    pub gps_position: Option<GpsPosition>,
    /// La rotta di GPS_RAW_INT, con qualunque fix. Scade con il GPS.
    pub gps_course: Option<GpsCourse>,
    /// 0 = RAW_IMU, 1 = SCALED_IMU2.
    pub imu: [Option<Imu>; 2],
    /// 0 = SCALED_PRESSURE, 1 = SCALED_PRESSURE2.
    pub baro: [Option<Baro>; 2],
    pub mag_mgauss: Option<[f32; 3]>,
    /// Il campo della bussola di priorità 1 da SCALED_IMU2 (`get_field(1)`
    /// in `send_scaled_imu`, `GCS_Common.cpp`, master letto il 03/12/2026),
    /// in mG; `None` con tre zeri (una sola bussola). Scade con SCALED_IMU2.
    pub mag2_mgauss: Option<[f32; 3]>,
    /// Vedi `BatteryReadings` per le fonti e la durata dei valori.
    pub battery: Option<Battery>,
    pub rc: Option<Rc>,
    /// L'arrivo dell'ultimo RC_CHANNELS sull'orologio monotono (l'istante della
    /// ricezione); `None` quando `rc` scade. Il pilota registra ogni RC_CHANNELS
    /// nella cronologia della prova al banco, anche a valori fermi, da `arrivals`.
    pub rc_at: Option<Instant>,
    /// L'arrivo dell'ultimo HEARTBEAT sull'orologio monotono (l'istante della
    /// ricezione). Il pilota ne ricava l'età dello stato d'armamento e registra
    /// ogni HEARTBEAT nella cronologia della prova al banco, anche a valori fermi,
    /// da `arrivals`.
    pub heartbeat_at: Option<Instant>,
    /// Gli ultimi HEARTBEAT e RC_CHANNELS, uno per arrivo (vedi `Arrivals`).
    pub arrivals: Arrivals,
    /// Le prime otto uscite di SERVO_OUTPUT_RAW con `port` 0, in µs. Con
    /// `SERVO_32_ENABLE` ArduPilot manda un secondo messaggio con `port` 1 per
    /// le uscite 17-32 (`GCS_MAVLINK::send_servo_output_raw`,
    /// libraries/GCS_MAVLink/GCS_Common.cpp, master (4.8.0-dev)): preso per
    /// OUT1-8 darebbe uscite comandate false, e si scarta. Le uscite 9-16
    /// (estensioni di MAVLink 2) non si leggono: le prove dei motori e degli
    /// ESC guardano solo le uscite dei quattro motori, OUT1-4 su questa scheda.
    pub servo: Option<[u16; 8]>,
    /// L'arrivo dell'ultimo SERVO_OUTPUT_RAW tenuto (`port` 0), sull'orologio
    /// monotono del worker: da qui la pagina calcola l'età delle uscite.
    /// `None` quando `servo` scade.
    pub servo_at: Option<Instant>,
    /// I testi in ordine d'arrivo (un testo ripetuto passa in fondo), al
    /// massimo `MAX_TEXTS`.
    pub texts: VecDeque<StatusText>,
    /// Le interruzioni degli heartbeat dopo le quali è tornata la scheda
    /// seguita (`LinkGap`), dalla più vecchia: solo quelle con almeno un testo
    /// di `texts` prima, al massimo `MAX_TEXTS`.
    pub gaps: VecDeque<LinkGap>,
    /// Ultima HOME_POSITION ricevuta; `None` finché la scheda non la manda, e
    /// dopo un riavvio o un'altra scheda finché non ne arriva una nuova.
    /// Su master (4.8.0-dev) la scheda non la manda finché la casa non è
    /// fissata (`GCS_MAVLINK::send_home_position`, `home_is_set`). Scade come
    /// il resto della telemetria: 24 s, dodici periodi a 0,5 Hz.
    pub home: Option<Home>,
    /// `system_status` dell'ultimo HEARTBEAT (MAV_STATE); scade come la
    /// telemetria (vedi il commento del modulo) e si dimentica a un riavvio,
    /// a una ripresa e con un'altra scheda, finché non arriva un heartbeat
    /// nuovo.
    pub system_status: Option<u8>,
    /// La telemetria della schermata di volo (posizione, EKF, energia, due
    /// campioni d'assetto), ognuna con la sua scadenza.
    pub flight: FlightTelemetry,
    /// La sessione di volo (armamento, tempo da armato, traccia, ultima
    /// posizione nota): resta attraverso ritorni, riaperture e riavvii della
    /// stessa scheda (`restart`, `resume`, `keep_history`); il worker la
    /// azzera quando la scheda è un'altra.
    pub session: FlightSession,
    pending_text: Option<PendingText>,
    /// L'ultimo `time_boot_ms` della scheda (in ms) e il suo arrivo
    /// sull'orologio monotono; `None` dopo `restart` e `resume`, finché non
    /// ne arriva uno di questo avvio. Vale solo se fresco: `expire` lo toglie
    /// dopo `BOARD_CLOCK_VALID`.
    board_clock: Option<(u64, Instant)>,
    battery_readings: BatteryReadings,
    /// L'ultima conferma di ogni gruppo di `GROUPS`, nello stesso ordine.
    confirmed: [Option<Instant>; GROUPS.len()],
}

/// Il `time_boot_ms` dei messaggi che lo portano: gli stessi da cui il worker
/// riconosce un riavvio (`link::BootClock`).
fn board_time_ms(m: &MavMessage) -> Option<u32> {
    match m {
        MavMessage::ATTITUDE(a) => Some(a.time_boot_ms),
        MavMessage::SCALED_IMU2(i) => Some(i.time_boot_ms),
        MavMessage::SCALED_PRESSURE(p) => Some(p.time_boot_ms),
        MavMessage::SCALED_PRESSURE2(p) => Some(p.time_boot_ms),
        _ => None,
    }
}

fn imu_from(at_ms: u64, acc: [i16; 3], gyro: [i16; 3], temperature: i16) -> Imu {
    Imu {
        at_ms,
        acc_g: acc.map(|a| f32::from(a) / 1000.0),
        gyro_dps: gyro.map(|g| f32::from(g) * MRAD_S_TO_DPS),
        // 0 = la IMU non fornisce la temperatura.
        temp_c: (temperature != 0).then(|| f32::from(temperature) / 100.0),
    }
}

fn baro_from(at_ms: u64, press_abs: f32, temperature: i16) -> Baro {
    Baro {
        at_ms,
        press_hpa: press_abs,
        temp_c: f32::from(temperature) / 100.0,
    }
}

/// `u8::MAX` = non noto.
fn present_u8(v: u8) -> Option<u8> {
    (v != u8::MAX).then_some(v)
}

/// `u16::MAX` = assente.
fn present_u16(v: u16) -> Option<u16> {
    (v != u16::MAX).then_some(v)
}

impl Vehicle {
    /// L'ultimo `time_boot_ms` della scheda di questo avvio (vedi
    /// `StatusText::board_ms`), con l'istante monotono del suo arrivo: un
    /// orologio della scheda più giovane del tempo passato da un comando di
    /// riavvio prova che la scheda è ripartita dopo il comando. `None` anche
    /// quando l'ultimo è più vecchio di `BOARD_CLOCK_VALID` (`expire`).
    pub fn board_clock(&self) -> Option<(u64, Instant)> {
        self.board_clock
    }

    /// Dimentica la posizione di casa e la sua conferma (per esempio dopo una
    /// nuova richiesta).
    pub fn forget_home(&mut self) {
        self.home = None;
        self.confirmed[Group::Home.index()] = None;
    }

    /// Toglie i testi e le interruzioni fra loro: la storia dei messaggi riparte vuota
    /// (il pulsante «Cancella» della pagina Messaggi). I testi che arrivano dopo entrano
    /// come nuovi, contati da uno.
    pub fn clear_texts(&mut self) {
        self.texts.clear();
        self.gaps.clear();
    }

    /// Fix 3D o migliore e posizione di casa presente, tutti e due non
    /// scaduti.
    pub fn gps_good(&self) -> bool {
        self.home.is_some() && self.gps.is_some_and(|g| g.fix >= 3)
    }

    /// Applica `msg`, arrivato a `now` sull'orologio monotono (le scadenze) e
    /// all'ora di sistema `wall` (l'ora dei testi e dell'ultima posizione
    /// nota).
    pub fn apply(&mut self, msg: &MavMessage, now: Instant, wall: SystemTime) {
        self.expire(now);
        if let Some(ms) = board_time_ms(msg) {
            self.board_clock = Some((u64::from(ms), now));
        }
        match msg {
            MavMessage::HEARTBEAT(h) => {
                self.heartbeat_at = Some(now);
                self.armed = h
                    .base_mode
                    .contains(MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED);
                Arrivals::push(
                    &mut self.arrivals.beats,
                    &mut self.arrivals.beat_count,
                    BeatArrival {
                        at: now,
                        armed: self.armed,
                        mode: h.custom_mode,
                        // Le varianti di MavState hanno i valori di MAVLink.
                        system_status: h.system_status as u8,
                    },
                );
                self.session.on_heartbeat(self.armed, now);
                self.mav_type = Some(h.mavtype);
                self.custom_mode = Some(h.custom_mode);
                self.mode = is_copter_type(h.mavtype)
                    .then(|| copter_mode_name(h.custom_mode))
                    .flatten();
                // Le varianti di MavState hanno i valori di MAVLink
                // (MAV_STATE_CRITICAL = 5): il cast dà il numero del messaggio.
                self.system_status = Some(h.system_status as u8);
            }
            MavMessage::HOME_POSITION(h) => {
                self.home = Some(Home {
                    lat_e7: h.latitude,
                    lon_e7: h.longitude,
                    alt_mm: h.altitude,
                });
            }
            MavMessage::SYS_STATUS(s) => {
                self.sensors_seen = true;
                self.sensors = SensorBits {
                    present: s.onboard_control_sensors_present.bits(),
                    enabled: s.onboard_control_sensors_enabled.bits(),
                    healthy: s.onboard_control_sensors_health.bits(),
                };
                if self.battery_readings.sys_status_counts(now) {
                    // SYS_STATUS dà solo la tensione.
                    self.battery_readings.extras = Extras::default();
                    // Su master `send_sys_status` (GCS_Common.cpp) manda
                    // `battery.gcs_voltage() * 1000`, che è 0 senza un driver
                    // (`AP_BattMonitor::gcs_voltage`); `update_sensor_status_flags`
                    // (GCS.cpp) mette il bit BATTERY sempre fra i presenti e fra gli
                    // abilitati solo con un monitor (`num_instances() > 0`). Senza i due
                    // bit lo 0 non è una misura, e la tensione di prima non vale più.
                    let battery = MavSysStatusSensor::MAV_SYS_STATUS_SENSOR_BATTERY;
                    let monitored = s.onboard_control_sensors_present.contains(battery)
                        && s.onboard_control_sensors_enabled.contains(battery);
                    if monitored {
                        let volt = present_u16(s.voltage_battery).map(|mv| f32::from(mv) / 1000.0);
                        self.battery_readings.confirm(now, volt);
                    } else {
                        self.battery_readings.volt = None;
                    }
                    self.battery = self.battery_readings.view();
                }
            }
            // Solo la batteria 0: le altre non sono quella del veicolo.
            MavMessage::BATTERY_STATUS(s) if s.id == 0 => {
                let cells: Vec<u16> = s.voltages.iter().copied().filter_map(present_u16).collect();
                let volt = (!cells.is_empty())
                    .then(|| cells.iter().map(|&mv| f32::from(mv)).sum::<f32>() / 1000.0);
                if self.battery_readings.sys_status_counts(now) {
                    // Si torna alla fonte preferita: il valore di SYS_STATUS
                    // non si mescola ai suoi.
                    self.battery_readings = BatteryReadings::default();
                }
                self.battery_readings.status_at = Some(now);
                self.battery_readings.extras =
                    Extras::from_status(s.current_battery, s.current_consumed, s.battery_remaining);
                self.battery_readings.confirm(now, volt);
                self.battery = self.battery_readings.view();
            }
            MavMessage::ATTITUDE(a) => {
                self.attitude = Some(Attitude {
                    roll: a.roll,
                    pitch: a.pitch,
                    yaw: a.yaw,
                });
                self.attitude_rates = Some([a.rollspeed, a.pitchspeed, a.yawspeed]);
            }
            MavMessage::GPS_RAW_INT(g) => {
                // GPS_FIX_TYPE_3D_FIX = 3; sotto, la posizione non vale.
                self.gps_position = (g.fix_type as u8 >= 3).then(|| GpsPosition {
                    lat_deg: f64::from(g.lat) / 1e7,
                    lon_deg: f64::from(g.lon) / 1e7,
                    alt_msl_m: g.alt as f32 / 1000.0,
                });
                self.gps_course = Some(GpsCourse {
                    at_ms: g.time_usec / 1000,
                    cog_deg: present_u16(g.cog).map(|c| f32::from(c) / 100.0),
                    speed_m_s: present_u16(g.vel).map(|c| f32::from(c) / 100.0),
                });
                self.gps = Some(Gps {
                    // Le varianti di GpsFixType hanno i valori di MAVLink
                    // (GPS_FIX_TYPE_3D_FIX = 3): il cast dà il numero del
                    // messaggio.
                    fix: g.fix_type as u8,
                    sats: present_u8(g.satellites_visible),
                    hdop: present_u16(g.eph).map(|v| f32::from(v) / 100.0),
                });
            }
            MavMessage::RAW_IMU(i) => {
                self.imu[0] = Some(imu_from(
                    i.time_usec / 1000,
                    [i.xacc, i.yacc, i.zacc],
                    [i.xgyro, i.ygyro, i.zgyro],
                    i.temperature,
                ));
                // Tre zeri: la scheda non ha i dati della bussola.
                let mag = [i.xmag, i.ymag, i.zmag];
                self.mag_mgauss = (mag != [0; 3]).then(|| mag.map(f32::from));
            }
            MavMessage::SCALED_IMU2(i) => {
                self.imu[1] = Some(imu_from(
                    u64::from(i.time_boot_ms),
                    [i.xacc, i.yacc, i.zacc],
                    [i.xgyro, i.ygyro, i.zgyro],
                    i.temperature,
                ));
                let mag = [i.xmag, i.ymag, i.zmag];
                self.mag2_mgauss = (mag != [0; 3]).then(|| mag.map(f32::from));
            }
            MavMessage::SCALED_PRESSURE(p) => {
                self.baro[0] = Some(baro_from(
                    u64::from(p.time_boot_ms),
                    p.press_abs,
                    p.temperature,
                ));
            }
            MavMessage::SCALED_PRESSURE2(p) => {
                self.baro[1] = Some(baro_from(
                    u64::from(p.time_boot_ms),
                    p.press_abs,
                    p.temperature,
                ));
            }
            MavMessage::RC_CHANNELS(r) => {
                self.rc_at = Some(now);
                Arrivals::push(
                    &mut self.arrivals.echoes,
                    &mut self.arrivals.echo_count,
                    EchoArrival {
                        at: now,
                        ch: [r.chan1_raw, r.chan2_raw, r.chan3_raw, r.chan4_raw],
                    },
                );
                self.rc = Some(Rc {
                    count: r.chancount,
                    channels: [
                        r.chan1_raw,
                        r.chan2_raw,
                        r.chan3_raw,
                        r.chan4_raw,
                        r.chan5_raw,
                        r.chan6_raw,
                        r.chan7_raw,
                        r.chan8_raw,
                        r.chan9_raw,
                        r.chan10_raw,
                        r.chan11_raw,
                        r.chan12_raw,
                        r.chan13_raw,
                        r.chan14_raw,
                        r.chan15_raw,
                        r.chan16_raw,
                        r.chan17_raw,
                        r.chan18_raw,
                    ],
                    rssi: r.rssi,
                });
            }
            MavMessage::SERVO_OUTPUT_RAW(s) if s.port == 0 => {
                self.servo_at = Some(now);
                self.servo = Some([
                    s.servo1_raw,
                    s.servo2_raw,
                    s.servo3_raw,
                    s.servo4_raw,
                    s.servo5_raw,
                    s.servo6_raw,
                    s.servo7_raw,
                    s.servo8_raw,
                ]);
            }
            MavMessage::AUTOPILOT_VERSION(v) => {
                let w = v.flight_sw_version;
                self.firmware = Some(Firmware {
                    major: (w >> 24) as u8,
                    minor: (w >> 16) as u8,
                    patch: (w >> 8) as u8,
                    kind: FirmwareKind::from_byte(w as u8),
                });
            }
            MavMessage::STATUSTEXT(t) => {
                // Il testo finisce al primo NUL o riempie il campo.
                let len = t.text.iter().position(|&b| b == 0).unwrap_or(t.text.len());
                let chunk = t.text[..len].to_vec();
                // Le varianti di MavSeverity hanno i valori di MAVLink
                // (0 = EMERGENCY ... 7 = DEBUG): il cast dà il numero del
                // messaggio.
                let severity = t.severity as u8;
                if t.id == 0 {
                    // Testo completo così com'è.
                    self.flush_pending_text();
                    let board_ms = self.board_clock.map(|(ms, _)| ms);
                    self.push_text(wall, now, board_ms, severity, &chunk);
                } else {
                    // Il testo a pezzi in attesa è finito anche se arriva un
                    // altro id, o un pezzo che non viene dopo l'ultimo (un
                    // testo nuovo con lo stesso id, o un pezzo ripetuto).
                    if self
                        .pending_text
                        .as_ref()
                        .is_some_and(|p| p.id != t.id || t.chunk_seq <= p.last_seq)
                    {
                        self.flush_pending_text();
                    }
                    // Un pezzo più corto del campo è l'ultimo. Un testo lungo
                    // esattamente un multiplo di 50 byte non ha un pezzo corto:
                    // si chiude con il pezzo dopo (vedi sopra) o dopo 1 s senza
                    // pezzi (`expire`).
                    let last = len < TEXT_CHUNK_LEN;
                    let board_ms = self.board_clock.map(|(ms, _)| ms);
                    let p = self.pending_text.get_or_insert_with(|| PendingText {
                        id: t.id,
                        severity,
                        first_at: wall,
                        first_seen: now,
                        board_ms,
                        last_at: now,
                        last_seq: t.chunk_seq,
                        chunks: BTreeMap::new(),
                    });
                    p.last_at = now;
                    p.last_seq = t.chunk_seq;
                    p.chunks.insert(t.chunk_seq, chunk);
                    if last {
                        self.flush_pending_text();
                    }
                }
            }
            _ => {}
        }
        self.flight.apply(msg, now);
        match msg {
            MavMessage::ATTITUDE(a) => self.session.on_board_clock(a.time_boot_ms, now),
            MavMessage::GLOBAL_POSITION_INT(g) => {
                self.session.on_board_clock(g.time_boot_ms, now);
                // Solo una posizione garantita dall'EKF e sulla Terra.
                let proven = self.flight.proven_position();
                if let Some(p) = proven.and_then(|(lat, lon)| LatLon::from_e7(lat, lon)) {
                    self.session.on_position(p, now, wall);
                }
            }
            _ => {}
        }
        self.confirm_groups(msg, now);
    }

    /// Segna confermati i gruppi che `msg` porta. La bussola che il messaggio
    /// segna assente non è confermata.
    fn confirm_groups(&mut self, msg: &MavMessage, now: Instant) {
        // Le uscite 17-32 (`port` 1) non sono quelle di `servo`.
        if matches!(msg, MavMessage::SERVO_OUTPUT_RAW(s) if s.port != 0) {
            return;
        }
        let id = msg.message_id();
        for (i, g) in GROUPS.into_iter().enumerate() {
            if g.message_id() == id {
                let absent = g == Group::Mag && self.mag_mgauss.is_none();
                self.confirmed[i] = (!absent).then_some(now);
            }
        }
    }

    /// Quello che cambia con il tempo, senza messaggi: un testo a pezzi senza
    /// il pezzo successivo da 1 s si chiude com'è; un valore della telemetria
    /// senza conferme da più del suo limite (vedi il commento del modulo) non
    /// vale più. La chiama `apply`, e il worker a ogni giro, con l'istante
    /// dell'orologio monotono. `true` se è cambiato qualcosa.
    pub(crate) fn expire(&mut self, now: Instant) -> bool {
        let mut changed = false;
        if self
            .pending_text
            .as_ref()
            .is_some_and(|p| now.saturating_duration_since(p.last_at) >= CHUNK_TIMEOUT)
        {
            self.flush_pending_text();
            changed = true;
        }
        if self
            .board_clock
            .is_some_and(|(_, at)| now.saturating_duration_since(at) > BOARD_CLOCK_VALID)
        {
            self.board_clock = None;
            changed = true;
        }
        for (i, g) in GROUPS.into_iter().enumerate() {
            let valid = streams::valid_for(g.message_id());
            if self.confirmed[i].is_some_and(|at| older_than(at, now, valid)) {
                self.confirmed[i] = None;
                g.clear(self);
                changed = true;
            }
        }
        self.battery_readings.expire(now);
        let battery = self.battery_readings.view();
        if battery != self.battery {
            self.battery = battery;
            changed = true;
        }
        changed |= self.flight.expire(now);
        changed
    }

    /// Aggiunge un testo, decodificato con perdita (un byte non UTF-8 diventa
    /// U+FFFD). Un testo vuoto, o di soli spazi, non entra. `at` è l'ora di
    /// sistema da mostrare, `arrived` l'arrivo sull'orologio monotono,
    /// `board_ms` l'orologio della scheda a quell'arrivo.
    fn push_text(
        &mut self,
        at: SystemTime,
        arrived: Instant,
        board_ms: Option<u64>,
        severity: u8,
        bytes: &[u8],
    ) {
        let text = String::from_utf8_lossy(bytes);
        let text = text.trim();
        if text.is_empty() {
            return;
        }
        let again = self
            .texts
            .iter()
            .rposition(|t| t.severity == severity && t.text == text)
            .and_then(|i| self.texts.remove(i));
        let entry = match again {
            Some(t) => StatusText {
                at,
                arrived,
                board_ms,
                count: t.count.saturating_add(1),
                ..t
            },
            None => StatusText {
                at,
                first_at: at,
                count: 1,
                severity,
                text: text.to_string(),
                arrived,
                board_ms,
            },
        };
        if self.texts.len() == MAX_TEXTS {
            self.texts.pop_front();
        }
        self.texts.push_back(entry);
        self.prune_gaps();
    }

    /// Tiene solo le interruzioni con almeno un testo prima: `texts` è in ordine
    /// d'arrivo, quindi il primo è il più vecchio.
    fn prune_gaps(&mut self) {
        let oldest = self.texts.front().map(|t| t.arrived);
        self.gaps
            .retain(|g| oldest.is_some_and(|o| o < g.back_seen));
    }

    /// Chiude il testo a pezzi in attesa, con i pezzi arrivati in ordine di
    /// `chunk_seq`.
    fn flush_pending_text(&mut self) {
        if let Some(p) = self.pending_text.take() {
            let bytes: Vec<u8> = p.chunks.into_values().flatten().collect();
            self.push_text(p.first_at, p.first_seen, p.board_ms, p.severity, &bytes);
        }
    }

    /// Torna com'era prima del primo messaggio, ma tiene i testi arrivati
    /// l'ultima volta da `since` in poi (con il loro conto, anche delle volte
    /// prima), le interruzioni cominciate da allora e il testo a pezzi in attesa
    /// cominciato da allora. `since` e gli arrivi sono sull'orologio monotono:
    /// l'ora di sistema non conta. Il worker la chiama quando la scheda è
    /// un'altra o è ripartita (riavvio confermato): i testi della scheda di
    /// adesso, o del suo avvio, restano, quelli di prima no.
    ///
    /// Restano anche i campi dell'heartbeat (armato, tipo, modo): sono
    /// l'ultima cosa che la scheda ha detto, e il prossimo heartbeat li
    /// sostituisce. Azzerarli darebbe un valore inventato: "disarmato" senza
    /// che la scheda l'abbia detto. `system_status` invece si dimentica, come la
    /// telemetria: un controllo non deve vedere lo stato del vecchio avvio, e
    /// `None` vuol dire solo "non noto". Resta la sessione di volo: dopo un
    /// riavvio la chiude `flight_rebooted`, e con un'altra scheda il worker
    /// la azzera.
    pub(crate) fn restart(&mut self, since: Instant) {
        let mut texts = std::mem::take(&mut self.texts);
        texts.retain(|t| t.arrived >= since);
        let mut gaps = std::mem::take(&mut self.gaps);
        gaps.retain(|g| g.lost_seen >= since);
        let pending_text = self.pending_text.take().filter(|p| p.first_seen >= since);
        *self = Vehicle {
            armed: self.armed,
            mav_type: self.mav_type,
            custom_mode: self.custom_mode,
            mode: self.mode,
            texts,
            gaps,
            pending_text,
            session: std::mem::take(&mut self.session),
            arrivals: std::mem::take(&mut self.arrivals),
            ..Vehicle::default()
        };
        self.prune_gaps();
    }

    /// La scheda è ripartita (riavvio confermato dal worker, dopo `restart`):
    /// il tempo da armato non continua, la traccia resta in vista con il
    /// tratto chiuso, l'ultima posizione nota resta (spec §2.5).
    pub(crate) fn flight_rebooted(&mut self) {
        self.session.on_reboot();
    }

    /// La scheda seguita è tornata dopo l'interruzione `gap` (dopo `Lost` o
    /// una riapertura: un silenzio vero o solo heartbeat mancanti), e non si sa
    /// che sia un'altra o che sia ripartita: come `restart`, ma tutti i testi
    /// restano (anche il testo a pezzi in attesa), e l'interruzione si segna fra
    /// quelli di prima e quelli di dopo. Una caduta del collegamento in volo non
    /// cancella la storia, né la sessione di volo (tempo da armato, traccia,
    /// ultima posizione nota). Se poi la scheda si rivela un'altra, o
    /// ripartita, `restart` toglie i testi di prima.
    ///
    /// Un riavvio della scheda durante un silenzio più lungo di 3 s (`Lost`:
    /// quasi tutti, ArduPilot riparte in più tempo) si riconosce dopo il
    /// ritorno: l'orologio di prima del silenzio resta, due `time_boot_ms`
    /// tornati indietro lo rivelano e la versione conferma che è la stessa
    /// scheda. Fino a lì la storia del vecchio avvio resta, sotto il silenzio;
    /// il riavvio riconosciuto (anche più corto, senza `Lost`) passa da
    /// `restart` e la toglie.
    pub(crate) fn resume(&mut self, gap: LinkGap) {
        *self = Vehicle {
            armed: self.armed,
            mav_type: self.mav_type,
            custom_mode: self.custom_mode,
            mode: self.mode,
            texts: std::mem::take(&mut self.texts),
            gaps: std::mem::take(&mut self.gaps),
            pending_text: self.pending_text.take(),
            session: std::mem::take(&mut self.session),
            arrivals: std::mem::take(&mut self.arrivals),
            ..Vehicle::default()
        };
        self.mark_gap(gap);
    }

    /// Segna l'interruzione `gap` fra i testi, senza toccare il resto: la ripresa
    /// corta (meno di 3 s, senza `Lost`) tiene la telemetria, e `resume` la
    /// azzera prima. Al più `MAX_TEXTS` interruzioni, solo quelle con un testo
    /// prima: al limite esce la più vecchia, e i testi prima e dopo di lei restano
    /// senza la sua riga.
    pub(crate) fn mark_gap(&mut self, gap: LinkGap) {
        if self.gaps.len() == MAX_TEXTS {
            self.gaps.pop_front();
        }
        self.gaps.push_back(gap);
        self.prune_gaps();
    }

    /// La scheda ha riconfermato la sua identità (lo stesso UID): ogni
    /// interruzione segnata finora è della stessa scheda (`LinkGap::confirmed`).
    /// I testi di prima delle riprese corte tornano attuali; dopo le interruzioni
    /// lunghe restano non attuali (`current_from`).
    pub(crate) fn confirm_gaps(&mut self) {
        for g in &mut self.gaps {
            g.confirmed = true;
        }
    }

    /// L'interruzione da cui i testi contano come attuali: la più recente fra
    /// quelle lunghe (`GapKind::Long`) e le riprese corte non ancora
    /// riconfermate. Le interruzioni dei soli heartbeat non nascondono niente: un
    /// testo arrivato senza un silenzio non è mai "di prima".
    fn current_from(&self) -> Option<&LinkGap> {
        self.gaps.iter().rev().find(|g| match g.kind {
            GapKind::HeartbeatsOnly => false,
            GapKind::Short => !g.confirmed,
            GapKind::Long => true,
        })
    }

    /// Il testo arrivato per ultimo, se è attuale (arrivato dopo `current_from`,
    /// la stessa regola di `prearm_messages`): l'"ultimo messaggio della scheda"
    /// da mostrare come di adesso. Uno di prima è nella storia, non è di adesso.
    pub fn last_current_text(&self) -> Option<&StatusText> {
        let back = self.current_since();
        self.texts
            .back()
            .filter(|t| back.is_none_or(|b| t.arrived >= b))
    }

    /// L'istante monotono da cui i testi della scheda sono attuali: il ritorno
    /// dopo l'interruzione di `current_from` (`LinkGap::back_seen`); `None` se
    /// nessuna interruzione li rende "di prima". Un testo arrivato prima
    /// (`StatusText::arrived` minore) non è una richiesta attuale della scheda:
    /// è la regola di `prearm_messages` e `last_current_text`, per chi filtra i
    /// testi da sé (la pagina Accelerometri).
    pub fn current_since(&self) -> Option<Instant> {
        self.current_from().map(|g| g.back_seen)
    }

    /// L'ora del ritorno dopo l'interruzione di `current_from`, se è entro
    /// `within` prima di `now`: in quel tempo `prearm_messages` non ha i motivi di
    /// prima, e chi li mostra lo dice.
    pub fn current_since_within(&self, now: SystemTime, within: Duration) -> Option<SystemTime> {
        self.current_from()
            .map(|g| g.back_at)
            .filter(|at| !wall_older_than(*at, now, within))
    }

    /// Dimentica tutto tranne la storia dei testi (testi, silenzi e il testo a
    /// pezzi in attesa) e la sessione di volo: il collegamento si riapre e la
    /// scheda che risponde si giudica dopo (`resume` se è la stessa, `restart`
    /// se è un'altra, e allora il worker azzera anche la sessione).
    pub(crate) fn keep_history(&mut self) {
        *self = Vehicle {
            texts: std::mem::take(&mut self.texts),
            gaps: std::mem::take(&mut self.gaps),
            pending_text: self.pending_text.take(),
            session: std::mem::take(&mut self.session),
            arrivals: std::mem::take(&mut self.arrivals),
            ..Vehicle::default()
        };
        // Il collegamento ha perso l'orologio della scheda: il tempo da
        // armato aspetta di nuovo la prova dello stesso avvio.
        self.session.on_reopen();
    }

    /// `Some(true)` se l'heartbeat dichiara un tipo di ArduCopter (un multirotore
    /// o l'elicottero), `Some(false)` per ogni altro tipo, `None` prima
    /// dell'heartbeat.
    pub fn is_copter(&self) -> Option<bool> {
        self.mav_type.map(is_copter_type)
    }

    /// `Some(true)` se il controllo pre-volo è presente, abilitato e superato.
    pub fn prearm_ok(&self) -> Option<bool> {
        let bit = MavSysStatusSensor::MAV_SYS_STATUS_PREARM_CHECK.bits();
        let s = &self.sensors;
        (s.present & bit != 0 && s.enabled & bit != 0).then_some(s.healthy & bit != 0)
    }

    /// La salute del sensore che il profilo chiama `key` (`imu0`, `baro1`, ...), letta
    /// dai bit di SYS_STATUS con la stessa regola di `prearm_ok`: sano se il bit è
    /// presente, abilitato e sano. `None` solo se `key` non è un sensore noto.
    ///
    /// ArduPilot manda un solo bit per tipo di sensore, sano se lo sono tutte le
    /// istanze: giroscopio e accelerometro per le due IMU, pressione assoluta per i
    /// due barometri. Quel bit vale allora per tutte le istanze (`shared`). Solo se la
    /// scheda segnala presenti anche il secondo giroscopio e il secondo accelerometro,
    /// le due IMU hanno ciascuna il proprio verdetto.
    pub fn sensor_health(&self, key: &str) -> Option<SensorHealth> {
        use MavSysStatusSensor as S;
        let first = S::MAV_SYS_STATUS_SENSOR_3D_GYRO | S::MAV_SYS_STATUS_SENSOR_3D_ACCEL;
        let second = S::MAV_SYS_STATUS_SENSOR_3D_GYRO2 | S::MAV_SYS_STATUS_SENSOR_3D_ACCEL2;
        let second_present = self.sensors.present & second.bits() == second.bits();
        let (bits, shared) = match key {
            "imu0" => (first, !second_present),
            "imu1" if second_present => (second, false),
            "imu1" => (first, true),
            "baro0" | "baro1" => (S::MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE, true),
            "mag0" => (S::MAV_SYS_STATUS_SENSOR_3D_MAG, false),
            "gps0" => (S::MAV_SYS_STATUS_SENSOR_GPS, false),
            _ => return None,
        };
        let bits = bits.bits();
        let s = &self.sensors;
        let state = if !self.sensors_seen {
            SensorState::Unknown
        } else if s.present & bits != bits {
            SensorState::NotPresent
        } else if s.enabled & bits != bits {
            SensorState::Disabled
        } else if s.healthy & bits == bits {
            SensorState::Healthy
        } else {
            SensorState::Unhealthy
        };
        Some(SensorHealth {
            state,
            shared,
            bits,
        })
    }

    /// I testi "PreArm:" arrivati l'ultima volta entro `within` prima di `now`
    /// (o dopo, con l'orologio tornato indietro), senza doppioni, ognuno nella
    /// riga più recente, dal più vecchio. Il prefisso è quello di
    /// `AP_Arming::check_failed` (`"PreArm: %s"`; `"Arm: %s"` durante un
    /// armamento, che qui non conta), letto su master: la scheda ha la
    /// 4.8.0-dev. ArduPilot ripete ogni 30 s circa i motivi ancora validi
    /// (`PREARM_DISPLAY_PERIOD`): quanto aspettare prima di non mostrarne uno come
    /// attuale lo sceglie chi chiama. Un motivo arrivato l'ultima volta prima
    /// dell'interruzione di `current_from` non è attuale, comunque sia vicino:
    /// dopo `Lost` o una riapertura la scheda può essere ripartita senza che si
    /// sia visto, e dopo una ripresa corta l'identità non è ancora riconfermata;
    /// un motivo ancora valido torna con la sua ripetizione.
    pub fn prearm_messages(&self, now: SystemTime, within: Duration) -> Vec<&StatusText> {
        let back = self.current_since();
        let mut out: Vec<&StatusText> = Vec::new();
        for t in self.texts.iter().rev() {
            if t.text.starts_with("PreArm:")
                && back.is_none_or(|b| t.arrived >= b)
                && !wall_older_than(t.at, now, within)
                && !out.iter().any(|o| o.text == t.text)
            {
                out.push(t);
            }
        }
        out.reverse();
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mavlink::dialects::ardupilotmega::*;
    use mavlink::types::CharArray;
    use std::sync::OnceLock;

    /// L'origine dell'orologio monotono dei test: `t(ms)` è `ms` dopo.
    fn t(ms: u64) -> Instant {
        static ORIGIN: OnceLock<Instant> = OnceLock::new();
        *ORIGIN.get_or_init(Instant::now) + Duration::from_millis(ms)
    }

    /// `m` all'istante 0 su tutti e due gli orologi.
    fn apply(v: &mut Vehicle, m: MavMessage) {
        v.apply(&m, t(0), at(0));
    }

    /// `m` a `ms` su tutti e due gli orologi.
    fn put(v: &mut Vehicle, m: &MavMessage, ms: u64) {
        v.apply(m, t(ms), at(ms));
    }

    fn text(s: &str) -> MavMessage {
        MavMessage::STATUSTEXT(STATUSTEXT_DATA {
            severity: MavSeverity::MAV_SEVERITY_WARNING,
            text: CharArray::from(s),
            ..STATUSTEXT_DATA::DEFAULT
        })
    }

    fn heartbeat(mavtype: MavType, custom_mode: u32) -> MavMessage {
        MavMessage::HEARTBEAT(HEARTBEAT_DATA {
            custom_mode,
            mavtype,
            base_mode: MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED,
            ..HEARTBEAT_DATA::DEFAULT
        })
    }

    /// Ogni testo porta l'istante monotono del suo ultimo arrivo, quello che
    /// il worker passa con il messaggio: un testo ripetuto quello della
    /// ripetizione, un testo a pezzi quello del primo pezzo, anche se si chiude
    /// dopo. Le calibrazioni lo confrontano con i loro istanti.
    #[test]
    fn each_text_carries_the_instant_of_its_last_arrival() {
        let mut v = Vehicle::default();
        let wall = SystemTime::UNIX_EPOCH;
        v.apply(&text("Calibration successful"), t(0), wall);
        assert_eq!(v.texts[0].arrived, t(0));
        v.apply(&text("Calibration successful"), t(5), wall);
        assert_eq!((v.texts.len(), v.texts[0].arrived), (1, t(5)));
        let full = "PreArm: Compass offsets too high, recalibrate the compass before flight";
        v.apply(&chunk(7, 0, &full[..50]), t(10), wall);
        v.apply(&chunk(7, 1, &full[50..]), t(20), wall);
        let long = v.texts.back().expect("testo");
        assert_eq!(long.text, full);
        assert_eq!(long.arrived, t(10));
    }

    fn home_msg(lat: i32, lon: i32, alt: i32) -> MavMessage {
        MavMessage::HOME_POSITION(HOME_POSITION_DATA {
            latitude: lat,
            longitude: lon,
            altitude: alt,
            ..HOME_POSITION_DATA::DEFAULT
        })
    }

    fn gps_fix(fix: GpsFixType) -> MavMessage {
        MavMessage::GPS_RAW_INT(GPS_RAW_INT_DATA {
            fix_type: fix,
            ..GPS_RAW_INT_DATA::DEFAULT
        })
    }

    #[test]
    fn attitude_carries_body_rates() {
        let mut v = Vehicle::default();
        apply(
            &mut v,
            MavMessage::ATTITUDE(ATTITUDE_DATA {
                rollspeed: 0.5,
                ..ATTITUDE_DATA::DEFAULT
            }),
        );
        assert_eq!(v.attitude_rates, Some([0.5, 0.0, 0.0]));
        // Scadono con l'assetto.
        v.expire(t(10_000));
        assert_eq!(v.attitude_rates, None);
    }

    #[test]
    fn gps_position_only_with_3d_fix() {
        let mut v = Vehicle::default();
        let gps = |fix_type, lat| {
            MavMessage::GPS_RAW_INT(GPS_RAW_INT_DATA {
                fix_type,
                lat,
                lon: 91_000_000,
                alt: 123_456,
                ..GPS_RAW_INT_DATA::DEFAULT
            })
        };
        apply(&mut v, gps(GpsFixType::GPS_FIX_TYPE_2D_FIX, 454_384_000));
        assert_eq!(v.gps_position, None);
        apply(&mut v, gps(GpsFixType::GPS_FIX_TYPE_3D_FIX, 454_384_000));
        let p = v.gps_position.expect("posizione con il fix 3D");
        assert!((p.lat_deg - 45.4384).abs() < 1e-7, "{p:?}");
        assert!((p.lon_deg - 9.1).abs() < 1e-7, "{p:?}");
        assert!((p.alt_msl_m - 123.456).abs() < 1e-4, "{p:?}");
        // Il fix che peggiora toglie la posizione.
        apply(&mut v, gps(GpsFixType::GPS_FIX_TYPE_2D_FIX, 454_384_000));
        assert_eq!(v.gps_position, None);
    }

    #[test]
    fn home_position_sets_home() {
        let mut v = Vehicle::default();
        assert_eq!(v.home, None);
        apply(&mut v, home_msg(455_000_000, 91_000_000, 123_000));
        assert_eq!(
            v.home,
            Some(Home {
                lat_e7: 455_000_000,
                lon_e7: 91_000_000,
                alt_mm: 123_000
            })
        );
    }

    /// Casa e `system_status` scadono come la telemetria: dodici periodi di
    /// HOME_POSITION (24 s a 0,5 Hz), il minimo di 3 s per l'heartbeat. Un
    /// valore scaduto è sconosciuto, non l'ultimo arrivato.
    #[test]
    fn home_and_system_status_expire() {
        let mut v = Vehicle::default();
        put(&mut v, &home_msg(1, 2, 3), 0);
        put(&mut v, &heartbeat(MavType::MAV_TYPE_QUADROTOR, 0), 0);
        put(&mut v, &gps_fix(GpsFixType::GPS_FIX_TYPE_3D_FIX), 0);
        assert!(v.system_status.is_some() && v.gps_good());
        assert!(!v.expire(t(3000)));
        assert!(v.expire(t(3001)));
        assert_eq!(v.system_status, None);
        // Il GPS (3 s) è scaduto con lui: senza fix il GPS non è buono.
        assert!(!v.gps_good());
        put(&mut v, &gps_fix(GpsFixType::GPS_FIX_TYPE_3D_FIX), 23_000);
        assert!(v.gps_good());
        assert!(!v.expire(t(24_000)));
        assert!(v.expire(t(24_001)));
        assert_eq!(v.home, None);
        assert!(!v.gps_good());
    }

    /// Un riavvio o un'altra scheda (`restart`), una riapertura del
    /// collegamento (`keep_history`) e una ripresa (`resume`) non tengono la
    /// casa né `system_status`: tornano con i messaggi nuovi.
    #[test]
    fn restart_and_resume_forget_home_and_system_status() {
        let mut v = Vehicle::default();
        apply(&mut v, home_msg(1, 2, 3));
        apply(&mut v, heartbeat(MavType::MAV_TYPE_QUADROTOR, 0));
        v.restart(t(0));
        assert_eq!((v.home, v.system_status), (None, None));
        apply(&mut v, home_msg(1, 2, 3));
        apply(&mut v, heartbeat(MavType::MAV_TYPE_QUADROTOR, 0));
        v.keep_history();
        assert_eq!((v.home, v.system_status), (None, None));
        apply(&mut v, home_msg(1, 2, 3));
        apply(&mut v, heartbeat(MavType::MAV_TYPE_QUADROTOR, 0));
        assert!(v.home.is_some() && v.system_status.is_some());
        v.resume(gap(200, 5000));
        assert_eq!((v.home, v.system_status), (None, None));
    }

    #[test]
    fn heartbeat_sets_mode_and_armed() {
        let mut v = Vehicle::default();
        apply(&mut v, heartbeat(MavType::MAV_TYPE_QUADROTOR, 5));
        assert_eq!(v.mode, Some("Loiter"));
        assert!(v.armed);
        assert_eq!(v.custom_mode, Some(5));
        assert_eq!(v.mav_type, Some(MavType::MAV_TYPE_QUADROTOR));
    }

    #[test]
    fn copter_mode_names_only_for_copters() {
        let mut v = Vehicle::default();
        // Prima dell'heartbeat non si sa niente.
        assert_eq!((v.mav_type, v.custom_mode, v.mode), (None, None, None));
        assert_eq!(v.is_copter(), None);
        for copter in [
            MavType::MAV_TYPE_TRICOPTER,
            MavType::MAV_TYPE_QUADROTOR,
            MavType::MAV_TYPE_HEXAROTOR,
            MavType::MAV_TYPE_OCTOROTOR,
            MavType::MAV_TYPE_COAXIAL,
            MavType::MAV_TYPE_HELICOPTER,
            MavType::MAV_TYPE_DECAROTOR,
            MavType::MAV_TYPE_DODECAROTOR,
        ] {
            apply(&mut v, heartbeat(copter, 6));
            assert_eq!(v.is_copter(), Some(true), "{copter:?}");
            assert_eq!(v.mode, Some("RTL"), "{copter:?}");
        }
        // Un aereo, un rover, un tipo generico: il modo resta un numero.
        for other in [
            MavType::MAV_TYPE_FIXED_WING,
            MavType::MAV_TYPE_GROUND_ROVER,
            MavType::MAV_TYPE_GENERIC,
            MavType::MAV_TYPE_VTOL_TAILSITTER_QUADROTOR,
        ] {
            apply(&mut v, heartbeat(other, 6));
            assert_eq!(v.is_copter(), Some(false), "{other:?}");
            assert_eq!((v.mav_type, v.custom_mode), (Some(other), Some(6)));
            assert_eq!(v.mode, None, "{other:?}");
        }
    }

    #[test]
    fn firmware_kind_is_read_by_range_with_its_offset() {
        let version = |kind: u32| {
            let mut v = Vehicle::default();
            apply(
                &mut v,
                MavMessage::AUTOPILOT_VERSION(AUTOPILOT_VERSION_DATA {
                    flight_sw_version: 0x0405_0700 | kind,
                    ..AUTOPILOT_VERSION_DATA::DEFAULT
                }),
            );
            v.firmware.expect("firmware")
        };
        let f = version(192);
        assert_eq!((f.major, f.minor, f.patch), (4, 5, 7));
        // I due capi di ogni intervallo.
        for (byte, kind) in [
            (0, FirmwareKind::Dev(0)),
            (63, FirmwareKind::Dev(63)),
            (64, FirmwareKind::Alpha(0)),
            (127, FirmwareKind::Alpha(63)),
            (128, FirmwareKind::Beta(0)),
            (129, FirmwareKind::Beta(1)),
            (191, FirmwareKind::Beta(63)),
            (192, FirmwareKind::Rc(0)),
            (254, FirmwareKind::Rc(62)),
            (255, FirmwareKind::Official),
        ] {
            assert_eq!(version(byte).kind, kind, "byte {byte}");
        }
    }

    #[test]
    fn prerelease_number_follows_ardupilot() {
        // beta2 = 129: lo scarto 1 è il secondo pre-rilascio.
        assert_eq!(FirmwareKind::Beta(1).prerelease(), Some(2));
        assert_eq!(FirmwareKind::Rc(62).prerelease(), Some(63));
        // Dev e alpha non hanno un numero: ArduPilot non li numera.
        assert_eq!(FirmwareKind::Dev(7).prerelease(), None);
        assert_eq!(FirmwareKind::Alpha(63).prerelease(), None);
        assert_eq!(FirmwareKind::Beta(63).prerelease(), Some(64));
        // Lo scarto 0 non dice se è il primo: nessun numero.
        assert_eq!(FirmwareKind::Beta(0).prerelease(), None);
        assert_eq!(FirmwareKind::Rc(0).prerelease(), None);
        assert_eq!(FirmwareKind::Official.prerelease(), None);
    }

    #[test]
    fn heartbeat_sets_system_status() {
        let mut v = Vehicle::default();
        assert_eq!(v.system_status, None);
        apply(
            &mut v,
            MavMessage::HEARTBEAT(HEARTBEAT_DATA {
                system_status: MavState::MAV_STATE_CRITICAL,
                ..HEARTBEAT_DATA::DEFAULT
            }),
        );
        assert_eq!(v.system_status, Some(5));
    }

    #[test]
    fn gps_good_needs_3d_fix_and_home() {
        let mut v = Vehicle::default();
        assert!(!v.gps_good());
        apply(&mut v, gps_fix(GpsFixType::GPS_FIX_TYPE_3D_FIX));
        assert!(!v.gps_good());
        apply(&mut v, gps_fix(GpsFixType::GPS_FIX_TYPE_2D_FIX));
        apply(&mut v, home_msg(1, 2, 3));
        assert!(!v.gps_good());
        apply(&mut v, gps_fix(GpsFixType::GPS_FIX_TYPE_3D_FIX));
        assert!(v.gps_good());
    }

    #[test]
    fn forget_home_clears_it() {
        let mut v = Vehicle::default();
        apply(&mut v, home_msg(1, 2, 3));
        v.forget_home();
        assert_eq!(v.home, None);
        // Dimenticata, non ha più una conferma che scada.
        assert!(!v.expire(t(24_001)));
    }

    #[test]
    fn groups_are_listed_in_declaration_order() {
        for (i, g) in GROUPS.into_iter().enumerate() {
            assert_eq!(g.index(), i, "{g:?}");
        }
    }

    #[test]
    fn system_status_is_forgotten_at_a_restart_unlike_the_heartbeat() {
        let mut v = Vehicle::default();
        let standby = MavMessage::HEARTBEAT(HEARTBEAT_DATA {
            system_status: MavState::MAV_STATE_STANDBY,
            custom_mode: 5,
            ..HEARTBEAT_DATA::DEFAULT
        });
        put(&mut v, &standby, 0);
        put(&mut v, &home_msg(1, 2, 3), 0);
        v.restart(t(100));
        // La casa e lo stato erano del vecchio avvio: non noti finché non
        // arrivano di nuovo. Il modo resta, come gli altri campi dell'heartbeat.
        assert_eq!((v.system_status, v.home), (None, None));
        assert_eq!(v.custom_mode, Some(5));
        put(&mut v, &standby, 200);
        assert_eq!(v.system_status, Some(3));
    }

    #[test]
    fn raw_imu_converts_units() {
        let mut v = Vehicle::default();
        apply(
            &mut v,
            MavMessage::RAW_IMU(RAW_IMU_DATA {
                xacc: -12,
                zacc: -1003,
                zgyro: 3,
                ..RAW_IMU_DATA::DEFAULT
            }),
        );
        let imu = v.imu[0].expect("imu");
        assert!((imu.acc_g[0] + 0.012).abs() < 1e-3);
        assert!((imu.acc_g[2] + 1.003).abs() < 1e-3);
        assert!((imu.gyro_dps[2] - 0.1719).abs() < 1e-3);
        assert!(v.imu[1].is_none());
    }

    #[test]
    fn samples_carry_the_board_time_in_ms() {
        let mut v = Vehicle::default();
        apply(
            &mut v,
            MavMessage::RAW_IMU(RAW_IMU_DATA {
                time_usec: 12_345_678,
                ..RAW_IMU_DATA::DEFAULT
            }),
        );
        apply(
            &mut v,
            MavMessage::SCALED_IMU2(SCALED_IMU2_DATA {
                time_boot_ms: 12_346,
                ..SCALED_IMU2_DATA::DEFAULT
            }),
        );
        apply(
            &mut v,
            MavMessage::SCALED_PRESSURE(SCALED_PRESSURE_DATA {
                time_boot_ms: 12_347,
                ..SCALED_PRESSURE_DATA::DEFAULT
            }),
        );
        apply(
            &mut v,
            MavMessage::SCALED_PRESSURE2(SCALED_PRESSURE2_DATA {
                time_boot_ms: 12_348,
                ..SCALED_PRESSURE2_DATA::DEFAULT
            }),
        );
        assert_eq!(v.imu[0].expect("imu").at_ms, 12_345);
        assert_eq!(v.imu[1].expect("imu2").at_ms, 12_346);
        assert_eq!(v.baro[0].expect("baro").at_ms, 12_347);
        assert_eq!(v.baro[1].expect("baro2").at_ms, 12_348);
    }

    #[test]
    fn imu_temperature_from_extension() {
        let mut v = Vehicle::default();
        apply(
            &mut v,
            MavMessage::RAW_IMU(RAW_IMU_DATA {
                temperature: 3862,
                ..RAW_IMU_DATA::DEFAULT
            }),
        );
        apply(
            &mut v,
            MavMessage::SCALED_IMU2(SCALED_IMU2_DATA {
                temperature: 0,
                ..SCALED_IMU2_DATA::DEFAULT
            }),
        );
        let t = v.imu[0].expect("imu").temp_c.expect("temp");
        assert!((t - 38.62).abs() < 1e-3);
        assert_eq!(v.imu[1].expect("imu2").temp_c, None);
        apply(
            &mut v,
            MavMessage::SCALED_IMU2(SCALED_IMU2_DATA {
                temperature: 4100,
                ..SCALED_IMU2_DATA::DEFAULT
            }),
        );
        assert_eq!(v.imu[1].expect("imu2").temp_c, Some(41.0));
    }

    #[test]
    fn gps_missing_hdop_is_none() {
        let mut v = Vehicle::default();
        let gps = |eph| {
            MavMessage::GPS_RAW_INT(GPS_RAW_INT_DATA {
                eph,
                fix_type: GpsFixType::GPS_FIX_TYPE_3D_FIX,
                satellites_visible: 9,
                ..GPS_RAW_INT_DATA::DEFAULT
            })
        };
        apply(&mut v, gps(120));
        let g = v.gps.expect("gps");
        assert_eq!(g.hdop, Some(1.2));
        assert_eq!((g.fix, g.sats), (3, Some(9)));
        apply(&mut v, gps(u16::MAX));
        assert_eq!(v.gps.expect("gps").hdop, None);
    }

    #[test]
    fn gps_unknown_satellites_are_none() {
        let mut v = Vehicle::default();
        apply(
            &mut v,
            MavMessage::GPS_RAW_INT(GPS_RAW_INT_DATA {
                fix_type: GpsFixType::GPS_FIX_TYPE_NO_FIX,
                satellites_visible: u8::MAX,
                ..GPS_RAW_INT_DATA::DEFAULT
            }),
        );
        let gps = v.gps.expect("gps");
        assert_eq!((gps.fix, gps.sats), (1, None));
    }

    #[test]
    fn prearm_from_sys_status_bit() {
        let mut v = Vehicle::default();
        assert_eq!(v.prearm_ok(), None);
        let bit = MavSysStatusSensor::MAV_SYS_STATUS_PREARM_CHECK;
        apply(
            &mut v,
            MavMessage::SYS_STATUS(SYS_STATUS_DATA {
                onboard_control_sensors_present: bit,
                onboard_control_sensors_enabled: bit,
                onboard_control_sensors_health: MavSysStatusSensor::empty(),
                ..SYS_STATUS_DATA::DEFAULT
            }),
        );
        assert_eq!(v.prearm_ok(), Some(false));
        apply(
            &mut v,
            MavMessage::SYS_STATUS(SYS_STATUS_DATA {
                onboard_control_sensors_present: bit,
                onboard_control_sensors_enabled: bit,
                onboard_control_sensors_health: bit,
                ..SYS_STATUS_DATA::DEFAULT
            }),
        );
        assert_eq!(v.prearm_ok(), Some(true));
    }

    fn sys_status(present: MavSysStatusSensor, healthy: MavSysStatusSensor) -> MavMessage {
        MavMessage::SYS_STATUS(SYS_STATUS_DATA {
            onboard_control_sensors_present: present,
            onboard_control_sensors_enabled: present,
            onboard_control_sensors_health: healthy,
            ..SYS_STATUS_DATA::DEFAULT
        })
    }

    fn state(v: &Vehicle, key: &str) -> SensorState {
        v.sensor_health(key).expect("sensore noto").state
    }

    #[test]
    fn sensor_health_shares_the_board_wide_bits() {
        use MavSysStatusSensor as S;
        let mut v = Vehicle::default();
        let gyro = S::MAV_SYS_STATUS_SENSOR_3D_GYRO;
        let accel = S::MAV_SYS_STATUS_SENSOR_3D_ACCEL;
        let mag = S::MAV_SYS_STATUS_SENSOR_3D_MAG;
        let baro = S::MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE;
        // Prima di ogni SYS_STATUS non si sa niente, mai "non presente".
        assert_eq!(state(&v, "imu0"), SensorState::Unknown);
        // Senza i bit del secondo giroscopio e accelerometro (come ArduPilot di solito):
        // le due IMU e i due barometri condividono il verdetto.
        apply(&mut v, sys_status(gyro | accel | mag | baro, gyro | mag));
        let imu0 = v.sensor_health("imu0").expect("imu0");
        let imu1 = v.sensor_health("imu1").expect("imu1");
        assert_eq!(imu0, imu1);
        assert!(imu0.state == SensorState::Unhealthy && imu0.shared);
        let (b0, b1) = (v.sensor_health("baro0"), v.sensor_health("baro1"));
        assert_eq!(b0, b1);
        assert!(b0.is_some_and(|b| b.state == SensorState::Unhealthy && b.shared));
        let mag = v.sensor_health("mag0").expect("mag0");
        assert!(mag.state == SensorState::Healthy && !mag.shared);
        // Il GPS non è tra i sensori presenti; una chiave sconosciuta non ha verdetto.
        assert_eq!(state(&v, "gps0"), SensorState::NotPresent);
        assert_eq!(v.sensor_health("lidar"), None);
    }

    #[test]
    fn sensor_health_tells_disabled_from_absent() {
        use MavSysStatusSensor as S;
        let mut v = Vehicle::default();
        let gps = S::MAV_SYS_STATUS_SENSOR_GPS;
        // GPS presente ma non abilitato.
        apply(
            &mut v,
            MavMessage::SYS_STATUS(SYS_STATUS_DATA {
                onboard_control_sensors_present: gps,
                onboard_control_sensors_enabled: S::empty(),
                onboard_control_sensors_health: gps,
                ..SYS_STATUS_DATA::DEFAULT
            }),
        );
        assert_eq!(state(&v, "gps0"), SensorState::Disabled);
        assert_eq!(state(&v, "mag0"), SensorState::NotPresent);
    }

    #[test]
    fn sensor_health_is_per_instance_when_the_board_reports_the_second_imu() {
        use MavSysStatusSensor as S;
        let mut v = Vehicle::default();
        let first = S::MAV_SYS_STATUS_SENSOR_3D_GYRO | S::MAV_SYS_STATUS_SENSOR_3D_ACCEL;
        let second = S::MAV_SYS_STATUS_SENSOR_3D_GYRO2 | S::MAV_SYS_STATUS_SENSOR_3D_ACCEL2;
        apply(&mut v, sys_status(first | second, first));
        let imu0 = v.sensor_health("imu0").expect("imu0");
        let imu1 = v.sensor_health("imu1").expect("imu1");
        assert!(imu0.state == SensorState::Healthy && !imu0.shared);
        assert!(imu1.state == SensorState::Unhealthy && !imu1.shared);
        assert_ne!(imu0.bits, imu1.bits);
    }

    #[test]
    fn prearm_messages_deduplicated() {
        let mut v = Vehicle::default();
        for _ in 0..3 {
            apply(&mut v, text("PreArm: RC not calibrated"));
        }
        apply(&mut v, text("PreArm: Compass not calibrated"));
        apply(&mut v, text("EKF3 IMU0 initialised"));
        assert_eq!(
            v.prearm_messages(SystemTime::UNIX_EPOCH, Duration::ZERO)
                .len(),
            2
        );
    }

    #[test]
    fn a_repeated_text_keeps_first_and_last_time_and_count() {
        let mut v = Vehicle::default();
        put(&mut v, &text("PreArm: RC not calibrated"), 0);
        put(&mut v, &text("EKF3 IMU0 initialised"), 100);
        put(&mut v, &text("PreArm: RC not calibrated"), 30_000);
        let texts: Vec<(&str, u32)> = v.texts.iter().map(|t| (t.text.as_str(), t.count)).collect();
        // Una riga per testo, nell'ordine dell'ultimo arrivo.
        assert_eq!(
            texts,
            [
                ("EKF3 IMU0 initialised", 1),
                ("PreArm: RC not calibrated", 2)
            ]
        );
        let rc = &v.texts[1];
        assert_eq!((rc.first_at, rc.at), (at(0), at(30_000)));
        let ekf = &v.texts[0];
        assert_eq!((ekf.first_at, ekf.at), (at(100), at(100)));
        // Lo stesso testo con un'altra gravità è un'altra riga.
        put(
            &mut v,
            &MavMessage::STATUSTEXT(STATUSTEXT_DATA {
                severity: MavSeverity::MAV_SEVERITY_CRITICAL,
                text: CharArray::from("PreArm: RC not calibrated"),
                ..STATUSTEXT_DATA::DEFAULT
            }),
            31_000,
        );
        assert_eq!(v.texts.len(), 3);
        assert_eq!(v.texts[2].count, 1);
    }

    #[test]
    fn prearm_reasons_only_if_seen_within_the_window() {
        let mut v = Vehicle::default();
        let window = Duration::from_secs(45);
        let names = |v: &Vehicle, ms| -> Vec<String> {
            v.prearm_messages(at(ms), window)
                .iter()
                .map(|t| t.text.clone())
                .collect()
        };
        put(&mut v, &text("PreArm: A"), 0);
        put(&mut v, &text("PreArm: B"), 20_000);
        put(&mut v, &text("Altro"), 21_000);
        assert_eq!(names(&v, 45_000), ["PreArm: A", "PreArm: B"]);
        // A, vista 45 s fa e non più ripetuta, non è più attuale.
        assert_eq!(names(&v, 45_001), ["PreArm: B"]);
        assert_eq!(names(&v, 65_000), ["PreArm: B"]);
        assert!(names(&v, 65_001).is_empty());
        // Ripetuta, torna attuale.
        put(&mut v, &text("PreArm: A"), 70_000);
        assert_eq!(names(&v, 70_000), ["PreArm: A"]);
        // Con l'orologio tornato indietro il testo resta.
        assert_eq!(names(&v, 69_000), ["PreArm: A"]);
    }

    #[test]
    fn battery_absent_values_stay_none() {
        let mut v = Vehicle::default();
        apply(
            &mut v,
            MavMessage::SYS_STATUS(SYS_STATUS_DATA {
                voltage_battery: u16::MAX,
                ..SYS_STATUS_DATA::DEFAULT
            }),
        );
        assert!(v.battery.is_none());
        let mut voltages = [u16::MAX; 10];
        voltages[0] = 3900;
        voltages[1] = 3950;
        apply(
            &mut v,
            MavMessage::BATTERY_STATUS(BATTERY_STATUS_DATA {
                voltages,
                current_battery: -1,
                current_consumed: 250,
                battery_remaining: -1,
                ..BATTERY_STATUS_DATA::DEFAULT
            }),
        );
        let b = v.battery.expect("battery");
        assert!((b.volt - 7.85).abs() < 1e-3);
    }

    fn chunk(id: u16, seq: u8, s: &str) -> MavMessage {
        MavMessage::STATUSTEXT(STATUSTEXT_DATA {
            id,
            chunk_seq: seq,
            text: CharArray::from(s),
            ..STATUSTEXT_DATA::DEFAULT
        })
    }

    #[test]
    fn long_statustext_reassembled() {
        let full = "PreArm: Compass offsets too high, recalibrate the compass before flight";
        assert!(full.len() > 50 && full.len() < 100);
        let mut v = Vehicle::default();
        apply(&mut v, chunk(7, 0, &full[..50]));
        assert!(v.texts.is_empty());
        apply(&mut v, chunk(7, 1, &full[50..]));
        assert_eq!(v.texts.len(), 1);
        assert_eq!(v.texts[0].text, full);
        let pre = v.prearm_messages(SystemTime::UNIX_EPOCH, Duration::ZERO);
        assert_eq!(pre.len(), 1);
        assert_eq!(pre[0].text, full);
    }

    #[test]
    fn short_statustext_id_zero_unchanged() {
        let mut v = Vehicle::default();
        apply(&mut v, text("PreArm: RC not calibrated"));
        assert_eq!(v.texts.len(), 1);
        assert_eq!(v.texts[0].text, "PreArm: RC not calibrated");
    }

    #[test]
    fn partial_statustext_flushed_on_new_id_and_timeout() {
        let mut v = Vehicle::default();
        let first = "a".repeat(50);
        apply(&mut v, chunk(1, 0, &first));
        apply(&mut v, chunk(2, 0, "b"));
        assert_eq!(v.texts.len(), 2);
        assert_eq!(v.texts[0].text, first);
        let mut v = Vehicle::default();
        put(&mut v, &chunk(3, 0, &first), 0);
        put(&mut v, &text("x"), 1500);
        assert_eq!(v.texts.len(), 2);
        assert_eq!(v.texts[0].text, first);
    }

    #[test]
    fn a_wall_clock_going_back_does_not_stop_the_expiry() {
        let mut v = Vehicle::default();
        v.apply(
            &MavMessage::ATTITUDE(ATTITUDE_DATA::DEFAULT),
            t(0),
            at(3_600_000),
        );
        v.apply(&chunk(3, 0, &"a".repeat(50)), t(0), at(3_600_000));
        // Un'ora indietro sull'orologio di sistema, 3,001 s avanti su quello
        // monotono: l'assetto scade e il testo a pezzi si chiude lo stesso.
        v.apply(&text("dopo"), t(3001), at(0));
        assert_eq!(v.attitude, None);
        let texts: Vec<&str> = v.texts.iter().map(|t| t.text.as_str()).collect();
        assert_eq!(texts, ["a".repeat(50).as_str(), "dopo"]);
        // E un orologio di sistema che salta avanti non fa scadere niente.
        v.apply(
            &MavMessage::ATTITUDE(ATTITUDE_DATA::DEFAULT),
            t(4000),
            at(4000),
        );
        v.apply(&text("avanti"), t(4100), at(10_000_000));
        assert!(v.attitude.is_some());
    }

    #[test]
    fn invalid_utf8_statustext_is_kept_and_empty_texts_are_not() {
        let mut v = Vehicle::default();
        let mut raw = [0u8; 50];
        raw[..4].copy_from_slice(&[b'A', 0xFF, b'B', b'C']);
        apply(
            &mut v,
            MavMessage::STATUSTEXT(STATUSTEXT_DATA {
                text: CharArray::new(raw),
                ..STATUSTEXT_DATA::DEFAULT
            }),
        );
        apply(&mut v, text(""));
        apply(&mut v, text("\x20\x20\x20"));
        let texts: Vec<&str> = v.texts.iter().map(|t| t.text.as_str()).collect();
        assert_eq!(texts, ["A\u{FFFD}BC"]);
    }

    #[test]
    fn gps_course_with_speed_and_its_sample() {
        let mut v = Vehicle::default();
        let gps = |time_usec, cog, vel| {
            MavMessage::GPS_RAW_INT(GPS_RAW_INT_DATA {
                time_usec,
                fix_type: GpsFixType::GPS_FIX_TYPE_3D_FIX,
                cog,
                vel,
                ..GPS_RAW_INT_DATA::DEFAULT
            })
        };
        apply(&mut v, gps(5_000_000, 35_550, 140));
        let c = v.gps_course.expect("rotta");
        assert_eq!(c.at_ms, 5_000);
        assert_eq!(c.cog_deg, Some(355.5));
        assert_eq!(c.speed_m_s, Some(1.4));
        // 65535 vuol dire «non noto».
        apply(&mut v, gps(5_200_000, u16::MAX, u16::MAX));
        let c = v.gps_course.expect("rotta");
        assert_eq!((c.cog_deg, c.speed_m_s), (None, None));
        // Scade con il GPS.
        v.expire(t(10_000));
        assert_eq!(v.gps_course, None);
    }

    #[test]
    fn the_second_compass_comes_from_scaled_imu2() {
        let mut v = Vehicle::default();
        let imu2 = |xmag, ymag, zmag| {
            MavMessage::SCALED_IMU2(SCALED_IMU2_DATA {
                zacc: -1000,
                xmag,
                ymag,
                zmag,
                ..SCALED_IMU2_DATA::DEFAULT
            })
        };
        apply(&mut v, imu2(0, 0, 0));
        assert_eq!(v.mag2_mgauss, None);
        apply(&mut v, imu2(150, -20, 410));
        assert_eq!(v.mag2_mgauss, Some([150.0, -20.0, 410.0]));
        v.expire(t(10_000));
        assert_eq!(v.mag2_mgauss, None);
    }

    #[test]
    fn mag_without_compass_stays_none() {
        let mut v = Vehicle::default();
        let raw_imu = |xmag, ymag, zmag| {
            MavMessage::RAW_IMU(RAW_IMU_DATA {
                zacc: -1000,
                xmag,
                ymag,
                zmag,
                ..RAW_IMU_DATA::DEFAULT
            })
        };
        apply(&mut v, raw_imu(0, 0, 0));
        assert_eq!(v.mag_mgauss, None);
        apply(&mut v, raw_imu(120, 0, -400));
        assert_eq!(v.mag_mgauss, Some([120.0, 0.0, -400.0]));
        // La bussola sparisce: di nuovo tre zeri.
        apply(&mut v, raw_imu(0, 0, 0));
        assert_eq!(v.mag_mgauss, None);
    }

    /// Tensione, corrente, consumo e carica di una batteria.
    type Readings = (f32, Option<f32>, Option<f32>, Option<u8>);

    /// La batteria com'è, tutti i campi dei valori.
    fn batt(v: &Vehicle) -> Option<Readings> {
        v.battery
            .map(|b| (b.volt, b.current_a, b.consumed_mah, b.remaining_pct))
    }

    fn battery_status(mv: u16, ca: i16, mah: i32, pct: i8) -> MavMessage {
        let mut voltages = [u16::MAX; 10];
        voltages[0] = mv;
        MavMessage::BATTERY_STATUS(BATTERY_STATUS_DATA {
            voltages,
            current_battery: ca,
            current_consumed: mah,
            battery_remaining: pct,
            ..BATTERY_STATUS_DATA::DEFAULT
        })
    }

    /// SYS_STATUS con il monitor della batteria configurato: su master il bit BATTERY è
    /// sempre presente e abilitato solo con un monitor.
    fn sys_status_battery(mv: u16, ca: i16, pct: i8) -> MavMessage {
        sys_status_monitor(mv, true, true, ca, pct)
    }

    fn sys_status_monitor(mv: u16, present: bool, enabled: bool, ca: i16, pct: i8) -> MavMessage {
        let bit = |on: bool| {
            if on {
                MavSysStatusSensor::MAV_SYS_STATUS_SENSOR_BATTERY
            } else {
                MavSysStatusSensor::empty()
            }
        };
        MavMessage::SYS_STATUS(SYS_STATUS_DATA {
            onboard_control_sensors_present: bit(present),
            onboard_control_sensors_enabled: bit(enabled),
            onboard_control_sensors_health: bit(enabled),
            voltage_battery: mv,
            current_battery: ca,
            battery_remaining: pct,
            ..SYS_STATUS_DATA::DEFAULT
        })
    }

    fn at(ms: u64) -> SystemTime {
        SystemTime::UNIX_EPOCH + Duration::from_millis(ms)
    }

    #[test]
    fn battery_absent_value_keeps_known() {
        let mut v = Vehicle::default();
        put(&mut v, &battery_status(11_100, 1520, 250, 80), 0);
        // Nessuna cella: resta la tensione di prima, ancora valida.
        put(&mut v, &battery_status(u16::MAX, -1, 260, -1), 1000);
        assert_eq!(batt(&v), Some((11.1, None, Some(260.0), None)));
        assert_eq!(v.battery.map(|b| b.volt_at), Some(t(0)));
        assert_eq!(v.battery.and_then(|b| b.current_at), None);
    }

    #[test]
    fn battery_status_minus_one_is_unknown() {
        let mut v = Vehicle::default();
        // −1 è «non noto» per il firmware (`send_battery_status`): mai zero.
        put(&mut v, &battery_status(11_100, -1, -1, -1), 0);
        assert_eq!(batt(&v), Some((11.1, None, None, None)));
        assert_eq!(v.battery.and_then(|b| b.current_at), None);
        put(&mut v, &battery_status(11_100, 150, 250, 80), 500);
        assert_eq!(batt(&v), Some((11.1, Some(1.5), Some(250.0), Some(80))));
        // Ogni messaggio porta il suo istante.
        assert_eq!(v.battery.map(|b| b.volt_at), Some(t(500)));
        assert_eq!(v.battery.and_then(|b| b.current_at), Some(t(500)));
        // Una corrente negativa vera (sensore con l'offset sbagliato) resta un dato.
        put(&mut v, &battery_status(11_100, -40, 250, 80), 1000);
        assert_eq!(batt(&v), Some((11.1, Some(-0.4), Some(250.0), Some(80))));
        // Il messaggio dopo, con −1, toglie i valori di prima.
        put(&mut v, &battery_status(11_100, -1, -1, -1), 1500);
        assert_eq!(batt(&v), Some((11.1, None, None, None)));
        assert_eq!(v.battery.and_then(|b| b.current_sample()), None);
        assert_eq!(v.battery.map(|b| b.volt_sample()), Some((t(1500), 11.1)));
    }

    #[test]
    fn battery_sys_status_fallback_gives_only_the_voltage() {
        let mut v = Vehicle::default();
        put(&mut v, &battery_status(11_100, 150, 250, 80), 0);
        // BATTERY_STATUS tace da più di 6 s: SYS_STATUS dà la tensione, e
        // corrente, consumo e carica di prima non restano.
        put(&mut v, &sys_status_battery(11_000, 500, 70), 6100);
        assert_eq!(batt(&v), Some((11.0, None, None, None)));
        assert_eq!(v.battery.map(|b| b.volt_at), Some(t(6100)));
        assert_eq!(v.battery.and_then(|b| b.current_at), None);
    }

    #[test]
    fn battery_extras_expire_with_the_battery_status() {
        let mut v = Vehicle::default();
        put(&mut v, &battery_status(11_100, 150, 250, 80), 0);
        // Un BATTERY_STATUS senza celle tiene la tensione, ma la corrente è sua.
        put(&mut v, &battery_status(u16::MAX, 160, 260, 79), 2000);
        assert_eq!(batt(&v), Some((11.1, Some(1.6), Some(260.0), Some(79))));
        // La tensione è del primo messaggio, la corrente del secondo.
        assert_eq!(v.battery.map(|b| b.volt_at), Some(t(0)));
        assert_eq!(v.battery.and_then(|b| b.current_at), Some(t(2000)));
        put(&mut v, &text("a"), 6000);
        assert_eq!(batt(&v), Some((11.1, Some(1.6), Some(260.0), Some(79))));
        // Oltre 6 s dalla tensione la batteria non c'è più.
        put(&mut v, &text("b"), 6001);
        assert_eq!(v.battery, None);
    }

    #[test]
    fn battery_status_is_preferred_over_sys_status() {
        let mut v = Vehicle::default();
        put(&mut v, &battery_status(11_100, 1520, 250, 80), 0);
        // SYS_STATUS mentre arriva BATTERY_STATUS: non conta.
        put(&mut v, &sys_status_battery(11_000, 500, 70), 1000);
        assert_eq!(batt(&v), Some((11.1, Some(15.2), Some(250.0), Some(80))));
        // Fino a 6 s di silenzio di BATTERY_STATUS non conta ancora.
        put(&mut v, &sys_status_battery(11_000, 500, 70), 6000);
        assert_eq!(batt(&v), Some((11.1, Some(15.2), Some(250.0), Some(80))));
        // BATTERY_STATUS tace da più di 6 s: vale SYS_STATUS.
        put(&mut v, &sys_status_battery(11_000, 500, 70), 6100);
        assert_eq!(batt(&v), Some((11.0, None, None, None)));
    }

    #[test]
    fn battery_status_replaces_the_sys_status_values() {
        let mut v = Vehicle::default();
        put(&mut v, &sys_status_battery(11_000, 500, 70), 0);
        // Arriva la fonte preferita, senza celle: la tensione di SYS_STATUS
        // non resta.
        put(&mut v, &battery_status(u16::MAX, -1, 250, -1), 500);
        assert_eq!(v.battery, None);
        put(&mut v, &battery_status(11_100, -1, 250, -1), 600);
        assert_eq!(batt(&v), Some((11.1, None, Some(250.0), None)));
    }

    #[test]
    fn sys_status_voltage_needs_a_battery_monitor() {
        // Monitor configurato: la tensione c'è.
        let mut v = Vehicle::default();
        put(&mut v, &sys_status_monitor(11_820, true, true, 31, 100), 0);
        assert_eq!(batt(&v), Some((11.82, None, None, None)));
        // Senza monitor master manda 0 mV con il bit presente e non abilitato: non è
        // una misura.
        let mut v = Vehicle::default();
        put(&mut v, &sys_status_monitor(0, true, false, -1, -1), 0);
        assert_eq!(v.battery, None);
        // Abilitato ma non presente: non è la prova di un monitor.
        put(
            &mut v,
            &sys_status_monitor(11_820, false, true, 31, 100),
            50,
        );
        assert_eq!(v.battery, None);
        // Né presente né abilitato (firmware senza batteria): nemmeno.
        put(&mut v, &sys_status_monitor(0, false, false, -1, -1), 100);
        assert_eq!(v.battery, None);
        // Con il monitor, UINT16_MAX resta «non nota».
        put(
            &mut v,
            &sys_status_monitor(u16::MAX, true, true, -1, -1),
            200,
        );
        assert_eq!(v.battery, None);
        // Un monitor tolto mentre si è collegati: la tensione di prima non resta.
        put(
            &mut v,
            &sys_status_monitor(11_000, true, true, 31, 100),
            300,
        );
        assert_eq!(batt(&v), Some((11.0, None, None, None)));
        put(&mut v, &sys_status_monitor(0, true, false, -1, -1), 400);
        assert_eq!(v.battery, None);
    }

    #[test]
    fn sys_status_alone_gives_the_battery() {
        let mut v = Vehicle::default();
        put(&mut v, &sys_status_battery(11_820, 31, 100), 0);
        assert_eq!(batt(&v), Some((11.82, None, None, None)));
        assert_eq!(v.battery.map(|b| b.volt_at), Some(t(0)));
    }

    #[test]
    fn a_frame_loop_averages_each_message_once() {
        use crate::calc::battery::{Averager, MIN_SAMPLES, WINDOW};
        let mut v = Vehicle::default();
        let mut volt = Averager::new(WINDOW, MIN_SAMPLES);
        let mut amp = Averager::new(WINDOW, MIN_SAMPLES);
        // Un messaggio ogni 500 ms per 5 s, e un fotogramma ogni 50 ms.
        for ms in (0..=5000).step_by(50) {
            if ms % 500 == 0 {
                put(&mut v, &battery_status(11_100, 150, 250, 80), ms);
            }
            volt.push(v.battery.map(|b| b.volt_sample()));
            amp.push(v.battery.and_then(|b| b.current_sample()));
        }
        assert_eq!(volt.mean(t(5000)).map(|m| m.samples), Ok(11));
        assert_eq!(amp.mean(t(5000)).map(|m| m.samples), Ok(11));
        // I messaggi si fermano: i fotogrammi dopo non tengono fresca la
        // lettura, anche se la batteria vale ancora.
        for ms in (5050..=7000).step_by(50) {
            put(&mut v, &text("x"), ms);
            volt.push(v.battery.map(|b| b.volt_sample()));
            amp.push(v.battery.and_then(|b| b.current_sample()));
        }
        assert!(v.battery.is_some());
        assert_eq!(
            volt.mean(t(7000)),
            Err(crate::calc::battery::AverageError::Stale)
        );
        assert_eq!(
            amp.mean(t(7000)),
            Err(crate::calc::battery::AverageError::Stale)
        );
    }

    #[test]
    fn battery_expires_after_6_s_without_confirmation() {
        let mut v = Vehicle::default();
        put(&mut v, &battery_status(11_100, 1520, 250, 80), 0);
        put(&mut v, &battery_status(11_000, -1, 260, -1), 2000);
        // A 6 s dall'ultima conferma vale ancora; oltre no.
        put(&mut v, &text("a"), 8000);
        assert_eq!(batt(&v), Some((11.0, None, Some(260.0), None)));
        put(&mut v, &text("b"), 8001);
        assert_eq!(v.battery, None);
    }

    /// Un flusso a un quarto della frequenza chiesta (come durante lo
    /// scaricamento dei parametri) con un messaggio perso: il valore resta.
    #[test]
    fn a_quarter_rate_stream_with_one_lost_message_keeps_its_value() {
        // 5 Hz a un quarto: ogni 800 ms; 2 Hz a un quarto: ogni 2000 ms.
        // Qui il terzo campo è il periodo del flusso rallentato, in ms.
        let cases: [Case; 2] = [
            (
                MavMessage::GPS_RAW_INT(GPS_RAW_INT_DATA::DEFAULT),
                |v| v.gps.is_some(),
                800,
            ),
            (
                sys_status(
                    MavSysStatusSensor::MAV_SYS_STATUS_PREARM_CHECK,
                    MavSysStatusSensor::empty(),
                ),
                |v| v.sensors_seen,
                2000,
            ),
        ];
        for (m, present, period) in cases {
            let name = m.message_name();
            let mut v = Vehicle::default();
            for k in 0..6 {
                // Il terzo messaggio va perso.
                if k != 2 {
                    put(&mut v, &m, k * period);
                }
                assert!(present(&v), "{name}: sparito al messaggio {k}");
                assert!(!v.expire(t(k * period + period - 1)), "{name}");
                assert!(present(&v), "{name}: sparito dopo il messaggio {k}");
            }
        }
    }

    /// Un messaggio di telemetria, la vista del valore che porta e quanto vale
    /// senza conferme (dodici periodi del flusso, almeno 3 s).
    type Case = (MavMessage, fn(&Vehicle) -> bool, u64);

    fn telemetry_cases() -> Vec<Case> {
        let sys = sys_status(
            MavSysStatusSensor::MAV_SYS_STATUS_PREARM_CHECK,
            MavSysStatusSensor::empty(),
        );
        let raw_imu = MavMessage::RAW_IMU(RAW_IMU_DATA {
            xmag: 100,
            ..RAW_IMU_DATA::DEFAULT
        });
        vec![
            (sys, |v| v.sensors_seen && v.prearm_ok().is_some(), 6000),
            (
                MavMessage::ATTITUDE(ATTITUDE_DATA::DEFAULT),
                |v| v.attitude.is_some(),
                3000,
            ),
            (
                MavMessage::GPS_RAW_INT(GPS_RAW_INT_DATA::DEFAULT),
                |v| v.gps.is_some(),
                3000,
            ),
            (raw_imu.clone(), |v| v.imu[0].is_some(), 3000),
            (raw_imu, |v| v.mag_mgauss.is_some(), 3000),
            (
                MavMessage::SCALED_IMU2(SCALED_IMU2_DATA::DEFAULT),
                |v| v.imu[1].is_some(),
                3000,
            ),
            (
                MavMessage::SCALED_PRESSURE(SCALED_PRESSURE_DATA::DEFAULT),
                |v| v.baro[0].is_some(),
                3000,
            ),
            (
                MavMessage::SCALED_PRESSURE2(SCALED_PRESSURE2_DATA::DEFAULT),
                |v| v.baro[1].is_some(),
                3000,
            ),
            (
                MavMessage::RC_CHANNELS(RC_CHANNELS_DATA::DEFAULT),
                |v| v.rc.is_some(),
                3000,
            ),
            (
                MavMessage::SERVO_OUTPUT_RAW(SERVO_OUTPUT_RAW_DATA::DEFAULT),
                |v| v.servo.is_some(),
                3000,
            ),
            (
                MavMessage::HOME_POSITION(HOME_POSITION_DATA::DEFAULT),
                |v| v.home.is_some(),
                24_000,
            ),
            (
                MavMessage::ATTITUDE(ATTITUDE_DATA::DEFAULT),
                |v| v.flight.attitude[1].is_some(),
                3000,
            ),
            (
                MavMessage::GLOBAL_POSITION_INT(GLOBAL_POSITION_INT_DATA::DEFAULT),
                |v| v.flight.position.is_some(),
                3000,
            ),
            (
                MavMessage::EKF_STATUS_REPORT(EKF_STATUS_REPORT_DATA::DEFAULT),
                |v| v.flight.ekf.is_some(),
                6000,
            ),
            (
                MavMessage::BATTERY_STATUS(BATTERY_STATUS_DATA::DEFAULT),
                |v| v.flight.power.is_some(),
                6000,
            ),
        ]
    }

    #[test]
    fn every_telemetry_value_expires_when_its_stream_stops() {
        for (m, present, valid_ms) in telemetry_cases() {
            let name = m.message_name();
            let mut v = Vehicle::default();
            put(&mut v, &m, 0);
            assert!(present(&v), "{name}: valore non letto");
            // L'orologio della scheda ha la sua scadenza (`BOARD_CLOCK_VALID`):
            // qui si guarda solo il valore.
            v.board_clock = None;
            // Fino al limite vale ancora; un istante dopo non c'è più.
            assert!(!v.expire(t(valid_ms)), "{name}: scaduto prima");
            assert!(present(&v), "{name}: scaduto prima");
            assert!(v.expire(t(valid_ms + 1)), "{name}: non scaduto");
            assert!(!present(&v), "{name}: non scaduto");
            // Un messaggio nuovo lo conferma di nuovo, per un'altra durata.
            put(&mut v, &m, valid_ms + 2);
            put(&mut v, &m, 2 * valid_ms);
            v.expire(t(3 * valid_ms));
            assert!(present(&v), "{name}: conferma non contata");
        }
    }

    #[test]
    fn expired_sensor_bits_say_nothing() {
        let mut v = Vehicle::default();
        let bit = MavSysStatusSensor::MAV_SYS_STATUS_SENSOR_3D_MAG;
        put(&mut v, &sys_status(bit, bit), 0);
        assert_eq!(state(&v, "mag0"), SensorState::Healthy);
        v.expire(t(6001));
        assert_eq!(state(&v, "mag0"), SensorState::Unknown);
        assert_eq!(v.sensors, SensorBits::default());
    }

    #[test]
    fn servo_outputs_keep_only_port_zero() {
        let mut v = Vehicle::default();
        let raw = |port: u8, servo1_raw: u16| {
            MavMessage::SERVO_OUTPUT_RAW(SERVO_OUTPUT_RAW_DATA {
                port,
                servo1_raw,
                ..SERVO_OUTPUT_RAW_DATA::DEFAULT
            })
        };
        // Le uscite 17-32 non cambiano `servo` e non lo confermano.
        put(&mut v, &raw(1, 1500), 0);
        assert_eq!(v.servo, None);
        assert_eq!(v.servo_at, None);
        put(&mut v, &raw(0, 1100), 100);
        assert_eq!(v.servo.map(|s| s[0]), Some(1100));
        assert_eq!(v.servo_at, Some(t(100)));
        put(&mut v, &raw(1, 1900), 200);
        assert_eq!(v.servo.map(|s| s[0]), Some(1100));
        assert_eq!(v.servo_at, Some(t(100)));
        // Scade 3 s dopo il messaggio con `port` 0: quello con `port` 1 non
        // lo ha confermato (da lui sono passati meno di 3 s).
        v.expire(t(3150));
        assert_eq!(v.servo, None);
        assert_eq!(v.servo_at, None);
    }

    #[test]
    fn expire_works_without_messages() {
        let mut v = Vehicle::default();
        put(&mut v, &battery_status(11_100, 1520, 250, 80), 0);
        put(&mut v, &chunk(7, 0, &"a".repeat(50)), 0);
        assert!(!v.expire(t(900)), "niente da cambiare prima del tempo");
        // Il testo a pezzi senza seguito si chiude dopo 1 s.
        assert!(v.expire(t(1000)));
        assert_eq!(v.texts.len(), 1);
        assert!(v.battery.is_some());
        // La batteria scade dopo 6 s dall'ultima conferma.
        assert!(!v.expire(t(6000)));
        assert!(v.expire(t(6001)));
        assert_eq!(v.battery, None);
    }

    #[test]
    fn statustext_of_exactly_100_bytes() {
        let full: String = ('a'..='z').cycle().take(100).collect();
        // Due pezzi pieni: nessuno dice di essere l'ultimo.
        let mut v = Vehicle::default();
        apply(&mut v, chunk(7, 0, &full[..50]));
        apply(&mut v, chunk(7, 1, &full[50..]));
        assert!(v.texts.is_empty());
        // Il testo dopo ha un altro id: il primo è chiuso.
        apply(&mut v, chunk(8, 0, "dopo"));
        let texts: Vec<&str> = v.texts.iter().map(|t| t.text.as_str()).collect();
        assert_eq!(texts, [full.as_str(), "dopo"]);

        // Il testo dopo riusa lo stesso id e riparte dal pezzo 0: anche così il
        // primo è chiuso, e i due testi restano separati.
        let mut v = Vehicle::default();
        apply(&mut v, chunk(7, 0, &full[..50]));
        apply(&mut v, chunk(7, 1, &full[50..]));
        apply(&mut v, chunk(7, 0, "dopo"));
        let texts: Vec<&str> = v.texts.iter().map(|t| t.text.as_str()).collect();
        assert_eq!(texts, [full.as_str(), "dopo"]);
    }

    #[test]
    fn battery_status_other_id_ignored() {
        let mut v = Vehicle::default();
        let mut voltages = [u16::MAX; 10];
        voltages[0] = 4000;
        apply(
            &mut v,
            MavMessage::BATTERY_STATUS(BATTERY_STATUS_DATA {
                id: 1,
                voltages,
                ..BATTERY_STATUS_DATA::DEFAULT
            }),
        );
        assert!(v.battery.is_none());
    }

    /// Ogni testo porta l'orologio della scheda del suo ultimo arrivo: il più
    /// recente `time_boot_ms` di questo avvio, nessuno prima del primo, e
    /// nessuno di un avvio di prima dopo `restart` o `resume`.
    #[test]
    fn a_text_carries_the_board_clock_of_its_arrival() {
        let attitude = |ms| {
            MavMessage::ATTITUDE(ATTITUDE_DATA {
                time_boot_ms: ms,
                ..ATTITUDE_DATA::DEFAULT
            })
        };
        let imu2 = |ms| {
            MavMessage::SCALED_IMU2(SCALED_IMU2_DATA {
                time_boot_ms: ms,
                ..SCALED_IMU2_DATA::DEFAULT
            })
        };
        let board_ms =
            |v: &Vehicle, s: &str| v.texts.iter().find(|t| t.text == s).map(|t| t.board_ms);
        let mut v = Vehicle::default();
        put(&mut v, &text("prima dell'orologio"), 0);
        assert_eq!(board_ms(&v, "prima dell'orologio"), Some(None));
        assert_eq!(v.board_clock(), None);
        put(&mut v, &attitude(4_000), 10);
        put(&mut v, &imu2(8_200), 20);
        put(&mut v, &text("PreArm: Accels inconsistent"), 30);
        assert_eq!(
            board_ms(&v, "PreArm: Accels inconsistent"),
            Some(Some(8_200))
        );
        assert_eq!(v.board_clock(), Some((8_200, t(20))));
        // Lo stesso testo di nuovo: l'orologio del nuovo arrivo.
        put(&mut v, &attitude(38_000), 40);
        put(&mut v, &text("PreArm: Accels inconsistent"), 50);
        assert_eq!(
            board_ms(&v, "PreArm: Accels inconsistent"),
            Some(Some(38_000))
        );
        // Un testo a pezzi prende l'orologio del primo pezzo.
        put(&mut v, &chunk(3, 0, &"a".repeat(50)), 60);
        put(&mut v, &attitude(39_000), 70);
        put(&mut v, &chunk(3, 1, "b"), 80);
        let long = format!("{}b", "a".repeat(50));
        assert_eq!(board_ms(&v, &long), Some(Some(38_000)));
        // Dopo un riavvio riconosciuto o una ripresa: nessun orologio, finché
        // la scheda non ne manda uno.
        v.restart(t(90));
        assert_eq!(v.board_clock(), None);
        put(&mut v, &text("dopo il riavvio"), 100);
        assert_eq!(board_ms(&v, "dopo il riavvio"), Some(None));
        put(&mut v, &attitude(1_200), 110);
        v.resume(LinkGap {
            lost_at: at(120),
            lost_seen: t(120),
            back_at: at(130),
            back_seen: t(130),
            kind: GapKind::Long,
            confirmed: false,
        });
        assert_eq!(v.board_clock(), None);
    }

    /// L'orologio della scheda vale solo se fresco: senza telemetria che lo
    /// porti da più di `BOARD_CLOCK_VALID` non si stampa su un testo nuovo.
    #[test]
    fn the_board_clock_goes_stale_when_its_telemetry_stops() {
        let attitude = MavMessage::ATTITUDE(ATTITUDE_DATA {
            time_boot_ms: 8_200,
            ..ATTITUDE_DATA::DEFAULT
        });
        let board_ms = |v: &Vehicle, s: &str| {
            v.texts
                .iter()
                .rev()
                .find(|t| t.text == s)
                .and_then(|t| t.board_ms)
        };
        let mut v = Vehicle::default();
        put(&mut v, &attitude, 1_000);
        put(&mut v, &text("fresco"), 2_900);
        assert_eq!(board_ms(&v, "fresco"), Some(8_200));
        assert_eq!(v.board_clock(), Some((8_200, t(1_000))));
        // Il flusso si è fermato: a 2,1 s il valore vecchio non si usa più.
        put(&mut v, &text("scaduto"), 3_100);
        assert_eq!(board_ms(&v, "scaduto"), None);
        assert_eq!(v.board_clock(), None);
        // Anche solo con il passare del tempo (il giro del worker).
        put(&mut v, &attitude, 4_000);
        assert!(v.board_clock().is_some());
        v.expire(t(6_100));
        assert_eq!(v.board_clock(), None);
        // Un testo a pezzi prende l'orologio fresco del primo pezzo.
        put(&mut v, &attitude, 7_000);
        put(&mut v, &chunk(4, 0, &"a".repeat(50)), 7_500);
        put(&mut v, &chunk(4, 1, "b"), 7_600);
        assert_eq!(board_ms(&v, &format!("{}b", "a".repeat(50))), Some(8_200));
    }

    #[test]
    fn restart_keeps_only_the_texts_since_the_board_came_back() {
        let mut v = Vehicle::default();
        put(&mut v, &heartbeat(MavType::MAV_TYPE_QUADROTOR, 5), 0);
        put(&mut v, &MavMessage::ATTITUDE(ATTITUDE_DATA::DEFAULT), 0);
        put(
            &mut v,
            &MavMessage::AUTOPILOT_VERSION(AUTOPILOT_VERSION_DATA::DEFAULT),
            0,
        );
        put(&mut v, &text("prima"), 100);
        put(&mut v, &text("di nuovo"), 200);
        put(&mut v, &text("dopo"), 5000);
        put(&mut v, &text("di nuovo"), 5100);
        // Un testo a pezzi cominciato prima e uno dopo il ritorno.
        let mut old = v.clone();
        put(&mut old, &chunk(8, 0, &"v".repeat(50)), 4999);
        old.restart(t(5000));
        assert!(old.pending_text.is_none());
        put(&mut v, &chunk(9, 0, &"a".repeat(50)), 5200);
        v.restart(t(5000));
        // L'ultimo heartbeat resta finché non ne arriva un altro.
        assert!(v.armed);
        assert_eq!(
            (v.mav_type, v.custom_mode, v.mode),
            (Some(MavType::MAV_TYPE_QUADROTOR), Some(5), Some("Loiter"))
        );
        assert_eq!((v.firmware, v.attitude), (None, None));
        let texts: Vec<(&str, u32)> = v.texts.iter().map(|t| (t.text.as_str(), t.count)).collect();
        assert_eq!(texts, [("dopo", 1), ("di nuovo", 2)]);
        // Il testo a pezzi cominciato dopo resta, e si chiude.
        v.expire(t(6200));
        assert_eq!(v.texts.back().map(|t| t.text.len()), Some(50));
    }

    #[test]
    fn restart_clears_flight_telemetry() {
        let mut v = Vehicle::default();
        put(
            &mut v,
            &MavMessage::GLOBAL_POSITION_INT(GLOBAL_POSITION_INT_DATA::DEFAULT),
            0,
        );
        put(
            &mut v,
            &MavMessage::EKF_STATUS_REPORT(EKF_STATUS_REPORT_DATA::DEFAULT),
            0,
        );
        put(&mut v, &battery_status(11_100, 1520, 250, 80), 0);
        put(&mut v, &MavMessage::ATTITUDE(ATTITUDE_DATA::DEFAULT), 0);
        assert!(v.flight.position.is_some() && v.flight.ekf.is_some());
        assert!(v.flight.power.is_some() && v.flight.attitude[1].is_some());
        // Dati del vecchio avvio, della scheda di prima del silenzio o di
        // un'altra: in tutti e tre i casi non valgono più.
        let mut resumed = v.clone();
        let mut reopened = v.clone();
        v.restart(t(100));
        assert_eq!(v.flight, FlightTelemetry::default());
        resumed.resume(LinkGap {
            lost_at: at(0),
            lost_seen: t(0),
            back_at: at(4000),
            back_seen: t(4000),
            kind: GapKind::Long,
            confirmed: false,
        });
        assert_eq!(resumed.flight, FlightTelemetry::default());
        reopened.keep_history();
        assert_eq!(reopened.flight, FlightTelemetry::default());
    }

    #[test]
    fn restart_resume_and_reopen_keep_the_flight_session() {
        let mut v = Vehicle::default();
        put(&mut v, &heartbeat(MavType::MAV_TYPE_QUADROTOR, 5), 0);
        put(
            &mut v,
            &MavMessage::EKF_STATUS_REPORT(EKF_STATUS_REPORT_DATA {
                flags: EkfStatusFlags::EKF_POS_HORIZ_ABS,
                ..EKF_STATUS_REPORT_DATA::DEFAULT
            }),
            0,
        );
        put(
            &mut v,
            &MavMessage::GLOBAL_POSITION_INT(GLOBAL_POSITION_INT_DATA {
                lat: 454_384_000,
                lon: 109_916_000,
                ..GLOBAL_POSITION_INT_DATA::DEFAULT
            }),
            100,
        );
        let session = |v: &Vehicle| {
            (
                v.session.arm_events,
                v.session.track.len(),
                v.session.track.revision(),
                v.session.last_fix,
            )
        };
        let before = session(&v);
        assert_eq!((before.0, before.1), (1, 1));
        assert!(before.3.is_some());
        // La sessione è della scheda: un riavvio, un ritorno dopo un silenzio
        // e una riapertura del TCP la tengono (il worker la azzera quando la
        // scheda è un'altra).
        let mut resumed = v.clone();
        let mut reopened = v.clone();
        v.restart(t(200));
        assert_eq!(session(&v), before);
        resumed.resume(gap(200, 4000));
        assert_eq!(session(&resumed), before);
        reopened.keep_history();
        assert_eq!(session(&reopened), before);
        // Dopo la riapertura il veicolo non ha ancora un heartbeat, ma la
        // scheda armata che torna non è un armamento nuovo.
        put(
            &mut reopened,
            &heartbeat(MavType::MAV_TYPE_QUADROTOR, 5),
            4100,
        );
        assert_eq!(session(&reopened), before);
    }

    #[test]
    fn flight_rebooted_ends_the_timer_and_keeps_the_last_fix() {
        let mut v = Vehicle::default();
        put(
            &mut v,
            &MavMessage::HEARTBEAT(HEARTBEAT_DATA {
                mavtype: MavType::MAV_TYPE_QUADROTOR,
                base_mode: MavModeFlag::empty(),
                ..HEARTBEAT_DATA::DEFAULT
            }),
            0,
        );
        put(&mut v, &heartbeat(MavType::MAV_TYPE_QUADROTOR, 5), 1000);
        assert_eq!(v.session.armed_since, Some(t(1000)));
        v.session.last_fix = Some(crate::flight::session::LastFix {
            at: LatLon::new(45.0, 10.0).expect("punto di prova valido"),
            seen: t(1000),
            wall: at(1000),
        });
        let last_fix = v.session.last_fix;
        v.flight_rebooted();
        assert_eq!(v.session.armed_since, None);
        assert_eq!(v.session.last_fix, last_fix);
    }

    #[test]
    fn restart_ignores_the_wall_clock() {
        let mut v = Vehicle::default();
        // Un testo vecchio con l'ora di sistema avanti di un'ora, e uno nuovo
        // dopo che l'orologio di sistema è tornato indietro di un'ora.
        v.apply(&text("vecchio"), t(100), at(3_700_000));
        v.apply(&chunk(4, 0, &"v".repeat(50)), t(200), at(3_700_000));
        v.apply(&text("nuovo"), t(5100), at(0));
        v.restart(t(5000));
        let texts: Vec<&str> = v.texts.iter().map(|t| t.text.as_str()).collect();
        // Il testo a pezzi di prima si è chiuso con il testo nuovo, e va
        // con quelli di prima.
        assert_eq!(texts, ["nuovo"]);
        assert!(v.pending_text.is_none());
    }

    #[test]
    fn texts_are_capped() {
        let mut v = Vehicle::default();
        for i in 0..250 {
            apply(&mut v, text(&format!("m{i}")));
        }
        assert_eq!(v.texts.len(), MAX_TEXTS);
        assert_eq!(v.texts.front().map(|t| t.text.as_str()), Some("m50"));
    }

    /// Il silenzio fra `lost` e `back` ms, nei due orologi.
    fn gap(lost: u64, back: u64) -> LinkGap {
        gap_of(GapKind::Long, lost, back)
    }

    /// Un'interruzione di tipo `kind` fra `lost` e `back` ms, nei due orologi.
    fn gap_of(kind: GapKind, lost: u64, back: u64) -> LinkGap {
        LinkGap {
            lost_at: at(lost),
            lost_seen: t(lost),
            back_at: at(back),
            back_seen: t(back),
            kind,
            confirmed: false,
        }
    }

    #[test]
    fn what_counts_as_current_depends_on_the_kind_of_interruption() {
        let window = Duration::from_secs(45);
        let last = |v: &Vehicle| v.last_current_text().map(|t| t.text.clone());
        let reasons = |v: &Vehicle, ms| {
            v.prearm_messages(at(ms), window)
                .iter()
                .map(|t| t.text.clone())
                .collect::<Vec<_>>()
        };
        // Solo heartbeat mancanti: niente di nascosto, mai.
        let mut v = Vehicle::default();
        put(&mut v, &text("PreArm: A"), 100);
        v.mark_gap(gap_of(GapKind::HeartbeatsOnly, 50, 2_200));
        assert_eq!(last(&v).as_deref(), Some("PreArm: A"));
        assert_eq!(reasons(&v, 3_000), ["PreArm: A"]);
        assert_eq!(v.current_since_within(at(3_000), window), None);
        assert_eq!(v.current_since(), None);
        // Ripresa corta: nascosto finché l'identità non è riconfermata.
        let mut v = Vehicle::default();
        put(&mut v, &text("PreArm: A"), 100);
        v.mark_gap(gap_of(GapKind::Short, 150, 2_500));
        assert_eq!(last(&v), None);
        assert!(reasons(&v, 3_000).is_empty());
        assert_eq!(v.current_since_within(at(3_000), window), Some(at(2_500)));
        assert_eq!(v.current_since(), Some(t(2_500)));
        v.confirm_gaps();
        assert_eq!(last(&v).as_deref(), Some("PreArm: A"));
        assert_eq!(reasons(&v, 3_000), ["PreArm: A"]);
        assert_eq!(v.current_since_within(at(3_000), window), None);
        assert_eq!(v.current_since(), None);
        // Dopo Lost: nascosto anche dopo la conferma, e una ripresa corta
        // riconfermata dopo non lo fa tornare.
        let mut v = Vehicle::default();
        put(&mut v, &text("PreArm: A"), 100);
        v.mark_gap(gap_of(GapKind::Long, 150, 5_000));
        put(&mut v, &text("PreArm: B"), 6_000);
        v.mark_gap(gap_of(GapKind::Short, 6_100, 8_500));
        v.confirm_gaps();
        assert_eq!(last(&v).as_deref(), Some("PreArm: B"));
        assert_eq!(reasons(&v, 9_000), ["PreArm: B"]);
        assert_eq!(v.current_since_within(at(9_000), window), Some(at(5_000)));
        assert_eq!(v.current_since(), Some(t(5_000)));
    }

    #[test]
    fn resume_keeps_every_text_and_marks_the_silence() {
        let mut v = Vehicle::default();
        put(&mut v, &heartbeat(MavType::MAV_TYPE_QUADROTOR, 5), 0);
        put(&mut v, &MavMessage::ATTITUDE(ATTITUDE_DATA::DEFAULT), 0);
        put(&mut v, &text("prima"), 100);
        put(&mut v, &chunk(8, 0, &"v".repeat(50)), 150);
        v.resume(gap(200, 5000));
        // La telemetria si azzera, l'ultimo heartbeat resta.
        assert_eq!(v.attitude, None);
        assert!(v.armed);
        assert_eq!(v.mode, Some("Loiter"));
        // I testi restano tutti, anche quello a pezzi, che si chiude.
        put(&mut v, &text("dopo"), 5100);
        let texts: Vec<&str> = v.texts.iter().map(|t| t.text.as_str()).collect();
        assert_eq!(texts, ["prima", "v".repeat(50).as_str(), "dopo"]);
        assert_eq!(v.gaps, [gap(200, 5000)]);
        assert!(v.texts[1].arrived < v.gaps[0].back_seen);
        assert!(v.texts[2].arrived >= v.gaps[0].back_seen);
    }

    #[test]
    fn a_silence_with_no_text_before_it_is_not_kept() {
        let mut v = Vehicle::default();
        // Nessun testo prima: il silenzio non separa niente.
        v.resume(gap(100, 200));
        assert!(v.gaps.is_empty());
        put(&mut v, &text("a"), 300);
        v.resume(gap(400, 500));
        assert_eq!(v.gaps.len(), 1);
        // L'unico testo di prima torna dopo: passa in fondo, e prima del
        // silenzio non resta niente.
        put(&mut v, &text("a"), 600);
        assert!(v.gaps.is_empty());
        assert_eq!(v.texts[0].count, 2);
    }

    #[test]
    fn the_silences_leave_with_the_texts_before_them() {
        let mut v = Vehicle::default();
        put(&mut v, &text("m0"), 0);
        v.resume(gap(1, 2));
        for i in 1..=MAX_TEXTS {
            put(&mut v, &text(&format!("m{i}")), 2 + i as u64);
        }
        // "m0" è uscito: il silenzio dopo di lui non separa più niente.
        assert_eq!(v.texts.front().map(|t| t.text.as_str()), Some("m1"));
        assert!(v.gaps.is_empty());
        // Al più `MAX_TEXTS` silenzi, anche se ognuno ha testi prima.
        for i in 0..MAX_TEXTS as u64 + 10 {
            v.resume(gap(1000 + 2 * i, 1001 + 2 * i));
        }
        assert_eq!(v.gaps.len(), MAX_TEXTS);
        assert_eq!(v.gaps.back(), Some(&gap(1000 + 2 * 209, 1001 + 2 * 209)));
    }

    /// `clear_texts` toglie testi e interruzioni; un testo che arriva dopo riparte da uno.
    #[test]
    fn clear_texts_empties_the_history() {
        let mut v = Vehicle::default();
        let (at, now) = (SystemTime::now(), Instant::now());
        v.push_text(at, now, None, 4, b"PreArm: RC not found");
        v.push_text(at, now, None, 4, b"PreArm: RC not found");
        v.clear_texts();
        assert!(v.texts.is_empty() && v.gaps.is_empty());
        v.push_text(at, now, None, 4, b"PreArm: RC not found");
        assert_eq!(v.texts.front().map(|t| t.count), Some(1));
    }
    #[test]
    fn restart_drops_the_silences_before_it() {
        let mut v = Vehicle::default();
        put(&mut v, &text("vecchio"), 0);
        v.resume(gap(100, 200));
        put(&mut v, &text("dopo il buco"), 300);
        v.resume(gap(400, 500));
        put(&mut v, &text("ultimo"), 600);
        // Riavvio dal primo segno a 250: il primo silenzio era del vecchio
        // avvio, il secondo è venuto dopo.
        v.restart(t(250));
        let texts: Vec<&str> = v.texts.iter().map(|t| t.text.as_str()).collect();
        assert_eq!(texts, ["dopo il buco", "ultimo"]);
        assert_eq!(v.gaps, [gap(400, 500)]);
    }

    #[test]
    fn a_prearm_reason_from_before_the_silence_is_not_current() {
        let mut v = Vehicle::default();
        let window = Duration::from_secs(45);
        put(&mut v, &text("PreArm: Prima"), 0);
        // Un silenzio di 10 s: il motivo è ancora nella finestra, ma è di
        // prima del silenzio.
        v.resume(gap(100, 10_000));
        assert!(v.prearm_messages(at(10_000), window).is_empty());
        // Ripetuto dopo il ritorno, torna attuale.
        put(&mut v, &text("PreArm: Prima"), 12_000);
        let names: Vec<&str> = v
            .prearm_messages(at(12_000), window)
            .iter()
            .map(|t| t.text.as_str())
            .collect();
        assert_eq!(names, ["PreArm: Prima"]);
    }

    #[test]
    fn mark_gap_keeps_the_telemetry_and_the_last_text_is_only_after_the_return() {
        let mut v = Vehicle::default();
        put(&mut v, &MavMessage::ATTITUDE(ATTITUDE_DATA::DEFAULT), 0);
        put(&mut v, &text("prima"), 10);
        assert_eq!(
            v.last_current_text().map(|t| t.text.as_str()),
            Some("prima")
        );
        v.mark_gap(gap(20, 2_500));
        assert!(v.attitude.is_some());
        // Il testo di prima è nella storia, non è l'ultimo di adesso.
        assert!(v.last_current_text().is_none());
        put(&mut v, &text("dopo"), 2_600);
        assert_eq!(v.last_current_text().map(|t| t.text.as_str()), Some("dopo"));
    }

    #[test]
    fn the_return_is_recent_only_within_the_window() {
        let mut v = Vehicle::default();
        let window = Duration::from_secs(45);
        assert_eq!(v.current_since_within(at(0), window), None);
        put(&mut v, &text("a"), 0);
        v.mark_gap(gap(100, 10_000));
        assert_eq!(v.current_since_within(at(30_000), window), Some(at(10_000)));
        assert_eq!(v.current_since_within(at(55_000), window), Some(at(10_000)));
        assert_eq!(v.current_since_within(at(55_001), window), None);
    }

    #[test]
    fn keep_history_forgets_everything_but_the_texts() {
        let mut v = Vehicle::default();
        put(&mut v, &heartbeat(MavType::MAV_TYPE_QUADROTOR, 5), 0);
        put(&mut v, &text("a"), 10);
        v.resume(gap(20, 30));
        put(&mut v, &text("b"), 40);
        v.keep_history();
        assert_eq!((v.mav_type, v.mode, v.armed), (None, None, false));
        assert_eq!(v.texts.len(), 2);
        assert_eq!(v.gaps.len(), 1);
    }

    #[test]
    fn heartbeat_and_rc_channels_keep_their_arrival() {
        let mut v = Vehicle::default();
        assert_eq!((v.heartbeat_at, v.rc_at), (None, None));
        put(&mut v, &heartbeat(MavType::MAV_TYPE_QUADROTOR, 5), 10);
        put(
            &mut v,
            &MavMessage::RC_CHANNELS(RC_CHANNELS_DATA::DEFAULT),
            20,
        );
        assert_eq!((v.heartbeat_at, v.rc_at), (Some(t(10)), Some(t(20))));
        // Un altro con gli stessi valori: l'arrivo cambia lo stesso.
        put(&mut v, &heartbeat(MavType::MAV_TYPE_QUADROTOR, 5), 1010);
        assert_eq!(v.heartbeat_at, Some(t(1010)));
        // I canali scadono, e con loro il loro arrivo.
        assert!(v.expire(t(20 + 3001)));
        assert_eq!((v.rc, v.rc_at), (None, None));
    }

    /// Ogni HEARTBEAT e ogni RC_CHANNELS ha il suo arrivo in `arrivals`, anche due
    /// fra due letture e a valori fermi, con il conto di tutti: chi ha letto fino a
    /// `n` trova i nuovi dopo `n`, e una scadenza, una ripresa, un riavvio o una
    /// riapertura non li tolgono. Oltre `ARRIVALS_KEPT` esce il più vecchio, e il
    /// conto dice quanti sono arrivati lo stesso.
    #[test]
    fn every_heartbeat_and_rc_channels_has_its_arrival() {
        let mut v = Vehicle::default();
        let rc = |c: u16| {
            MavMessage::RC_CHANNELS(RC_CHANNELS_DATA {
                chan1_raw: c,
                chan4_raw: c + 3,
                chan5_raw: 2000,
                ..RC_CHANNELS_DATA::DEFAULT
            })
        };
        put(&mut v, &heartbeat(MavType::MAV_TYPE_QUADROTOR, 5), 10);
        put(&mut v, &rc(1500), 20);
        put(&mut v, &rc(1500), 40);
        let seen = (v.arrivals.beat_count, v.arrivals.echo_count);
        assert_eq!(seen, (1, 2));
        put(&mut v, &heartbeat(MavType::MAV_TYPE_QUADROTOR, 9), 60);
        put(&mut v, &rc(1100), 80);
        put(&mut v, &rc(1200), 100);
        let beats: Vec<BeatArrival> = v.arrivals.beats_after(seen.0).copied().collect();
        assert_eq!(
            beats,
            vec![BeatArrival {
                at: t(60),
                armed: true,
                mode: 9,
                system_status: 0,
            }]
        );
        let echoes: Vec<EchoArrival> = v.arrivals.echoes_after(seen.1).copied().collect();
        assert_eq!(
            echoes,
            vec![
                EchoArrival {
                    at: t(80),
                    ch: [1100, 0, 0, 1103],
                },
                EchoArrival {
                    at: t(100),
                    ch: [1200, 0, 0, 1203],
                },
            ]
        );
        // La scadenza dei canali, la ripresa, il riavvio, la riapertura: restano.
        assert!(v.expire(t(100 + 3001)));
        v.resume(gap(3200, 3300));
        v.restart(t(3300));
        v.keep_history();
        assert_eq!((v.arrivals.beat_count, v.arrivals.echo_count), (2, 4));
        assert_eq!(v.arrivals.echoes_after(0).count(), 4);
        // Oltre il limite: i più vecchi escono, il conto li conta.
        for i in 0..ARRIVALS_KEPT as u64 {
            put(&mut v, &rc(1000), 4000 + i);
        }
        assert_eq!(v.arrivals.echo_count, 4 + ARRIVALS_KEPT as u64);
        assert_eq!(v.arrivals.echoes.len(), ARRIVALS_KEPT);
        assert_eq!(v.arrivals.echoes_after(0).count(), ARRIVALS_KEPT);
        assert_eq!(
            v.arrivals.echoes_after(v.arrivals.echo_count - 1).count(),
            1
        );
        assert_eq!(v.arrivals.echoes_after(v.arrivals.echo_count).count(), 0);
    }
}
