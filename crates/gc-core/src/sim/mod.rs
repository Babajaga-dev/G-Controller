//! Veicolo finto su UDP, per i test e per l'avvio `--sim`. Manda l'heartbeat
//! di ArduCopter, registra i messaggi che riceve, conferma i COMMAND_LONG e
//! serve i parametri (PARAM_REQUEST_LIST e PARAM_REQUEST_READ) e accetta PARAM_SET
//! rispondendo come ArduPilot `master` (4.8.0-dev): PARAM_VALUE con indice
//! 65535; PARAM_ERROR per un nome ignoto; per NaN o infinito, e per un
//! parametro di sola lettura che conosce (dopo «Param write denied»), seguito
//! dal PARAM_VALUE con il valore di adesso (vedi `apply_set`). Come la scheda
//! vera, manda la telemetria solo se la GCS la chiede (vedi `Telemetry`): senza
//! richieste resta il solo heartbeat. Dopo un riavvio gli intervalli chiesti
//! sono persi, come nella RAM della scheda, e partono solo i gruppi di flussi
//! dei suoi parametri `MAV1_*` (`Telemetry::boot_streams`; di fabbrica 0 per
//! Copter, solo heartbeat; nel dump del banco `MAV1_EXTRA1` 4, `MAV1_RAW_SENS`
//! 2 e gli altri). All'accensione del finto invece niente parte senza
//! richieste, anche con quei parametri: il lato severo, la GCS deve chiedere
//! i flussi. I ganci `forget_streams` e `ignore_stream_requests` fanno tacere
//! i flussi con l'heartbeat vivo, senza riavvio. Il riavvio di fabbrica è
//! muto; con il gancio `boot_heartbeats` la scheda che si avvia manda
//! l'heartbeat in `MAV_STATE_BOOT` a 1 Hz, come la callback del ritardo di
//! master.
//!
//! Le calibrazioni e il riavvio della scheda stanno nei risponditori
//! (`Responder`): `accel` per accelerometri, livello e giroscopi, `mag` per
//! la calibrazione di bordo della bussola, `Reboot` per
//! `MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN`, `motors` per la prova motori e la
//! calibrazione degli ESC (l'unico che scrive le uscite, `SimState::servo`, e
//! i motori armati dalla prova, `SimState::test_armed`: l'heartbeat dice
//! armata con il modello o con la prova). Ciclo, telemetria e risponditori
//! condividono lo stato della scheda (`SimState`). Il finto produce solo
//! messaggi della scheda: non tocca mai lo stato della GCS.
//!
//! Per le pagine di configurazione: la batteria vera del banco, letta con i
//! moltiplicatori della scheda come il firmware (`FakeVehicle::set_true_battery`,
//! vedi `battery`), e i parametri del filtro notch, che compaiono solo dopo
//! `INS_HNTCH_ENABLE` 1 e un riavvio, o subito con
//! `FakeVehicle::notch_visible_at_once` (vedi `notch`).
//!
//! Il simulatore dell'app (`FakeVehicle::try_simulator`) parte con una scheda già
//! configurata (`SimBoard::Configured`, `simulator_board`) e con memoria: i parametri
//! che accetta finiscono in un file `.parm` (`SimMemory`, vedi `memory`) e al prossimo
//! avvio la scheda è com'era; `FakeVehicle::reset_board` la riporta ai consigliati o
//! a una scheda nuova, di fabbrica (`SimBoard::New`), come un riavvio.
//!
//! A comando vola (`FakeVehicle::fly` e gli altri metodi del volo, vedi `sim::flight`):
//! decollo, giro, ritorno e atterraggio, GPS perso, failsafe della radio, dell'EKF e della
//! batteria. Il finto di fabbrica parte come una scheda appena accesa (fix e posizione
//! dopo l'allineamento); `start_aligned` lo fa partire già allineato.
//!
//! Il lato del pilota è il modello di ArduCopter (`CopterModel`, in `copter`):
//! il ciclo gli passa MANUAL_CONTROL, l'HEARTBEAT della GCS (con il sysid del
//! mittente) e i COMMAND_LONG di modo, armamento, funzioni ausiliarie e
//! decollo, e manda le sue risposte; gli altri COMMAND_LONG hanno l'ACK
//! generico (`set_ack`). Le risposte del modello si perdono con il gancio
//! `set_command_ack_lost` («scheda armata, conferma persa»): il comando si
//! esegue lo stesso; `drop_link` perde invece comando e risposta insieme. A
//! ogni giro il ciclo chiama `tick`, e finché il
//! modello ha un'ora che può scadere (`CopterModel::has_timers`) fa un giro
//! almeno ogni `PILOT_TICK`: un failsafe scatta al primo giro dopo la sua ora,
//! al più `PILOT_TICK` dopo (il lato lento). Un riavvio della scheda è un
//! modello nuovo. I MANUAL_CONTROL non vanno in `received`, che crescerebbe
//! senza fine a 50 Hz, ma in un anello degli ultimi `MANUAL_LOG` (vedi
//! `manual_controls`). Con `set_link_delay` il modello li fa agire dopo il ritardo del
//! collegamento (il finto si sveglia al loro istante, `CopterModel::next_due`), e
//! l'anello li conta all'arrivo.
//!
//! L'heartbeat porta armamento, modo e `system_status` del modello. La scheda
//! vera lo manda a 1 Hz: un cambio fatto dalla scheda (un comando accettato, un
//! failsafe, il disarmo automatico, l'atterraggio) si vede nell'heartbeat fino
//! a un periodo dopo, e il finto fa lo stesso. Solo un cambio fatto da un
//! gancio dei test (`set_armed`, `set_mode`, `set_flying`) parte subito: è lo
//! strumento del test, non la scheda. Parte prima di `tick` e solo se dice
//! proprio quello che il gancio ha cambiato: un cambio del modello nello stesso
//! giro (un `set_armed(true)` senza flusso e il failsafe che ne segue) o ancora
//! in attesa del suo turno (un ARM accettato) non parte con lui, e un gancio che
//! non cambia niente non fa partire niente. Per la GCS vuol dire che una conferma
//! letta dall'heartbeat (armata dopo l'ACK di ARM, il modo dopo DO_SET_MODE,
//! CRITICAL dopo la fine del flusso) non può avere una scadenza più corta di un
//! periodo dell'heartbeat (1 s) più un margine; i testi STATUSTEXT e gli ACK
//! invece partono subito, come sulla scheda.
//!
//! Semplificazioni del lato del pilota (quelle del modello stanno in
//! `copter`), ognuna con il suo lato:
//! - l'heartbeat subito per un cambio fatto da un gancio dei test
//!   (`set_armed`, `set_mode`, `set_flying`): il lato permissivo sul tempo, il
//!   solo punto in cui il finto è più veloce della scheda. Una scadenza della
//!   GCS su un cambio di stato si prova con un cambio fatto da un comando (o
//!   dalla scheda), mai da un gancio;
//! - il fix del GPS è dell'ambiente (`set_gps_fix`): di fabbrica quello del
//!   banco (3), resta dopo un riavvio; posizione, home, `flags` dell'EKF e
//!   GPS_RAW_INT vengono dalla cellula del volo (`sim::flight`): accensione a
//!   freddo o già allineata, perdita e ritorno del GPS come master;
//! - HOME_POSITION parte solo come flusso chiesto con il suo intervallo, mai da
//!   sola quando la home si fissa: il lato severo, la GCS deve chiederla;
//! - «RC not calibrated» non si dice finché il modello dice «RC not found»: un
//!   motivo in meno nei testi, mai un armamento in più (rifiuta lo stesso);
//! - i motivi del banco (calibrazioni) stanno nel blocco dei controlli della
//!   libreria, dopo «RC not found» e prima di «Need Position Estimate»: rifiutano
//!   comunque, cambia solo l'ordine dei testi;
//! - accelerometri e bussola si calibrano con le loro calibrazioni; la radio sta
//!   nei parametri `RCn_*` dei quattro canali di volo: la scheda del banco li ha
//!   ancora di fabbrica e dice «RC not calibrated», quella configurata del
//!   simulatore li ha calibrati e si arma (`radio_calibrated`). Su master il
//!   testo «RC not calibrated» non c'è (`AP_Arming` dice «Radio … min too high»,
//!   «RC… MIN is greater than RC… TRIM»): la condizione «tutti di fabbrica» è una
//!   scelta del finto, non verificata. `set_calibrated` è il gancio delle prove
//!   che tolgono i tre motivi del banco in un colpo solo;
//! - RC_CHANNELS dà `chancount` 4 dopo il primo override di MANUAL_CONTROL: il
//!   lato permissivo, perché la scheda senza ricevitore forse dà 0 (il numero di
//!   canali del ricevitore) con i valori nei `chanN_raw`, e una GCS che legge
//!   l'eco da `chancount` passerebbe sul finto e non sulla scheda. Da
//!   confermare al banco o in SITL prima del task che legge l'eco;
//! - una PARAM_REQUEST_READ di un nome che il finto non ha resta
//!   senza risposta, dove la scheda manda PARAM_ERROR (`DOES_NOT_EXIST`): il lato
//!   severo, la GCS aspetta fino alla sua scadenza invece di saperlo subito;
//! - la levetta vera della radio (bit 14 di `RC_OPTIONS`) con una ricevente è il
//!   gancio `move_rc_stick`; senza ricevente il modello spegne gli override al
//!   primo MANUAL_CONTROL (vedi `copter`);
//! - PARAM_SET: dei parametri di sola lettura il finto conosce solo `MAVn_DEVID`;
//!   gli altri della scheda (per esempio identificativi dei sensori scritti dalla
//!   scheda) il finto li scrive dove la scheda risponde «Param write denied». Il
//!   lato permissivo: nasconde una GCS che scrive un parametro di sola lettura e
//!   crede di averlo cambiato. G-Controller scrive solo i parametri che l'utente
//!   sceglie nella pagina Parametri e rilegge il valore; da completare nel task
//!   della linea di base;
//! - `MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN` (vedi `Reboot`): il riavvio forzato da
//!   armata, il bootloader, lo spegnimento, la memoria di massa e il ramo (42,
//!   24, 71) di master (crash voluto, DFU con param4 99, se compilati) sono
//!   rifiutati (il lato severo, G-Controller non li manda).
//!
//! Da confermare al banco (o in SITL):
//! - `chancount` di RC_CHANNELS con gli override e senza ricevitore (vedi
//!   sopra);
//! - se la versione della scheda (4.8.0-dev) dice insieme «RC not found» e
//!   «RC not calibrated», il testo esatto della calibrazione della radio e dove
//!   stanno i motivi delle calibrazioni fra i testi «Arm: »;
//! - se la scheda manda HOME_POSITION da sola quando fissa la home;
//! - «Arm: Check FS_THR_VALUE» con `FS_THR_VALUE` 909 e niente con 910
//!   (`RC3_MIN` 1100), come il modello;
//! - il failsafe radio con il gas uguale a `FS_THR_VALUE` per tre letture
//!   (`<=` di master), come il modello;
//! - PARAM_SET con NaN (PARAM_ERROR `VALUE_OUT_OF_RANGE`, poi PARAM_VALUE) e di
//!   `MAV1_DEVID` («Param write denied»), come il finto.
//!
//! Due thread: uno riceve senza limite all'attesa (vedi `transport`) e passa i
//! messaggi su un canale; il ciclo principale aspetta il canale fino al
//! prossimo invio in programma. Il ritmo dei messaggi non dipende dal socket e
//! nessun datagramma va perso. Le impostazioni che valgono subito (armato,
//! pausa, risposte trattenute) e il periodo dell'heartbeat svegliano il ciclo
//! su un secondo canale. Nelle prove il ciclo può girare a passi all'ora data,
//! senza thread (`FakeVehicle::stepped`).

use std::collections::{BTreeMap, VecDeque};
use std::io;
use std::net::{Ipv4Addr, SocketAddr};
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicU8, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use crossbeam_channel::{select, Receiver, Sender};
use mavlink::dialects::ardupilotmega::{
    MagCalStatus, MavAutopilot, MavCmd, MavMessage, MavModeFlag, MavParamError, MavParamType,
    MavResult, MavSeverity, MavState, MavType, AUTOPILOT_VERSION_DATA, COMMAND_ACK_DATA,
    HEARTBEAT_DATA, MANUAL_CONTROL_DATA, PARAM_ERROR_DATA, PARAM_SET_DATA, PARAM_VALUE_DATA,
    STATUSTEXT_DATA,
};
use mavlink::types::CharArray;
use mavlink::MavHeader;

use crate::calc::accel_check::{partial_param_check, PartialCheck};
use crate::calc::initial::compute as compute_initial;
use crate::calc::motors::{rc_params_ok, RcCheck};
use crate::checks::ParamLookup;
use crate::params::file::parse_param_file;
use crate::profile::Profile;
use crate::training::World;
use crate::transport::{self, Transport};

mod accel;
mod battery;
mod copter;
mod debuglog;
mod dynamics;
mod flight;
mod mag;
mod memory;
mod motion;
mod motors;
mod notch;
mod telemetry;

use accel::{AccelResponder, CalHooks, SharedHooks};
use battery::TrueBattery;
pub use battery::{
    PIN_NOISE_CA, PIN_NOISE_MV, TRUE_AMPS, TRUE_AMP_PERVLT, TRUE_VOLT, TRUE_VOLT_MULT,
};
pub use copter::{CopterModel, CopterView, Reply, OVERRIDES_CLEARED};
pub use debuglog::{utc_clock, Clock, DebugLog, DEBUG_LOG_NAME};
pub use flight::{not_modelled, NotModelled};
use mag::{MagHooks, MagSim, SharedMagHooks};
use memory::BoardMemory;
pub use memory::SimMemory;
pub use motion::SimMotion;
pub use motors::{MotorCondition, ESC_AUTO_MAX, ESC_BLIND, ESC_RADIO_WAIT, MOTOR_LOOP};
use motors::{MotorHooks, MotorSim, SharedMotors};
use telemetry::Telemetry;

const HEARTBEAT_PERIOD: Duration = Duration::from_secs(1);
/// La pausa di un riavvio chiesto con `MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN`.
pub const REBOOT_PAUSE: Duration = Duration::from_secs(4);
/// Il periodo dell'heartbeat in BOOT durante l'avvio (`boot_heartbeats`):
/// `AP_Vehicle::scheduler_delay_callback` (master,
/// `libraries/AP_Vehicle/AP_Vehicle.cpp`) manda HEARTBEAT a 1 Hz durante i
/// `delay()` dell'avvio. Il primo parte un periodo dopo lo spegnimento: il
/// tempo vero fra il riavvio e la prima callback sul Pi non è verificato
/// (voce 3 della lista del banco).
const BOOT_BEAT_PERIOD: Duration = Duration::from_secs(1);
/// Il prefisso dei motivi periodici per cui la scheda non si arma.
const PREARM_PREFIX: &str = "PreArm: ";
/// La calibrazione della radio che manca alla scheda del banco: la radio sta
/// nei parametri `RCn_*` dei quattro canali di volo (`radio_calibrated`).
const RC_NOT_CALIBRATED: &str = "PreArm: RC not calibrated";
/// Al posto di `RC_NOT_CALIBRATED` finché il modello dice «RC not found».
const RC_NOT_FOUND: &str = "PreArm: RC not found";
/// I motivi per cui la scheda appena accesa non si arma: quelli del banco del
/// 01/12.
const PREARM_TEXTS: [&str; 3] = [accel::ACCEL_NEEDED, mag::COMPASS_NEEDED, RC_NOT_CALIBRATED];
/// I motivi del banco che `FakeVehicle::set_calibrated` toglie.
const BENCH_REASONS: [&str; 3] = PREARM_TEXTS;
/// Finché il modello ha un'ora che può scadere, il ciclo fa un giro almeno
/// così spesso: un failsafe scatta al più così tardi dopo la sua ora.
const PILOT_TICK: Duration = Duration::from_millis(100);
/// Quanti MANUAL_CONTROL tiene l'anello di `FakeVehicle::manual_controls`.
const MANUAL_LOG: usize = 512;

/// Lo stato della scheda finta, condiviso fra il ciclo, la telemetria e i
/// risponditori. Esiste solo nel simulatore.
pub(crate) struct SimState {
    /// I parametri, nell'ordine dell'elenco.
    pub params: Vec<(String, f32)>,
    /// I motivi per cui la scheda non si arma, ripetuti dalla telemetria.
    pub prearm: Vec<&'static str>,
    /// Il movimento simulato: l'unica fonte dell'assetto, per le IMU e per
    /// le calibrazioni.
    pub motion: SimMotion,
    /// L'orologio della scheda (`time_boot_ms`) in secondi, al giro in corso.
    pub t: f64,
    /// Le uscite 1-8 (SERVO_OUTPUT_RAW): le scrive solo `MotorSim`.
    pub servo: [u16; 8],
    /// I motori armati dalla prova motori (`motors->armed(true)` senza
    /// `AP_Arming`): li arma e disarma solo `MotorSim`.
    pub test_armed: bool,
    /// Il modello di ArduCopter, condiviso con `FakeVehicle` per i ganci dei
    /// test.
    pilot: Pilot,
    /// Il lato del pilota (armamento, modo, failsafe, canali, GPS) com'era
    /// all'ultimo giro: lo copia il ciclo dal modello (`sync`).
    pub copter: CopterView,
    /// `system_status` del modello all'ultimo giro.
    pub status: MavState,
    /// Il modello direbbe «RC not found» (vedi `CopterModel::rc_not_found`):
    /// nei testi periodici «PreArm: RC not calibrated» lascia il posto a
    /// «PreArm: RC not found».
    pub rc_not_found: bool,
    /// Accelerometri, bussola e radio calibrati (`FakeVehicle::set_calibrated`):
    /// i tre motivi del banco non valgono.
    pub calibrated: bool,
    /// Un riavvio chiesto da un risponditore: il ciclo mette la scheda in
    /// pausa per questa durata (vedi `FakeVehicle::pause_heartbeat`).
    pub reboot: Option<Duration>,
    /// Quanto resta cieca la scheda nella calibrazione degli ESC dell'avvio:
    /// il ciclo lo copia a ogni giro da `FakeVehicle::set_esc_blind`.
    pub esc_blind: Option<Duration>,
    /// Quando il messaggio che il ciclo tratta adesso è arrivato al socket
    /// (`None` fuori dal ciclo, nei test). Lo usa solo `MotorSim`: la scheda
    /// tratta in un giro tutto quello che è già nel buffer, e il tempo che il
    /// finto ci mette ad arrivare a un messaggio non deve separarlo dagli altri.
    pub arrived: Option<Instant>,
    /// Altri messaggi sono già arrivati e aspettano il ciclo: la scheda li
    /// leggerebbe nello stesso giro, e `MotorSim` non fa i suoi giri prima di
    /// loro.
    pub queued: bool,
    /// L'ora del giro in corso del ciclo: le uscite cambiate si segnano con
    /// questa (`FakeVehicle::esc_history`).
    pub now: Instant,
    /// La batteria vera del banco (`FakeVehicle::set_true_battery`); `None`:
    /// quella del modello di volo. Il ciclo la copia a ogni giro.
    true_battery: Option<TrueBattery>,
    /// `BATT_MONITOR` in uso: quello dell'ultimo avvio (`boot_config`).
    battery_monitor: Option<f32>,
    /// `FRAME_CLASS` e `FRAME_TYPE` in uso: quelli dell'ultimo avvio
    /// (`boot_config`), perché la scheda inizializza il telaio solo allora.
    boot_frame: Option<(f32, f32)>,
    /// I parametri del notch nascosti dallo spegnimento (`notch::at_boot`).
    hidden_notch: Vec<(String, f32)>,
    /// Il banco vuole i parametri del notch alla rilettura dopo
    /// `INS_HNTCH_ENABLE` (`FakeVehicle::notch_visible_at_once`): il ciclo lo
    /// copia a ogni giro.
    notch_at_once: bool,
}

impl SimState {
    /// Lo stato di una scheda appena accesa con un modello suo, per i test.
    #[cfg(test)]
    pub(crate) fn new(params: Vec<(String, f32)>) -> SimState {
        Self::with_pilot(params, Pilot::new(), Instant::now())
    }

    fn with_pilot(params: Vec<(String, f32)>, pilot: Pilot, now: Instant) -> SimState {
        // «Accel calibration needed» non c'è se i parametri non hanno niente che
        // la scheda rifiuterebbe (il criterio dei controlli, `partial_param_check`).
        let prearm = initial_prearm(&params);
        let mut state = SimState {
            params,
            prearm,
            motion: SimMotion::default(),
            t: 0.0,
            servo: [0; 8],
            test_armed: false,
            pilot,
            copter: CopterModel::new().view(),
            status: MavState::MAV_STATE_STANDBY,
            rc_not_found: false,
            calibrated: false,
            reboot: None,
            esc_blind: Some(ESC_BLIND),
            arrived: None,
            queued: false,
            now,
            true_battery: None,
            battery_monitor: None,
            boot_frame: None,
            hidden_notch: Vec::new(),
            notch_at_once: false,
        };
        state.boot_config();
        state.sync(&BTreeMap::new());
        state
    }

    /// Una scheda nuova al posto di quella di adesso (`FakeVehicle::reset_board`):
    /// i parametri, il notch nascosto e i motivi di rifiuto all'armo di una scheda
    /// accesa con questi parametri. Il riavvio che segue (`wipe_for_reboot`) fa il
    /// resto (`boot_config`).
    fn replace_params(&mut self, params: Vec<(String, f32)>) {
        self.prearm = initial_prearm(&params);
        self.params = params;
        self.hidden_notch.clear();
    }

    /// Quello che la scheda decide all'avvio dai suoi parametri: il monitor
    /// della batteria in uso (`BATT_MONITOR`), il telaio inizializzato
    /// (`FRAME_CLASS` e `FRAME_TYPE`) e quali parametri del notch elenca
    /// (`notch::at_boot`). Si chiama all'accensione e a ogni riavvio.
    pub(super) fn boot_config(&mut self) {
        let value = |name: &str| {
            self.params
                .iter()
                .find_map(|(n, v)| (n == name).then_some(*v))
        };
        self.battery_monitor = value("BATT_MONITOR");
        self.boot_frame = value("FRAME_CLASS").zip(value("FRAME_TYPE"));
        notch::at_boot(&mut self.params, &mut self.hidden_notch);
    }

    /// Dopo una scrittura: con il notch visibile subito (`notch_at_once`) il
    /// gruppo compare o sparisce secondo il nuovo `INS_HNTCH_ENABLE`, come
    /// all'avvio (`notch::at_boot`); altrimenti aspetta il riavvio.
    fn after_set(&mut self) {
        if self.notch_at_once {
            notch::at_boot(&mut self.params, &mut self.hidden_notch);
        }
    }

    /// Copia lo stato del modello, letto con i parametri della scheda.
    fn sync(&mut self, types: &BTreeMap<String, MavParamType>) {
        let pilot = self.pilot.clone();
        let model = pilot.lock();
        let rc_not_found = model.rc_not_found(&self.lookup(types));
        self.copter = model.view();
        self.status = model.system_status();
        self.rc_not_found = rc_not_found;
        self.calibrated = pilot.calibrated.load(Ordering::Relaxed);
    }

    /// I motivi per cui la scheda non si arma adesso, come li dicono i testi
    /// periodici: quelli di `prearm`, senza i tre del banco se la scheda è
    /// calibrata, senza «RC not calibrated» finché la radio è calibrata nei
    /// parametri di adesso (`radio_calibrated`: scrivere `RCn_*` lo toglie e lo
    /// rimette senza riavvio), e con «RC not found» al posto di «RC not calibrated» finché
    /// il modello lo dice (anche da calibrata: è il controllo del failsafe sul
    /// gas, non la calibrazione). Con un motivo della calibrazione della
    /// bussola «Compass not calibrated» non si dice: `compass_checks` si
    /// ferma al primo (vedi `mag`). Senza, si dice finché una bussola usata non
    /// è configurata (`Compass::configured`, calcolato dai parametri).
    pub(crate) fn prearm_texts(&self) -> Vec<&'static str> {
        let not_calibrated = mag::compass_not_calibrated(self);
        let compass_cal = self
            .prearm
            .iter()
            .any(|t| *t == mag::CAL_RUNNING || *t == mag::CAL_REBOOT);
        let empty = BTreeMap::new();
        let radio_ok = radio_calibrated(&self.lookup(&empty));
        let mut texts: Vec<&'static str> = self
            .prearm
            .iter()
            .copied()
            .filter(|t| !(self.calibrated && BENCH_REASONS.contains(t)))
            .filter(|t| !(*t == mag::COMPASS_NEEDED && (compass_cal || !not_calibrated)))
            .filter(|t| !(self.rc_not_found && *t == RC_NOT_CALIBRATED))
            .filter(|t| !(radio_ok && *t == RC_NOT_CALIBRATED))
            .collect();
        if self.rc_not_found {
            texts.push(RC_NOT_FOUND);
        }
        texts
    }

    /// La scheda armata per `hal.util->get_soft_armed()`: dal pilota o dalla
    /// prova motori. Le calibrazioni e il riavvio rifiutano così.
    pub(crate) fn soft_armed(&self) -> bool {
        self.copter.armed || self.test_armed
    }

    /// I parametri della scheda come li legge il modello.
    fn lookup<'a>(&'a self, types: &'a BTreeMap<String, MavParamType>) -> SimParams<'a> {
        SimParams {
            params: &self.params,
            types,
        }
    }
}

/// I valori di fabbrica di `RCn_MIN`, `RCn_MAX` e `RCn_TRIM` dei canali di volo
/// (quelli del dump del banco): una radio che li ha ancora non è stata calibrata.
const RADIO_FACTORY: [(&str, f32); 3] = [("MIN", 1100.0), ("MAX", 1900.0), ("TRIM", 1500.0)];

/// La radio è calibrata per il finto: una calibrazione scrive `RCn_MIN`,
/// `RCn_MAX` e `RCn_TRIM`, quindi almeno uno dei quattro canali di volo ha un
/// valore diverso da quello di fabbrica, e i parametri passano i controlli
/// dell'armo di master (`AP_Arming::rc_checks_copter_sub` e `rc_calibration_checks`,
/// vedi `rc_params_ok`). Su master il testo «RC not calibrated» non c'è: è il
/// motivo del banco, e la sua condizione qui è una scelta del finto, non
/// verificata (voce della lista del banco).
fn radio_calibrated(params: &SimParams) -> bool {
    let touched = (1..=4).any(|ch| {
        RADIO_FACTORY.iter().any(|(what, factory)| {
            params
                .value(&format!("RC{ch}_{what}"))
                .is_some_and(|v| v != *factory)
        })
    });
    touched && rc_params_ok(params) == RcCheck::Ok
}

/// I motivi per cui una scheda appena accesa con `params` non si arma. «Accel
/// calibration needed» non c'è se i parametri non hanno niente che la scheda
/// rifiuterebbe (il criterio dei controlli, `partial_param_check`). «RC not
/// calibrated» c'è sempre: `prearm_texts` lo toglie finché la radio è calibrata
/// (`radio_calibrated`, sui parametri di adesso).
fn initial_prearm(params: &[(String, f32)]) -> Vec<&'static str> {
    let types = BTreeMap::new();
    let lookup = SimParams {
        params,
        types: &types,
    };
    let accel_ok = partial_param_check(&lookup) == PartialCheck::NoFindingInReadParams;
    PREARM_TEXTS
        .into_iter()
        .filter(|t| *t != accel::ACCEL_NEEDED || !accel_ok)
        .collect()
}

/// I parametri della scheda finta per il modello: il valore di quelli che ha,
/// con il tipo dichiarato (REAL32 senza dichiarazione).
struct SimParams<'a> {
    params: &'a [(String, f32)],
    types: &'a BTreeMap<String, MavParamType>,
}

impl ParamLookup for SimParams<'_> {
    fn value(&self, name: &str) -> Option<f32> {
        self.params
            .iter()
            .find_map(|(n, v)| (n == name).then_some(*v))
    }

    fn kind(&self, name: &str) -> Option<MavParamType> {
        self.value(name).map(|_| param_type(self.types, name))
    }

    /// È l'elenco intero della scheda finta: un nome che manca è assente.
    fn all_read(&self) -> bool {
        true
    }
}

/// Il fix del GPS al banco del 01/12 (3D, 12 satelliti): quello con cui la
/// scheda finta parte e riparte, se un test non ne imposta un altro.
const BENCH_GPS_FIX: u8 = 3;
/// Il fix più alto di GPS_RAW_INT (`GPS_FIX_TYPE_PPP`).
const MAX_GPS_FIX: u8 = 8;

/// Il lato del pilota della scheda finta (`CopterModel`), condiviso fra il
/// ciclo e `FakeVehicle`, con quello che resta anche dopo un riavvio: il fix
/// del GPS (i satelliti non si spengono con la scheda) e le calibrazioni (sulla
/// scheda sono parametri).
#[derive(Clone)]
struct Pilot {
    model: Arc<Mutex<CopterModel>>,
    /// Scritto e letto sotto il lock del modello: un riavvio e un
    /// `set_gps_fix` non si mescolano.
    gps_fix: Arc<AtomicU8>,
    /// Vedi `FakeVehicle::set_calibrated`.
    calibrated: Arc<AtomicBool>,
    /// I ganci dei test che hanno cambiato quello che l'heartbeat dice, dal
    /// giro scorso: il ciclo li annuncia con un heartbeat subito (vedi
    /// `Heartbeat::announce`).
    announce: Arc<Mutex<Option<Announced>>>,
    /// Una levetta vera della radio mossa (`FakeVehicle::move_rc_stick`), che il
    /// ciclo passa al modello al suo prossimo giro, con i parametri della scheda.
    stick_moved: Arc<AtomicBool>,
    /// Le risposte dei comandi del modello da perdere, per `MavCmd`
    /// (`FakeVehicle::set_command_ack_lost`).
    acks_lost: Arc<Mutex<Vec<(MavCmd, u32)>>>,
    /// I comandi del modello che la scheda rifiuta senza eseguirli
    /// (`FakeVehicle::deny_command`).
    denied: Arc<Mutex<Vec<MavCmd>>>,
    /// La scheda parte già allineata (`FakeVehicle::start_aligned`) invece che
    /// appena accesa, anche dopo i riavvii.
    aligned: Arc<AtomicBool>,
}

/// Il cambio dell'heartbeat fatto dai ganci dei test fra due giri del ciclo:
/// quello che diceva prima del primo gancio e dopo l'ultimo.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Announced {
    before: Beat,
    after: Beat,
}

impl Pilot {
    /// Un modello appena acceso, senza GPS: il fix del banco lo dà `boot`.
    fn new() -> Pilot {
        Pilot {
            model: Arc::new(Mutex::new(CopterModel::new())),
            gps_fix: Arc::new(AtomicU8::new(BENCH_GPS_FIX)),
            calibrated: Arc::new(AtomicBool::new(false)),
            announce: Arc::new(Mutex::new(None)),
            stick_moved: Arc::new(AtomicBool::new(false)),
            acks_lost: Arc::new(Mutex::new(Vec::new())),
            denied: Arc::new(Mutex::new(Vec::new())),
            aligned: Arc::new(AtomicBool::new(false)),
        }
    }

    /// Vero se la scheda rifiuta `command` senza eseguirlo (`FakeVehicle::deny_command`).
    fn denies(&self, command: MavCmd) -> bool {
        self.denied
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .contains(&command)
    }

    fn lock(&self) -> MutexGuard<'_, CopterModel> {
        self.model.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// Un gancio dei test sul modello: `change` sotto il lock. Se ha cambiato
    /// quello che l'heartbeat dice (armamento, modo, `system_status`), lo
    /// segna da annunciare, ancora sotto il lock del modello: il ciclo che
    /// prende l'annuncio vede anche il cambio. Un gancio che non cambia niente
    /// non annuncia niente.
    fn hook(&self, change: impl FnOnce(&mut CopterModel)) {
        let mut model = self.lock();
        let before = Beat::of_model(&model);
        change(&mut model);
        let after = Beat::of_model(&model);
        if before != after {
            let mut slot = self.announce.lock().unwrap_or_else(PoisonError::into_inner);
            // Due ganci si uniscono solo se il secondo parte da dove il primo ha
            // lasciato: con un cambio del modello in mezzo vale il secondo da
            // solo, e il suo `before` (diverso dall'ultimo heartbeat) non fa
            // partire niente.
            let before = slot
                .filter(|a| a.after == before)
                .map_or(before, |a| a.before);
            *slot = Some(Announced { before, after });
        }
    }

    /// L'annuncio dei ganci dal giro scorso, se c'è.
    fn take_announce(&self) -> Option<Announced> {
        self.announce
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .take()
    }

    /// Il fix del GPS da adesso, anche dopo i riavvii.
    fn set_gps_fix(&self, fix: u8) {
        let fix = fix.min(MAX_GPS_FIX);
        let mut model = self.lock();
        self.gps_fix.store(fix, Ordering::Relaxed);
        model.set_gps_fix(fix);
    }

    /// La scheda si accende: il modello vede il GPS, e la cellula si accende a
    /// freddo se il finto non parte già allineato.
    fn boot(&self) {
        let mut model = self.lock();
        model.set_gps_fix(self.gps_fix.load(Ordering::Relaxed));
        model.set_cold(!self.aligned.load(Ordering::Relaxed));
    }

    /// La scheda che si spegne a `off` e riparte è un modello nuovo (disarmata, in
    /// Stabilize, senza ingresso RC né home, failsafe spenti, senza i ganci dei test salvo
    /// il volo con le levette, che è l'ambiente dell'addestramento e resta), con l'ambiente
    /// di prima (GPS, radio, batteria, volo con le levette) e la cellula ferma dove era a
    /// `off` (la pausa non è volo), che si riaccende alla ripresa
    /// (`CopterModel::rebooted`): tutto sotto un solo lock, così nessuno vede il modello
    /// nuovo senza GPS.
    fn reboot(&self, off: Instant) {
        let mut model = self.lock();
        *model = model.rebooted(off);
        model.set_gps_fix(self.gps_fix.load(Ordering::Relaxed));
        // Una levetta mossa prima del riavvio non tocca la scheda ripartita.
        self.stick_moved.store(false, Ordering::Relaxed);
        // Come i ganci del modello, quelli delle risposte non sopravvivono.
        self.acks_lost
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .clear();
        self.denied
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .clear();
    }

    /// Le prossime `count` risposte a `command` non partono (0 toglie il gancio).
    fn set_acks_lost(&self, command: MavCmd, count: u32) {
        let mut lost = self
            .acks_lost
            .lock()
            .unwrap_or_else(PoisonError::into_inner);
        lost.retain(|(c, _)| *c != command);
        if count > 0 {
            lost.push((command, count));
        }
    }

    /// Toglie dalle risposte del modello quelle che il gancio vuole perse, una unità
    /// per risposta: il comando si è eseguito lo stesso e i testi partono.
    fn drop_lost_acks(&self, replies: &mut Vec<Reply>) {
        let mut lost = self
            .acks_lost
            .lock()
            .unwrap_or_else(PoisonError::into_inner);
        replies.retain(|r| {
            let Reply::Ack(command, _) = r else {
                return true;
            };
            match lost.iter_mut().find(|(c, n)| c == command && *n > 0) {
                Some((_, n)) => {
                    *n -= 1;
                    false
                }
                None => true,
            }
        });
        lost.retain(|(_, n)| *n > 0);
    }
}

/// Una parte della scheda finta che risponde a certi messaggi della GCS e
/// manda messaggi suoi nel tempo, con gli istanti passati da fuori.
pub(crate) trait Responder: Send {
    /// `Some` con le risposte se il messaggio è suo: allora niente ACK
    /// generico. `None` se non lo riguarda.
    fn handle(&mut self, m: &MavMessage, s: &mut SimState, now: Instant)
        -> Option<Vec<MavMessage>>;
    /// I messaggi da mandare a `now`.
    fn due(&mut self, s: &mut SimState, now: Instant) -> Vec<MavMessage>;
    /// Quando ha di nuovo qualcosa da mandare.
    fn next_due(&self) -> Option<Instant>;
    /// La scheda è ripartita: tutto quello che era in corso si perde, e i
    /// parametri tornano quelli salvati.
    fn reboot(&mut self, s: &mut SimState);
    /// Il ciclo della scheda è fermo dentro un gestore (i giroscopi): la
    /// telemetria non parte, come sulla scheda, dove la callback del ritardo
    /// manda heartbeat, parametri, AUTOPILOT_VERSION, ACK e la coda degli
    /// STATUSTEXT, fra cui «Initialising ArduPilot» ogni 5 s
    /// (`GCS_MAVLINK::should_send_message_in_delay_callback`).
    fn holds_the_loop(&self) -> bool {
        false
    }
    /// Il ciclo della scheda non chiama nemmeno la callback del ritardo (la
    /// finestra del trim del livello, `delay(3)` sotto la soglia di 5 ms):
    /// fino all'istante restituito non parte neanche l'heartbeat.
    fn heartbeat_muted_until(&self, _now: Instant) -> Option<Instant> {
        None
    }
}

/// Il valore di param6 che fa riavviare una scheda armata
/// (`GCS_MAVLINK::handle_preflight_reboot`, `magic_force_reboot_value`, letto
/// in `packet.y`, che per un COMMAND_LONG è param6).
const FORCE_REBOOT: f32 = 20_190_226.0;

/// `MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN` come `GCS_MAVLINK::handle_preflight_reboot`
/// di master (4.8.0-dev), nell'ordine: un altro componente → DENIED; armata
/// (`hal.util->get_soft_armed()`: dal pilota o dalla prova motori, vedi
/// `SimState::soft_armed`) senza param6 = 20190226 → FAILED; param1 1
/// (riavvio) o 3 (riavvio nel bootloader) → ACK ACCEPTED, poi la pausa di
/// `REBOOT_PAUSE`, o di `SimState::esc_blind` se all'avvio la scheda resterà
/// nella calibrazione degli ESC (`motors::boot_pause`); ogni altro param1 →
/// UNSUPPORTED. La scheda manda l'ACK, aspetta 200 ms senza trattare
/// messaggi e senza mandarne (`AP_Vehicle::reboot`) e riparte: sul filo è
/// l'ACK seguito dal silenzio, come qui.
///
/// Semplificazioni: lo spegnimento (2) e la memoria di massa (4) esistono solo
/// se compilati (`AP_POWEROFF_ENABLED`, `AP_REBOOT_MASS_STORAGE_ENABLED`): qui
/// sono UNSUPPORTED, il lato severo; quali siano compilati nella scheda è da
/// confermare al banco. Il riavvio nel bootloader è un riavvio normale (su
/// una scheda Linux non c'è un bootloader da cui restare). La pausa di 4 s è
/// più corta di un riavvio vero del Pi (il lato veloce): G-Controller non ha
/// scadenze che un riavvio più lungo rompa, e la pausa è oltre i 3 s che
/// portano il collegamento in `Lost`.
struct Reboot;

/// Il componente del finto: quello delle sue intestazioni e dei comandi che
/// accetta (0 è «tutti»).
const COMPONENT_ID: u8 = 1;

impl Responder for Reboot {
    fn handle(
        &mut self,
        m: &MavMessage,
        s: &mut SimState,
        _now: Instant,
    ) -> Option<Vec<MavMessage>> {
        let MavMessage::COMMAND_LONG(c) = m else {
            return None;
        };
        if c.command != MavCmd::MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN {
            return None;
        }
        let result = if c.target_component != 0 && c.target_component != COMPONENT_ID {
            MavResult::MAV_RESULT_DENIED
        } else if s.soft_armed() && c.param6 != FORCE_REBOOT {
            MavResult::MAV_RESULT_FAILED
        } else if c.param1 == 1.0 || c.param1 == 3.0 {
            s.reboot = Some(motors::boot_pause(s));
            MavResult::MAV_RESULT_ACCEPTED
        } else {
            MavResult::MAV_RESULT_UNSUPPORTED
        };
        Some(vec![MavMessage::COMMAND_ACK(COMMAND_ACK_DATA {
            command: c.command,
            result,
            ..COMMAND_ACK_DATA::DEFAULT
        })])
    }

    fn due(&mut self, _s: &mut SimState, _now: Instant) -> Vec<MavMessage> {
        Vec::new()
    }

    fn next_due(&self) -> Option<Instant> {
        None
    }

    fn reboot(&mut self, _s: &mut SimState) {}
}

/// Il sistema MAVLink del finto: è fisso, mentre il modello legge `MAV_SYSID`
/// dai parametri (di fabbrica 1). Un test che scrive `MAV_SYSID` ha un finto
/// che manda e ascolta i comandi ancora come 1, ma accetta MANUAL_CONTROL solo
/// con `target` uguale al valore nuovo.
const SYSTEM_ID: u8 = 1;

/// Che cosa vuol dire una pausa del finto (vedi `FakeVehicle::pause_heartbeat`,
/// `reboot_board` e `drop_link`).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum PauseKind {
    /// Riavvio: alla ripresa flussi dimenticati, orologio da 0, calibrazioni
    /// in corso perse (vedi `wipe_for_reboot`).
    Reboot,
    /// Collegamento caduto: la scheda va avanti, niente arriva.
    Link,
}

/// Tutto quello che un riavvio della scheda cancella, spenta a `since` e con la ripresa a `end`:
/// i flussi chiesti (la GCS deve chiederli di nuovo; restano solo i gruppi dei
/// parametri `MAV1_*`, vedi `Telemetry::boot_streams`), l'orologio
/// (`time_boot_ms` riparte da 0 alla ripresa), le risposte in attesa, le
/// calibrazioni in corso, i motivi di rifiuto all'armo che chiedevano il
/// riavvio e il modello di ArduCopter (uno nuovo, vedi `Pilot::reboot`, con
/// la cellula ferma dove era quando la scheda si è spenta, senza contare la
/// pausa come volo); l'heartbeat torna alla ripresa. È
/// l'unico punto che lo fa, per `pause_heartbeat`, `reboot_board` e il comando
/// di riavvio.
fn wipe_for_reboot(
    (since, end): Wipe,
    telemetry: &mut Telemetry,
    responders: &mut [Box<dyn Responder>],
    state: &mut SimState,
    delayed: &mut Vec<(Instant, MavMessage)>,
    held: &mut Vec<MavMessage>,
    beat: &mut Heartbeat,
) {
    telemetry.reset(end);
    telemetry.boot_streams(&state.params, end);
    state.boot_config();
    for r in responders.iter_mut() {
        r.reboot(state);
    }
    state.prearm.retain(|t| !t.ends_with("requires reboot"));
    state.pilot.reboot(since);
    delayed.clear();
    held.clear();
    beat.resume_at(end);
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct Pause {
    /// Dove comincia: la scheda si spegne qui (il drone cade qui, non dove sarebbe alla
    /// ripresa), e da qui conta il ciclo bloccante degli ESC (`FakeVehicle::esc_outputs`).
    since: Instant,
    until: Instant,
    kind: PauseKind,
    /// Il ciclo ha già cancellato quello che un riavvio cancella.
    applied: bool,
}

impl Pause {
    fn new(since: Instant, until: Instant, kind: PauseKind) -> Pause {
        Pause {
            since,
            until,
            kind,
            applied: false,
        }
    }
}

/// Un riavvio da cancellare: la scheda si spegne a `since` e riparte a `end`.
type Wipe = (Instant, Instant);

/// La pausa di `slot` vista dal ciclo a `now`. Torna il riavvio
/// da cancellare adesso (`Wipe`), una volta sola per pausa e anche se il ciclo la vede
/// solo dopo la sua fine (un thread fermo per tutta la pausa), e la pausa se
/// è ancora in corso.
fn pause_turn(slot: &mut Option<Pause>, now: Instant) -> (Option<Wipe>, Option<Pause>) {
    let Some(p) = slot.as_mut() else {
        return (None, None);
    };
    let wipe = (p.kind == PauseKind::Reboot && !p.applied).then_some((p.since, p.until));
    p.applied = true;
    let p = *p;
    (wipe, (now < p.until).then_some(p))
}

/// La pausa `p` finita a `now` da `FakeVehicle::end_pause`, se è ancora in
/// corso. Un riavvio torna da cancellare con la ripresa a `now`: quello che il
/// ciclo ha già cancellato con la ripresa prevista (orologio, heartbeat) va
/// rifatto con quella vera. Il collegamento caduto non cancella niente.
fn end_pause_at(p: &mut Pause, now: Instant) {
    if now < p.until {
        p.until = now;
        if p.kind == PauseKind::Reboot {
            p.applied = false;
        }
    }
}

/// Una richiesta dei flussi: MAV_CMD_SET_MESSAGE_INTERVAL o REQUEST_DATA_STREAM.
#[allow(deprecated)]
fn is_stream_request(m: &MavMessage) -> bool {
    match m {
        MavMessage::COMMAND_LONG(c) => c.command == MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL,
        MavMessage::REQUEST_DATA_STREAM(_) => true,
        _ => false,
    }
}

/// Un COMMAND_LONG è per la scheda se il sistema di destinazione è 0 (tutti)
/// o quello del finto; gli altri messaggi lo sono sempre.
fn for_this_board(m: &MavMessage) -> bool {
    match m {
        MavMessage::COMMAND_LONG(c) => c.target_system == 0 || c.target_system == SYSTEM_ID,
        _ => true,
    }
}

/// Il prossimo istante di un ritmo a passo fisso di `period` dopo `next`,
/// come ArduPilot (`GCS_MAVLINK::update_send`): il passo tiene la frequenza
/// media; se il giro a `now` è in ritardo di più di un periodo, quelli
/// mancati non partono e il passo riparte da `now`.
pub(super) fn fixed_step(next: Instant, period: Duration, now: Instant) -> Instant {
    let after = next + period;
    if after < now {
        now + period
    } else {
        after
    }
}

/// Scrive `value` in `name`, se la scheda ha quel parametro.
fn set_param(params: &mut [(String, f32)], name: &str, value: f32) {
    if let Some(entry) = params.iter_mut().find(|(n, _)| n == name) {
        entry.1 = value;
    }
}

/// Scrive `value` in `name`; se la scheda non ha il parametro lo aggiunge.
fn put_param(params: &mut Vec<(String, f32)>, name: &str, value: f32) {
    match params.iter_mut().find(|(n, _)| n == name) {
        Some(entry) => entry.1 = value,
        None => params.push((name.to_string(), value)),
    }
}

/// I motivi periodici (`SimState::prearm_texts`) per il modello, senza
/// «PreArm: »: un comando di armamento li dice con «Arm: » (vedi
/// `CopterModel::set_other_reasons`). «RC not found» non c'è: è un controllo
/// del modello, che lo dice da sé.
fn other_reasons(texts: &[&str]) -> Vec<String> {
    texts
        .iter()
        .filter(|t| **t != RC_NOT_FOUND)
        .map(|t| t.strip_prefix(PREARM_PREFIX).unwrap_or(t).to_string())
        .collect()
}

/// Un messaggio della GCS al modello, dal sysid `sender`: MANUAL_CONTROL e
/// HEARTBEAT lo aggiornano senza risposte; un COMMAND_LONG del modello dà le
/// sue risposte (i testi, per ultimo l'ACK). `None` per ogni altro messaggio:
/// rispondono i risponditori o l'ACK generico. Un sysid oltre 255 non viene
/// dalla rete (MAVLink ne ha 8 bit): MANUAL_CONTROL e HEARTBEAT con quello
/// non toccano il modello.
fn pilot_turn(
    state: &SimState,
    types: &BTreeMap<String, MavParamType>,
    sender: u32,
    m: &MavMessage,
    now: Instant,
) -> Option<Vec<MavMessage>> {
    let lookup = state.lookup(types);
    let mut model = state.pilot.lock();
    model.set_test_armed(state.test_armed);
    let sender = u8::try_from(sender).ok();
    match m {
        MavMessage::MANUAL_CONTROL(d) => {
            if let Some(sender) = sender {
                model.on_manual(sender, d, &lookup, now);
            }
            None
        }
        MavMessage::HEARTBEAT(_) => {
            if let Some(sender) = sender {
                model.on_gcs_heartbeat(sender, &lookup, now);
            }
            None
        }
        MavMessage::COMMAND_LONG(c) => {
            // Solo l'armamento li legge.
            if c.command == MavCmd::MAV_CMD_COMPONENT_ARM_DISARM {
                model.set_other_reasons(other_reasons(&state.prearm_texts()));
            }
            let mut replies =
                if MODEL_COMMANDS.contains(&c.command) && state.pilot.denies(c.command) {
                    vec![Reply::Ack(c.command, MavResult::MAV_RESULT_DENIED)]
                } else {
                    model.on_command(c, &lookup, now)
                };
            // Un comando del modello resta suo anche quando la risposta si perde.
            let ours = !replies.is_empty();
            state.pilot.drop_lost_acks(&mut replies);
            ours.then(|| replies.into_iter().map(reply_message).collect())
        }
        _ => None,
    }
}

/// I comandi a cui risponde il modello di ArduCopter (`CopterModel::on_command`).
const MODEL_COMMANDS: [MavCmd; 4] = [
    MavCmd::MAV_CMD_DO_SET_MODE,
    MavCmd::MAV_CMD_COMPONENT_ARM_DISARM,
    MavCmd::MAV_CMD_DO_AUX_FUNCTION,
    MavCmd::MAV_CMD_NAV_TAKEOFF,
];

/// AUTOPILOT_VERSION con l'UID del processore `uid` (0: nessun UID); gli altri messaggi
/// restano come sono.
fn with_uid(m: MavMessage, uid: u64) -> MavMessage {
    match m {
        MavMessage::AUTOPILOT_VERSION(v) => {
            MavMessage::AUTOPILOT_VERSION(AUTOPILOT_VERSION_DATA { uid, ..v })
        }
        other => other,
    }
}

/// Una risposta del modello come messaggio della scheda.
fn reply_message(r: Reply) -> MavMessage {
    match r {
        Reply::Ack(command, result) => MavMessage::COMMAND_ACK(COMMAND_ACK_DATA {
            command,
            result,
            ..COMMAND_ACK_DATA::DEFAULT
        }),
        // Come la scheda, un testo oltre i 50 caratteri si tronca.
        Reply::Text(severity, text) => MavMessage::STATUSTEXT(STATUSTEXT_DATA {
            severity,
            text: CharArray::from(text.as_str()),
            ..STATUSTEXT_DATA::DEFAULT
        }),
    }
}

/// Gli ultimi `MANUAL_LOG` MANUAL_CONTROL arrivati, con l'istante del giro che
/// li ha trattati, e quanti ne sono arrivati in tutto.
#[derive(Default)]
struct ManualLog {
    last: VecDeque<(Instant, MANUAL_CONTROL_DATA)>,
    count: u64,
}

impl ManualLog {
    fn push(&mut self, at: Instant, m: MANUAL_CONTROL_DATA) {
        if self.last.len() == MANUAL_LOG {
            self.last.pop_front();
        }
        self.last.push_back((at, m));
        self.count += 1;
    }
}

/// I parametri della scheda letti il 18/11/2026, righe "NOME VALORE".
pub const BASELINE_PARAMS: &str = include_str!("../../data/params_2026-11-18.txt");

/// `BASELINE_PARAMS` come elenco per `FakeVehicle::with_params`.
pub fn baseline_params() -> Vec<(String, f32)> {
    parse_param_file(BASELINE_PARAMS).expect("il file di base è valido")
}

/// `baseline_params()` con lo stato del 01/12 al banco: FC montata con la
/// freccia verso la coda (`AHRS_ORIENTATION` 4), ESC in OneShot125 (`MOT_PWM_TYPE` 2)
/// e `RC_SPEED` 1600. In più l'ID del secondo accelerometro: il finto manda
/// SCALED_IMU2, cioè ha due IMU, e su una scheda con due accelerometri
/// `register_accel` scrive in RAM l'ID trovato anche nel secondo slot
/// (`INS_ACC2_ID`, nel dump del 18/11 a 0). Senza, il controllo parziale
/// dopo una calibrazione del finto troverebbe lo slot 2 «inutilizzato» con
/// offset e scale. L'ID (0x5A010A: un sensore su SPI, bus 1) è lo stesso dei
/// test di `calc::accel_check`. Accelerometri e bussola restano non
/// calibrati (offset a zero): è il finto delle prove che partono da lì, mentre
/// il simulatore dell'app parte da `simulator_board(SimBoard::Configured)`.
pub fn bench_params() -> Vec<(String, f32)> {
    let mut params = baseline_params();
    for (name, value) in [
        ("AHRS_ORIENTATION", 4.0),
        ("MOT_PWM_TYPE", 2.0),
        ("RC_SPEED", 1600.0),
        ("INS_ACC2_ID", 5_898_506.0),
    ] {
        let entry = params
            .iter_mut()
            .find(|(n, _)| n == name)
            .unwrap_or_else(|| panic!("{name} manca dalla baseline"));
        entry.1 = value;
    }
    params
}

/// Il ciclo prende la scheda nuova chiesta da `FakeVehicle::reset_board` e la mette
/// al posto di quella di adesso. Da armata (dal modello o dalla prova motori) la
/// richiesta cade e la scheda resta com'è. Dice se l'ha messa.
fn apply_new_board(slot: &Mutex<Option<NewBoard>>, state: &mut SimState) -> Option<SimBoard> {
    let wanted = slot.lock().unwrap_or_else(PoisonError::into_inner).take();
    let armed = state.pilot.lock().view().armed || state.test_armed;
    match wanted {
        Some((board, params)) if !armed => {
            state.replace_params(params);
            Some(board)
        }
        _ => None,
    }
}

/// Come nasce il registro di un veicolo che parte (`FakeVehicle::start`): dove, con
/// quale orologio e le righe di apertura.
struct LogStart {
    path: PathBuf,
    clock: Clock,
    intro: Vec<String>,
}

/// Scrive `text` nel registro di debug, se c'è.
fn log_event(log: &Option<DebugLog>, text: &str) {
    if let Some(log) = log {
        log.event(text);
    }
}

/// Il valore di `set.param_id` fra `params`.
fn set_value(params: &[(String, f32)], set: &PARAM_SET_DATA) -> Option<f32> {
    let name = set.param_id.to_str().unwrap_or("");
    params.iter().find(|(n, _)| n == name).map(|(_, v)| *v)
}

/// Un PARAM_SET arrivato alla scheda: nome, richiesto, prima e dopo.
fn log_param_set(
    log: &Option<DebugLog>,
    set: &PARAM_SET_DATA,
    before: Option<f32>,
    after: Option<f32>,
) {
    let show = |v: Option<f32>| v.map_or("—".to_string(), |v| v.to_string());
    let name = set.param_id.to_str().unwrap_or("?");
    let verdict = match (before, after) {
        (_, None) => "rifiutato (la scheda non ha il parametro)",
        (b, a) if a == Some(set.param_value) => {
            if b == a {
                "accettato (già quel valore)"
            } else {
                "accettato"
            }
        }
        (b, a) if a == b => "rifiutato (il valore non cambia)",
        _ => "accettato con un altro valore (limite della scheda)",
    };
    log_event(
        log,
        &format!(
            "PARAM_SET {name}: richiesto {}, prima {}, dopo {}: {verdict}",
            set.param_value,
            show(before),
            show(after)
        ),
    );
}

/// Quello che la scheda manda e il registro dice: i testi e gli esiti dei comandi.
fn log_outgoing(log: &Option<DebugLog>, m: &MavMessage) {
    match m {
        MavMessage::STATUSTEXT(t) => {
            let len = t.text.iter().position(|&b| b == 0).unwrap_or(t.text.len());
            log_event(
                log,
                &format!(
                    "STATUSTEXT {:?}: {}",
                    t.severity,
                    String::from_utf8_lossy(&t.text[..len])
                ),
            );
        }
        MavMessage::COMMAND_ACK(a) => {
            log_event(log, &format!("COMMAND_ACK {:?}: {:?}", a.command, a.result));
        }
        _ => {}
    }
}

/// Quello che il ciclo ha visto l'ultima volta, per scrivere solo i cambiamenti.
#[derive(Default)]
struct Watch {
    prearm: Option<Vec<&'static str>>,
    rc_not_found: Option<bool>,
    view: Option<CopterView>,
    paused: Option<bool>,
    /// L'ultimo comando o cambio di modo arrivato, e quando.
    cause: Option<(Instant, String)>,
}

/// Dopo quanto un comando non è più la causa di un cambio di stato.
const CAUSE_WITHIN: Duration = Duration::from_millis(1500);

impl Watch {
    /// Un messaggio arrivato alla scheda: i comandi si scrivono, e si ricordano come
    /// causa dei cambi che seguono. Il flusso (MANUAL_CONTROL, heartbeat) no.
    fn received(
        &mut self,
        log: &Option<DebugLog>,
        m: &MavMessage,
        from: u32,
        paused: bool,
        now: Instant,
    ) {
        let text = match m {
            MavMessage::COMMAND_LONG(c) => format!(
                "comando ricevuto COMMAND_LONG {:?} da sys {from} (p1 {}, p2 {}, p3 {})",
                c.command, c.param1, c.param2, c.param3
            ),
            MavMessage::COMMAND_INT(c) => {
                format!("comando ricevuto COMMAND_INT {:?} da sys {from}", c.command)
            }
            _ => return,
        };
        let text = if paused {
            format!("{text}: la scheda si sta riavviando, non lo vede")
        } else {
            text
        };
        log_event(log, &text);
        self.cause = Some((now, text));
    }

    /// I cambiamenti di stato dall'ultima volta: motivi di pre-armo, «RC not found»,
    /// override, modo, armo, a terra o in volo, failsafe, riavvio.
    fn changes(&mut self, log: &Option<DebugLog>, state: &SimState, paused: bool, now: Instant) {
        let Some(log) = log else {
            return;
        };
        if self.paused != Some(paused) {
            if self.paused.is_some() || paused {
                log.event(if paused {
                    "la scheda finta è in pausa (riavvio)"
                } else {
                    "la scheda finta è ripartita"
                });
            }
            self.paused = Some(paused);
        }
        if paused {
            return;
        }
        let texts = state.prearm_texts();
        if self.prearm.as_ref() != Some(&texts) {
            log.event(&format!(
                "motivi di pre-armo: {}",
                if texts.is_empty() {
                    "nessuno".to_string()
                } else {
                    texts.join("; ")
                }
            ));
            self.prearm = Some(texts);
        }
        if self.rc_not_found != Some(state.rc_not_found) {
            log.event(&format!("rc_not_found: {}", state.rc_not_found));
            self.rc_not_found = Some(state.rc_not_found);
        }
        let view = state.pilot.lock().view();
        let old = self.view.replace(view);
        // Il testo della causa si compone solo se un cambio lo chiede.
        let cause = || match &self.cause {
            Some((at, text)) if now.saturating_duration_since(*at) <= CAUSE_WITHIN => {
                format!("dopo: {text}")
            }
            _ => "senza un comando recente (failsafe, atterraggio o gancio)".to_string(),
        };
        let Some(old) = old else {
            log.event(&format!(
                "stato iniziale: modo {}, armata {}, in volo {}, ingresso RC visto {}",
                view.mode, view.armed, view.flying, view.rc_seen
            ));
            return;
        };
        if view == old {
            return;
        }
        if view.rc_seen != old.rc_seen {
            log.event(&format!("ingresso RC visto: {}", view.rc_seen));
        }
        if view.gcs_overrides != old.gcs_overrides {
            log.event(&format!(
                "override della GCS validi: {}",
                view.gcs_overrides
            ));
        }
        if view.mode != old.mode {
            log.event(&format!("modo {} -> {} {}", old.mode, view.mode, cause()));
        }
        if view.armed != old.armed {
            log.event(&format!(
                "{} {}",
                if view.armed { "ARMATA" } else { "DISARMATA" },
                cause()
            ));
        }
        if view.flying != old.flying {
            log.event(if view.flying { "in volo" } else { "a terra" });
        }
        for (name, now_on, was) in [
            ("failsafe radio", view.radio_failsafe, old.radio_failsafe),
            ("failsafe GCS", view.gcs_failsafe, old.gcs_failsafe),
            ("failsafe EKF", view.ekf_failsafe, old.ekf_failsafe),
            (
                "failsafe batteria",
                view.battery_failsafe,
                old.battery_failsafe,
            ),
        ] {
            if now_on != was {
                log.event(&format!("{name}: {now_on}"));
            }
        }
    }
}

/// La radio dei parametri, per il registro: `RCn_MIN/MAX/TRIM` dei canali 1-4 e
/// i quattro `RCMAP_*`; `—` per un parametro che la scheda non ha.
fn radio_summary(params: &[(String, f32)]) -> String {
    let value = |name: &str| {
        params
            .iter()
            .find(|(n, _)| n == name)
            .map_or("—".to_string(), |(_, v)| v.to_string())
    };
    let mut parts: Vec<String> = (1..=4)
        .map(|ch| {
            format!(
                "RC{ch} {}/{}/{}",
                value(&format!("RC{ch}_MIN")),
                value(&format!("RC{ch}_MAX")),
                value(&format!("RC{ch}_TRIM"))
            )
        })
        .collect();
    parts.push(format!(
        "RCMAP roll {} pitch {} gas {} yaw {}",
        value("RCMAP_ROLL"),
        value("RCMAP_PITCH"),
        value("RCMAP_THROTTLE"),
        value("RCMAP_YAW")
    ));
    parts.join(", ")
}

/// I parametri di una scheda, nell'ordine dell'elenco.
type BoardParams = Vec<(String, f32)>;

/// Una scheda chiesta con `FakeVehicle::reset_board`: quale e i suoi parametri.
type NewBoard = (SimBoard, BoardParams);

/// Perché una scheda armata non si cambia (`FakeVehicle::can_reset_board`).
pub const RESET_ARMED: &str = "La scheda finta è armata: disarma prima di cambiarla";

/// Quale scheda finta parte nel simulatore dell'app.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SimBoard {
    /// Già configurata: la scheda nuova con sopra i valori consigliati del profilo,
    /// così Configura e il cancello del joypad non chiedono niente che dipenda solo
    /// dai parametri.
    Configured,
    /// Di fabbrica, per esercitarsi nella configurazione (`simulator_params`).
    New,
}

/// I parametri della scheda finta `board` del simulatore dell'app (`FakeVehicle::try_simulator`,
/// `FakeVehicle::reset_board`).
///
/// `Configured` è `simulator_params()` con sopra, per ogni pezzo del profilo, i
/// consigliati dei suoi parametri (`Profile::recommended_for`: ogni voce di
/// Configura e del cancello del joypad che dipende solo dai parametri è a posto) e
/// i valori che il calcolo dei parametri iniziali dà per l'elica e la batteria del
/// profilo (`calc::initial`). Restano fuori i consigliati che nessun pezzo
/// giudica: il recinto (`FENCE_*`, che il finto non modella, quindi accenderlo
/// direbbe una protezione che non esiste), `BARO_PRIMARY`, `INS_GYRO_RATE` e
/// `GPS1_RATE_MS`. Le voci che chiedono un gesto vero (la
/// prova al banco del joypad, l'eco, il modo di volo) e quelle che aspettano il
/// volo (il notch) restano com'è giusto che siano. La radio è calibrata:
/// `RCn_MIN` e `RCn_MAX` dei quattro canali di volo non sono quelli di fabbrica e
/// passano i controlli dell'armo, quindi la scheda non dice «RC not calibrated»
/// (`radio_calibrated`); `New` li ha di fabbrica e lo dice.
pub fn simulator_board(board: SimBoard) -> Vec<(String, f32)> {
    let mut params = simulator_params();
    if board == SimBoard::New {
        return params;
    }
    let profile = Profile::embedded();
    for name in profile.pieces.iter().flat_map(|piece| &piece.params) {
        if let Some(rec) = profile.recommended_for(name) {
            put_param(&mut params, &rec.param, rec.value);
        }
    }
    // I dati sono incorporati: un errore è un difetto del profilo, non della scheda.
    let initial =
        compute_initial(&profile.airframe).expect("il profilo incorporato dà i parametri iniziali");
    for v in initial {
        put_param(&mut params, v.param, v.value);
    }
    // La radio calibrata: l'escursione di un radiocomando vero sui quattro canali
    // di volo, che passa i controlli dell'armo (`radio_calibrated`).
    calibrate_radio(&mut params);
    params
}

/// La radio calibrata di `simulator_board(SimBoard::Configured)` su `params`.
fn calibrate_radio(params: &mut Vec<(String, f32)>) {
    for ch in 1..=4 {
        put_param(params, &format!("RC{ch}_MIN"), RADIO_CALIBRATED_MIN);
        put_param(params, &format!("RC{ch}_MAX"), RADIO_CALIBRATED_MAX);
    }
}

/// I parametri di una scheda configurata ritrovati dal file della memoria: se i
/// quattro canali di volo hanno ancora tutti `MIN`, `MAX` e `TRIM` di fabbrica (il
/// file di una versione che non li calibrava, la 0.2.10) prendono la radio
/// calibrata; un valore cambiato dall'utente li lascia come sono. Dice se li ha calibrati.
fn migrate_radio(params: &mut Vec<(String, f32)>) -> bool {
    let untouched = (1..=4).all(|ch| {
        RADIO_FACTORY.iter().all(|(what, factory)| {
            let name = format!("RC{ch}_{what}");
            params.iter().any(|(n, v)| *n == name && v == factory)
        })
    });
    if untouched {
        calibrate_radio(params);
    }
    untouched
}

/// Il minimo e il massimo dei quattro canali di volo di una radio calibrata
/// (`simulator_board(SimBoard::Configured)`): fuori da quelli di fabbrica, dentro i
/// limiti dell'armo (1300 e 1700), con il trim di fabbrica in mezzo.
const RADIO_CALIBRATED_MIN: f32 = 1000.0;
const RADIO_CALIBRATED_MAX: f32 = 2000.0;

/// La scheda nuova del simulatore: `bench_params()` con i sensori fisici già
/// calibrati. Il drone finto nasce calibrato come una scheda che ha già fatto le
/// calibrazioni di accelerometri e bussola: gli offset e il resto sono quelli che
/// compensano gli errori che il finto simula (`accel::calibrate_at_factory`,
/// `mag::calibrate_at_factory`), e le calibrazioni si possono rifare. Il resto è come
/// il banco: la radio, le scelte dell'utente (batteria, failsafe, parametri
/// iniziali, notch, ESC e motori) e il joypad, che è un dispositivo vero, non
/// cambiano. Per un finto non calibrato, `bench_params()`; per quello già
/// configurato che il simulatore offre per primo, `simulator_board`.
pub fn simulator_params() -> Vec<(String, f32)> {
    let mut params = bench_params();
    accel::calibrate_at_factory(&mut params);
    mag::calibrate_at_factory(&mut params);
    params
}

/// `params` con i gruppi di flussi del canale MAVLink 1 (`MAV1_*`, gli stessi
/// di `Telemetry::boot_streams`) a 0, aggiunti se mancano: dopo un riavvio il
/// finto manda solo heartbeat, come la scheda con i valori di fabbrica di
/// Copter, o su un canale con `MAVn_*` a 0. È l'unico modo di dare al finto i
/// flussi della scheda: i parametri con cui parte.
pub fn with_board_streams_at_0(mut params: Vec<(String, f32)>) -> Vec<(String, f32)> {
    for name in telemetry::boot_group_names() {
        put_param(&mut params, name, 0.0);
    }
    params
}

/// `baseline_params()` con i valori che il cancello dei parametri del joypad vuole
/// (`pilot::preflight::gate`): il finto su cui il joypad si attiva, nelle prove del
/// runtime del pilota e in quelle delle schede della pagina del joypad.
pub fn joypad_params() -> Vec<(String, f32)> {
    let mut p = baseline_params();
    for (name, value) in [
        ("FS_GCS_ENABLE", 1.0),
        ("FS_OPTIONS", 8.0),
        ("RC_OPTIONS", 33.0),
        ("FLTMODE_CH", 0.0),
        ("PILOT_THR_BHV", 1.0),
        ("ARMING_RUDDER", 0.0),
    ] {
        put_param(&mut p, name, value);
    }
    p
}

/// Il ciclo della scheda finta: lo stato e i ganci che il giro guarda. Un giro
/// (`turn`) lo fa il thread `gc-sim` e, nelle prove a passi,
/// `SimStepper::step`.
struct SimLoop {
    transport: Arc<dyn Transport>,
    pause: Arc<Mutex<Option<Pause>>>,
    received: Arc<Mutex<Vec<MavMessage>>>,
    manual: Arc<Mutex<ManualLog>>,
    ack: Arc<AtomicBool>,
    drop_nth: Arc<AtomicUsize>,
    ignore_reads: Arc<AtomicBool>,
    ignore_sets: Arc<AtomicBool>,
    set_delay_ms: Arc<AtomicU64>,
    hold_sets: Arc<AtomicBool>,
    clamps: Arc<Mutex<BTreeMap<String, f32>>>,
    replays: Arc<Mutex<Vec<(String, f32, bool)>>>,
    types: Arc<Mutex<BTreeMap<String, MavParamType>>>,
    board_sets: Arc<Mutex<Vec<(String, f32)>>>,
    other_beats: Arc<Mutex<Vec<u8>>>,
    uid: Arc<AtomicU64>,
    version: Arc<AtomicBool>,
    forget_streams: Arc<AtomicBool>,
    ignore_streams: Arc<AtomicBool>,
    boot_beats: Arc<AtomicBool>,
    heartbeat_us: Arc<AtomicU64>,
    motion: Arc<Mutex<SimMotion>>,
    true_battery: Arc<Mutex<Option<TrueBattery>>>,
    notch_at_once: Arc<AtomicBool>,
    power_on_shift: Arc<Mutex<Duration>>,
    memory: Arc<Mutex<BoardMemory>>,
    dlog: Option<DebugLog>,
    new_board: Arc<Mutex<Option<NewBoard>>>,
    resetting: Arc<AtomicBool>,
    motor_hooks: SharedMotors,
    responders: Vec<Box<dyn Responder>>,
    state: SimState,
    /// Il numero di sequenza del prossimo messaggio.
    sequence: u8,
    telemetry: Telemetry,
    beat: Heartbeat,
    delayed: Vec<(Instant, MavMessage)>,
    held: Vec<MavMessage>,
    /// L'ultimo heartbeat in BOOT (`boot_heartbeats`).
    boot_beat: Option<Instant>,
    watch: Watch,
}

impl SimLoop {
    /// Il ciclo di `fake` con i parametri `params`, acceso a `now`.
    fn new(fake: &FakeVehicle, params: Vec<(String, f32)>, now: Instant) -> SimLoop {
        let state = SimState::with_pilot(params, fake.pilot.clone(), now);
        fake.memory
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .sync(&state.params, &state.hidden_notch, now);
        SimLoop {
            transport: fake.transport.clone(),
            pause: fake.pause.clone(),
            received: fake.received.clone(),
            manual: fake.manual.clone(),
            ack: fake.ack.clone(),
            drop_nth: fake.drop_nth.clone(),
            ignore_reads: fake.ignore_reads.clone(),
            ignore_sets: fake.ignore_sets.clone(),
            set_delay_ms: fake.set_delay_ms.clone(),
            hold_sets: fake.hold_sets.clone(),
            clamps: fake.clamps.clone(),
            replays: fake.replays.clone(),
            types: fake.types.clone(),
            board_sets: fake.board_sets.clone(),
            other_beats: fake.other_beats.clone(),
            uid: fake.uid.clone(),
            version: fake.version.clone(),
            forget_streams: fake.forget_streams.clone(),
            ignore_streams: fake.ignore_streams.clone(),
            boot_beats: fake.boot_beats.clone(),
            heartbeat_us: fake.heartbeat_us.clone(),
            motion: fake.motion.clone(),
            true_battery: fake.true_battery.clone(),
            notch_at_once: fake.notch_at_once.clone(),
            power_on_shift: fake.power_on_shift.clone(),
            memory: fake.memory.clone(),
            dlog: fake.log.clone(),
            new_board: fake.new_board.clone(),
            resetting: fake.resetting.clone(),
            motor_hooks: fake.motors.clone(),
            responders: vec![
                Box::new(Reboot),
                Box::new(AccelResponder::new(fake.cal_hooks.clone())),
                Box::new(MagSim::new(fake.mag_hooks.clone())),
                Box::new(MotorSim::new(fake.motors.clone(), now)),
            ],
            state,
            sequence: 0,
            telemetry: Telemetry::new(now),
            beat: Heartbeat::new(now),
            delayed: Vec::new(),
            held: Vec::new(),
            boot_beat: None,
            watch: Watch::default(),
        }
    }

    /// Alla chiusura il file ha l'ultimo valore, anche se la scrittura era
    /// rimandata.
    fn close(&self) {
        sync_memory_now(&self.memory, &self.state);
    }

    /// Un giro a `now`, con il messaggio arrivato se c'è (`queued`: altri
    /// sono già arrivati e aspettano, vedi `SimState::queued`). Il prossimo
    /// istante in cui il ciclo ha qualcosa da fare. La scrittura accorpata
    /// della memoria si segna all'ora che dà `clock` a giro finito, come
    /// l'ora dopo un invio nel worker del collegamento.
    fn turn(
        &mut self,
        message: Option<(Instant, (MavHeader, MavMessage))>,
        queued: bool,
        now: Instant,
        clock: impl Fn() -> Instant,
    ) -> Instant {
        let SimLoop {
            transport,
            pause,
            received,
            manual,
            ack,
            drop_nth,
            ignore_reads,
            ignore_sets,
            set_delay_ms,
            hold_sets,
            clamps,
            replays,
            types,
            board_sets,
            other_beats,
            uid,
            version,
            forget_streams,
            ignore_streams,
            boot_beats,
            heartbeat_us,
            motion,
            true_battery,
            notch_at_once,
            power_on_shift,
            memory,
            dlog,
            new_board,
            resetting,
            motor_hooks,
            responders,
            state,
            sequence,
            telemetry,
            beat,
            delayed,
            held,
            boot_beat,
            watch,
        } = self;
        let header = MavHeader {
            system_id: SYSTEM_ID.into(),
            component_id: COMPONENT_ID,
            sequence: 0,
        };
        let mut send = |m: &MavMessage| {
            log_outgoing(dlog, m);
            let h = MavHeader {
                sequence: *sequence,
                ..header
            };
            *sequence = sequence.wrapping_add(1);
            // Un invio perso è come un pacchetto perso in rete.
            let _ = transport.send(&h, m);
        };
        let close = |state: &SimState| sync_memory_now(memory, state);
        state.now = now;
        state.queued = queued;
        state.motion = *motion.lock().unwrap_or_else(PoisonError::into_inner);
        state.true_battery = *true_battery.lock().unwrap_or_else(PoisonError::into_inner);
        state.notch_at_once = notch_at_once.load(Ordering::Relaxed);
        // Una scheda nuova (`reset_board`) sta al posto della vecchia
        // prima del riavvio che la accompagna, che parte da qui: lo
        // cancella tutto quello che dipende dai parametri. Il file
        // segue subito, con la scheda di prima e poi con quella nuova.
        if new_board
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .is_some()
        {
            close(state);
            if let Some(board) = apply_new_board(new_board, state) {
                log_event(
                    dlog,
                    &format!(
                        "scheda {} messa al posto della vecchia: {}",
                        memory::label_word(board),
                        radio_summary(&state.params)
                    ),
                );
                memory
                    .lock()
                    .unwrap_or_else(PoisonError::into_inner)
                    .set_board(board);
                state.reboot = Some(REBOOT_PAUSE);
                close(state);
            } else {
                resetting.store(false, Ordering::SeqCst);
            }
        }
        state.esc_blind = motor_hooks
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .esc_blind;
        let (wipe, current) = pause_turn(
            &mut pause.lock().unwrap_or_else(PoisonError::into_inner),
            now,
        );
        if let Some(wipe) = wipe {
            log_event(
                dlog,
                "riavvio della scheda finta: modello e parametri di avvio rifatti",
            );
            wipe_for_reboot(wipe, telemetry, responders, state, delayed, held, beat);
        }
        // Un gancio dei test: la scheda risulta accesa da
        // prima (l'orologio va avanti, come senza il gancio
        // dopo quel tempo).
        let shift = std::mem::take(
            &mut *power_on_shift
                .lock()
                .unwrap_or_else(PoisonError::into_inner),
        );
        if !shift.is_zero() {
            telemetry.power_on_earlier(shift);
        }
        state.t = telemetry.board_time(now);
        if forget_streams.swap(false, Ordering::Relaxed) {
            telemetry.forget_streams();
        }
        // Un parametro cambiato dalla scheda da sé (`set_board_param`).
        for (name, value) in
            std::mem::take(&mut *board_sets.lock().unwrap_or_else(PoisonError::into_inner))
        {
            set_param(&mut state.params, &name, value);
        }
        // La prua del banco: quella del drone a terra.
        state
            .pilot
            .lock()
            .set_ground_yaw(motion::pose_at(&state.motion, state.t).yaw);
        // I ganci dei test cambiano il modello da fuori.
        state.sync(&types.lock().unwrap_or_else(PoisonError::into_inner));
        let paused = current.is_some();
        if let Some((arrived, (from, m))) = message {
            state.arrived = Some(arrived.min(now));
            watch.received(dlog, &m, from.system_id, paused, now);
            let mut replies = Vec::new();
            // Una scheda che si riavvia, o un collegamento
            // caduto, non fa arrivare le richieste: niente
            // risposte a parametri e comandi; i messaggi si
            // registrano comunque. Un comando per un altro
            // sistema (né 0 né il finto) non è per la scheda.
            if !paused && for_this_board(&m) {
                let types = types.lock().unwrap_or_else(PoisonError::into_inner);
                replies = param_replies(
                    &m,
                    &state.params,
                    &types,
                    drop_nth.load(Ordering::Relaxed),
                    &from,
                );
                if let (MavMessage::PARAM_SET(set), false) =
                    (&m, ignore_sets.load(Ordering::Relaxed))
                {
                    let clamps = clamps.lock().unwrap_or_else(PoisonError::into_inner);
                    let before = set_value(&state.params, set);
                    let reply = apply_set(&mut state.params, &clamps, &types, set, &from);
                    log_param_set(dlog, set, before, set_value(&state.params, set));
                    state.after_set();
                    let delay = set_delay_ms.load(Ordering::Relaxed);
                    if hold_sets.load(Ordering::Relaxed) {
                        held.extend(reply);
                    } else if delay > 0 {
                        let due = now + Duration::from_millis(delay);
                        delayed.extend(reply.into_iter().map(|r| (due, r)));
                    } else {
                        replies.extend(reply);
                    }
                }
                if ignore_reads.load(Ordering::Relaxed)
                    && matches!(m, MavMessage::PARAM_REQUEST_READ(_))
                {
                    replies.clear();
                }
                let uid = uid.load(Ordering::Relaxed);
                let answer = version.load(Ordering::Relaxed);
                // Una scheda che ignora le richieste dei flussi
                // (`ignore_stream_requests`): non arrivano alla
                // telemetria; l'ACK generico resta.
                let ignored = ignore_streams.load(Ordering::Relaxed) && is_stream_request(&m);
                let told = if ignored {
                    Vec::new()
                } else {
                    telemetry.handle(&m, now)
                };
                replies.extend(
                    told.into_iter()
                        .filter(|r| answer || !matches!(r, MavMessage::AUTOPILOT_VERSION(_)))
                        .map(|r| with_uid(r, uid)),
                );
                let from_pilot = pilot_turn(state, &types, from.system_id, &m, now);
                state.sync(&types);
                drop(types);
                // Un comando del modello non è dei risponditori.
                let mut handled = from_pilot.is_some();
                replies.extend(from_pilot.into_iter().flatten());
                if !handled {
                    for r in responders.iter_mut() {
                        if let Some(out) = r.handle(&m, state, now) {
                            replies.extend(out);
                            handled = true;
                            break;
                        }
                    }
                }
                if let (MavMessage::COMMAND_LONG(c), true, false) =
                    (&m, ack.load(Ordering::Relaxed), handled)
                {
                    replies.push(MavMessage::COMMAND_ACK(COMMAND_ACK_DATA {
                        command: c.command,
                        result: MavResult::MAV_RESULT_ACCEPTED,
                        ..COMMAND_ACK_DATA::DEFAULT
                    }));
                }
            }
            // Si registra prima di rispondere: chi legge
            // `received` dopo una risposta trova la richiesta.
            // MANUAL_CONTROL va nell'anello, con l'istante del
            // giro che l'ha ricevuto: lo stesso che il modello
            // ha avuto, fuori da una pausa; in pausa si registra
            // senza arrivare al modello.
            if let MavMessage::MANUAL_CONTROL(d) = &m {
                manual
                    .lock()
                    .unwrap_or_else(PoisonError::into_inner)
                    .push(now, d.clone());
            } else {
                received
                    .lock()
                    .unwrap_or_else(PoisonError::into_inner)
                    .push(m);
            }
            for reply in &replies {
                send(reply);
            }
        }
        // Un riavvio chiesto adesso comincia subito, dopo il
        // suo ACK.
        let current = match state.reboot.take() {
            Some(d) => {
                let mut slot = pause.lock().unwrap_or_else(PoisonError::into_inner);
                *slot = Some(Pause::new(now, now + d, PauseKind::Reboot));
                let (wipe, current) = pause_turn(&mut slot, now);
                drop(slot);
                // La pausa c'è: la richiesta di una scheda nuova ha
                // finito (`resetting`).
                resetting.store(false, Ordering::SeqCst);
                if let Some(wipe) = wipe {
                    log_event(
                        dlog,
                        "riavvio della scheda finta: modello e parametri di avvio rifatti",
                    );
                    wipe_for_reboot(wipe, telemetry, responders, state, delayed, held, beat);
                }
                current
            }
            None => current,
        };
        // Un gancio dei test: durante un riavvio la scheda che
        // si avvia manda l'heartbeat in BOOT a 1 Hz, come
        // `scheduler_delay_callback`; niente altro.
        let boot_due = |last: Option<Instant>| {
            current
                .filter(|p| p.kind == PauseKind::Reboot && boot_beats.load(Ordering::Relaxed))
                .map(|p| boot_beat_due(p.since, last))
        };
        if boot_due(*boot_beat).is_some_and(|due| now >= due) {
            send(&heartbeat(Beat {
                status: MavState::MAV_STATE_BOOT,
                ..Beat::BOOT
            }));
            *boot_beat = Some(now);
        }
        let boot_next = boot_due(*boot_beat);
        // Con il collegamento caduto la scheda va avanti, ma
        // niente di quello che manda arriva.
        let deliver = current.is_none();
        let mut send = |m: &MavMessage| {
            if deliver {
                send(m);
            }
        };
        // Durante un riavvio la scheda è spenta: si aspetta la
        // ripresa.
        let next = if let Some(p) = current.filter(|p| p.kind == PauseKind::Reboot) {
            boot_next.map_or(p.until, |due| due.min(p.until))
        } else {
            let (due, later): (Vec<_>, Vec<_>) = delayed.drain(..).partition(|(t, _)| now >= *t);
            *delayed = later;
            for (_, reply) in &due {
                send(reply);
            }
            if !hold_sets.load(Ordering::Relaxed) {
                for reply in held.drain(..) {
                    send(&reply);
                }
            }
            let copies =
                std::mem::take(&mut *replays.lock().unwrap_or_else(PoisonError::into_inner));
            let types = types.lock().unwrap_or_else(PoisonError::into_inner);
            for (name, value, listed) in copies {
                if let Some(m) = late_copy(&state.params, &types, &name, value, listed) {
                    send(&m);
                }
            }
            let others =
                std::mem::take(&mut *other_beats.lock().unwrap_or_else(PoisonError::into_inner));
            for component in others {
                let h = MavHeader {
                    component_id: component,
                    ..header
                };
                let _ = transport.send(&h, &companion_heartbeat());
            }
            // Un gancio dei test da annunciare: preso prima del
            // modello, così il cambio che annuncia è già visto, e
            // annunciato prima di `tick`. Quello che `tick` cambia
            // aspetta il turno dell'heartbeat, come sulla scheda.
            let announced = state.pilot.take_announce();
            // Il periodo dopo l'annuncio: un periodo cambiato
            // prima di un gancio vale già per l'heartbeat che il
            // gancio fa partire (vedi `set_armed`).
            let period = Duration::from_micros(heartbeat_us.load(Ordering::Relaxed));
            if let Some(announced) = announced {
                state.sync(&types);
                for m in beat.announce(now, period, Beat::of(state), announced) {
                    send(&m);
                }
            }
            // Il tempo del modello: failsafe, volo, disarmo
            // automatico, prima dell'heartbeat che li dice.
            let (texts, timers, manual_due) = {
                let mut model = state.pilot.lock();
                let lookup = state.lookup(&types);
                if state.pilot.stick_moved.swap(false, Ordering::Relaxed) {
                    model.pilot_stick_moved(&lookup, now);
                }
                (
                    model.tick(&lookup, now),
                    model.has_timers(&lookup),
                    model.next_due(),
                )
            };
            // Quello che `tick` ha cambiato, per l'heartbeat del
            // turno e per la telemetria.
            state.sync(&types);
            drop(types);
            for text in texts {
                send(&reply_message(text));
            }
            // Con il ciclo della scheda fermo nei giroscopi
            // parte solo l'heartbeat: la telemetria riprende
            // alla fine (`Responder::holds_the_loop`).
            let held = responders.iter().any(|r| r.holds_the_loop());
            // Nella finestra del trim del livello la scheda non
            // chiama neanche la callback: niente heartbeat
            // (`Responder::heartbeat_muted_until`).
            let muted = responders
                .iter()
                .filter_map(|r| r.heartbeat_muted_until(now))
                .max();
            let beats = if muted.is_some() {
                Vec::new()
            } else {
                beat.due(now, period, Beat::of(state))
            };
            let streams = if held {
                Vec::new()
            } else {
                telemetry.due(state, now)
            };
            for m in beats.into_iter().chain(streams) {
                send(&m);
            }
            for r in responders.iter_mut() {
                for m in r.due(state, now) {
                    send(&m);
                }
            }
            // Finiti i giroscopi in questo giro, la telemetria
            // riparte al prossimo.
            let held = responders.iter().any(|r| r.holds_the_loop());
            let muted = responders
                .iter()
                .filter_map(|r| r.heartbeat_muted_until(now))
                .max();
            let next_beat = muted.map_or(beat.next(), |m| beat.next().max(m));
            [
                (!held).then(|| telemetry.next_due()).flatten(),
                delayed.iter().map(|(t, _)| *t).min(),
                manual_due,
                timers.then_some(now + PILOT_TICK),
            ]
            .into_iter()
            .chain(responders.iter().map(|r| r.next_due()))
            .flatten()
            .fold(next_beat, Instant::min)
        };
        // I cambiamenti dei parametri si scrivono accorpati: il ciclo si
        // sveglia quando l'ultimo rimandato è da scrivere.
        watch.changes(dlog, state, paused, now);
        let mut memory = memory.lock().unwrap_or_else(PoisonError::into_inner);
        memory.sync(&state.params, &state.hidden_notch, clock());
        let next = memory.next_due().map_or(next, |due| due.min(next));
        drop(memory);
        next
    }
}

/// Scrive subito nel file della memoria i parametri di `state`.
fn sync_memory_now(memory: &Mutex<BoardMemory>, state: &SimState) {
    memory
        .lock()
        .unwrap_or_else(PoisonError::into_inner)
        .sync_now(&state.params, &state.hidden_notch);
}

/// Gancio dei test: il veicolo finto fatto girare a passi, con l'ora data
/// (`FakeVehicle::stepped`).
#[cfg(feature = "test-hooks")]
pub struct SimStepper {
    /// `None` quando il ciclo è finito: il trasporto è chiuso o il veicolo
    /// non c'è più.
    sim: Option<SimLoop>,
    transport: Arc<dyn Transport>,
    wakes: Receiver<()>,
    /// L'ora dei ganci (`FakeVehicle::now`).
    clock: Arc<Mutex<Option<Instant>>>,
    /// Il prossimo istante in cui il ciclo ha qualcosa da fare.
    next: Instant,
}

#[cfg(feature = "test-hooks")]
impl SimStepper {
    /// Un giro all'ora `now`, che non torna indietro: quello che i due thread
    /// fanno con quello che è pronto a `now`. Ogni messaggio già arrivato al
    /// trasporto è un giro, con l'ora del passo come arrivo; poi un giro
    /// senza messaggio se un gancio ha svegliato il ciclo o se è l'ora del
    /// prossimo invio in programma. Come il thread, il ciclo finisce dopo i
    /// messaggi arrivati prima, quando il trasporto dà errore (chiuso) o il
    /// veicolo cade: da lì `false`.
    pub fn step(&mut self, now: Instant) -> bool {
        use crossbeam_channel::TryRecvError;
        let Some(sim) = self.sim.as_mut() else {
            return false;
        };
        *self.clock.lock().unwrap_or_else(PoisonError::into_inner) = Some(now);
        let mut arrived = VecDeque::new();
        let mut closed = false;
        while let Some(received) = self.transport.try_recv() {
            match received {
                Ok(m) => arrived.push_back((now, m)),
                Err(_) => {
                    closed = true;
                    break;
                }
            }
        }
        let woken = match self.wakes.try_recv() {
            Ok(()) => true,
            Err(TryRecvError::Empty) => false,
            Err(TryRecvError::Disconnected) => {
                closed = true;
                false
            }
        };
        while let Some(m) = arrived.pop_front() {
            self.next = sim.turn(Some(m), !arrived.is_empty(), now, || now);
        }
        if woken || now >= self.next {
            self.next = sim.turn(None, false, now, || now);
        }
        if closed {
            sim.close();
            self.sim = None;
            return false;
        }
        true
    }
}

pub struct FakeVehicle {
    transport: Arc<dyn Transport>,
    /// La pausa in corso o l'ultima, con il suo tipo.
    pause: Arc<Mutex<Option<Pause>>>,
    /// I messaggi ricevuti, tranne MANUAL_CONTROL (vedi `manual`).
    received: Arc<Mutex<Vec<MavMessage>>>,
    manual: Arc<Mutex<ManualLog>>,
    ack: Arc<AtomicBool>,
    drop_nth: Arc<AtomicUsize>,
    ignore_reads: Arc<AtomicBool>,
    ignore_sets: Arc<AtomicBool>,
    /// Il modello di ArduCopter, per i ganci dei test.
    pilot: Pilot,
    set_delay_ms: Arc<AtomicU64>,
    hold_sets: Arc<AtomicBool>,
    clamps: Arc<Mutex<BTreeMap<String, f32>>>,
    /// Le copie in ritardo da mandare (`replay_param_value`): nome, valore e
    /// se è una voce dell'elenco.
    replays: Arc<Mutex<Vec<(String, f32, bool)>>>,
    /// I tipi dichiarati con `set_param_type`; gli altri parametri sono REAL32.
    types: Arc<Mutex<BTreeMap<String, MavParamType>>>,
    /// I valori scritti da fuori (`set_board_param`), da applicare al prossimo giro.
    board_sets: Arc<Mutex<Vec<(String, f32)>>>,
    /// Gli HEARTBEAT da mandare una volta, da un altro componente dello stesso sistema.
    other_beats: Arc<Mutex<Vec<u8>>>,
    /// L'UID del processore in AUTOPILOT_VERSION (`set_uid`); 0 di fabbrica: nessun UID.
    uid: Arc<AtomicU64>,
    /// La scheda risponde alla richiesta di AUTOPILOT_VERSION (`answer_version`).
    version: Arc<AtomicBool>,
    /// I flussi in programma da dimenticare al prossimo giro (`forget_streams`).
    forget_streams: Arc<AtomicBool>,
    /// Le richieste dei flussi non cambiano niente (`ignore_stream_requests`).
    ignore_streams: Arc<AtomicBool>,
    /// Durante un riavvio parte l'heartbeat in BOOT (`boot_heartbeats`).
    boot_beats: Arc<AtomicBool>,
    heartbeat_us: Arc<AtomicU64>,
    /// Il movimento simulato; il ciclo lo copia in `SimState` a ogni giro.
    motion: Arc<Mutex<SimMotion>>,
    /// La batteria vera del banco (`set_true_battery`).
    true_battery: Arc<Mutex<Option<TrueBattery>>>,
    /// I parametri del notch alla rilettura dopo `ENABLE` (`notch_visible_at_once`).
    notch_at_once: Arc<AtomicBool>,
    /// Le regolazioni delle calibrazioni per i test.
    cal_hooks: SharedHooks,
    /// Le regolazioni della calibrazione della bussola per i test.
    mag_hooks: SharedMagHooks,
    /// I ganci e le uscite della prova motori (`MotorSim`).
    motors: SharedMotors,
    /// Di quanto anticipare l'accensione della scheda al prossimo giro
    /// (`power_on_earlier`).
    power_on_shift: Arc<Mutex<Duration>>,
    /// La memoria su file della scheda (`try_simulator`); senza file non salva.
    memory: Arc<Mutex<BoardMemory>>,
    /// Il registro di debug (`debug_log`): solo con il simulatore e la sua memoria su file.
    log: Option<DebugLog>,
    /// Le frasi della memoria (`BoardMemory::shown`), lette senza aspettare il ciclo.
    memory_notes: Arc<Mutex<Vec<String>>>,
    /// Il ritardo delle scritture della memoria (`slow_board_writes`).
    write_delay: Arc<AtomicU64>,
    /// I parametri di una scheda nuova da mettere al prossimo giro del ciclo
    /// (`reset_board`).
    new_board: Arc<Mutex<Option<NewBoard>>>,
    /// Una scheda nuova chiesta e il suo riavvio non ancora cominciato: vero da
    /// `reset_board` fino al momento in cui il ciclo mette la pausa del riavvio (o
    /// scarta la richiesta), mai prima. Così fra la richiesta e la pausa c'è sempre
    /// una delle due cose da vedere (`reset_pending`, `paused`), anche mentre il ciclo
    /// scrive il file.
    resetting: Arc<AtomicBool>,
    /// Sveglia il ciclo principale.
    wake: Sender<()>,
    threads: Vec<JoinHandle<()>>,
    /// Vedi `started`.
    started: Instant,
    /// Gancio dei test: l'ora dell'ultimo passo del veicolo a passi
    /// (`SimStepper::step`), per i ganci che guardano l'ora; senza, l'ora vera.
    #[cfg(feature = "test-hooks")]
    clock: Arc<Mutex<Option<Instant>>>,
}

impl FakeVehicle {
    /// Manda un heartbeat ArduPilot (sistema 1, componente 1) al secondo verso `to`.
    pub fn spawn_udp(to: SocketAddr) -> FakeVehicle {
        Self::with_params(to, Vec::new())
    }

    /// Come `spawn_udp`, e in più serve i parametri dati: REAL32, se
    /// `set_param_type` non dichiara un altro tipo.
    pub fn with_params(to: SocketAddr, params: Vec<(String, f32)>) -> FakeVehicle {
        Self::with_setup(to, params, |_| {})
    }

    /// Come `with_params`, con l'errore al posto del panico quando il socket o un
    /// thread non si aprono: per il simulatore scelto dall'interfaccia.
    pub fn try_with_params(to: SocketAddr, params: Vec<(String, f32)>) -> io::Result<FakeVehicle> {
        Self::try_with_setup(to, params, |_| {})
    }

    /// Come `with_params`, con `setup` chiamata prima che il finto parta: le
    /// impostazioni (per esempio `set_ack` o `drop_every_nth_param`) valgono
    /// già per le prime richieste della GCS.
    pub fn with_setup(
        to: SocketAddr,
        params: Vec<(String, f32)>,
        setup: impl FnOnce(&FakeVehicle),
    ) -> FakeVehicle {
        Self::try_with_setup(to, params, setup)
            .expect("veicolo finto: socket UDP o thread non disponibili")
    }

    /// `with_setup` con l'errore restituito. Verso un indirizzo di loopback il finto
    /// apre il suo socket solo su loopback: dalla rete non si raggiunge.
    pub fn try_with_setup(
        to: SocketAddr,
        params: Vec<(String, f32)>,
        setup: impl FnOnce(&FakeVehicle),
    ) -> io::Result<FakeVehicle> {
        Self::start(to, params, BoardMemory::none(), None, setup)
    }

    /// Il simulatore dell'app: la scheda finta configurata (`SimBoard::Configured`)
    /// con i suoi parametri ritrovati nella memoria `memory` (`SimMemory`): ogni
    /// parametro che accetta, e ogni calibrazione che ne scrive, finisce nel file, e
    /// al prossimo avvio la scheda è com'era. Quello che non andava nel file lo
    /// dice `board_notes`. Con l'errore al posto del panico, come `try_with_params`.
    pub fn try_simulator(to: SocketAddr, memory: SimMemory) -> io::Result<FakeVehicle> {
        Self::try_simulator_with_clock(to, memory, utc_clock)
    }

    /// `try_simulator` con `clock` per l'ora delle righe del registro di debug
    /// (`DebugLog`): l'applicazione dà l'ora locale. Il registro nasce con la
    /// memoria su file, nella stessa cartella (`DEBUG_LOG_NAME`), da vuoto.
    pub fn try_simulator_with_clock(
        to: SocketAddr,
        memory: SimMemory,
        clock: Clock,
    ) -> io::Result<FakeVehicle> {
        let log_path = match &memory {
            SimMemory::File(path) => Some(path.with_file_name(DEBUG_LOG_NAME)),
            _ => None,
        };
        let configured = simulator_board(SimBoard::Configured);
        let (memory, params) = match memory {
            SimMemory::Off => (BoardMemory::none(), configured),
            SimMemory::File(path) => BoardMemory::open(path, simulator_board),
            SimMemory::Unavailable(why) => (BoardMemory::unavailable(&why), configured),
        };
        // Il registro nasce in `start`, quando il socket è aperto: un veicolo che non
        // parte non tronca il registro del collegamento di prima.
        let log = log_path.map(|path| LogStart {
            path,
            clock,
            intro: [format!(
                "simulatore avviato, gc-core {}",
                env!("CARGO_PKG_VERSION")
            )]
            .into_iter()
            .chain(memory.report().iter().cloned())
            .chain(memory.notes())
            .chain([format!("parametri di partenza: {}", radio_summary(&params))])
            .collect(),
        });
        Self::start(to, params, memory, log, |_| {})
    }

    /// Il registro di debug, se il simulatore ce l'ha: una maniglia per chi vuole
    /// scrivere eventi suoi (le pagine dell'app) senza sapere chi c'è dietro.
    pub fn debug_log(&self) -> Option<DebugLog> {
        self.log.clone()
    }

    fn start(
        to: SocketAddr,
        params: Vec<(String, f32)>,
        memory: BoardMemory,
        log: Option<LogStart>,
        setup: impl FnOnce(&FakeVehicle),
    ) -> io::Result<FakeVehicle> {
        let bind = if to.ip().is_loopback() {
            SocketAddr::new(to.ip(), 0)
        } else {
            (Ipv4Addr::UNSPECIFIED, 0).into()
        };
        let transport = transport::udp(bind, Some(to))?;
        let log = log.map(|start| {
            let log = DebugLog::create(&start.path, start.clock);
            for line in &start.intro {
                log.event(line);
            }
            log
        });
        let (mut fake, wakes) = Self::new(transport, memory, log, Instant::now());
        setup(&fake);
        // La scheda si accende con il GPS del banco, o con quello di `setup`.
        fake.pilot.boot();
        let (tx, incoming) = crossbeam_channel::unbounded();

        let receiver = {
            let transport = fake.transport.clone();
            thread::Builder::new()
                .name("gc-sim-recv".into())
                .spawn(move || {
                    // Finisce al primo errore, anche quello di `close`: il
                    // canale chiuso ferma poi il ciclo principale.
                    // Con l'istante di arrivo: la scheda tratta insieme
                    // quello che trova nel buffer (vedi `SimState::arrived`).
                    while let Ok(received) = transport.recv() {
                        if tx.send((Instant::now(), received)).is_err() {
                            return;
                        }
                    }
                })?
        };
        // Da qui un errore lascia cadere il finto: `Drop` chiude il trasporto e
        // aspetta chi riceve.
        fake.threads.push(receiver);

        let mut sim = SimLoop::new(&fake, params, Instant::now());
        let main = thread::Builder::new()
            .name("gc-sim".into())
            .spawn(move || {
                let mut wait = Duration::ZERO;
                loop {
                    let message = select! {
                        recv(incoming) -> m => match m {
                            Ok(m) => Some(m),
                            // Il thread che riceve è finito: `close`.
                            Err(_) => {
                                sim.close();
                                return;
                            }
                        },
                        recv(wakes) -> w => match w {
                            Ok(()) => None,
                            // Il veicolo finto non c'è più.
                            Err(_) => {
                                sim.close();
                                return;
                            }
                        },
                        default(wait) => None,
                    };
                    let now = Instant::now();
                    let next = sim.turn(message, !incoming.is_empty(), now, Instant::now);
                    wait = next.saturating_duration_since(Instant::now());
                }
            })?;
        fake.threads.push(main);
        Ok(fake)
    }

    /// Il veicolo con i ganci a riposo sul trasporto `transport`, acceso a
    /// `now`, senza thread, e il canale dei risvegli del ciclo.
    fn new(
        transport: Arc<dyn Transport>,
        memory: BoardMemory,
        log: Option<DebugLog>,
        now: Instant,
    ) -> (FakeVehicle, Receiver<()>) {
        let (wake, wakes) = crossbeam_channel::bounded(1);
        let fake = FakeVehicle {
            log,
            transport,
            pause: Arc::new(Mutex::new(None)),
            received: Arc::new(Mutex::new(Vec::new())),
            manual: Arc::new(Mutex::new(ManualLog::default())),
            ack: Arc::new(AtomicBool::new(true)),
            drop_nth: Arc::new(AtomicUsize::new(0)),
            ignore_reads: Arc::new(AtomicBool::new(false)),
            ignore_sets: Arc::new(AtomicBool::new(false)),
            pilot: Pilot::new(),
            set_delay_ms: Arc::new(AtomicU64::new(0)),
            hold_sets: Arc::new(AtomicBool::new(false)),
            clamps: Arc::new(Mutex::new(BTreeMap::new())),
            replays: Arc::new(Mutex::new(Vec::new())),
            types: Arc::new(Mutex::new(BTreeMap::new())),
            board_sets: Arc::new(Mutex::new(Vec::new())),
            other_beats: Arc::new(Mutex::new(Vec::new())),
            uid: Arc::new(AtomicU64::new(0)),
            version: Arc::new(AtomicBool::new(true)),
            forget_streams: Arc::new(AtomicBool::new(false)),
            ignore_streams: Arc::new(AtomicBool::new(false)),
            boot_beats: Arc::new(AtomicBool::new(false)),
            heartbeat_us: Arc::new(AtomicU64::new(micros(HEARTBEAT_PERIOD))),
            motion: Arc::new(Mutex::new(SimMotion::default())),
            true_battery: Arc::new(Mutex::new(None)),
            notch_at_once: Arc::new(AtomicBool::new(false)),
            cal_hooks: Arc::new(Mutex::new(CalHooks::default())),
            mag_hooks: Arc::new(Mutex::new(MagHooks::default())),
            motors: Arc::new(Mutex::new(MotorHooks::default())),
            power_on_shift: Arc::new(Mutex::new(Duration::ZERO)),
            memory_notes: memory.shown(),
            write_delay: memory.delay(),
            memory: Arc::new(Mutex::new(memory)),
            new_board: Arc::new(Mutex::new(None)),
            resetting: Arc::new(AtomicBool::new(false)),
            wake,
            threads: Vec::new(),
            started: now,
            #[cfg(feature = "test-hooks")]
            clock: Arc::default(),
        };
        (fake, wakes)
    }

    /// Gancio dei test: il veicolo finto senza thread, sul trasporto
    /// `transport` (quello in memoria, `transport::memory_pair`), acceso a
    /// `now`, con i parametri `params` e `setup` chiamata prima che parta, come
    /// `with_setup`. Ogni giro lo fa `SimStepper::step` all'ora data, con lo
    /// stesso codice del thread; i ganci che guardano l'ora (`drop_link`,
    /// `paused`, `esc_outputs`…) prendono quella dell'ultimo passo.
    #[cfg(feature = "test-hooks")]
    pub fn stepped(
        transport: Arc<dyn Transport>,
        params: Vec<(String, f32)>,
        setup: impl FnOnce(&FakeVehicle),
        now: Instant,
    ) -> (FakeVehicle, SimStepper) {
        let (fake, wakes) = Self::new(transport.clone(), BoardMemory::none(), None, now);
        *fake.clock.lock().unwrap_or_else(PoisonError::into_inner) = Some(now);
        setup(&fake);
        fake.pilot.boot();
        let stepper = SimStepper {
            sim: Some(SimLoop::new(&fake, params, now)),
            transport,
            wakes,
            clock: fake.clock.clone(),
            next: now,
        };
        (fake, stepper)
    }

    /// L'ora dei ganci: adesso, o quella dell'ultimo passo del veicolo a passi.
    fn now(&self) -> Instant {
        #[cfg(feature = "test-hooks")]
        if let Some(t) = *self.clock.lock().unwrap_or_else(PoisonError::into_inner) {
            return t;
        }
        Instant::now()
    }

    /// Un riavvio della scheda lungo `d`, scelto dal test. Durante la pausa:
    /// niente heartbeat (tranne quelli in BOOT, con `boot_heartbeats`),
    /// telemetria, COMMAND_ACK e risposte sui parametri (anche quelle in
    /// ritardo o trattenute), e le richieste non si sentono.
    /// Alla ripresa la scheda è ripartita: i flussi chiesti sono dimenticati
    /// (la GCS deve chiederli di nuovo), l'orologio dei messaggi
    /// (`time_boot_ms`) riparte da 0, le calibrazioni in corso non ci sono
    /// più, i motivi di rifiuto all'armo che chiedevano il riavvio sono
    /// spariti e il modello di ArduCopter è nuovo, disarmato, con il solo fix
    /// del GPS di prima (`wipe_for_reboot`, come `reboot_board`). Un gancio
    /// del modello (`set_armed`, `set_mode`, …) dato prima che il ciclo veda la
    /// pausa si perde con il riavvio; dato dopo va nel primo heartbeat dopo la
    /// ripresa. Una pausa in corso,
    /// di qualunque tipo, è sostituita da questa, che finisce `d` da adesso,
    /// o prima con `end_pause`. Per un collegamento caduto con la scheda che
    /// va avanti c'è `drop_link`.
    pub fn pause_heartbeat(&self, d: Duration) {
        self.start_pause(d, PauseKind::Reboot);
    }

    /// Il riavvio comandato: quello che fa
    /// `MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN` dopo l'ACK, cioè `pause_heartbeat`
    /// per `REBOOT_PAUSE` (4 s). Una pausa in corso è sostituita da questa.
    pub fn reboot_board(&self) {
        self.pause_heartbeat(REBOOT_PAUSE);
    }

    /// Una scheda finta nuova (`SimBoard::New`, di fabbrica) o configurata
    /// (`SimBoard::Configured`, con i consigliati) al posto di questa: il ciclo
    /// del finto ne mette i parametri al posto di quelli di adesso e riavvia la
    /// scheda (come `reboot_board`), così la GCS li riscarica come dopo un riavvio
    /// vero; il file della memoria segue. Da armata no: `can_reset_board` lo dice
    /// qui e il ciclo lo rifà quando la prende (`apply_new_board`), perché nel
    /// frattempo la scheda può essersi armata; il motivo resta quello. Finché il
    /// ciclo non l'ha presa la richiesta è in attesa (`reset_pending`).
    pub fn reset_board(&self, board: SimBoard) -> Result<(), &'static str> {
        if let Err(why) = self.can_reset_board() {
            log_event(
                &self.log,
                &format!(
                    "richiesta scheda {} rifiutata: {why}",
                    memory::label_word(board)
                ),
            );
            return Err(why);
        }
        log_event(
            &self.log,
            &format!("richiesta scheda {}", memory::label_word(board)),
        );
        *self
            .new_board
            .lock()
            .unwrap_or_else(PoisonError::into_inner) = Some((board, simulator_board(board)));
        self.resetting.store(true, Ordering::SeqCst);
        self.wake();
        Ok(())
    }

    /// Una scheda nuova chiesta con `reset_board` il cui riavvio non è ancora
    /// cominciato. Fra la richiesta e `paused` vero ce n'è sempre una delle due: chi
    /// la legge prima di `paused` non vede mai un buco, nemmeno mentre il ciclo scrive
    /// il file.
    pub fn reset_pending(&self) -> bool {
        self.resetting.load(Ordering::SeqCst)
    }

    /// Fa lente le scritture della memoria su file: ognuna aspetta `d` prima di
    /// partire, come una cartella lenta (le prove della raffica e dell'etichetta).
    pub fn slow_board_writes(&self, d: Duration) {
        self.write_delay.store(
            u64::try_from(d.as_millis()).unwrap_or(u64::MAX),
            Ordering::Relaxed,
        );
    }

    /// La scheda si può cambiare adesso: se è armata (dal pilota o da una prova
    /// motori), come per un riavvio vero, il motivo.
    pub fn can_reset_board(&self) -> Result<(), &'static str> {
        if self.copter().armed || self.motor_test_active() {
            Err(RESET_ARMED)
        } else {
            Ok(())
        }
    }

    /// Quello che la memoria su file ha da dire: il file che non andava, le righe
    /// scartate, l'ultima scrittura non riuscita. Vuoto se va tutto bene.
    pub fn board_notes(&self) -> Vec<String> {
        self.memory_notes
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .clone()
    }

    /// Il collegamento cade per `d` con la scheda che va avanti: niente di
    /// quello che manda arriva e niente di quello che riceve la raggiunge, ma
    /// l'orologio, i flussi chiesti e la sessione delle sei pose restano. Alla
    /// fine la scheda riprende da dove è arrivata (per esempio ripete la
    /// richiesta della posa in corso), come dopo un buco del Wi-Fi. È l'unico
    /// silenzio puro del finto. Una pausa in corso è sostituita da questa.
    pub fn drop_link(&self, d: Duration) {
        self.start_pause(d, PauseKind::Link);
    }

    fn start_pause(&self, d: Duration, kind: PauseKind) {
        let now = self.now();
        *self.pause.lock().unwrap_or_else(PoisonError::into_inner) =
            Some(Pause::new(now, now + d, kind));
        self.wake();
    }

    /// Fa finire adesso la pausa in corso, di qualunque tipo: così un test la
    /// tiene finché non ha visto lo stato che aspetta, invece che per un tempo
    /// fisso. Un riavvio (`pause_heartbeat`, `reboot_board`, il comando) finisce
    /// come alla ripresa prevista ma adesso: il ciclo passa di nuovo da
    /// `wipe_for_reboot` con la ripresa adesso, anche se non aveva ancora visto
    /// la pausa, e l'heartbeat e l'orologio ripartono da qui. Un collegamento
    /// caduto (`drop_link`) si riapre e basta: la scheda era andata avanti.
    /// Senza una pausa in corso non fa niente.
    pub fn end_pause(&self) {
        let mut slot = self.pause.lock().unwrap_or_else(PoisonError::into_inner);
        if let Some(p) = slot.as_mut() {
            end_pause_at(p, self.now());
        }
        drop(slot);
        self.wake();
    }

    /// Una pausa di qualunque tipo è in corso adesso: anche quella del
    /// riavvio comandato, che il ciclo comincia dopo l'ACK. Così un test sa
    /// che una sua `pause_heartbeat` viene dopo quella e la sostituisce.
    pub fn paused(&self) -> bool {
        let now = self.now();
        self.pause
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .is_some_and(|p| now < p.until)
    }

    /// Tutti i messaggi ricevuti dalla GCS finora, in ordine di arrivo, tranne
    /// MANUAL_CONTROL (vedi `manual_controls`).
    pub fn received(&self) -> Vec<MavMessage> {
        self.received
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .clone()
    }

    /// Con `true` (predefinito) ogni COMMAND_LONG che non è del modello di
    /// ArduCopter (modo, armamento, funzioni ausiliarie, decollo) né di un
    /// risponditore (calibrazioni, riavvio) riceve un COMMAND_ACK accettato;
    /// con `false` la scheda tace, come un firmware che ignora i comandi di
    /// intervallo. Il modello e i risponditori rispondono sempre con i loro ACK
    /// (i risponditori hanno i loro ganci, per esempio `lose_next_cal_ack`).
    pub fn set_ack(&self, on: bool) {
        self.ack.store(on, Ordering::Relaxed);
    }

    /// Allo scaricamento dell'elenco salta ogni `n`-esimo parametro (il 37°, il
    /// 74°, ...), come un collegamento che perde pacchetti; con 0 non salta
    /// niente. Le richieste per indice o per nome ricevono sempre risposta.
    pub fn drop_every_nth_param(&self, n: usize) {
        self.drop_nth.store(n, Ordering::Relaxed);
    }

    /// Con `true` le PARAM_REQUEST_READ restano senza risposta, come una scheda
    /// che perde anche i recuperi.
    pub fn ignore_param_reads(&self, on: bool) {
        self.ignore_reads.store(on, Ordering::Relaxed);
    }

    /// Con `true` le PARAM_SET restano senza risposta e senza effetto.
    pub fn ignore_param_sets(&self, on: bool) {
        self.ignore_sets.store(on, Ordering::Relaxed);
    }

    /// Con `true` le risposte a PARAM_SET restano trattenute (il valore si
    /// applica subito); con `false` partono subito, comprese quelle trattenute.
    pub fn hold_param_set_replies(&self, on: bool) {
        self.hold_sets.store(on, Ordering::Relaxed);
        self.wake();
    }

    /// La risposta a PARAM_SET parte dopo `d`; il valore si applica subito.
    pub fn delay_param_set_reply(&self, d: Duration) {
        self.set_delay_ms.store(
            u64::try_from(d.as_millis()).unwrap_or(u64::MAX),
            Ordering::Relaxed,
        );
    }

    /// Arma o disarma il modello di ArduCopter senza i controlli dell'armamento
    /// (`CopterModel::set_armed`): con un failsafe attivo non arma, e disarmare
    /// toglie il volo. L'heartbeat lo dice subito (se la scheda non è in pausa e
    /// se il gancio ha cambiato qualcosa): è un gancio dei test, e i ganci si
    /// annunciano subito; un armamento fatto dalla scheda (un comando) e un
    /// cambio del modello nello stesso giro (il failsafe che segue) aspettano
    /// invece il prossimo heartbeat, come sulla scheda, e con un cambio del
    /// modello ancora in attesa nemmeno il gancio parte subito. Un periodo
    /// cambiato prima di qui (`set_heartbeat_period`) vale già per
    /// quell'heartbeat: il ciclo legge il periodo dopo aver preso l'annuncio del
    /// gancio. Come la scheda, un modello armato senza MANUAL_CONTROL con
    /// `FS_THR_ENABLE` ≠ 0 (il valore di fabbrica e del banco) va in failsafe
    /// radio e, a terra, disarma al primo giro: un test che vuole la scheda
    /// armata senza flusso spegne quel failsafe nei parametri.
    pub fn set_armed(&self, on: bool) {
        self.pilot.hook(|m| m.set_armed(on));
        self.wake();
    }

    /// Gancio dei test e della dimostrazione, per le schede che partono non
    /// calibrate (`bench_params`; il simulatore dell'app nasce con la radio e i
    /// sensori già calibrati nei parametri): con `true` la scheda ha
    /// accelerometri, bussola e radio calibrati, e i tre motivi del banco («3D
    /// Accel calibration needed», «Compass not calibrated», «RC not
    /// calibrated») lasciano i testi periodici «PreArm: » e i rifiuti «Arm: »
    /// dell'armamento; con `false` tornano i motivi del banco ancora presenti
    /// (dopo una calibrazione degli accelerometri riuscita, per esempio, quel
    /// motivo non c'è più). Resta dopo un riavvio (sulla scheda le calibrazioni
    /// sono parametri), a differenza dei ganci del modello. Non tocca i
    /// controlli del modello (RC not found, failsafe, posizione, modo, gas,
    /// levette), che rifiutano lo stesso. Con gli accelerometri: il motivo
    /// «requires reboot» che il risponditore `accel` mette dopo una
    /// calibrazione riuscita non è uno dei tre e resta fino al riavvio.
    pub fn set_calibrated(&self, on: bool) {
        self.pilot.calibrated.store(on, Ordering::Relaxed);
        self.wake();
    }

    /// Il fix del GPS dell'ambiente da adesso, anche dopo i riavvii: sotto il
    /// 3D il ricevitore non serve all'EKF (una perdita), e l'EKF fissa la home
    /// quando si allinea (vedi `sim::flight`). Senza chiamarla è quello del
    /// banco, 3; da chiamare in `with_setup` per una scheda che si accende
    /// senza. Un valore oltre 8 (`GPS_FIX_TYPE_PPP`) vale 8.
    pub fn set_gps_fix(&self, fix: u8) {
        self.pilot.set_gps_fix(fix);
        self.wake();
    }

    /// In volo o a terra (`CopterModel::set_flying`): da disarmata `true` non
    /// ha effetto. Come `set_armed`, l'heartbeat lo dice subito solo se cambia
    /// quello che dice e nessun cambio del modello aspetta il suo turno: dopo
    /// un ARM accettato, per esempio, l'armamento resta al suo turno.
    pub fn set_flying(&self, on: bool) {
        self.pilot.hook(|m| m.set_flying(on));
        self.wake();
    }

    /// Con `true` il volo in Stabilize, AltHold e Loiter è delle levette
    /// (`CopterModel::set_sticks_flight`, `sim::dynamics`) e non del copione; di fabbrica
    /// `false`. Spento con il drone in volo alle levette, questo frena e resta alla quota
    /// (vedi `CopterModel::set_sticks_flight`). Consumatore: l'addestramento nel simulatore
    /// (`pages::volo::simpanel::drive_training` e `release_training`).
    pub fn set_sticks_flight(&self, on: bool) {
        self.pilot.hook(|m| m.set_sticks_flight(on));
        self.wake();
    }

    /// Il volo con le levette è acceso (`set_sticks_flight`): sola lettura, per chi vuole
    /// sapere se l'ha spento (la pagina di volo e le sue prove).
    pub fn sticks_flight(&self) -> bool {
        self.pilot.lock().sticks_flight()
    }

    /// C'è un mondo dell'addestramento (`set_world`): sola lettura.
    pub fn has_world(&self) -> bool {
        self.pilot.lock().has_world()
    }

    /// Il mondo dell'addestramento (`CopterModel::set_world`) o nessuno: con le levette
    /// (`set_sticks_flight`) il drone urta i solidi e la terra a velocità di schianto lo
    /// schianta; il volo a copione (rotta fissa, RTL, Land, sosta) non urta (lato più gentile).
    /// Resta dopo un riavvio. Consumatore: l'addestramento nel simulatore (`simpanel::drive_training`).
    pub fn set_world(&self, world: Option<World>) {
        self.pilot.hook(|m| m.set_world(world));
        self.wake();
    }

    /// Rimette il drone sulla piazzola, disarmato (`CopterModel::place_on_pad`): `false`, senza
    /// cambiare niente, se la scheda è armata. Non è un messaggio MAVLink e c'è solo con il
    /// simulatore. Consumatore: il pulsante «Ricomincia» dell'addestramento (`simpanel::drive_training`).
    pub fn place_on_pad(&self) -> bool {
        let mut done = false;
        self.pilot.hook(|m| done = m.place_on_pad());
        self.wake();
        done
    }

    /// Il ritardo del collegamento fra la GCS e la scheda (`CopterModel::set_link_delay`): un
    /// MANUAL_CONTROL agisce non prima di `d` dopo il suo arrivo. Di fabbrica zero; la
    /// costante vera la dà il banco (task 30). Resta dopo un riavvio.
    pub fn set_link_delay(&self, d: Duration) {
        self.pilot.hook(|m| m.set_link_delay(d));
        self.wake();
    }

    /// Il modo, senza controlli (`CopterModel::set_mode`): un modo che la
    /// scheda non ha non si prende. L'heartbeat lo dice subito alle condizioni
    /// di `set_flying`.
    pub fn set_mode(&self, mode: u32) {
        self.pilot.hook(|m| m.set_mode(mode));
        self.wake();
    }

    /// Le prossime `count` risposte (COMMAND_ACK) a `command` non partono, qualunque sia
    /// l'esito: il comando si esegue lo stesso e i suoi testi STATUSTEXT arrivano. Vale per
    /// i comandi del modello di ArduCopter (COMPONENT_ARM_DISARM, DO_SET_MODE,
    /// DO_AUX_FUNCTION, NAV_TAKEOFF) e per la prova motori (DO_MOTOR_TEST: un avvio, un
    /// rinnovo o uno STOP eseguiti senza conferma), e il conto è per `MavCmd`: con
    /// COMPONENT_ARM_DISARM si perde anche la risposta di un disarmo. Ogni reinvio della GCS
    /// (`confirmation` 1, 2) è un comando e consuma un'unità: 3 (`COMMAND_ATTEMPTS`) perde
    /// tutti i tentativi. `count` 0 toglie il gancio, e un riavvio della scheda lo toglie
    /// come i ganci del modello. Così si prova «scheda armata, conferma persa».
    pub fn set_command_ack_lost(&self, command: MavCmd, count: u32) {
        self.pilot.set_acks_lost(command, count);
    }

    /// Gancio dei test: un HEARTBEAT, una volta, da un altro componente `component` dello
    /// stesso sistema (un computer di bordo), che si dice armato e in stato critico: chi lo
    /// prendesse per la scheda lo vedrebbe subito.
    pub fn send_heartbeat_from(&self, component: u8) {
        self.other_beats
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .push(component);
        self.wake();
    }

    /// Gancio dei test: con `true` la scheda rifiuta `command` (un comando del modello:
    /// COMPONENT_ARM_DISARM, DO_SET_MODE, DO_AUX_FUNCTION, NAV_TAKEOFF) con DENIED, senza
    /// eseguirlo, anche «Spegni i motori» (la scheda vera non lo rifiuta: serve a provare
    /// come G-Controller mostra un rifiuto). Un riavvio della scheda lo toglie.
    pub fn deny_command(&self, command: MavCmd, on: bool) {
        let mut denied = self
            .pilot
            .denied
            .lock()
            .unwrap_or_else(PoisonError::into_inner);
        denied.retain(|c| *c != command);
        if on {
            denied.push(command);
        }
    }

    /// Gancio dei test: l'UID del processore che AUTOPILOT_VERSION dà da adesso (0: nessun
    /// UID, come di fabbrica). Cambiarlo fa sembrare il finto un'altra scheda con lo stesso
    /// sistema alla prossima richiesta della versione.
    pub fn set_uid(&self, uid: u64) {
        self.uid.store(uid, Ordering::Relaxed);
    }

    /// Gancio dei test: con `false` la scheda non risponde più alla richiesta di
    /// AUTOPILOT_VERSION (una risposta persa a ogni richiesta), e la GCS non può confermare
    /// la sua identità; con `true` (di fabbrica) risponde di nuovo.
    pub fn answer_version(&self, on: bool) {
        self.version.store(on, Ordering::Relaxed);
    }

    /// Gancio dei test: la scheda dimentica al prossimo giro i flussi in programma, senza
    /// riavvio, come gli intervalli azzerati da un'altra stazione sullo stesso canale.
    /// L'heartbeat continua; una richiesta nuova li fa ripartire.
    pub fn forget_streams(&self) {
        self.forget_streams.store(true, Ordering::Relaxed);
        self.wake();
    }

    /// Gancio dei test: con `true` ogni riavvio (`pause_heartbeat`,
    /// `reboot_board`, il comando) manda l'heartbeat in `MAV_STATE_BOOT` a 1 Hz
    /// dal primo secondo della pausa alla fine (`BOOT_BEAT_PERIOD`), come
    /// `AP_Vehicle::scheduler_delay_callback` di master durante l'avvio
    /// (`GCS_MAVLINK_Copter::vehicle_system_status` dice BOOT finché
    /// `!copter.ap.initialised`); nient'altro parte e le richieste non si
    /// sentono. Con `false` (di fabbrica) il riavvio è muto.
    pub fn boot_heartbeats(&self, on: bool) {
        self.boot_beats.store(on, Ordering::Relaxed);
        self.wake();
    }

    /// Gancio dei test: con `true` le richieste dei flussi (SET_MESSAGE_INTERVAL e
    /// REQUEST_DATA_STREAM) non cambiano niente, ma l'ACK generico parte lo stesso
    /// (vedi `set_ack`): una scheda che accetta e non manda. Con `false` (di fabbrica)
    /// valgono di nuovo.
    pub fn ignore_stream_requests(&self, on: bool) {
        self.ignore_streams.store(on, Ordering::Relaxed);
    }

    /// Gancio dei test: la scheda cambia da sé il valore di un parametro che ha (un'altra
    /// stazione, uno script a bordo), anche da armata, dove G-Controller rifiuta di
    /// scrivere. Vale dal prossimo giro del finto, per il modello e per le risposte; la GCS
    /// lo vede solo rileggendo i parametri. Un nome che la scheda non ha non cambia niente.
    pub fn set_board_param(&self, name: &str, value: f32) {
        self.board_sets
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .push((name.to_string(), value));
        self.wake();
    }

    /// Vero finché un `set_board_param` aspetta il prossimo giro del finto: il valore
    /// non è ancora sui parametri della scheda. Chi ferma il veicolo subito dopo il
    /// gancio, e vuole che il valore sia già sulla scheda quando si ferma, aspetta
    /// che sia falso (fermato prima del giro, il gancio non è mai valso).
    pub fn board_param_change_waiting(&self) -> bool {
        !self
            .board_sets
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .is_empty()
    }

    /// Con `on` il cambio verso `mode` si rifiuta, con il testo di una
    /// posizione che manca (`CopterModel::refuse_mode`). Un riavvio lo toglie.
    pub fn refuse_mode(&self, mode: u32, on: bool) {
        self.pilot.lock().refuse_mode(mode, on);
        self.wake();
    }

    /// Il pilota muove una levetta vera della radio (`CopterModel::pilot_stick_moved`),
    /// al prossimo giro del finto: con il bit 14 di `RC_OPTIONS` acceso e gli override
    /// attivi la scheda manda «RC overrides cleared by pilot input» (NOTICE) e da lì scarta
    /// ogni MANUAL_CONTROL: nessun eco in RC_CHANNELS, nessun ingresso nuovo (il failsafe
    /// radio segue dopo `RC_FS_TIMEOUT`), ma il contatto con la GCS resta. Senza quel bit
    /// non cambia niente. Un riavvio riaccende gli override e toglie una levetta mossa che
    /// il ciclo non ha ancora visto.
    pub fn move_rc_stick(&self) {
        self.pilot.stick_moved.store(true, Ordering::Relaxed);
        self.wake();
    }

    /// Un comando di volo (`CopterModel::fly`), valido una volta: con `true`
    /// arma e decolla in Loiter, solo a terra, con la posizione dell'EKF e
    /// senza failsafe (altrimenti non succede niente, anche dopo); con
    /// `false`, in andata, torna a casa (RTL), atterra e si disarma. Un `true`
    /// durante il ritorno o un atterraggio si perde, come un comando dato
    /// prima di un riavvio. È un gancio delle prove, senza i controlli
    /// dell'armamento: consumatore `tests/sim_flight.rs`. La schermata di volo non
    /// lo usa più (task 32): il suo «Decolla» manda al finto gli stessi comandi
    /// MAVLink del drone vero.
    pub fn fly(&self, on: bool) {
        self.pilot.hook(|m| m.fly(on));
        self.wake();
    }

    /// Con `true` il ricevitore GPS non riceve: fix NO_FIX, i `flags`
    /// dell'EKF come master (`flight::gps_lost_flags`), latitudine e
    /// longitudine ferme all'ultimo punto e, perduta la posizione, il
    /// failsafe dell'EKF; con `false` torna. Resta dopo un riavvio.
    pub fn set_gps_lost(&self, on: bool) {
        self.pilot.hook(|m| m.set_gps_lost(on));
        self.wake();
    }

    /// Con `true` la ricevente della radio (accesa da `fly(true)`) non
    /// riceve: dopo `RC_FS_TIMEOUT` il failsafe della radio come master (in
    /// volo «Radio Failsafe», CRITICAL e RTL; a terra armato «Radio Failsafe -
    /// Disarming»; senza radio mai vista niente); con `false` finisce («Radio
    /// Failsafe Cleared»). Resta dopo un riavvio.
    pub fn set_failsafe(&self, on: bool) {
        self.pilot.hook(|m| m.set_radio_lost(on));
        self.wake();
    }

    /// Con `true` la tensione della batteria è 10,30 V, a terra e in volo:
    /// da armato, dopo `BATT_LOW_TIMER`, il failsafe della batteria. Resta
    /// dopo un riavvio.
    pub fn set_battery_low(&self, on: bool) {
        self.pilot.hook(|m| m.set_battery_low(on));
        self.wake();
    }

    /// La varianza della bussola di EKF_STATUS_REPORT, al posto di quella del
    /// finto, anche non finita (un guasto del filtro); da sola non fa
    /// scattare il failsafe dell'EKF. Resta dopo un riavvio.
    pub fn set_ekf_variance(&self, v: f32) {
        self.pilot.hook(|m| m.set_compass_variance(Some(v)));
        self.wake();
    }

    /// La varianza della bussola torna quella del finto, dopo `set_ekf_variance`.
    /// Consumatore: i guasti finti della schermata di volo di gc-app (task 16 e 32), per spegnere
    /// l'interruttore «EKF oltre la soglia».
    pub fn clear_ekf_variance(&self) {
        self.pilot.hook(|m| m.set_compass_variance(None));
        self.wake();
    }

    /// Il finto parte come una scheda già allineata (fix, EKF con il GPS,
    /// casa) invece che appena accesa, anche dopo i riavvii: da chiamare in
    /// `with_setup`. Consumatori: le prove che vogliono subito la posizione
    /// (`tests/sim.rs`, `tests/sim_flight.rs`, `tests/sim_pilot.rs`).
    pub fn start_aligned(&self) {
        self.pilot.aligned.store(true, Ordering::Relaxed);
    }

    /// Lo stato del modello di ArduCopter adesso.
    pub fn copter(&self) -> CopterView {
        self.pilot.lock().view()
    }

    /// Gli ultimi `MANUAL_LOG` (512) MANUAL_CONTROL arrivati, dal più vecchio,
    /// con l'istante del giro del finto che li ha ricevuti: lo stesso istante
    /// con cui il modello li ha avuti. Si registrano e si contano anche durante
    /// una pausa, quando al modello non arrivano. Non stanno in `received`.
    pub fn manual_controls(&self) -> Vec<(Instant, MANUAL_CONTROL_DATA)> {
        self.manual_log().last.iter().cloned().collect()
    }

    /// Quanti MANUAL_CONTROL sono arrivati in tutto.
    pub fn manual_count(&self) -> u64 {
        self.manual_log().count
    }

    fn manual_log(&self) -> MutexGuard<'_, ManualLog> {
        self.manual.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// La scheda tiene al massimo `max` per `name`: una scrittura più alta viene
    /// limitata e riletta con `max`.
    pub fn clamp_param(&self, name: &str, max: f32) {
        self.clamps
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .insert(name.to_string(), max);
    }

    /// Manda subito una copia in ritardo di un PARAM_VALUE di `name` con
    /// `value`, che non cambia il valore del finto: con `listed` come voce
    /// dell'elenco (il suo indice), altrimenti come risposta a una scrittura
    /// (indice 65535). Un nome che il finto non ha non manda niente; durante
    /// una pausa la copia parte alla ripresa.
    pub fn replay_param_value(&self, name: &str, value: f32, listed: bool) {
        self.replays
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .push((name.to_string(), value, listed));
        self.wake();
    }

    /// Dichiara `name` di tipo `kind` (senza dichiarazione è REAL32), da
    /// chiamare in `with_setup`: vale per l'elenco e per le scritture. Con un
    /// tipo intero la scheda tiene il valore scritto come ArduPilot
    /// (`AP_Param::set_float`): aggiunge 0,01 verso il segno e tronca. I limiti
    /// del tipo non si applicano (per quelli c'è `clamp_param`).
    pub fn set_param_type(&self, name: &str, kind: MavParamType) {
        self.types
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .insert(name.to_string(), kind);
    }

    /// Un heartbeat ogni `d` invece che al secondo, per le prove di carico e per
    /// accorciare le prove del finto. Un test che controlla una scadenza della
    /// GCS su una conferma letta dall'heartbeat non deve scendere sotto il
    /// secondo della scheda: con un periodo più corto la conferma arriva prima
    /// che sulla scheda. Un periodo più corto vale subito; con uno più lungo
    /// parte ancora l'heartbeat già in programma con il periodo di prima, e il
    /// nuovo conta da lì.
    pub fn set_heartbeat_period(&self, d: Duration) {
        // In µs interi: con 0 il ciclo del finto non uscirebbe più dagli
        // heartbeat da recuperare.
        let us = micros(d);
        assert!(
            us > 0,
            "periodo dell'heartbeat sotto il microsecondo: {d:?}"
        );
        self.heartbeat_us.store(us, Ordering::Relaxed);
        self.wake();
    }

    /// Come si muove il drone da adesso: vale subito, dal prossimo messaggio.
    /// Senza chiamarla è `SimMotion::default()`: fermo a terra, in piano.
    pub fn set_motion(&self, m: SimMotion) {
        *self.motion.lock().unwrap_or_else(PoisonError::into_inner) = m;
        self.wake();
    }

    /// La batteria vera del banco da adesso: `volt` ai morsetti (V) e `amps`
    /// nel ramo che il sensore di corrente vede (A, la sola elettronica: il
    /// sensore non vede gli ESC). BATTERY_STATUS e SYS_STATUS dicono quello che
    /// leggerebbe la scheda dai suoi pin con i suoi `BATT_VOLT_MULT`,
    /// `BATT_VLT_OFFSET`, `BATT_AMP_PERVLT` e `BATT_AMP_OFFSET`, contro i
    /// moltiplicatori veri del banco (`TRUE_VOLT_MULT`, `TRUE_AMP_PERVLT`, offset
    /// 0), e −1 per la corrente, il consumo e la carica se `BATT_MONITOR` all'avvio
    /// era 3 (vedi `battery`). Di fabbrica non è chiamata: resta la batteria del
    /// modello di volo. Con la batteria vera consumo, carica e failsafe di bassa
    /// tensione restano quelli del modello di volo, non seguono la tensione
    /// vera: una prova di consumo, carica o failsafe (la 9.5) non va scritta
    /// contro questo modo. BATTERY_STATUS ha il rumore piccolo e deterministico
    /// dell'ADC (`PIN_NOISE_MV`, `PIN_NOISE_CA`). Vale dal prossimo messaggio; i
    /// valori di partenza del banco sono `TRUE_VOLT` e `TRUE_AMPS`.
    pub fn set_true_battery(&self, volt: f32, amps: f32) {
        *self
            .true_battery
            .lock()
            .unwrap_or_else(PoisonError::into_inner) = Some(TrueBattery { volt, amps });
        self.wake();
    }

    /// L'interruttore del banco per il notch armonico. Spento (di fabbrica) gli
    /// `INS_HNTCH_*` oltre `ENABLE` compaiono solo dopo il riavvio e prima non
    /// si scrivono (DOES_NOT_EXIST): il lato severo. Acceso compaiono alla
    /// rilettura dell'elenco dopo `INS_HNTCH_ENABLE` = 1 e si scrivono per nome,
    /// come può fare il firmware vero (non verificato: voce del banco). Vale dal
    /// prossimo giro.
    pub fn notch_visible_at_once(&self, on: bool) {
        self.notch_at_once.store(on, Ordering::Relaxed);
        self.wake();
    }

    /// La scheda risulta accesa `d` prima: il suo orologio (`time_boot_ms`)
    /// salta avanti di `d` dal prossimo giro, come se fosse passato quel tempo
    /// dall'accensione. Per i test che altrimenti aspetterebbero davvero i
    /// primi 5 s in cui la scheda rifiuta il livello; un riavvio riparte da 0.
    pub fn power_on_earlier(&self, d: Duration) {
        *self
            .power_on_shift
            .lock()
            .unwrap_or_else(PoisonError::into_inner) += d;
        let _ = self.wake.try_send(());
    }

    /// I giroscopi che non convergono (il movimento `Tumble`) rinunciano dopo
    /// `d` invece che dopo i 30,275 s della scheda (`GYRO_CAL_GIVE_UP`): il lato
    /// veloce, per i test con l'orologio vero.
    pub fn set_gyro_fail_time(&self, d: Duration) {
        self.hooks().gyro_fail = d;
    }

    /// Quanto durano, da adesso, la calibrazione dei giroscopi che converge
    /// (anche all'avvio degli accelerometri e del livello) e il campionamento
    /// di una posa: di default 2 s e 0,5 s.
    pub fn set_cal_timing(&self, gyro: Duration, sample: Duration) {
        let mut hooks = self.hooks();
        hooks.gyro = gyro;
        hooks.sample = sample;
    }

    /// La prossima sessione delle sei pose finisce con 16777216 e
    /// "Calibration FAILED" anche con le pose giuste; quella dopo torna
    /// normale.
    pub fn fail_next_accel_cal(&self) {
        self.hooks().fail_next = true;
    }

    /// Il prossimo calibratore della bussola che finisce il passo due ha lo
    /// stato `status` (uno di fallimento, da `MAG_CAL_FAILED` a
    /// `MAG_CAL_FAILED_RESIDUALS_HIGH`) e fitness 22; quelli dopo tornano
    /// normali. Un altro stato non cambia niente. È la scheda che non riesce
    /// il fit (un campo disturbato, una bussola guasta): il finto non ha il
    /// fit (vedi `mag`).
    pub fn fail_next_mag_cal(&self, status: MagCalStatus) {
        self.mag_hooks().fail_next = Some(status);
    }

    /// Ogni quanto arriva un campione della bussola durante la calibrazione
    /// (100 ms di default, al più 1 ms).
    pub fn set_mag_sample_period(&self, d: Duration) {
        self.mag_hooks().sample = d.max(Duration::from_millis(1));
        self.wake();
    }

    /// Un'altra GCS fa ripartire le bussole di `mask` subito prima del
    /// prossimo MAV_CMD_DO_ACCEPT_MAG_CAL: il suo START è arrivato almeno un
    /// `update` del calibratore prima, e il primo avanzamento non è ancora
    /// partito. Sulla scheda è una gara possibile; qui la si rende certa,
    /// per provare l'«Accetta» FAILED con una bussola salvata e una no.
    pub fn restart_mag_cal_before_next_accept(&self, mask: u8) {
        self.mag_hooks().restart_before_accept = mask;
    }

    fn mag_hooks(&self) -> MutexGuard<'_, MagHooks> {
        self.mag_hooks
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
    }

    /// Il prossimo COMMAND_ACK di accelerometri, livello o giroscopi si perde
    /// in rete: la scheda fa lo stesso quello che l'ACK conferma.
    pub fn lose_next_cal_ack(&self) {
        self.hooks().lose_next_ack = true;
    }

    /// Con `Some(d)` lo STATUSTEXT «Trim OK» del livello parte `d` dopo il
    /// suo ACK (di default `Some(0)`: subito dopo, perché il testo della
    /// scheda passa da una coda); con `None` prima dell'ACK, l'altro ordine
    /// possibile sul filo (da confermare al banco).
    pub fn set_trim_text_delay(&self, d: Option<Duration>) {
        self.hooks().trim_text_delay = d;
    }

    /// Gancio dei test: accende o spegne una condizione della scheda per la prova motori
    /// (vedi `MotorCondition`): un rifiuto dell'avvio per ogni causa, con il suo testo, o
    /// l'interlock che cancella una prova in corso. Resta dopo un riavvio, come
    /// l'ambiente.
    pub fn set_motor_condition(&self, c: MotorCondition, on: bool) {
        let mut hooks = self.motor_hooks();
        hooks.conditions.retain(|x| *x != c);
        if on {
            hooks.conditions.push(c);
        }
        drop(hooks);
        self.wake();
    }

    /// Gancio dei test, **non verificato** (voce 12 del banco): con `true` un riavvio
    /// della scheda lascia le uscite del PCA9685 all'ultimo impulso finché ArduPilot
    /// ripartito non le riscrive; con `false` (predefinito) il riavvio le spegne (0).
    /// SERVO_OUTPUT_RAW non lo dice mai (la scheda in riavvio tace): lo dice
    /// `esc_outputs`.
    pub fn keep_outputs_on_reboot(&self, on: bool) {
        self.motor_hooks().keep_outputs_on_reboot = on;
    }

    /// Gancio dei test: quanto resta cieca la scheda nella calibrazione degli ESC
    /// dell'avvio (`ESC_CALIBRATION` 2 o 3 a un riavvio chiesto). `Some(d)`: torna
    /// dopo `d`, come con il watchdog di systemd (predefinito `ESC_BLIND`, non
    /// verificato). `None`: come master, che non esce mai dal ciclo bloccante; la
    /// scheda torna solo quando il test la spegne (`end_pause`, `reboot_board`).
    /// Vale per il prossimo riavvio chiesto.
    pub fn set_esc_blind(&self, d: Option<Duration>) {
        self.motor_hooks().esc_blind = d;
        self.wake();
    }

    /// Gancio dei test: dopo `after` DO_MOTOR_TEST che arrivano, i `count` seguenti si
    /// perdono in rete. Restano in `received` (la GCS li ha mandati), ma la scheda non
    /// li vede: niente giro, niente ACK. Così si prova un'uscita che non sale (un
    /// comando della salita perso) e un rinnovo perso. `count` 0 toglie il gancio.
    pub fn lose_motor_commands(&self, after: u32, count: u32) {
        let mut hooks = self.motor_hooks();
        hooks.lose_after = after;
        hooks.lose = count;
    }

    /// Le uscite 1-8 che arrivano agli ESC adesso, anche quando la GCS non le vede: nel
    /// collegamento caduto sono quelle della scheda che va avanti; in un riavvio quelle
    /// del PCA9685 (vedi `keep_outputs_on_reboot`) e, nella calibrazione degli ESC
    /// dell'avvio, il massimo e il minimo del ciclo bloccante (vedi `motors`).
    pub fn esc_outputs(&self) -> [u16; 8] {
        let now = self.now();
        let pause = *self.pause.lock().unwrap_or_else(PoisonError::into_inner);
        let hooks = self.motor_hooks();
        match (pause, hooks.esc_boot) {
            (Some(p), Some(esc)) if p.kind == PauseKind::Reboot && now < p.until => esc
                .outputs(now.saturating_duration_since(p.since))
                .unwrap_or(hooks.outputs),
            _ => hooks.outputs,
        }
    }

    /// Ogni cambio delle uscite 1-8 della scheda, in ordine, con l'istante del giro
    /// che l'ha scritto: sola lettura, per provare che dopo un certo momento
    /// nessuna uscita è più stata sopra il minimo (non include i valori del ciclo
    /// bloccante della calibrazione degli ESC dell'avvio, vedi `esc_outputs`).
    pub fn esc_history(&self) -> Vec<(Instant, [u16; 8])> {
        self.motor_hooks().history.clone()
    }

    /// Una prova motori è in corso nella scheda (`ap.motor_test`), anche con il
    /// collegamento caduto.
    pub fn motor_test_active(&self) -> bool {
        self.motor_hooks().active
    }

    fn motor_hooks(&self) -> MutexGuard<'_, MotorHooks> {
        self.motors.lock().unwrap_or_else(PoisonError::into_inner)
    }

    fn hooks(&self) -> std::sync::MutexGuard<'_, CalHooks> {
        self.cal_hooks
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
    }

    /// Fa fare subito un giro al ciclo principale. Se c'è già un risveglio in
    /// attesa basta quello.
    fn wake(&self) {
        let _ = self.wake.try_send(());
    }

    /// L'istante preso prima che il finto mandi il suo primo pacchetto. La GCS
    /// in udpin scrive solo a chi le ha già scritto: niente di quello che il
    /// finto riceve può essere partito prima.
    pub fn started(&self) -> Instant {
        self.started
    }

    /// Ferma il veicolo: come lasciarlo cadere (vedi `Drop`), con un nome che
    /// dice dove finisce.
    pub fn stop(self) {
        drop(self);
    }

    /// L'indirizzo del socket del finto, da cui manda i suoi messaggi.
    pub fn local_addr(&self) -> Option<SocketAddr> {
        self.transport.local_addr()
    }
}

impl Drop for FakeVehicle {
    /// Ferma il veicolo e ne aspetta i thread, se il risveglio di chi riceve è
    /// partito: chi riceve si sveglia, il ciclo vede il canale chiuso. Se no i
    /// thread finiscono da soli al prossimo datagramma. Vale anche per un
    /// veicolo che cade prima di `stop`, in un test finito prima (`?`, un
    /// `assert`).
    fn drop(&mut self) {
        if self.transport.close() {
            for thread in self.threads.drain(..) {
                let _ = thread.join();
            }
        }
    }
}

/// Quello che l'heartbeat dice della scheda: armamento, modo (`custom_mode`)
/// e `system_status` del modello.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Beat {
    armed: bool,
    custom_mode: u32,
    status: MavState,
}

impl Beat {
    /// La scheda appena accesa: disarmata, in Stabilize, a terra.
    const BOOT: Beat = Beat {
        armed: false,
        custom_mode: 0,
        status: MavState::MAV_STATE_STANDBY,
    };

    fn of(s: &SimState) -> Beat {
        Beat {
            armed: s.copter.armed || s.test_armed,
            custom_mode: s.copter.mode,
            status: s.status,
        }
    }

    fn of_model(m: &CopterModel) -> Beat {
        let v = m.view();
        Beat {
            armed: v.armed,
            custom_mode: v.mode,
            status: m.system_status(),
        }
    }
}

/// Il ritmo dell'heartbeat del finto, con gli istanti passati da fuori (per i
/// test).
struct Heartbeat {
    /// Quando parte il prossimo.
    next: Instant,
    period: Duration,
    /// Il contenuto dell'ultimo heartbeat mandato.
    last: Beat,
}

impl Heartbeat {
    /// Il primo parte subito, poi uno ogni `HEARTBEAT_PERIOD`.
    fn new(now: Instant) -> Heartbeat {
        Heartbeat {
            next: now,
            period: HEARTBEAT_PERIOD,
            last: Beat::BOOT,
        }
    }

    /// Gli heartbeat da mandare a `now`, con il periodo e il contenuto di
    /// adesso. Come ArduPilot (`GCS_MAVLINK::update_send`) e come la
    /// telemetria del finto: al più uno per giro, a passo fisso; se il giro è
    /// in ritardo di più di un periodo, quelli mancati non partono e il passo
    /// riparte da adesso. Un periodo più corto vale subito: il prossimo non
    /// aspetta quello già in programma; con uno più lungo parte ancora quello
    /// in programma, e il periodo nuovo conta da lì.
    ///
    /// Un cambio del contenuto (armamento, modo, `system_status`) fatto dal
    /// modello (un comando, un failsafe, il disarmo automatico) aspetta questo
    /// turno, come sulla scheda: solo i ganci dei test hanno un heartbeat
    /// subito (`announce`).
    fn due(&mut self, now: Instant, period: Duration, beat: Beat) -> Vec<MavMessage> {
        let mut out = Vec::new();
        if period != self.period {
            self.period = period;
            self.next = self.next.min(now + period);
        }
        if now >= self.next {
            self.last = beat;
            out.push(heartbeat(beat));
            self.next = fixed_step(self.next, period, now);
        }
        out
    }

    /// L'heartbeat subito per il cambio `announced` dei ganci dei test, con il
    /// contenuto `beat` di adesso (prima di `tick`), e il passo che riparte da
    /// qui. Parte solo se dice proprio il cambio dei ganci: l'heartbeat
    /// mandato per ultimo diceva lo stato di prima dei ganci (nessun cambio del
    /// modello in attesa del suo turno) e adesso il modello dice quello che i
    /// ganci hanno lasciato (nessun cambio del modello dopo di loro), diverso
    /// da prima. Altrimenti tutto aspetta il turno: un cambio del modello non
    /// parte mai prima del tempo, nemmeno insieme a quello di un gancio.
    fn announce(
        &mut self,
        now: Instant,
        period: Duration,
        beat: Beat,
        announced: Announced,
    ) -> Vec<MavMessage> {
        if announced.before != self.last || beat != announced.after || beat == self.last {
            return Vec::new();
        }
        self.period = period;
        self.last = beat;
        self.next = now + period;
        vec![heartbeat(beat)]
    }

    /// Dopo una pausa (vedi `FakeVehicle::pause_heartbeat`) l'heartbeat torna
    /// alla ripresa, senza recuperare quelli della pausa.
    fn resume_at(&mut self, end: Instant) {
        self.next = end;
    }

    fn next(&self) -> Instant {
        self.next
    }
}

fn micros(d: Duration) -> u64 {
    u64::try_from(d.as_micros()).unwrap_or(u64::MAX)
}

/// L'HEARTBEAT di un computer di bordo dello stesso sistema (`send_heartbeat_from`).
fn companion_heartbeat() -> MavMessage {
    MavMessage::HEARTBEAT(HEARTBEAT_DATA {
        mavtype: MavType::MAV_TYPE_ONBOARD_CONTROLLER,
        autopilot: MavAutopilot::MAV_AUTOPILOT_INVALID,
        base_mode: MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED,
        system_status: MavState::MAV_STATE_CRITICAL,
        ..HEARTBEAT_DATA::DEFAULT
    })
}

/// Il prossimo heartbeat in BOOT di un riavvio cominciato a `since`, dopo
/// l'ultimo `last` (uno di un riavvio di prima non conta).
fn boot_beat_due(since: Instant, last: Option<Instant>) -> Instant {
    last.filter(|l| *l >= since).unwrap_or(since) + BOOT_BEAT_PERIOD
}

fn heartbeat(beat: Beat) -> MavMessage {
    let mut base_mode = MavModeFlag::MAV_MODE_FLAG_CUSTOM_MODE_ENABLED;
    if beat.armed {
        base_mode |= MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED;
    }
    MavMessage::HEARTBEAT(HEARTBEAT_DATA {
        custom_mode: beat.custom_mode,
        mavtype: MavType::MAV_TYPE_QUADROTOR,
        autopilot: MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA,
        base_mode,
        system_status: beat.status,
        ..HEARTBEAT_DATA::DEFAULT
    })
}

/// Il tipo di `name`: quello dichiarato, o REAL32.
fn param_type(types: &BTreeMap<String, MavParamType>, name: &str) -> MavParamType {
    types
        .get(name)
        .copied()
        .unwrap_or(MavParamType::MAV_PARAM_TYPE_REAL32)
}

/// Il valore che la scheda tiene quando le si scrive `value`: un tipo intero
/// come ArduPilot (`AP_Param::set_float`), che aggiunge 0,01 verso il segno e
/// tronca.
fn stored_value(value: f32, kind: MavParamType) -> f32 {
    match kind {
        MavParamType::MAV_PARAM_TYPE_REAL32 | MavParamType::MAV_PARAM_TYPE_REAL64 => value,
        _ => (value + 0.01f32.copysign(value)).trunc(),
    }
}

fn param_value(
    params: &[(String, f32)],
    types: &BTreeMap<String, MavParamType>,
    index: usize,
) -> MavMessage {
    let (name, value) = &params[index];
    MavMessage::PARAM_VALUE(PARAM_VALUE_DATA {
        param_value: *value,
        param_count: params.len() as u16,
        param_index: index as u16,
        param_id: CharArray::from(name.as_str()),
        param_type: param_type(types, name),
    })
}

/// Una copia in ritardo di un PARAM_VALUE di `name` con `value`: con
/// `listed` all'indice di `name` nell'elenco, altrimenti a 65535. `None` per
/// un nome che il finto non ha.
fn late_copy(
    params: &[(String, f32)],
    types: &BTreeMap<String, MavParamType>,
    name: &str,
    value: f32,
    listed: bool,
) -> Option<MavMessage> {
    let index = params.iter().position(|(n, _)| n == name)?;
    Some(MavMessage::PARAM_VALUE(PARAM_VALUE_DATA {
        param_value: value,
        param_count: params.len() as u16,
        param_index: if listed { index as u16 } else { u16::MAX },
        param_id: CharArray::from(name),
        param_type: param_type(types, name),
    }))
}

/// Un PARAM_ERROR per chi ha mandato la richiesta (`from`), come
/// `GCS_MAVLINK::send_param_error`: il nome com'è arrivato.
fn param_error(
    from: &MavHeader,
    param_id: CharArray<16>,
    index: i16,
    error: MavParamError,
) -> MavMessage {
    MavMessage::PARAM_ERROR(PARAM_ERROR_DATA {
        param_index: index,
        target_system: u8::try_from(from.system_id).unwrap_or(u8::MAX),
        target_component: from.component_id,
        param_id,
        error,
    })
}

/// Un parametro di sola lettura che il finto conosce: `MAVn_DEVID` (nuovo su
/// master 4.8.0-dev, «ID of device using this MAVLink channel», scritto dalla
/// scheda). Gli altri parametri di sola lettura della scheda il finto non li
/// conosce e li scrive (vedi le semplificazioni del modulo).
fn read_only(name: &str) -> bool {
    name.strip_prefix("MAV")
        .and_then(|rest| rest.strip_suffix("_DEVID"))
        .is_some_and(|n| !n.is_empty() && n.bytes().all(|b| b.is_ascii_digit()))
}

/// PARAM_SET dall'intestazione `from`, come `handle_param_set` di
/// master (4.8.0-dev): un nome sconosciuto riceve PARAM_ERROR
/// (`DOES_NOT_EXIST`); un valore NaN o infinito riceve PARAM_ERROR
/// (`VALUE_OUT_OF_RANGE`) e poi PARAM_VALUE con il valore che resta (la
/// 4.7.3 mandava solo l'errore); un parametro di sola lettura (`read_only`)
/// riceve «Param write denied (NOME)» WARNING, PARAM_ERROR
/// (`PERMISSION_DENIED`) e il valore che resta; altrimenti salva il valore (limitato, se
/// serve, e intero per un tipo intero) e risponde con PARAM_VALUE, indice
/// 65535.
fn apply_set(
    params: &mut [(String, f32)],
    clamps: &BTreeMap<String, f32>,
    types: &BTreeMap<String, MavParamType>,
    set: &PARAM_SET_DATA,
    from: &MavHeader,
) -> Vec<MavMessage> {
    let count = params.len() as u16;
    let found = set
        .param_id
        .to_str()
        .ok()
        .and_then(|name| params.iter_mut().find(|(n, _)| n == name));
    let Some((name, value)) = found else {
        return vec![param_error(
            from,
            set.param_id,
            -1,
            MavParamError::MAV_PARAM_ERROR_DOES_NOT_EXIST,
        )];
    };
    let kind = param_type(types, name);
    let reply = |v: f32| {
        MavMessage::PARAM_VALUE(PARAM_VALUE_DATA {
            param_value: v,
            param_count: count,
            param_index: u16::MAX,
            param_id: CharArray::from(name.as_str()),
            param_type: kind,
        })
    };
    if !set.param_value.is_finite() {
        return vec![
            param_error(
                from,
                set.param_id,
                -1,
                MavParamError::MAV_PARAM_ERROR_VALUE_OUT_OF_RANGE,
            ),
            reply(*value),
        ];
    }
    if read_only(name) {
        return vec![
            MavMessage::STATUSTEXT(STATUSTEXT_DATA {
                severity: MavSeverity::MAV_SEVERITY_WARNING,
                text: CharArray::from(format!("Param write denied ({name})").as_str()),
                ..STATUSTEXT_DATA::DEFAULT
            }),
            param_error(
                from,
                set.param_id,
                -1,
                MavParamError::MAV_PARAM_ERROR_PERMISSION_DENIED,
            ),
            reply(*value),
        ];
    }
    let limited = clamps
        .get(name.as_str())
        .map_or(set.param_value, |max| set.param_value.min(*max));
    *value = stored_value(limited, kind);
    vec![reply(*value)]
}

/// Le risposte ai messaggi sui parametri. Una PARAM_REQUEST_READ di un nome
/// che il finto non ha, o di un indice fuori elenco, ha il PARAM_ERROR
/// DOES_NOT_EXIST con l'indice chiesto, come master (`param_io_timer`,
/// `send_parameter_async_replies`).
fn param_replies(
    m: &MavMessage,
    params: &[(String, f32)],
    types: &BTreeMap<String, MavParamType>,
    drop_nth: usize,
    from: &MavHeader,
) -> Vec<MavMessage> {
    match m {
        MavMessage::PARAM_REQUEST_LIST(_) => (0..params.len())
            .filter(|i| drop_nth == 0 || (i + 1) % drop_nth != 0)
            .map(|i| param_value(params, types, i))
            .collect(),
        MavMessage::PARAM_REQUEST_READ(r) => {
            let name = r.param_id.to_str().unwrap_or("");
            let index = match usize::try_from(r.param_index) {
                Ok(i) => Some(i),
                Err(_) => params.iter().position(|(n, _)| n == name),
            };
            match index.filter(|i| *i < params.len()) {
                Some(i) => vec![param_value(params, types, i)],
                None => {
                    // Per indice il nome della risposta è vuoto.
                    let name = if r.param_index < 0 { name } else { "" };
                    vec![param_error(
                        from,
                        CharArray::from(name),
                        r.param_index,
                        MavParamError::MAV_PARAM_ERROR_DOES_NOT_EXIST,
                    )]
                }
            }
        }
        _ => Vec::new(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mavlink::dialects::ardupilotmega::{GpsFixType, COMMAND_LONG_DATA};
    use mavlink::Message;

    /// Verso un indirizzo di loopback il finto apre il suo socket solo su loopback;
    /// fermato, il socket è chiuso (i thread, che lo tengono, sono finiti) e la sua
    /// porta si riapre subito.
    #[test]
    fn toward_loopback_the_fake_listens_only_on_loopback_and_frees_its_socket() {
        let to: SocketAddr = (Ipv4Addr::LOCALHOST, 9).into();
        let fake = FakeVehicle::try_with_params(to, Vec::new()).expect("finto");
        let local = fake.local_addr().expect("indirizzo locale");
        assert!(local.ip().is_loopback(), "{local}");
        fake.stop();
        assert!(
            std::net::UdpSocket::bind(local).is_ok(),
            "{local} ancora preso"
        );
    }

    /// Task 26a, rilievo m1: `FakeVehicle::set_sticks_flight` arriva al modello e il
    /// riavvio della scheda (`Pilot::reboot`) non lo tocca, né acceso né spento.
    #[test]
    fn the_sticks_flight_hook_reaches_the_model_and_survives_a_reboot() {
        let to: SocketAddr = (Ipv4Addr::LOCALHOST, 9).into();
        let fake = FakeVehicle::try_with_params(to, Vec::new()).expect("finto");
        assert!(!fake.pilot.lock().sticks_flight(), "di fabbrica spento");
        fake.set_sticks_flight(true);
        assert!(fake.pilot.lock().sticks_flight());
        fake.pilot.reboot(Instant::now());
        assert!(
            fake.pilot.lock().sticks_flight(),
            "dopo il riavvio c'è ancora"
        );
        fake.set_sticks_flight(false);
        fake.pilot.reboot(Instant::now());
        assert!(!fake.pilot.lock().sticks_flight());
        fake.stop();
    }

    /// Task 26c: `set_link_delay`, `set_world` e `place_on_pad` arrivano al modello; il
    /// ritardo e il mondo restano dopo il riavvio della scheda; la piazzola si rifiuta da
    /// armati.
    #[test]
    fn the_world_pad_and_link_delay_hooks_reach_the_model_and_survive_a_reboot() {
        let to: SocketAddr = (Ipv4Addr::LOCALHOST, 9).into();
        let fake = FakeVehicle::try_with_params(to, Vec::new()).expect("finto");
        assert!(fake.pilot.lock().link_delay().is_zero() && !fake.pilot.lock().has_world());
        fake.set_link_delay(Duration::from_millis(120));
        fake.set_world(Some(World {
            solids: Vec::new(),
            bound_half: 20.0,
        }));
        assert_eq!(fake.pilot.lock().link_delay(), Duration::from_millis(120));
        assert!(fake.pilot.lock().has_world());
        fake.pilot.reboot(Instant::now());
        assert_eq!(fake.pilot.lock().link_delay(), Duration::from_millis(120));
        assert!(fake.pilot.lock().has_world(), "dopo il riavvio c'è ancora");
        fake.set_world(None);
        assert!(!fake.pilot.lock().has_world());
        // La piazzola: da armata si rifiuta.
        assert!(fake.place_on_pad(), "disarmata: sulla piazzola");
        fake.set_armed(true);
        assert!(!fake.place_on_pad(), "armata: rifiutata");
        fake.set_armed(false);
        assert!(fake.place_on_pad());
        fake.stop();
    }

    // Il ritmo del finto con istanti virtuali: nessun thread, nessun
    // orologio vero, lo stesso risultato con qualunque carico.

    fn ms(n: u64) -> Duration {
        Duration::from_millis(n)
    }

    fn interval(id: f32, interval_us: f32) -> MavMessage {
        MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
            command: MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL,
            param1: id,
            param2: interval_us,
            ..COMMAND_LONG_DATA::DEFAULT
        })
    }

    #[allow(deprecated)]
    fn legacy(start_stop: u8, rate: u16) -> MavMessage {
        use mavlink::dialects::ardupilotmega::{MavDataStream, REQUEST_DATA_STREAM_DATA};
        MavMessage::REQUEST_DATA_STREAM(REQUEST_DATA_STREAM_DATA {
            req_message_rate: rate,
            target_system: 1,
            target_component: 1,
            req_stream_id: MavDataStream::MAV_DATA_STREAM_ALL,
            start_stop,
        })
    }

    /// Per ogni messaggio, gli istanti (ms da `t0`) in cui `due` lo manda, con
    /// un giro del ciclo ogni 10 ms da `from` incluso a `to` escluso.
    fn sent(
        t: &mut Telemetry,
        t0: Instant,
        from: u64,
        to: u64,
    ) -> BTreeMap<&'static str, Vec<u64>> {
        let mut out: BTreeMap<&'static str, Vec<u64>> = BTreeMap::new();
        for at in (from..to).step_by(10) {
            for m in t.due(&SimState::new(Vec::new()), t0 + ms(at)) {
                out.entry(m.message_name()).or_default().push(at);
            }
        }
        out
    }

    fn every(from: u64, to: u64, step: usize) -> Vec<u64> {
        (from..to).step_by(step).collect()
    }

    #[test]
    fn interval_is_in_microseconds() {
        let t0 = Instant::now();
        let mut t = Telemetry::new(t0);
        t.handle(&interval(30.0, 50_000.0), t0);
        let sent = sent(&mut t, t0, 0, 1000);
        assert_eq!(sent["ATTITUDE"], every(0, 1000, 50));
        // Solo ATTITUDE, più i motivi di rifiuto all'armo: c'è una GCS.
        let names: Vec<&str> = sent.keys().copied().collect();
        assert_eq!(names, ["ATTITUDE", "STATUSTEXT"]);
    }

    #[test]
    fn interval_zero_is_one_hertz_and_negative_is_off() {
        let t0 = Instant::now();
        let mut t = Telemetry::new(t0);
        t.handle(&interval(24.0, 0.0), t0);
        t.handle(&interval(30.0, 100_000.0), t0);
        let on = sent(&mut t, t0, 0, 3000);
        assert_eq!(on["GPS_RAW_INT"], [0, 1000, 2000]);
        assert_eq!(on["ATTITUDE"], every(0, 3000, 100));
        t.handle(&interval(30.0, -1.0), t0 + ms(3000));
        let after = sent(&mut t, t0, 3000, 5000);
        assert!(!after.contains_key("ATTITUDE"), "{after:?}");
        assert_eq!(after["GPS_RAW_INT"], [3000, 4000]);
    }

    #[test]
    fn legacy_request_sends_every_stream_at_its_rate_and_stops() {
        let t0 = Instant::now();
        let mut t = Telemetry::new(t0);
        t.handle(&interval(30.0, 50_000.0), t0);
        t.handle(&legacy(1, 4), t0);
        let on = sent(&mut t, t0, 0, 1000);
        // 4 Hz per tutti, tranne ATTITUDE che ha un intervallo suo.
        for name in [
            "SYS_STATUS",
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
        ] {
            assert_eq!(on[name], [0, 250, 500, 750], "{name}");
        }
        assert_eq!(on["ATTITUDE"], every(0, 1000, 50));
        // HOME_POSITION non è in nessun gruppo di flussi di ArduCopter.
        assert!(!on.contains_key("HOME_POSITION"), "{on:?}");
        // Lo stop del metodo vecchio ferma solo quello che ha avviato.
        t.handle(&legacy(0, 2), t0 + ms(1000));
        let after = sent(&mut t, t0, 1000, 2000);
        let names: Vec<&str> = after.keys().copied().collect();
        assert_eq!(names, ["ATTITUDE"]);
        assert_eq!(after["ATTITUDE"], every(1000, 2000, 50));
    }

    /// Il drone fermo al banco con il fix 3D di fabbrica: posizione e casa del
    /// banco, l'EKF con la posizione assoluta.
    #[test]
    fn flight_messages_are_those_of_a_parked_drone() {
        let mut s = SimState::new(Vec::new());
        s.pilot.set_gps_fix(3);
        s.sync(&BTreeMap::new());
        let t0 = Instant::now();
        let mut t = Telemetry::new(t0);
        for (id, us) in [(33.0, 200_000.0), (193.0, 500_000.0), (242.0, 2_000_000.0)] {
            t.handle(&interval(id, us), t0);
        }
        let mut homes = Vec::new();
        for at in (0..4000).step_by(10) {
            for m in t.due(&s, t0 + ms(at)) {
                if matches!(m, MavMessage::HOME_POSITION(_)) {
                    homes.push(at);
                }
            }
        }
        assert_eq!(homes, [0, 2000]);
        let out = t.due(&s, t0 + ms(4000));
        let position = out.iter().find_map(|m| match m {
            MavMessage::GLOBAL_POSITION_INT(p) => Some(p.clone()),
            _ => None,
        });
        let p = position.expect("GLOBAL_POSITION_INT");
        assert!(
            (p.lat - telemetry::BENCH_LAT).abs() <= 3 && (p.lon - telemetry::BENCH_LON).abs() <= 3
        );
        assert!(p.relative_alt.abs() <= 60 && p.alt == telemetry::BENCH_ALT_MM + p.relative_alt);
        assert!(p.vx.abs() <= 3 && p.vy.abs() <= 3 && p.vz.abs() <= 2);
        assert!(p.hdg < 36_000);
        let ekf = out.iter().find_map(|m| match m {
            MavMessage::EKF_STATUS_REPORT(e) => Some(e.clone()),
            _ => None,
        });
        let e = ekf.expect("EKF_STATUS_REPORT");
        assert_eq!(e.flags.bits(), 1 + 2 + 4 + 8 + 16 + 32 + 256 + 512);
        for v in [
            e.velocity_variance,
            e.pos_horiz_variance,
            e.pos_vert_variance,
            e.compass_variance,
        ] {
            assert!((0.0..0.1).contains(&v), "{v}");
        }
        let home = t.due(&s, t0 + ms(6000)).into_iter().find_map(|m| match m {
            MavMessage::HOME_POSITION(h) => Some(h),
            _ => None,
        });
        let h = home.expect("HOME_POSITION");
        assert_eq!(
            (h.latitude, h.longitude, h.altitude),
            (
                telemetry::BENCH_LAT,
                telemetry::BENCH_LON,
                telemetry::BENCH_ALT_MM
            )
        );
    }

    /// Senza il fix 3D l'EKF non ha la posizione assoluta: GLOBAL_POSITION_INT
    /// senza posizione, l'EKF senza origine (`AID_NONE`, 165, vedi
    /// `sim::flight`), nessuna casa.
    #[test]
    fn flight_messages_without_a_3d_fix_have_no_position() {
        let mut s = SimState::new(Vec::new());
        s.pilot.set_gps_fix(2);
        s.sync(&BTreeMap::new());
        let t0 = Instant::now();
        let mut t = Telemetry::new(t0);
        for id in [33.0, 193.0, 242.0] {
            t.handle(&interval(id, 100_000.0), t0);
        }
        let out = t.due(&s, t0);
        let p = out
            .iter()
            .find_map(|m| match m {
                MavMessage::GLOBAL_POSITION_INT(p) => Some(p.clone()),
                _ => None,
            })
            .expect("GLOBAL_POSITION_INT");
        assert_eq!((p.lat, p.lon, p.alt), (0, 0, 0));
        let e = out
            .iter()
            .find_map(|m| match m {
                MavMessage::EKF_STATUS_REPORT(e) => Some(e.clone()),
                _ => None,
            })
            .expect("EKF_STATUS_REPORT");
        assert_eq!(e.flags.bits(), 1 + 4 + 32 + 128);
        assert!(!out
            .iter()
            .any(|m| matches!(m, MavMessage::HOME_POSITION(_))));
    }

    #[test]
    fn a_late_loop_catches_up_without_bursts() {
        let t0 = Instant::now();
        let mut t = Telemetry::new(t0);
        t.handle(&interval(30.0, 50_000.0), t0);
        let mut attitude = |at: u64| {
            t.due(&SimState::new(Vec::new()), t0 + ms(at))
                .iter()
                .filter(|m| m.message_name() == "ATTITUDE")
                .count()
        };
        assert_eq!(attitude(0), 1);
        // In ritardo di meno di un periodo: il passo resta fisso.
        assert_eq!(attitude(60), 1);
        assert_eq!(attitude(99), 0);
        assert_eq!(attitude(100), 1);
        // In ritardo di più periodi: uno solo, non i tre mancati, e il passo
        // riparte da adesso.
        assert_eq!(attitude(275), 1);
        assert_eq!(attitude(324), 0);
        assert_eq!(attitude(325), 1);
    }

    /// Dopo il riavvio partono solo i gruppi dei parametri `MAV1_*`: con
    /// `MAV1_EXTRA1` 4 e `MAV1_RAW_SENS` 2 ATTITUDE a 4 Hz e le IMU e i
    /// barometri a 2 Hz; senza parametri, o a 0, niente.
    #[test]
    fn after_a_reboot_only_the_mav1_groups_stream() {
        let t0 = Instant::now();
        let mut t = Telemetry::new(t0);
        t.handle(&interval(30.0, 50_000.0), t0);
        t.reset(t0 + ms(1000));
        t.boot_streams(&[], t0 + ms(1000));
        assert_eq!(t.next_due(), None);
        let bench = [
            ("MAV1_EXTRA1".to_string(), 4.0),
            ("MAV1_RAW_SENS".to_string(), 2.0),
            ("MAV1_EXTRA2".to_string(), 0.0),
        ];
        t.reset(t0 + ms(2000));
        t.boot_streams(&bench, t0 + ms(2000));
        let out = sent(&mut t, t0, 2000, 3000);
        assert_eq!(out.get("ATTITUDE"), Some(&vec![2000, 2250, 2500, 2750]));
        for name in [
            "RAW_IMU",
            "SCALED_IMU2",
            "SCALED_PRESSURE",
            "SCALED_PRESSURE2",
        ] {
            assert_eq!(out.get(name), Some(&vec![2000, 2500]), "{name}");
        }
        assert!(!out.contains_key("VFR_HUD") && !out.contains_key("SYS_STATUS"));
        // Il gancio: tutto dimenticato, senza riavvio.
        t.forget_streams();
        assert!(sent(&mut t, t0, 3000, 4000)
            .keys()
            .all(|k| *k == "STATUSTEXT"));
    }

    #[test]
    fn a_pause_forgets_the_streams_and_restarts_the_clock() {
        let t0 = Instant::now();
        let mut t = Telemetry::new(t0);
        t.handle(&interval(30.0, 50_000.0), t0);
        let clock = |t: &mut Telemetry, at: u64| {
            t.due(&SimState::new(Vec::new()), t0 + ms(at))
                .into_iter()
                .find_map(|m| match m {
                    MavMessage::ATTITUDE(a) => Some(a.time_boot_ms),
                    _ => None,
                })
        };
        assert_eq!(clock(&mut t, 0), Some(0));
        assert_eq!(clock(&mut t, 2000), Some(2000));
        // Pausa fino a 3 s: niente in programma, nemmeno i testi.
        t.reset(t0 + ms(3000));
        assert_eq!(t.next_due(), None);
        assert!(sent(&mut t, t0, 2010, 3500).is_empty());
        // Chiesto di nuovo: l'orologio della scheda riparte dalla ripresa.
        t.handle(&interval(30.0, 50_000.0), t0 + ms(3500));
        assert_eq!(clock(&mut t, 3500), Some(500));
    }

    /// Il contenuto della scheda appena accesa, armata o no.
    fn armed(on: bool) -> Beat {
        Beat {
            armed: on,
            ..Beat::BOOT
        }
    }

    fn beats(b: &mut Heartbeat, t0: Instant, at: u64, period: u64, on: bool) -> usize {
        b.due(t0 + ms(at), ms(period), armed(on)).len()
    }

    #[test]
    fn a_late_heartbeat_goes_out_once_and_restarts_from_now() {
        let t0 = Instant::now();
        let mut b = Heartbeat::new(t0);
        assert_eq!(beats(&mut b, t0, 0, 1000, false), 1);
        assert_eq!(beats(&mut b, t0, 999, 1000, false), 0);
        assert_eq!(beats(&mut b, t0, 1000, 1000, false), 1);
        // In ritardo di meno di un periodo: il passo resta fisso.
        assert_eq!(beats(&mut b, t0, 2400, 1000, false), 1);
        assert_eq!(b.next(), t0 + ms(3000));
        // Il giro arriva a 4,5 s: uno solo, non quelli di 3 s e 4 s, e il passo
        // riparte da adesso, come ArduPilot.
        assert_eq!(beats(&mut b, t0, 4500, 1000, false), 1);
        assert_eq!(b.next(), t0 + ms(5500));
    }

    #[test]
    fn the_third_heartbeat_after_any_instant_is_a_period_later() {
        // Giri del ciclo a istanti irregolari, anche molto in ritardo
        // (xorshift: ripetibile).
        let t0 = Instant::now();
        let mut b = Heartbeat::new(t0);
        let mut x = 0x2545_f491u32;
        let mut at = 0u64;
        let mut sent = Vec::new();
        for _ in 0..5000 {
            x ^= x << 13;
            x ^= x >> 17;
            x ^= x << 5;
            at += u64::from(x % 2500);
            let n = beats(&mut b, t0, at, 1000, false);
            assert!(n <= 1, "{n} heartbeat insieme a {at} ms");
            sent.extend(std::iter::repeat_n(at, n));
        }
        // Dopo un istante qualunque, il terzo heartbeat parte almeno un periodo
        // dopo: i test d'integrazione lo usano come orologio.
        for w in sent.windows(3) {
            assert!(w[2] >= w[0] + 1000, "{w:?}");
        }
    }

    #[test]
    fn heartbeat_period_change_and_arming() {
        let t0 = Instant::now();
        let mut b = Heartbeat::new(t0);
        assert_eq!(beats(&mut b, t0, 0, 1000, false), 1);
        // Più corto: vale subito, il prossimo non aspetta quello a 1 s.
        assert_eq!(beats(&mut b, t0, 100, 50, false), 0);
        assert_eq!(b.next(), t0 + ms(150));
        assert_eq!(beats(&mut b, t0, 150, 50, false), 1);
        // Più lungo: parte ancora quello in programma, poi il periodo nuovo.
        assert_eq!(beats(&mut b, t0, 160, 10_000, false), 0);
        assert_eq!(beats(&mut b, t0, 200, 10_000, false), 1);
        assert_eq!(b.next(), t0 + ms(10_200));
        // L'armato di un gancio parte subito, con il flag.
        let hook = Announced {
            before: armed(false),
            after: armed(true),
        };
        let sent = b.announce(t0 + ms(300), ms(10_000), armed(true), hook);
        assert!(matches!(sent.as_slice(), [MavMessage::HEARTBEAT(h)]
            if h.base_mode.contains(MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED)));
        assert_eq!(b.next(), t0 + ms(10_300));
    }

    #[test]
    fn heartbeat_carries_the_model_at_its_pace_and_hooks_at_once() {
        let t0 = Instant::now();
        let mut b = Heartbeat::new(t0);
        assert_eq!(beats(&mut b, t0, 0, 1000, false), 1);
        // Un cambio del modello (un failsafe: CRITICAL, RTL) aspetta il turno,
        // come sulla scheda.
        let critical = Beat {
            armed: true,
            custom_mode: 6,
            status: MavState::MAV_STATE_CRITICAL,
        };
        assert!(b.due(t0 + ms(100), ms(1000), critical).is_empty());
        assert!(b.due(t0 + ms(999), ms(1000), critical).is_empty());
        let sent = b.due(t0 + ms(1000), ms(1000), critical);
        assert!(matches!(sent.as_slice(), [MavMessage::HEARTBEAT(h)]
            if h.custom_mode == 6 && h.system_status == MavState::MAV_STATE_CRITICAL
                && h.base_mode.contains(MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED)));
        // Un gancio che cambia l'heartbeat parte subito, e il passo riparte.
        let landed = Beat {
            custom_mode: 9,
            ..critical
        };
        let hook = |before, after| Announced { before, after };
        let sent = b.announce(t0 + ms(1200), ms(1000), landed, hook(critical, landed));
        assert!(matches!(sent.as_slice(), [MavMessage::HEARTBEAT(h)] if h.custom_mode == 9));
        assert_eq!(b.next(), t0 + ms(2200));
    }

    #[test]
    fn a_hook_announces_only_what_it_changes() {
        let p = Pilot::new();
        // Da disarmata `set_flying(true)` non cambia niente: nessun annuncio.
        p.hook(|m| m.set_flying(true));
        assert_eq!(p.take_announce(), None);
        // Il modo che c'è già: niente.
        p.hook(|m| m.set_mode(0));
        assert_eq!(p.take_announce(), None);
        // Due ganci fra due giri: lo stato prima del primo, dopo l'ultimo.
        p.hook(|m| m.set_mode(2));
        p.hook(|m| m.set_armed(true));
        let alt_hold = Beat {
            custom_mode: 2,
            ..Beat::BOOT
        };
        assert_eq!(
            p.take_announce(),
            Some(Announced {
                before: Beat::BOOT,
                after: Beat {
                    armed: true,
                    ..alt_hold
                },
            })
        );
        assert_eq!(p.take_announce(), None);
        // Un gancio, un cambio del modello (qui fatto direttamente, come un
        // comando o `tick`), un secondo gancio: non si uniscono, vale il secondo
        // da solo, con lo stato di prima del secondo.
        let p = Pilot::new();
        p.hook(|m| m.set_mode(2));
        p.lock().set_armed(true);
        p.hook(|m| m.set_mode(5));
        let armed_alt_hold = Beat {
            armed: true,
            ..alt_hold
        };
        assert_eq!(
            p.take_announce(),
            Some(Announced {
                before: armed_alt_hold,
                after: Beat {
                    custom_mode: 5,
                    ..armed_alt_hold
                },
            })
        );
    }

    #[test]
    fn a_hook_never_carries_a_change_of_the_model_early() {
        let t0 = Instant::now();
        let mut b = Heartbeat::new(t0);
        assert_eq!(beats(&mut b, t0, 0, 1000, false), 1);
        let hook = |before, after| Announced { before, after };
        let disarmed = armed(false);
        let armed_ = armed(true);
        let flying = Beat {
            status: MavState::MAV_STATE_ACTIVE,
            ..armed_
        };
        // Armata dal comando (il modello), poi un gancio (in volo): l'armamento
        // del modello aspetta ancora il suo turno, e il gancio con lui.
        assert!(b
            .announce(t0 + ms(100), ms(1000), flying, hook(armed_, flying))
            .is_empty());
        // Un gancio che arma, ma il modello va in failsafe prima del giro: niente
        // subito, né l'armamento né il failsafe.
        let critical = Beat {
            status: MavState::MAV_STATE_CRITICAL,
            ..disarmed
        };
        assert!(b
            .announce(t0 + ms(200), ms(1000), critical, hook(disarmed, armed_))
            .is_empty());
        // Il turno dice lo stato di adesso.
        let sent = b.due(t0 + ms(1000), ms(1000), critical);
        assert!(matches!(sent.as_slice(), [MavMessage::HEARTBEAT(h)]
            if h.system_status == MavState::MAV_STATE_CRITICAL));
    }

    #[test]
    fn heartbeat_returns_at_the_end_of_a_pause_without_catching_up() {
        let t0 = Instant::now();
        let mut b = Heartbeat::new(t0);
        assert_eq!(beats(&mut b, t0, 0, 1000, false), 1);
        // Pausa fino a 3,5 s: alla ripresa uno solo, non i tre della pausa.
        b.resume_at(t0 + ms(3500));
        assert_eq!(beats(&mut b, t0, 3499, 1000, false), 0);
        assert_eq!(beats(&mut b, t0, 3500, 1000, false), 1);
        assert_eq!(b.next(), t0 + ms(4500));
    }

    /// La scheda calibrata di fabbrica non dice più i motivi delle calibrazioni
    /// fisiche; quella del banco sì. La radio resta com'era.
    #[test]
    fn a_calibrated_board_has_no_calibration_prearm_reasons() {
        let calibrated = SimState::new(simulator_params()).prearm_texts();
        assert!(
            !calibrated.contains(&accel::ACCEL_NEEDED)
                && !calibrated.contains(&mag::COMPASS_NEEDED),
            "{calibrated:?}"
        );
        assert_eq!(calibrated, [RC_NOT_FOUND]);
        let bench = SimState::new(bench_params()).prearm_texts();
        assert!(bench.contains(&accel::ACCEL_NEEDED) && bench.contains(&mag::COMPASS_NEEDED));
    }

    /// Il criterio dei controlli (`partial_param_check`) non trova niente nei
    /// parametri del simulatore e trova gli offset mancanti in quelli del banco.
    #[test]
    fn the_checks_criterion_accepts_the_simulator_params_and_not_the_bench() {
        let verdict = |params: &[(String, f32)]| {
            let types = BTreeMap::new();
            partial_param_check(&SimParams {
                params,
                types: &types,
            })
        };
        assert_eq!(
            verdict(&simulator_params()),
            PartialCheck::NoFindingInReadParams
        );
        assert!(matches!(
            verdict(&bench_params()),
            PartialCheck::Findings(_)
        ));
    }

    #[test]
    fn simulator_params_are_the_bench_with_calibrated_sensors() {
        let bench: BTreeMap<_, _> = bench_params().into_iter().collect();
        let sim = simulator_params();
        assert_eq!(sim.len(), bench.len());
        let changed: Vec<&str> = sim
            .iter()
            .filter(|(n, v)| bench[n.as_str()] != *v)
            .map(|(n, _)| n.as_str())
            .collect();
        for name in &changed {
            assert!(
                name.starts_with("INS_ACC") || name.starts_with("COMPASS_"),
                "{name}"
            );
        }
        assert!(changed.contains(&"INS_ACCOFFS_X") && changed.contains(&"COMPASS_OFS_X"));
    }

    #[test]
    fn baseline_params_are_parsed() {
        let params = baseline_params();
        let lines = BASELINE_PARAMS
            .lines()
            .filter(|l| !l.trim().is_empty())
            .count();
        assert_eq!(params.len(), lines, "ogni riga deve diventare un parametro");
        assert!(params
            .iter()
            .any(|(n, v)| n == "ACRO_RP_RATE" && *v == 360.0));
    }

    fn param_set(name: &str, value: f32) -> PARAM_SET_DATA {
        PARAM_SET_DATA {
            param_value: value,
            target_system: 1,
            target_component: 1,
            param_id: CharArray::from(name),
            param_type: MavParamType::MAV_PARAM_TYPE_REAL32,
        }
    }

    #[test]
    fn param_set_with_nan_or_infinity_answers_like_master() {
        // Master (4.8.0-dev, `handle_param_set`): PARAM_ERROR VALUE_OUT_OF_RANGE e poi
        // PARAM_VALUE con il valore che resta; la 4.7.3 mandava solo l'errore.
        for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            let mut params = vec![("BATT_CAPACITY".to_string(), 5000.0)];
            let out = apply_set(
                &mut params,
                &BTreeMap::new(),
                &BTreeMap::new(),
                &param_set("BATT_CAPACITY", bad),
                &gcs_header(),
            );
            assert_eq!(params[0].1, 5000.0, "{bad}: il valore resta");
            let [MavMessage::PARAM_ERROR(e), MavMessage::PARAM_VALUE(v)] = out.as_slice() else {
                panic!("{bad}: {out:?}");
            };
            assert_eq!(
                (e.target_system, e.target_component, e.param_index),
                (255, 190, -1)
            );
            assert_eq!(e.error, MavParamError::MAV_PARAM_ERROR_VALUE_OUT_OF_RANGE);
            assert_eq!(e.param_id.to_str().ok(), Some("BATT_CAPACITY"));
            assert_eq!((v.param_value, v.param_index), (5000.0, u16::MAX));
            assert_eq!(v.param_id.to_str().ok(), Some("BATT_CAPACITY"));
        }
    }

    #[test]
    fn param_set_of_an_unknown_name_answers_does_not_exist() {
        let mut params = vec![("BATT_CAPACITY".to_string(), 5000.0)];
        let out = apply_set(
            &mut params,
            &BTreeMap::new(),
            &BTreeMap::new(),
            &param_set("NO_SUCH_PARAM", 1.0),
            &gcs_header(),
        );
        let [MavMessage::PARAM_ERROR(e)] = out.as_slice() else {
            panic!("{out:?}");
        };
        assert_eq!(e.error, MavParamError::MAV_PARAM_ERROR_DOES_NOT_EXIST);
        assert_eq!(e.param_id.to_str().ok(), Some("NO_SUCH_PARAM"));
        // Un valore buono si scrive e torna con PARAM_VALUE soltanto.
        let out = apply_set(
            &mut params,
            &BTreeMap::new(),
            &BTreeMap::new(),
            &param_set("BATT_CAPACITY", 4000.0),
            &gcs_header(),
        );
        assert!(matches!(out.as_slice(), [MavMessage::PARAM_VALUE(v)] if v.param_value == 4000.0));
        assert_eq!(params[0].1, 4000.0);
    }

    #[test]
    fn param_set_of_a_read_only_parameter_is_denied() {
        // `handle_param_set`: «Param write denied (NOME)», PERMISSION_DENIED, il valore.
        let mut params = vec![("MAV1_DEVID".to_string(), 65542.0)];
        let out = apply_set(
            &mut params,
            &BTreeMap::new(),
            &BTreeMap::new(),
            &param_set("MAV1_DEVID", 1.0),
            &gcs_header(),
        );
        let [MavMessage::STATUSTEXT(t), MavMessage::PARAM_ERROR(e), MavMessage::PARAM_VALUE(v)] =
            out.as_slice()
        else {
            panic!("{out:?}");
        };
        assert_eq!(t.severity, MavSeverity::MAV_SEVERITY_WARNING);
        assert_eq!(
            t.text.to_str().ok(),
            Some("Param write denied (MAV1_DEVID)")
        );
        assert_eq!(e.error, MavParamError::MAV_PARAM_ERROR_PERMISSION_DENIED);
        assert_eq!(v.param_value, 65542.0);
        assert_eq!(params[0].1, 65542.0, "il valore resta");
        assert!(read_only("MAV12_DEVID"));
        for name in ["MAV_DEVID", "MAVX_DEVID", "MAV1_OPTIONS", "BARO1_DEVID"] {
            assert!(!read_only(name), "{name}");
        }
    }

    fn reboot_command(param1: f32) -> MavMessage {
        MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
            command: MavCmd::MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN,
            param1,
            ..COMMAND_LONG_DATA::DEFAULT
        })
    }

    fn ack_result(replies: Option<Vec<MavMessage>>) -> Option<MavResult> {
        match replies.as_deref() {
            Some([MavMessage::COMMAND_ACK(a)]) => Some(a.result),
            _ => None,
        }
    }

    #[test]
    fn reboot_is_acked_then_asks_for_the_pause_and_is_refused_while_armed() {
        let now = Instant::now();
        let mut s = SimState::new(Vec::new());
        s.copter.armed = true;
        let replies = Reboot.handle(&reboot_command(1.0), &mut s, now);
        assert_eq!(ack_result(replies), Some(MavResult::MAV_RESULT_FAILED));
        assert_eq!(s.reboot, None);
        s.copter.armed = false;
        let replies = Reboot.handle(&reboot_command(1.0), &mut s, now);
        assert_eq!(ack_result(replies), Some(MavResult::MAV_RESULT_ACCEPTED));
        assert_eq!(s.reboot, Some(REBOOT_PAUSE));
        // Il riavvio nel bootloader (3) è un riavvio anche lui.
        s.reboot = None;
        let replies = Reboot.handle(&reboot_command(3.0), &mut s, now);
        assert_eq!(ack_result(replies), Some(MavResult::MAV_RESULT_ACCEPTED));
        assert_eq!(s.reboot, Some(REBOOT_PAUSE));
        // Ogni altra azione (lo spegnimento 2, la memoria di massa 4 non
        // compilati, un valore qualunque) è UNSUPPORTED, come master: mai un
        // ACCEPTED generico.
        for param1 in [0.0, 2.0, 4.0, 7.0, 42.0] {
            s.reboot = None;
            let replies = Reboot.handle(&reboot_command(param1), &mut s, now);
            assert_eq!(
                ack_result(replies),
                Some(MavResult::MAV_RESULT_UNSUPPORTED),
                "{param1}"
            );
            assert_eq!(s.reboot, None);
        }
        // Armata, il rifiuto viene prima dell'azione: anche un valore ignoto
        // è FAILED. Con il valore che forza (param6 = 20190226) si riavvia.
        s.copter.armed = true;
        let replies = Reboot.handle(&reboot_command(7.0), &mut s, now);
        assert_eq!(ack_result(replies), Some(MavResult::MAV_RESULT_FAILED));
        let replies = Reboot.handle(&reboot_command(3.0), &mut s, now);
        assert_eq!(ack_result(replies), Some(MavResult::MAV_RESULT_FAILED));
        assert_eq!(s.reboot, None);
        let mut forced = reboot_command(1.0);
        if let MavMessage::COMMAND_LONG(c) = &mut forced {
            c.param6 = 20_190_226.0;
        }
        let replies = Reboot.handle(&forced, &mut s, now);
        assert_eq!(ack_result(replies), Some(MavResult::MAV_RESULT_ACCEPTED));
        assert_eq!(s.reboot, Some(REBOOT_PAUSE));
        // Per un altro componente: DENIED, la scheda non si riavvia.
        s.copter.armed = false;
        s.reboot = None;
        for component in [2, 154] {
            let mut other = reboot_command(1.0);
            if let MavMessage::COMMAND_LONG(c) = &mut other {
                c.target_component = component;
            }
            let replies = Reboot.handle(&other, &mut s, now);
            assert_eq!(ack_result(replies), Some(MavResult::MAV_RESULT_DENIED));
            assert_eq!(s.reboot, None);
        }
    }

    /// Il gancio dell'accensione: l'orologio della scheda salta avanti; un
    /// riavvio lo fa ripartire da 0 come sempre.
    #[test]
    fn power_on_earlier_moves_the_board_clock_forward() {
        let t0 = Instant::now();
        let mut t = Telemetry::new(t0);
        t.power_on_earlier(ms(5000));
        assert_eq!(t.board_time(t0 + ms(1000)), 6.0);
        t.reset(t0 + ms(2000));
        assert_eq!(t.board_time(t0 + ms(3000)), 1.0);
    }

    /// La GCS che manda: sistema 255, componente 190.
    fn gcs_header() -> MavHeader {
        MavHeader {
            system_id: 255,
            component_id: 190,
            sequence: 0,
        }
    }

    /// PARAM_SET come `GCS_MAVLINK::handle_param_set` di master: un nome
    /// ignoto dà PARAM_ERROR DOES_NOT_EXIST; NaN o infinito danno PARAM_ERROR
    /// VALUE_OUT_OF_RANGE e poi il PARAM_VALUE con il valore di adesso, che
    /// non cambia.
    #[test]
    fn param_set_errors_answer_as_master() {
        use mavlink::dialects::ardupilotmega::MavParamError;
        let mut params = vec![("BATT_CAPACITY".to_string(), 5000.0)];
        let none = BTreeMap::new();
        let from = gcs_header();
        let error = |m: &MavMessage| match m {
            MavMessage::PARAM_ERROR(e) => Some((
                e.param_id.to_str().unwrap_or("").to_string(),
                e.param_index,
                (e.target_system, e.target_component),
                e.error,
            )),
            _ => None,
        };
        let out = apply_set(
            &mut params,
            &none,
            &BTreeMap::new(),
            &param_set("NESSUNO", 1.0),
            &from,
        );
        assert_eq!(out.len(), 1);
        assert_eq!(
            error(&out[0]),
            Some((
                "NESSUNO".to_string(),
                -1,
                (255, 190),
                MavParamError::MAV_PARAM_ERROR_DOES_NOT_EXIST
            ))
        );
        for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            let out = apply_set(
                &mut params,
                &none,
                &BTreeMap::new(),
                &param_set("BATT_CAPACITY", bad),
                &from,
            );
            assert_eq!(out.len(), 2, "{bad}");
            assert_eq!(
                error(&out[0]).map(|e| e.3),
                Some(MavParamError::MAV_PARAM_ERROR_VALUE_OUT_OF_RANGE)
            );
            let MavMessage::PARAM_VALUE(v) = &out[1] else {
                panic!("atteso PARAM_VALUE: {out:?}")
            };
            assert_eq!((v.param_value, v.param_index), (5000.0, u16::MAX));
            assert_eq!(params[0].1, 5000.0);
        }
        let out = apply_set(
            &mut params,
            &none,
            &BTreeMap::new(),
            &param_set("BATT_CAPACITY", 4000.0),
            &from,
        );
        assert!(matches!(&out[..], [MavMessage::PARAM_VALUE(v)] if v.param_value == 4000.0));
    }

    /// PARAM_REQUEST_READ di un nome ignoto o di un indice fuori elenco:
    /// PARAM_ERROR DOES_NOT_EXIST con l'indice chiesto, come master
    /// (`param_io_timer`, `send_parameter_async_replies`).
    #[test]
    fn reading_an_unknown_parameter_answers_param_error() {
        use mavlink::dialects::ardupilotmega::{MavParamError, PARAM_REQUEST_READ_DATA};
        let params = vec![("BATT_CAPACITY".to_string(), 5000.0)];
        let none = BTreeMap::new();
        let read = |name: &str, index: i16| {
            MavMessage::PARAM_REQUEST_READ(PARAM_REQUEST_READ_DATA {
                param_index: index,
                target_system: 1,
                target_component: 1,
                param_id: CharArray::from(name),
            })
        };
        for (m, name, index) in [(read("NESSUNO", -1), "NESSUNO", -1), (read("", 7), "", 7)] {
            let out = param_replies(&m, &params, &none, 0, &gcs_header());
            match &out[..] {
                [MavMessage::PARAM_ERROR(e)] => {
                    assert_eq!(e.param_id.to_str().unwrap_or("?"), name);
                    assert_eq!(e.param_index, index);
                    assert_eq!((e.target_system, e.target_component), (255, 190));
                    assert_eq!(e.error, MavParamError::MAV_PARAM_ERROR_DOES_NOT_EXIST);
                }
                other => panic!("atteso PARAM_ERROR: {other:?}"),
            }
        }
        let out = param_replies(&read("BATT_CAPACITY", -1), &params, &none, 0, &gcs_header());
        assert!(matches!(&out[..], [MavMessage::PARAM_VALUE(v)] if v.param_value == 5000.0));
    }

    #[test]
    fn telemetry_takes_texts_and_outputs_from_the_board_state() {
        let t0 = Instant::now();
        let mut t = Telemetry::new(t0);
        t.handle(&interval(36.0, 100_000.0), t0);
        let mut s = SimState::new(Vec::new());
        s.prearm = vec!["PreArm: prova"];
        // Senza il controllo «RC not found» del modello: solo i motivi dati qui.
        s.rc_not_found = false;
        s.servo[2] = 1234;
        let sent = t.due(&s, t0);
        let texts: Vec<_> = sent
            .iter()
            .filter_map(|m| match m {
                MavMessage::STATUSTEXT(x) => Some(x.text.to_str().ok()?.to_string()),
                _ => None,
            })
            .collect();
        assert_eq!(texts, ["PreArm: prova"]);
        assert!(sent.iter().any(|m| matches!(m,
            MavMessage::SERVO_OUTPUT_RAW(o) if o.servo3_raw == 1234 && o.servo1_raw == 0)));
    }

    /// Unione dei task 9 e 20: in volo SERVO_OUTPUT_RAW viene dal volo, ma con la prova
    /// motori in corso le uscite sono di `MotorSim` (`Copter::motors_output` chiama solo
    /// `motor_test_output`): un padrone solo. Vista fallire senza il controllo di
    /// `test_armed` in `Telemetry::message`.
    #[test]
    fn the_motor_test_owns_the_outputs_even_in_flight() {
        let t0 = Instant::now();
        let mut t = Telemetry::new(t0);
        t.handle(&interval(36.0, 100_000.0), t0);
        let mut s = SimState::new(bench_params());
        let types = BTreeMap::new();
        s.pilot.hook(|m| {
            m.set_armed(true);
            m.set_flying(true);
        });
        for n in 0..20 {
            let lookup = s.lookup(&types);
            s.pilot.lock().tick(&lookup, t0 + ms(50 * n));
        }
        assert!(s.pilot.lock().snapshot(t0 + ms(1000)).air.is_some());
        s.servo = [1300; 8];
        let servo1 = |sent: &[MavMessage]| {
            sent.iter().find_map(|m| match m {
                MavMessage::SERVO_OUTPUT_RAW(o) => Some(o.servo1_raw),
                _ => None,
            })
        };
        let flight = servo1(&t.due(&s, t0 + ms(1000)));
        assert!(flight.is_some_and(|v| v != 1300), "{flight:?}");
        s.test_armed = true;
        assert_eq!(servo1(&t.due(&s, t0 + ms(1100))), Some(1300));
    }

    /// Un risponditore che conta i riavvii.
    struct Counting(Arc<AtomicUsize>);

    impl Responder for Counting {
        fn handle(
            &mut self,
            _m: &MavMessage,
            _s: &mut SimState,
            _now: Instant,
        ) -> Option<Vec<MavMessage>> {
            None
        }

        fn due(&mut self, _s: &mut SimState, _now: Instant) -> Vec<MavMessage> {
            Vec::new()
        }

        fn next_due(&self) -> Option<Instant> {
            None
        }

        fn reboot(&mut self, _s: &mut SimState) {
            self.0.fetch_add(1, Ordering::Relaxed);
        }
    }

    #[test]
    fn a_reboot_first_seen_after_its_end_is_still_applied_from_its_end() {
        let t0 = Instant::now();
        let reboots = Arc::new(AtomicUsize::new(0));
        let mut responders: Vec<Box<dyn Responder>> = vec![Box::new(Counting(reboots.clone()))];
        let mut t = Telemetry::new(t0);
        t.handle(&interval(30.0, 50_000.0), t0);
        let mut s = SimState::new(Vec::new());
        s.prearm = vec![accel::ACCEL_REBOOT, "PreArm: RC not calibrated"];
        // Il modello prima del riavvio: armato, in AltHold, con un fix 2D
        // dato dal test.
        s.pilot.set_gps_fix(2);
        s.pilot.lock().set_armed(true);
        s.pilot.lock().set_mode(2);
        let (mut delayed, mut held) = (Vec::new(), Vec::new());
        let mut beat = Heartbeat::new(t0);
        // Un riavvio da 1 s a 2 s che il ciclo, fermo, vede solo a 5 s.
        let mut slot = Some(Pause::new(t0 + ms(1000), t0 + ms(2000), PauseKind::Reboot));
        let (wipe, current) = pause_turn(&mut slot, t0 + ms(5000));
        assert_eq!(wipe, Some((t0 + ms(1000), t0 + ms(2000))));
        assert!(current.is_none(), "la pausa è già finita");
        wipe_for_reboot(
            (t0 + ms(1000), t0 + ms(2000)),
            &mut t,
            &mut responders,
            &mut s,
            &mut delayed,
            &mut held,
            &mut beat,
        );
        assert_eq!(reboots.load(Ordering::Relaxed), 1);
        assert_eq!(s.prearm, ["PreArm: RC not calibrated"]);
        // Un modello nuovo, con il GPS di prima.
        let model = s.pilot.lock().view();
        assert_eq!(
            model,
            CopterView {
                gps_fix: 2,
                ..CopterModel::new().view()
            }
        );
        // L'orologio riparte dalla fine della pausa, e i flussi sono
        // dimenticati.
        assert_eq!(t.board_time(t0 + ms(5000)), 3.0);
        assert_eq!(t.next_due(), None);
        // Una volta sola: il giro dopo non cancella di nuovo.
        assert_eq!(pause_turn(&mut slot, t0 + ms(5010)), (None, None));
    }

    #[test]
    fn a_reboot_leaves_the_drone_where_the_board_went_down() {
        // La scheda si spegne in volo a 10 s e riparte a 14 s: il drone cade
        // dove era a 10 s, non dove la rotta l'avrebbe portato a 14 s.
        let t0 = Instant::now();
        let params: std::collections::HashMap<String, f32> = parse_param_file(BASELINE_PARAMS)
            .expect("file dei parametri leggibile")
            .into_iter()
            .collect();
        let mut s = SimState::new(Vec::new());
        let mut flying = CopterModel::new();
        flying.set_gps_fix(3);
        flying.fly(true);
        for step in (0..=10_000).step_by(100) {
            let _ = flying.tick(&params, t0 + ms(step));
        }
        let (since, end) = (t0 + ms(10_000), t0 + ms(14_000));
        let down = flying.rebooted(since).snapshot(end).parked_e7;
        let late = flying.rebooted(end).snapshot(end).parked_e7;
        assert_ne!(down, late, "la rotta va avanti in 4 s");
        *s.pilot.lock() = flying;
        let (mut delayed, mut held) = (Vec::new(), Vec::new());
        let mut telemetry = Telemetry::new(t0);
        let mut beat = Heartbeat::new(t0);
        wipe_for_reboot(
            (since, end),
            &mut telemetry,
            &mut [],
            &mut s,
            &mut delayed,
            &mut held,
            &mut beat,
        );
        assert_eq!(s.pilot.lock().snapshot(end).parked_e7, down);
    }

    #[test]
    fn a_link_drop_wipes_nothing_and_is_silent_until_its_end() {
        let t0 = Instant::now();
        let mut slot = Some(Pause::new(t0, t0 + ms(2000), PauseKind::Link));
        let (wipe, current) = pause_turn(&mut slot, t0 + ms(1000));
        assert_eq!(wipe, None);
        assert!(current.is_some_and(|p| p.kind == PauseKind::Link));
        assert_eq!(pause_turn(&mut slot, t0 + ms(2000)), (None, None));
        // Un riavvio ancora in corso si cancella al primo giro e resta.
        let mut slot = Some(Pause::new(t0, t0 + ms(2000), PauseKind::Reboot));
        let (wipe, current) = pause_turn(&mut slot, t0 + ms(1000));
        assert_eq!(wipe, Some((t0, t0 + ms(2000))));
        assert!(current.is_some());
        let (wipe, current) = pause_turn(&mut slot, t0 + ms(1500));
        assert_eq!(wipe, None);
        assert!(current.is_some());
    }

    #[test]
    fn an_ended_reboot_is_wiped_again_from_now_and_an_ended_link_drop_only_reopens() {
        let t0 = Instant::now();
        // Riavvio già visto e cancellato con la ripresa prevista: finito prima,
        // si cancella di nuovo con la ripresa vera, una volta sola.
        let mut slot = Some(Pause::new(t0, t0 + ms(4000), PauseKind::Reboot));
        assert_eq!(
            pause_turn(&mut slot, t0 + ms(100)).0,
            Some((t0, t0 + ms(4000)))
        );
        end_pause_at(slot.as_mut().unwrap(), t0 + ms(1000));
        assert_eq!(
            pause_turn(&mut slot, t0 + ms(1010)),
            (Some((t0, t0 + ms(1000))), None)
        );
        assert_eq!(pause_turn(&mut slot, t0 + ms(1020)), (None, None));
        // Riavvio finito prima che il ciclo lo veda: si cancella lo stesso, con
        // la ripresa quando è finito.
        let mut slot = Some(Pause::new(t0, t0 + ms(4000), PauseKind::Reboot));
        end_pause_at(slot.as_mut().unwrap(), t0 + ms(50));
        assert_eq!(
            pause_turn(&mut slot, t0 + ms(60)),
            (Some((t0, t0 + ms(50))), None)
        );
        // Collegamento caduto: si riapre e basta, senza niente da cancellare.
        let mut slot = Some(Pause::new(t0, t0 + ms(4000), PauseKind::Link));
        assert_eq!(pause_turn(&mut slot, t0 + ms(100)).0, None);
        end_pause_at(slot.as_mut().unwrap(), t0 + ms(1000));
        assert_eq!(pause_turn(&mut slot, t0 + ms(1010)), (None, None));
        // Una pausa già finita non cambia: un riavvio cancellato resta tale.
        let mut slot = Some(Pause::new(t0, t0 + ms(1000), PauseKind::Reboot));
        assert_eq!(
            pause_turn(&mut slot, t0 + ms(100)).0,
            Some((t0, t0 + ms(1000)))
        );
        end_pause_at(slot.as_mut().unwrap(), t0 + ms(2000));
        assert_eq!(pause_turn(&mut slot, t0 + ms(2010)), (None, None));
    }

    // --- Il modello di ArduCopter nel ciclo (task 12) ---

    fn manual(y: i16, target: u8) -> MANUAL_CONTROL_DATA {
        MANUAL_CONTROL_DATA {
            y,
            z: 500,
            target,
            ..MANUAL_CONTROL_DATA::DEFAULT
        }
    }

    #[test]
    fn manual_log_keeps_the_last_512_and_counts_all() {
        let t0 = Instant::now();
        let mut log = ManualLog::default();
        for i in 0..2000u16 {
            log.push(
                t0,
                MANUAL_CONTROL_DATA {
                    buttons: i,
                    ..manual(0, 1)
                },
            );
        }
        assert_eq!(log.count, 2000);
        let kept: Vec<u16> = log.last.iter().map(|(_, m)| m.buttons).collect();
        assert_eq!(kept, (1488..2000).collect::<Vec<u16>>());
    }

    #[test]
    fn other_reasons_drop_the_prefix_and_leave_rc_not_found_to_the_model() {
        assert_eq!(
            other_reasons(&PREARM_TEXTS),
            [
                "3D Accel calibration needed",
                "Compass not calibrated",
                "RC not calibrated"
            ]
        );
        assert_eq!(
            other_reasons(&[accel::ACCEL_NEEDED, RC_NOT_FOUND]),
            ["3D Accel calibration needed"]
        );
    }

    #[test]
    fn calibrated_board_drops_the_bench_reasons_only() {
        let mut s = SimState::new(bench_params());
        s.pilot.calibrated.store(true, Ordering::Relaxed);
        s.sync(&BTreeMap::new());
        // «RC not found» è un controllo del modello: resta.
        assert_eq!(s.prearm_texts(), [RC_NOT_FOUND]);
        // Il motivo del riavvio dopo la calibrazione degli accelerometri resta.
        s.prearm.insert(0, accel::ACCEL_REBOOT);
        assert_eq!(s.prearm_texts(), [accel::ACCEL_REBOOT, RC_NOT_FOUND]);
        // Un riavvio non toglie la calibrazione.
        s.pilot.reboot(Instant::now());
        s.sync(&BTreeMap::new());
        assert!(s.calibrated);
        // Senza calibrazione torna il banco.
        s.pilot.calibrated.store(false, Ordering::Relaxed);
        s.sync(&BTreeMap::new());
        assert_eq!(
            s.prearm_texts(),
            [
                accel::ACCEL_REBOOT,
                accel::ACCEL_NEEDED,
                "PreArm: Compass not calibrated",
                RC_NOT_FOUND
            ]
        );
    }

    fn turn(s: &SimState, sender: u32, m: MavMessage, now: Instant) -> Option<Vec<MavMessage>> {
        pilot_turn(s, &BTreeMap::new(), sender, &m, now)
    }

    fn command(command: MavCmd, param1: f32, param2: f32) -> MavMessage {
        MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
            command,
            param1,
            param2,
            target_system: 1,
            ..COMMAND_LONG_DATA::DEFAULT
        })
    }

    #[test]
    fn model_commands_answer_with_texts_then_the_ack() {
        let t0 = Instant::now();
        let s = SimState::new(bench_params());
        // Armamento senza ingresso RC e con le calibrazioni del banco: tutti i
        // motivi con «Arm: », «RC not found» al posto di «RC not calibrated».
        let replies = turn(
            &s,
            255,
            command(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, 1.0, 0.0),
            t0,
        )
        .unwrap();
        let texts: Vec<(MavSeverity, String)> = replies
            .iter()
            .filter_map(|m| match m {
                MavMessage::STATUSTEXT(t) => Some((t.severity, t.text.to_str().ok()?.to_string())),
                _ => None,
            })
            .collect();
        let critical = |t: &str| (MavSeverity::MAV_SEVERITY_CRITICAL, t.to_string());
        assert_eq!(
            texts,
            [
                critical("Arm: RC not found"),
                critical("Arm: 3D Accel calibration needed"),
                critical("Arm: Compass not calibrated"),
            ]
        );
        assert!(matches!(replies.last(), Some(MavMessage::COMMAND_ACK(a))
            if a.result == MavResult::MAV_RESULT_FAILED));
        // Un comando che non è del modello va ai risponditori.
        assert!(turn(&s, 255, reboot_command(1.0), t0).is_none());
        assert!(turn(&s, 255, interval(30.0, 0.0), t0).is_none());
    }

    #[test]
    fn manual_control_reaches_the_model_only_from_a_real_sysid() {
        let t0 = Instant::now();
        let s = SimState::new(Vec::new());
        assert!(turn(
            &s,
            255 + 256,
            MavMessage::MANUAL_CONTROL(manual(1000, 1)),
            t0
        )
        .is_none());
        assert!(!s.pilot.lock().view().rc_seen);
        assert!(turn(&s, 255, MavMessage::MANUAL_CONTROL(manual(1000, 1)), t0).is_none());
        assert_eq!(s.pilot.lock().view().channels, [1900, 1500, 1500, 1500]);
    }

    /// I messaggi che la telemetria manda a `t0` con lo stato `s`, dopo la
    /// richiesta di `id` ogni 100 ms.
    fn streamed(s: &SimState, id: f32) -> Vec<MavMessage> {
        let t0 = Instant::now();
        let mut t = Telemetry::new(t0);
        t.handle(&interval(id, 100_000.0), t0);
        t.due(s, t0)
    }

    #[test]
    fn rc_channels_echo_the_model_after_the_first_override() {
        let t0 = Instant::now();
        let mut s = SimState::new(Vec::new());
        s.sync(&BTreeMap::new());
        let rc = |s: &SimState| {
            streamed(s, 65.0).into_iter().find_map(|m| match m {
                MavMessage::RC_CHANNELS(r) => Some((
                    r.chancount,
                    [r.chan1_raw, r.chan2_raw, r.chan3_raw, r.chan4_raw],
                )),
                _ => None,
            })
        };
        assert_eq!(rc(&s), Some((0, [0; 4])));
        turn(&s, 255, MavMessage::MANUAL_CONTROL(manual(1000, 1)), t0);
        s.sync(&BTreeMap::new());
        assert_eq!(rc(&s), Some((4, [1900, 1500, 1500, 1500])));
    }

    #[test]
    fn gps_and_home_follow_the_fix() {
        let mut s = SimState::new(Vec::new());
        s.sync(&BTreeMap::new());
        let gps = |s: &SimState| {
            streamed(s, 24.0).into_iter().find_map(|m| match m {
                MavMessage::GPS_RAW_INT(g) => Some(g),
                _ => None,
            })
        };
        let fix = |s: &SimState| gps(s).map(|g| (g.fix_type, g.satellites_visible));
        // Posizione e precisione: (lat, lon, alt, eph, epv).
        let position = |s: &SimState| gps(s).map(|g| (g.lat, g.lon, g.alt, g.eph, g.epv));
        let none = Some((0, 0, 0, u16::MAX, u16::MAX));
        let bench = Some((
            telemetry::BENCH_LAT,
            telemetry::BENCH_LON,
            telemetry::BENCH_ALT_MM,
            90,
            140,
        ));
        let home = |s: &SimState| {
            streamed(s, 242.0)
                .iter()
                .any(|m| matches!(m, MavMessage::HOME_POSITION(_)))
        };
        // Un modello appena acceso, prima di `boot`: senza GPS né home.
        assert_eq!(fix(&s), Some((GpsFixType::GPS_FIX_TYPE_NO_GPS, 0)));
        assert_eq!(position(&s), none, "senza fix nessuna posizione");
        assert!(!home(&s));
        s.pilot.set_gps_fix(1);
        s.sync(&BTreeMap::new());
        assert_eq!(fix(&s), Some((GpsFixType::GPS_FIX_TYPE_NO_FIX, 0)));
        assert_eq!(position(&s), none, "senza fix nessuna posizione");
        s.pilot.set_gps_fix(2);
        s.sync(&BTreeMap::new());
        assert_eq!(fix(&s), Some((GpsFixType::GPS_FIX_TYPE_2D_FIX, 12)));
        assert_eq!(position(&s), bench, "dal 2D la posizione del banco");
        assert!(!home(&s));
        // Il fix del banco (`boot`) fissa la home.
        s.pilot.set_gps_fix(BENCH_GPS_FIX);
        s.sync(&BTreeMap::new());
        assert_eq!(fix(&s), Some((GpsFixType::GPS_FIX_TYPE_3D_FIX, 12)));
        assert_eq!(position(&s), bench);
        assert!(home(&s));
        // Oltre 8 vale 8.
        s.pilot.set_gps_fix(200);
        s.sync(&BTreeMap::new());
        assert_eq!(fix(&s), Some((GpsFixType::GPS_FIX_TYPE_PPP, 12)));
    }

    #[test]
    fn the_radio_reason_follows_the_rc_parameters_as_they_are_now() {
        let mut s = SimState::new(simulator_board(SimBoard::New));
        s.rc_not_found = false;
        assert!(s.prearm_texts().contains(&RC_NOT_CALIBRATED));
        set_param(&mut s.params, "RC1_MIN", 1000.0);
        assert!(!s.prearm_texts().contains(&RC_NOT_CALIBRATED));
        // Fuori dai limiti dell'armo (MIN oltre 1300) la radio non passa.
        set_param(&mut s.params, "RC1_MIN", 1350.0);
        assert!(s.prearm_texts().contains(&RC_NOT_CALIBRATED));
        set_param(&mut s.params, "RC1_MIN", 1000.0);
        set_param(&mut s.params, "RC1_MIN", 1100.0);
        assert!(s.prearm_texts().contains(&RC_NOT_CALIBRATED));
    }

    #[test]
    fn prearm_texts_say_rc_not_found_until_the_first_override() {
        let t0 = Instant::now();
        let texts = |s: &SimState| -> Vec<String> {
            streamed(s, 30.0)
                .into_iter()
                .filter_map(|m| match m {
                    MavMessage::STATUSTEXT(t) => Some(t.text.to_str().ok()?.to_string()),
                    _ => None,
                })
                .collect()
        };
        let mut s = SimState::new(bench_params());
        s.sync(&BTreeMap::new());
        assert_eq!(
            texts(&s),
            [
                accel::ACCEL_NEEDED,
                "PreArm: Compass not calibrated",
                RC_NOT_FOUND
            ]
        );
        turn(&s, 255, MavMessage::MANUAL_CONTROL(manual(0, 1)), t0);
        s.sync(&BTreeMap::new());
        assert_eq!(texts(&s), PREARM_TEXTS);
        // Con il failsafe radio spento la scheda non dice «RC not found».
        let mut params = bench_params();
        set_param(&mut params, "FS_THR_ENABLE", 0.0);
        let mut s = SimState::new(params);
        s.sync(&BTreeMap::new());
        assert_eq!(texts(&s), PREARM_TEXTS);
    }

    /// La scheda nuova chiesta si mette al posto di quella di adesso solo se la scheda
    /// non è armata nel momento in cui il ciclo la prende: la richiesta fatta
    /// disarmata, con la scheda armata nel frattempo, cade e niente cambia.
    #[test]
    fn a_new_board_is_applied_only_while_disarmed() {
        let wanted = simulator_board(SimBoard::New);
        let slot = Mutex::new(Some((SimBoard::New, wanted.clone())));
        let mut s = SimState::new(simulator_board(SimBoard::Configured));
        assert_ne!(s.params, wanted);
        // Armata dalla prova motori: la richiesta cade, i parametri restano.
        s.test_armed = true;
        let before = s.params.clone();
        assert!(apply_new_board(&slot, &mut s).is_none());
        assert!(slot.lock().unwrap().is_none(), "la richiesta cade");
        assert_eq!(s.params, before);
        // Disarmata: la scheda nuova prende il posto, e i motivi dell'armo sono quelli
        // di una scheda accesa con questi parametri.
        s.test_armed = false;
        *slot.lock().unwrap() = Some((SimBoard::New, wanted.clone()));
        assert_eq!(apply_new_board(&slot, &mut s), Some(SimBoard::New));
        assert_eq!(s.params, wanted);
        assert_eq!(s.prearm, initial_prearm(&wanted));
    }
}
