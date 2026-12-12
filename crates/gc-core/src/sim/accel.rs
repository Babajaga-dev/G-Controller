//! Il lato della scheda di accelerometri (sei pose), livello e giroscopi nel
//! veicolo finto, come ArduCopter lo mostra alla GCS: stessi comandi, stessi
//! ACK, stessi testi (`calib::firmware`), mai più permissivo né più veloce
//! della scheda, salvo le semplificazioni elencate sotto. I fatti sono stati
//! letti su ArduPilot `master` (4.8.0-dev, la versione della scheda; commit
//! `e51c99e5` del 01/12/2026) in `GCS_MAVLink/GCS_Common.cpp`
//! (`handle_command_preflight_calibration`,
//! `_handle_command_preflight_calibration`,
//! `handle_command_accelcal_vehicle_pos`, `send_accelcal_vehicle_position`,
//! `should_send_message_in_delay_callback`), `AP_AccelCal/AP_AccelCal.cpp`,
//! `AP_AccelCal/AccelCalibrator.cpp`, `AP_InertialSensor/AP_InertialSensor.cpp`
//! (`_init_gyro`, `calibrating`, `calibrate_gyros`, `calibrate_trim`,
//! `_calculate_trim`, `_acal_save_calibrations`, `_acal_event_failure`) e
//! `AP_Vehicle/AP_Vehicle.cpp` (`accel_cal_update`,
//! `scheduler_delay_callback`).
//!
//! Che cosa fa, come la scheda:
//! - **Armata:** ogni `MAV_CMD_PREFLIGHT_CALIBRATION` di questo risponditore
//!   ha l'ACK FAILED e il testo «Disarm to allow calibration» (NOTICE).
//! - **Giroscopi in corso:** un comando di calibrazione, se la scheda non sta
//!   già calibrando, calibra i giroscopi prima di rispondere: `gyro` (2 s di
//!   default) se il drone è fermo, `GYRO_CAL_GIVE_UP` (30,275 s, uguale per
//!   il livello, che rinuncia insieme ai giroscopi) e poi FAILED se si muove
//!   (`SimMotion::Tumble`). Intanto il ciclo della scheda è fermo nel
//!   gestore: niente richieste delle pose e niente telemetria
//!   (`holds_the_loop`); la callback del ritardo manda heartbeat, parametri,
//!   ACK e la coda dei testi, e accoda «Initialising ArduPilot» (INFO)
//!   alla prima chiamata e poi ogni 5 s (`calib::firmware::INITIALISING`):
//!   il testo parte al passo dopo della callback, 21 ms dopo
//!   (`CALLBACK_STEP`). Negli ultimi 500 ms di un livello riuscito (il trim,
//!   `delay(3)` sotto la soglia della callback) non parte nemmeno
//!   l'heartbeat (`heartbeat_muted_until`). I
//!   comandi che arrivano intanto hanno la risposta subito, dalla callback del
//!   ritardo: un livello TEMPORARILY_REJECTED; giroscopi o avvio l'esito della
//!   calibrazione dei giroscopi di prima, senza ricalibrare (un avvio apre la
//!   sessione, che chiede la posa 1 quando la scheda si libera).
//! - **Sei pose (param5 = 1):** giroscopi, poi ACK ACCEPTED e richiesta della
//!   posa 1 (COMMAND_LONG 42429 a sistema e componente 0, `confirmation` 0),
//!   ripetuta quando ne è passato più di 1 s, a passi di 10 Hz: ogni 1,1 s.
//!   Con la sessione aperta la scheda «calibra» (`calibrating()`): un altro
//!   avvio o i giroscopi hanno ACCEPTED subito, senza ricalibrare, e la
//!   sessione resta com'è (`AP_AccelCal::start`). «Place vehicle … and press
//!   any key.» arriva per ogni posa nuova solo finché la GCS non ha mandato un
//!   eco: con un eco, solo per la prima. Mentre la scheda è armata le
//!   richieste si fermano (`accel_cal_update` non gira).
//! - **Eco:** ACK ACCEPTED solo con la posa chiesta adesso e in attesa della
//!   posa, altrimenti FAILED. Il campionamento comincia al passo dopo (fino a
//!   100 ms) e dura `sample` (0,5 s di default, come `AccelCalibrator`).
//! - **Nessun controllo della posa:** come il firmware, una posa storta
//!   finisce nei numeri. Il solo controllo sui campioni è la distanza da ogni
//!   campione già preso, misurata come corda (`accept_sample`, circa 765 mG):
//!   violata, la sessione fallisce alla fine del campionamento.
//! - **Fine riuscita:** al passo del campione pronto il salvataggio, con
//!   `INS_TRIM_OPTION` = 1 «Trim OK: …» (o «trim over maximum of 10 degrees» e
//!   trim a zero); al passo dopo «Calibration successful»; 16777215 non prima
//!   di un altro passo.
//! - **Fine fallita:** «Calibration FAILED», poi offset a 0 e scale a 1 in
//!   RAM annunciati con PARAM_VALUE, non salvati, e di nuovo «3D Accel
//!   calibration needed» (`_acal_event_failure`); 16777216 non prima del
//!   passo dopo. Al riavvio tornano i valori salvati.
//! - La fine si ripete al passo delle richieste fino a un avvio nuovo o al
//!   riavvio.
//! - **Livello (param5 = 2):** `TEMPORARILY_REJECTED` subito mentre la scheda
//!   calibra (giroscopi in corso o sessione delle sei pose aperta), entro 5 s
//!   da un altro livello arrivato oltre i giroscopi e nei primi 5 s dopo
//!   l'accensione (sull'orologio della scheda); mai per la fine delle sei
//!   pose. Altrimenti giroscopi, 100 ms di attesa e 400 ms di media, poi ACK
//!   ACCEPTED e «Trim OK: roll=%.2f pitch=%.2f yaw=0.00», o «trim over maximum
//!   of 10 degrees» e ACK FAILED.
//! - **Giroscopi (param1 = 1):** ACK dopo la calibrazione, FAILED se non
//!   converge.
//!
//! Semplificazioni, ognuna con il suo lato:
//! - i giroscopi fermi durano `gyro` (2 s di default; la scheda, se
//!   convergono, poco meno o poco più): un test che vuole un'altra durata la
//!   dà con `set_cal_timing`; `set_gyro_fail_time` accorcia la rinuncia, il
//!   lato veloce del percorso del fallimento, per i test con l'orologio vero;
//! - che i giroscopi convergano si decide dal movimento all'inizio e alla
//!   fine della calibrazione, non durante. Sempre il lato severo: un moto
//!   che comincia a metà fa fallire dopo `gyro`, dove la scheda, ferma nel
//!   primo mezzo secondo, avrebbe già converso; un moto che finisce prima
//!   della fine fa fallire dopo 30,275 s, dove la scheda converge appena il
//!   drone è fermo; per il livello, un moto negli ultimi 500 ms (il trim) fa
//!   fallire «i giroscopi», dove la scheda li ha già convalidati e calcola
//!   il trim dal moto;
//! - la finestra del trim del livello: con `SCHED_LOOP_RATE` 400
//!   `calibrate_trim` usa `delay(3)`, sotto la soglia di 5 ms della callback,
//!   quindi negli ultimi 500 ms del livello la scheda non riceve comandi e
//!   non manda heartbeat. L'heartbeat fermo è emulato. I comandi no: sulla
//!   scheda un comando arrivato lì è trattato dopo l'ACK, e un avvio o i
//!   giroscopi allora ricalibrano davvero; il finto risponde subito con
//!   l'esito di prima. Il lato veloce, solo in quei 500 ms e solo con due
//!   comandi insieme, che G-Controller non manda (confidenza media: dipende
//!   da `SCHED_LOOP_RATE` della scheda);
//! - «Initialising ArduPilot» e l'accensione. Due scarti, nessuno dei due
//!   tocca G-Controller, che non reagisce al testo (lo provano
//!   `link::tests::initialising_texts_during_the_gyros_change_nothing` e il
//!   test della pagina in «Fermo»):
//!   - sulla scheda la callback gira anche durante l'avvio, quindi dopo un
//!     avvio più lungo di 5 s `last_5s` è già vicino alla fine dell'avvio, e
//!     un comando entro 5 s da quel testo non ne manda un altro. Il finto
//!     non ha l'avvio: parte da «nessun testo» e guarda solo se l'orologio
//!     della scheda è oltre i 5 s, quindi può mandarne uno dove la scheda
//!     tace. Il lato severo: un testo in più da ignorare, mai uno in meno
//!     dove la scheda lo manda;
//!   - con il primo testo mai partito il finto non si sveglia al passare dei
//!     5 s dell'orologio della scheda: il testo esce al primo giro dopo, fino
//!     a circa 1 s più tardi. Il lato lento;
//! - «Config Error: fix problem then reboot» (CRITICAL), che la callback
//!   manda al posto di «Initialising ArduPilot» con un errore di
//!   configurazione, non c'è: il finto non ha errori di configurazione;
//! - il fit dell'ellissoide non c'è: dopo sei campioni separati la sessione
//!   riesce sempre, salvo `fail_next_accel_cal`. Il lato permissivo: la scheda
//!   può fallire per il fit (`_fitness`, offset oltre 9,8 m/s², scale fuori
//!   da 0,8–1,2); il percorso del fallimento si prova con il gancio;
//! - i passi di `AP_AccelCal::update` sono al più tardi (100 ms): la scheda
//!   può essere fino a 100 ms prima su ogni passo, il finto mai prima di lei;
//! - l'ordine sul filo fra un ACK e il testo mandato dallo stesso comando
//!   (il «Trim OK» del livello, «Disarm to allow calibration»): dal sorgente
//!   il testo passa da una coda e l'ACK parte al ritorno del gestore, quindi
//!   prima. Il finto manda prima l'ACK; `set_trim_text_delay(None)` dà
//!   l'altro ordine per il livello. Da confermare al banco;
//! - `INS_TRIM_OPTION` = 2 (trim dall'accelerometro montato dritto) non è
//!   emulato: il trim resta com'è e non arriva testo. Il lato severo per chi
//!   aspetta un «Trim OK»; G-Controller non lo usa;
//! - il modo legacy non c'è: la scheda fa andare avanti la posa anche con un
//!   COMMAND_ACK del sistema e del componente che hanno avviato, con
//!   `command` ≤ 6 e `result` TEMPORARILY_REJECTED
//!   (`AP_AccelCal::handle_command_ack`). Il lato severo, il finto va avanti
//!   solo con l'eco; G-Controller non manda COMMAND_ACK alla scheda;
//! - la calibrazione semplice (param5 = 4) e le altre di
//!   `MAV_CMD_PREFLIGHT_CALIBRATION` non sono di questo risponditore (ACK
//!   generico del finto): G-Controller non le manda;
//! - la scheda armata durante una sessione: le richieste si fermano, ma il
//!   campionamento in corso non scade (sulla scheda scadrebbe dopo 1,5 s,
//!   `check_for_timeout`). Il lato permissivo, solo con un gancio dei test;
//! - gli annunci dei parametri della sessione fallita sono `float` con
//!   l'indice 65535, anche se un test ha dichiarato un altro tipo.
//!
//! La gravità che la scheda "misura" è quella del movimento simulato
//! (`SimState::motion`), la stessa da cui la telemetria ricava le IMU: il
//! finto non ha un'altra fonte dell'assetto.

use std::sync::{Arc, Mutex, PoisonError};
use std::time::{Duration, Instant};

use mavlink::dialects::ardupilotmega::{
    MavCmd, MavMessage, MavParamType, MavResult, MavSeverity, COMMAND_ACK_DATA, COMMAND_LONG_DATA,
    PARAM_VALUE_DATA, STATUSTEXT_DATA,
};
use mavlink::types::CharArray;

use super::motion::{pose_at, SimMotion};
use super::{fixed_step, set_param, Responder, SimState};
use crate::calc::pose::{trim_preview_deg, AccelPose};
use crate::calc::V3;
use crate::calib::firmware::{
    place_vehicle, CALIBRATION_FAILED, CALIBRATION_SUCCESSFUL, DISARM_TO_CALIBRATE,
    GYRO_CAL_GIVE_UP, INITIALISING, INITIALISING_EVERY, TRIM_OVER_LIMIT,
};

/// Il testo di rifiuto all'armo prima della calibrazione degli accelerometri
/// (`calib::firmware::prearm` di `AccelPrearm::CalibrationNeeded`).
pub(super) const ACCEL_NEEDED: &str = "PreArm: 3D Accel calibration needed";
/// Il testo di rifiuto all'armo dopo una calibrazione riuscita, fino al
/// riavvio (`calib::firmware::prearm` di `AccelPrearm::RequiresReboot`).
pub(super) const ACCEL_REBOOT: &str = "PreArm: Accels calibrated requires reboot";

/// La calibrazione dei giroscopi di default: la scheda vera ci mette da 1 a
/// 30 s.
const DEFAULT_GYRO: Duration = Duration::from_secs(2);
/// Il campionamento di una posa di default (`AccelCalibrator::start` con
/// 0,5 s, dal gestore di `AP_AccelCal::start`).
const DEFAULT_SAMPLE: Duration = Duration::from_millis(500);
/// Il passo di `AP_AccelCal::update` (`accel_cal_update` a 10 Hz): il
/// campionamento comincia al passo dopo l'eco, qui sempre al più tardi.
const ACAL_STEP: Duration = Duration::from_millis(100);
/// Il livello, dopo i giroscopi: 100 ms perché i filtri salgano
/// (`calibrate_trim`).
const LEVEL_SETTLE: Duration = Duration::from_millis(100);
/// Il passo della callback del ritardo (`tnow - last_50hz > 20` in
/// `scheduler_delay_callback`): un testo accodato da lei parte al passo dopo,
/// al più presto 21 ms dopo.
const CALLBACK_STEP: Duration = Duration::from_millis(21);
/// Il livello, dopo l'attesa: la media di 400 ms dell'IMU 0.
const LEVEL_AVERAGE: Duration = Duration::from_millis(400);
/// La scheda ripete la richiesta della posa, e la fine, quando ne è passato
/// più di 1 s (`AP_ACCELCAL_POSITION_REQUEST_INTERVAL_MS`), guardando a passi
/// di 100 ms: ogni 1,1 s. La cadenza esatta, con il carico della scheda, è da
/// confermare al banco; qui è il lato lento.
const REQUEST_PERIOD: Duration = Duration::from_millis(1100);
/// Durante il campionamento la gravità si legge ogni 50 ms.
const SAMPLE_STEP: Duration = Duration::from_millis(50);
/// L'angolo θ con cui `AccelCalibrator::start` calcola la distanza minima fra
/// due campioni per sei pose (vedi `too_close`); violata, la sessione
/// fallisce alla fine del campionamento.
const MIN_SEPARATION_DEG: f64 = 45.0;
/// Il trim più grande che il livello accetta, in gradi
/// (`HAL_INS_TRIM_LIMIT_DEG`).
const MAX_TRIM_DEG: f64 = 10.0;
/// Il livello è rifiutato per 5 s dopo un altro livello e dopo l'accensione
/// (`calibrate_trim`, `last_accel_cal_ms`).
const LEVEL_QUIET: Duration = Duration::from_secs(5);
/// `param1` della fine riuscita e di quella fallita.
const SUCCESS: f32 = 16_777_215.0;
const FAILED: f32 = 16_777_216.0;
const STEPS: u8 = 6;

/// La scheda di fabbrica del simulatore ha già gli accelerometri calibrati:
/// gli stessi valori che scrive una calibrazione riuscita (`CALIBRATION`), cioè
/// gli scarti dei due accelerometri simulati (`telemetry::IMU1` e `IMU2`, in
/// m/s²: l'offset di ArduPilot si sottrae alla lettura, quindi è lo scarto
/// stesso), così rifare la calibrazione non cambia i numeri.
pub(super) fn calibrate_at_factory(params: &mut Vec<(String, f32)>) {
    for (name, value) in CALIBRATION {
        super::put_param(params, name, value);
    }
}

/// Gli scarti scritti da una calibrazione riuscita: quelli dell'IMU 1 del
/// finto in m/s², poi quelli dell'IMU 2, le scale e le temperature. Gli offset
/// sono gli scarti simulati; la scala 1,002 e le due `CALTEMP` sono numeri
/// scelti del finto, senza un errore simulato che li giustifichi (il finto non
/// ha errori di scala). RAW_IMU e SCALED_IMU2 non applicano la correzione: gli
/// scarti restano nella telemetria, come dopo la calibrazione del finto.
const CALIBRATION: [(&str, f32); 14] = [
    ("INS_ACCOFFS_X", -0.118),
    ("INS_ACCOFFS_Y", 0.078),
    ("INS_ACCOFFS_Z", -0.029),
    ("INS_ACC2OFFS_X", 0.059),
    ("INS_ACC2OFFS_Y", -0.088),
    ("INS_ACC2OFFS_Z", 0.049),
    ("INS_ACCSCAL_X", 1.002),
    ("INS_ACCSCAL_Y", 1.002),
    ("INS_ACCSCAL_Z", 1.002),
    ("INS_ACC2SCAL_X", 1.002),
    ("INS_ACC2SCAL_Y", 1.002),
    ("INS_ACC2SCAL_Z", 1.002),
    ("INS_ACC1_CALTEMP", 38.62),
    ("INS_ACC2_CALTEMP", 37.10),
];

/// Offset e scale delle due IMU del finto: quelli che una sessione fallita
/// porta a 0 e 1 in RAM (`_acal_event_failure`).
const OFFSETS_AND_SCALES: [&str; 12] = [
    "INS_ACCOFFS_X",
    "INS_ACCOFFS_Y",
    "INS_ACCOFFS_Z",
    "INS_ACC2OFFS_X",
    "INS_ACC2OFFS_Y",
    "INS_ACC2OFFS_Z",
    "INS_ACCSCAL_X",
    "INS_ACCSCAL_Y",
    "INS_ACCSCAL_Z",
    "INS_ACC2SCAL_X",
    "INS_ACC2SCAL_Y",
    "INS_ACC2SCAL_Z",
];

/// Le regolazioni dei test, condivise fra `FakeVehicle` e il risponditore.
#[derive(Debug, Clone)]
pub(super) struct CalHooks {
    /// Quanto dura la calibrazione dei giroscopi (anche all'avvio delle sei
    /// pose e del livello).
    pub(super) gyro: Duration,
    /// Quanto dura il campionamento di una posa.
    pub(super) sample: Duration,
    /// La prossima sessione delle sei pose finisce con 16777216.
    pub(super) fail_next: bool,
    /// Il prossimo ACK delle calibrazioni si perde.
    pub(super) lose_next_ack: bool,
    /// Il «Trim OK» del livello parte `d` dopo l'ACK (`Some(d)`, di default
    /// subito dopo), o prima dell'ACK (`None`).
    pub(super) trim_text_delay: Option<Duration>,
    /// Dopo quanto rinunciano i giroscopi che non convergono (il drone in
    /// `Tumble`): di default quanto la scheda, `GYRO_CAL_GIVE_UP`.
    pub(super) gyro_fail: Duration,
}

impl Default for CalHooks {
    fn default() -> Self {
        CalHooks {
            gyro: DEFAULT_GYRO,
            sample: DEFAULT_SAMPLE,
            fail_next: false,
            lose_next_ack: false,
            trim_text_delay: Some(Duration::ZERO),
            gyro_fail: GYRO_CAL_GIVE_UP,
        }
    }
}

pub(super) type SharedHooks = Arc<Mutex<CalHooks>>;

/// Un comando di calibrazione accettato, che risponde alla fine della sua
/// attesa.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Job {
    Accel,
    Level,
    Gyro,
}

/// La sessione delle sei pose.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Session {
    Off,
    /// La scheda chiede la posa `step` (da 1 a 6) ogni `REQUEST_PERIOD`.
    Waiting {
        step: u8,
        next_request: Instant,
        /// Il testo «Place vehicle…» va con la prossima richiesta.
        announce: bool,
    },
    /// Eco accettato: la scheda media la gravità fino a `until`.
    Sampling {
        step: u8,
        until: Instant,
        next_sample: Instant,
        sum: V3,
        count: u32,
    },
    /// Finita: la scheda ripete `param` al passo delle richieste fino a un
    /// avvio nuovo o al riavvio.
    Ended {
        param: f32,
        next_repeat: Instant,
    },
}

/// Il comando che sta calibrando i giroscopi: finisce a `end`; `fails` se
/// i giroscopi non convergono (il drone in movimento all'inizio).
#[derive(Debug, Clone, Copy, PartialEq)]
struct Turn {
    end: Instant,
    job: Job,
    fails: bool,
}

/// Accelerometri, livello e giroscopi della scheda finta.
pub(super) struct AccelResponder {
    hooks: SharedHooks,
    /// Il comando che calibra i giroscopi: finché c'è, il ciclo della scheda
    /// è fermo nel gestore (niente richieste, niente telemetria) e gli altri
    /// comandi hanno la risposta subito (`command`).
    turn: Option<Turn>,
    /// L'esito dell'ultima calibrazione dei giroscopi (`gyro_calibrated_ok_all`):
    /// è quello che risponde un comando arrivato mentre la scheda calibra.
    /// Vero all'accensione (la scheda calibra i giroscopi fermi).
    gyros_ok: bool,
    /// I valori salvati di offset e scale mentre in RAM ci sono quelli di una
    /// sessione fallita (`_acal_event_failure`): tornano al riavvio.
    stored: Option<Vec<(String, f32)>>,
    /// C'era «3D Accel calibration needed» prima della sessione fallita.
    needed_before_failure: bool,
    /// I testi in ritardo (il "Trim OK" dopo l'ACK).
    texts: Vec<(Instant, MavMessage)>,
    session: Session,
    /// La gravità media delle pose già campionate, in mG.
    samples: Vec<V3>,
    /// L'ultima richiesta mandata (di una posa o della fine): le richieste
    /// tengono il loro passo anche da una posa all'altra.
    last_request: Option<Instant>,
    /// La GCS non ha ancora mandato un eco in questa sessione: la scheda
    /// manda «Place vehicle…» a ogni posa nuova (`_use_gcs_snoop`).
    snoop: bool,
    /// L'ultimo «Initialising ArduPilot» (`last_5s` della callback).
    last_initialising: Option<Instant>,
    /// La fine dell'ultimo livello giudicato (riuscito o fallito dopo i
    /// giroscopi): il prossimo aspetta `LEVEL_QUIET` (`last_accel_cal_ms`).
    last_level: Option<Instant>,
}

impl AccelResponder {
    pub(super) fn new(hooks: SharedHooks) -> AccelResponder {
        AccelResponder {
            hooks,
            turn: None,
            gyros_ok: true,
            stored: None,
            needed_before_failure: false,
            texts: Vec::new(),
            session: Session::Off,
            samples: Vec::new(),
            last_request: None,
            snoop: true,
            last_level: None,
            last_initialising: None,
        }
    }

    fn hooks(&self) -> std::sync::MutexGuard<'_, CalHooks> {
        self.hooks.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// L'ACK di `command`, se il gancio `lose_next_ack` non lo perde.
    fn ack(&self, command: MavCmd, result: MavResult) -> Option<MavMessage> {
        let lost = std::mem::take(&mut self.hooks().lose_next_ack);
        (!lost).then_some(MavMessage::COMMAND_ACK(COMMAND_ACK_DATA {
            command,
            result,
            ..COMMAND_ACK_DATA::DEFAULT
        }))
    }

    /// Il rifiuto immediato di un comando di calibrazione.
    fn refuse(&self, result: MavResult) -> Vec<MavMessage> {
        self.ack(MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION, result)
            .into_iter()
            .collect()
    }

    /// Il livello è rifiutato (`TEMPORARILY_REJECTED`, subito): mentre la
    /// scheda calibra (`calibrating()`: giroscopi in corso o sessione delle sei
    /// pose aperta), entro `LEVEL_QUIET` dall'ultimo livello e nei primi
    /// `LEVEL_QUIET` dopo l'accensione, sull'orologio della scheda `board_s`.
    fn level_refused(&self, now: Instant, board_s: f64) -> bool {
        let after_level = self
            .last_level
            .is_some_and(|t| now.saturating_duration_since(t) < LEVEL_QUIET);
        let after_boot = board_s < LEVEL_QUIET.as_secs_f64();
        self.calibrating() || after_level || after_boot
    }

    /// `AP_InertialSensor::calibrating()` per quello che il finto emula: i
    /// giroscopi in corso o una sessione delle sei pose aperta.
    fn calibrating(&self) -> bool {
        self.busy() || self.running()
    }

    /// Una sessione delle sei pose aspetta una posa o campiona.
    fn running(&self) -> bool {
        matches!(
            self.session,
            Session::Waiting { .. } | Session::Sampling { .. }
        )
    }

    /// Il prossimo istante, da `now`, che tiene il passo delle richieste
    /// (`REQUEST_PERIOD`) dall'ultima mandata.
    fn cadence(&self, now: Instant) -> Instant {
        self.last_request
            .map_or(now, |last| (last + REQUEST_PERIOD).max(now))
    }

    /// Un comando di calibrazione appena arrivato. La scheda lo tratta subito
    /// anche mentre calibra i giroscopi: il gestore di un altro comando è
    /// fermo nei `delay(5)` di `_init_gyro`, e la callback del ritardo
    /// (`AP_Vehicle::scheduler_delay_callback`, ogni 20 ms) riceve i
    /// messaggi. Così, mentre la scheda calibra (`calibrating()`):
    /// - un livello è TEMPORARILY_REJECTED (`calibrate_trim`);
    /// - giroscopi o avvio non ricalibrano (`_init_gyro` esce subito) e hanno
    ///   subito l'esito della calibrazione di prima (`calibrate_gyros`); un
    ///   avvio apre la sessione se non c'è (`AP_AccelCal::start`).
    ///
    /// Altrimenti il comando calibra i giroscopi (`turn`) e risponde alla
    /// fine.
    fn command(&mut self, job: Job, s: &mut SimState, now: Instant) -> Vec<MavMessage> {
        let mut out = Vec::new();
        // Un comando finito ma non ancora visto dal ciclo risponde prima.
        self.finish_turn(s, now, &mut out);
        // "*preflight*, remember?": armata, la scheda rifiuta con FAILED e un
        // testo (`handle_command_preflight_calibration`).
        if s.soft_armed() {
            out.extend(self.refuse(MavResult::MAV_RESULT_FAILED));
            out.push(text(MavSeverity::MAV_SEVERITY_NOTICE, DISARM_TO_CALIBRATE));
            return out;
        }
        if job == Job::Level && self.level_refused(now, s.t) {
            out.extend(self.refuse(MavResult::MAV_RESULT_TEMPORARILY_REJECTED));
            return out;
        }
        if self.calibrating() {
            let result = if !self.gyros_ok {
                MavResult::MAV_RESULT_FAILED
            } else {
                if job == Job::Accel {
                    self.open_session(now);
                }
                MavResult::MAV_RESULT_ACCEPTED
            };
            out.extend(self.refuse(result));
            return out;
        }
        let fails = tumbling(s);
        let hooks = self.hooks().clone();
        // Giroscopi che non convergono: `calibrate_trim` risponde FAILED
        // subito dopo `calibrate_gyros`, senza i suoi 500 ms; il livello
        // rinuncia quindi insieme ai giroscopi.
        let wait = match (fails, job) {
            (true, _) => hooks.gyro_fail,
            (false, Job::Level) => hooks.gyro + LEVEL_SETTLE + LEVEL_AVERAGE,
            (false, Job::Accel | Job::Gyro) => hooks.gyro,
        };
        self.turn = Some(Turn {
            end: now + wait,
            job,
            fails,
        });
        // La callback del ritardo gira subito: «Initialising ArduPilot», se
        // ne è passato il tempo.
        self.initialising(s.t, now);
        out
    }

    /// `AP_Vehicle::scheduler_delay_callback`, mentre il ciclo è fermo nei
    /// giroscopi: accoda «Initialising ArduPilot» (INFO) quando dall'ultimo
    /// sono passati più di `INITIALISING_EVERY` (da 0 all'accensione,
    /// sull'orologio della scheda `board_s`). Nella callback il blocco dei
    /// 5 s viene dopo quello dei 50 Hz (`update_send`): il testo accodato
    /// parte al giro dopo, più di 20 ms dopo (`CALLBACK_STEP`).
    fn initialising(&mut self, board_s: f64, now: Instant) {
        let due = match self.last_initialising {
            Some(t) => now.saturating_duration_since(t) > INITIALISING_EVERY,
            None => board_s > INITIALISING_EVERY.as_secs_f64(),
        };
        if due {
            self.texts.push((
                now + CALLBACK_STEP,
                text(MavSeverity::MAV_SEVERITY_INFO, INITIALISING),
            ));
            self.last_initialising = Some(now);
        }
    }

    /// La finestra del trim del livello: dopo giroscopi riusciti, negli
    /// ultimi `LEVEL_SETTLE` + `LEVEL_AVERAGE` del comando, `calibrate_trim`
    /// usa `delay(3)` (con `SCHED_LOOP_RATE` 400), sotto la soglia di 5 ms
    /// della callback del ritardo: niente heartbeat fino alla fine.
    fn trim_window_end(&self, now: Instant) -> Option<Instant> {
        let turn = self.turn.filter(|t| t.job == Job::Level && !t.fails)?;
        let from = turn.end.checked_sub(LEVEL_SETTLE + LEVEL_AVERAGE)?;
        (now >= from && now < turn.end).then_some(turn.end)
    }

    /// Quando la callback del ritardo manderà il prossimo «Initialising
    /// ArduPilot», se la scheda è ferma nei giroscopi.
    fn next_initialising(&self) -> Option<Instant> {
        let last = self.last_initialising.filter(|_| self.busy())?;
        Some(last + INITIALISING_EVERY + Duration::from_millis(1))
    }

    /// Il comando in corso, se la sua attesa è finita a `now`: risponde.
    fn finish_turn(&mut self, s: &mut SimState, now: Instant, out: &mut Vec<MavMessage>) {
        if let Some(turn) = self.turn.filter(|t| now >= t.end) {
            self.turn = None;
            self.run(turn, s, now, out);
        }
    }

    /// Apre una sessione delle sei pose, se non ce n'è una (`AP_AccelCal::start`
    /// non fa niente con `_started`). `start` azzera
    /// `_last_position_request_ms`: la prima richiesta parte al primo passo
    /// libero.
    fn open_session(&mut self, now: Instant) {
        if self.running() {
            return;
        }
        self.samples.clear();
        self.snoop = true;
        self.session = Session::Waiting {
            step: 1,
            next_request: now,
            announce: true,
        };
    }

    /// La scheda è ferma nei giroscopi: c'è un comando in corso.
    fn busy(&self) -> bool {
        self.turn.is_some()
    }

    /// L'eco della GCS: accettato solo con la posa chiesta adesso, e allora
    /// comincia il campionamento, al passo dopo di `AP_AccelCal::update`
    /// (`gcs_vehicle_position`). Qualunque eco spegne il modo legacy: niente
    /// più «Place vehicle…».
    fn echo(&mut self, param1: f32, s: &SimState, now: Instant) -> Vec<MavMessage> {
        self.snoop = false;
        let result = match self.session {
            Session::Waiting { step, .. } if param1 == f32::from(step) => {
                let sample = self.hooks().sample;
                self.session = Session::Sampling {
                    step,
                    until: now + ACAL_STEP + sample,
                    next_sample: now + SAMPLE_STEP,
                    sum: gravity(s),
                    count: 1,
                };
                MavResult::MAV_RESULT_ACCEPTED
            }
            _ => MavResult::MAV_RESULT_FAILED,
        };
        self.ack(MavCmd::MAV_CMD_ACCELCAL_VEHICLE_POS, result)
            .into_iter()
            .collect()
    }

    /// Un comando alla fine della sua calibrazione dei giroscopi. I
    /// giroscopi non convergono con il drone in movimento (all'inizio o alla
    /// fine): FAILED, e il livello non arriva al trim (`last_level` resta).
    fn run(&mut self, turn: Turn, s: &mut SimState, now: Instant, out: &mut Vec<MavMessage>) {
        let fails = turn.fails || tumbling(s);
        self.gyros_ok = !fails;
        let result = if fails {
            MavResult::MAV_RESULT_FAILED
        } else {
            match turn.job {
                Job::Gyro => MavResult::MAV_RESULT_ACCEPTED,
                Job::Accel => {
                    self.open_session(now);
                    MavResult::MAV_RESULT_ACCEPTED
                }
                Job::Level => return self.level(s, now, out),
            }
        };
        out.extend(self.ack(MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION, result));
    }

    /// Il livello: il trim dalla gravità simulata, entro 10°
    /// (`AP_InertialSensor::calibrate_trim`, `_calculate_trim`). Riuscito o
    /// no, il prossimo livello aspetta `LEVEL_QUIET`.
    fn level(&mut self, s: &mut SimState, now: Instant, out: &mut Vec<MavMessage>) {
        self.last_level = Some(now);
        let (trim, result) = match trim_within_limit(gravity(s)) {
            Some((roll, pitch)) => {
                set_trim(s, roll, pitch);
                (trim_ok(roll, pitch), MavResult::MAV_RESULT_ACCEPTED)
            }
            None => (
                text(MavSeverity::MAV_SEVERITY_INFO, TRIM_OVER_LIMIT),
                MavResult::MAV_RESULT_FAILED,
            ),
        };
        let ack = self.ack(MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION, result);
        let delay = self.hooks().trim_text_delay;
        match delay {
            None => {
                out.push(trim);
                out.extend(ack);
            }
            Some(d) => {
                out.extend(ack);
                self.texts.push((now + d, trim));
            }
        }
    }

    /// Manda la richiesta con `param1` e ne tiene il passo.
    fn send_request(&mut self, param1: f32, now: Instant, out: &mut Vec<MavMessage>) {
        out.push(request(param1));
        self.last_request = Some(now);
    }

    /// La sessione delle sei pose a `now`: richieste, campionamento, fine.
    fn session(&mut self, s: &mut SimState, now: Instant, out: &mut Vec<MavMessage>) {
        match &mut self.session {
            Session::Off => {}
            Session::Waiting {
                step,
                next_request,
                announce,
            } => {
                if now >= *next_request {
                    let step = *step;
                    if std::mem::take(announce) {
                        let pose =
                            AccelPose::from_param(f32::from(step)).unwrap_or(AccelPose::Level);
                        out.push(text(
                            MavSeverity::MAV_SEVERITY_CRITICAL,
                            &place_vehicle(pose),
                        ));
                    }
                    // Come `AP_AccelCal::update`: il passo riparte dall'invio.
                    *next_request = now + REQUEST_PERIOD;
                    self.send_request(f32::from(step), now, out);
                }
            }
            Session::Sampling {
                step,
                until,
                next_sample,
                sum,
                count,
            } => {
                if now >= *next_sample || now >= *until {
                    let g = gravity(s);
                    for (acc, v) in sum.iter_mut().zip(g) {
                        *acc += v;
                    }
                    *count += 1;
                    *next_sample = fixed_step(*next_sample, SAMPLE_STEP, now);
                }
                if now >= *until {
                    let n = f64::from(*count);
                    let mean = sum.map(|v| v / n);
                    let step = *step;
                    self.sampled(step, mean, s, now, out);
                }
            }
            Session::Ended { param, next_repeat } => {
                if now >= *next_repeat {
                    let param = *param;
                    *next_repeat = now + REQUEST_PERIOD;
                    self.send_request(param, now, out);
                }
            }
        }
    }

    /// Il campione della posa `step` è pronto: troppo vicino a uno già preso
    /// fa fallire la sessione, altrimenti si passa alla posa dopo o alla
    /// fine. La richiesta dopo tiene il passo delle richieste; il testo
    /// «Place vehicle…» la accompagna solo in modo legacy (senza eco).
    fn sampled(
        &mut self,
        step: u8,
        mean: V3,
        s: &mut SimState,
        now: Instant,
        out: &mut Vec<MavMessage>,
    ) {
        let close = self.samples.iter().any(|p| too_close(*p, mean));
        if close {
            self.end(false, s, now, out);
            return;
        }
        self.samples.push(mean);
        if step < STEPS {
            self.session = Session::Waiting {
                step: step + 1,
                next_request: self.cadence(now),
                announce: self.snoop,
            };
            self.session(s, now, out);
        } else {
            let forced = std::mem::take(&mut self.hooks().fail_next);
            self.end(!forced, s, now, out);
        }
    }

    /// La fine della sessione, ai passi di `AP_AccelCal::update`:
    /// - riuscita: al passo in cui il campione è pronto il salvataggio (con
    ///   il suo testo del trim), al passo dopo «Calibration successful»
    ///   (`success`), e 16777215 non prima di un altro passo;
    /// - fallita: «Calibration FAILED» e quello che fa `_acal_event_failure`
    ///   (`fail_in_ram`) subito, e 16777216 non prima del passo dopo.
    ///
    /// Poi la fine si ripete al passo delle richieste. Le sei pose non toccano
    /// l'attesa del livello (`last_level`).
    fn end(&mut self, ok: bool, s: &mut SimState, now: Instant, out: &mut Vec<MavMessage>) {
        let (param, first_repeat) = if ok {
            out.extend(save_calibration(s, self.samples.first().copied()));
            self.stored = None;
            self.texts.push((
                now + ACAL_STEP,
                text(MavSeverity::MAV_SEVERITY_CRITICAL, CALIBRATION_SUCCESSFUL),
            ));
            (SUCCESS, now + ACAL_STEP * 2)
        } else {
            // Sul filo gli annunci partono subito (`send_to_active_channels`),
            // il testo dalla coda al giro dopo (`fail` chiama prima `_printf`,
            // ma il testo aspetta `update_send`).
            self.fail_in_ram(s, out);
            out.push(text(MavSeverity::MAV_SEVERITY_CRITICAL, CALIBRATION_FAILED));
            (FAILED, now + ACAL_STEP)
        };
        self.session = Session::Ended {
            param,
            next_repeat: self.cadence(now).max(first_repeat),
        };
    }

    /// `AP_InertialSensor::_acal_event_failure`: offset a 0 e scale a 1 in
    /// RAM con `set_and_notify` (il PARAM_VALUE parte, il valore non si
    /// salva). Con gli offset a zero `accel_calibrated_ok_all` è falso: fino
    /// al riavvio torna «3D Accel calibration needed», che in `ins_checks`
    /// viene prima di «requires reboot». Al riavvio tornano i valori salvati
    /// (`reboot`). `INS_ACCn_CALTEMP` non cambia.
    fn fail_in_ram(&mut self, s: &mut SimState, out: &mut Vec<MavMessage>) {
        if self.stored.is_none() {
            self.stored = Some(
                OFFSETS_AND_SCALES
                    .iter()
                    .filter_map(|name| {
                        let value = s.params.iter().find(|(n, _)| n == name)?.1;
                        Some(((*name).to_string(), value))
                    })
                    .collect(),
            );
            self.needed_before_failure = s.prearm.contains(&ACCEL_NEEDED);
        }
        let count = s.params.len() as u16;
        for name in OFFSETS_AND_SCALES {
            let value = if name.contains("SCAL") { 1.0 } else { 0.0 };
            if s.params.iter().any(|(n, _)| n == name) {
                set_param(&mut s.params, name, value);
                out.push(notify(name, value, count));
            }
        }
        s.prearm.retain(|t| *t != ACCEL_REBOOT);
        if !s.prearm.contains(&ACCEL_NEEDED) {
            s.prearm.insert(0, ACCEL_NEEDED);
        }
    }
}

impl Responder for AccelResponder {
    fn handle(
        &mut self,
        m: &MavMessage,
        s: &mut SimState,
        now: Instant,
    ) -> Option<Vec<MavMessage>> {
        let MavMessage::COMMAND_LONG(c) = m else {
            return None;
        };
        match c.command {
            MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION => {
                // L'ordine dei controlli di ArduCopter: giroscopi, poi
                // accelerometri e livello. Le altre calibrazioni non sono di
                // questo risponditore.
                let job = if c.param1 == 1.0 {
                    Job::Gyro
                } else if c.param5 == 1.0 {
                    Job::Accel
                } else if c.param5 == 2.0 {
                    Job::Level
                } else {
                    return None;
                };
                Some(self.command(job, s, now))
            }
            MavCmd::MAV_CMD_ACCELCAL_VEHICLE_POS => Some(self.echo(c.param1, s, now)),
            _ => None,
        }
    }

    fn due(&mut self, s: &mut SimState, now: Instant) -> Vec<MavMessage> {
        let mut out = Vec::new();
        if self.busy() {
            self.initialising(s.t, now);
        }
        self.finish_turn(s, now, &mut out);
        let (due, later): (Vec<_>, Vec<_>) = self.texts.drain(..).partition(|(at, _)| now >= *at);
        self.texts = later;
        out.extend(due.into_iter().map(|(_, m)| m));
        // Ferma nei giroscopi, la scheda non chiede e non campiona; armata
        // nemmeno (`AP_Vehicle::accel_cal_update` non gira).
        if !self.busy() && !s.soft_armed() {
            self.session(s, now, &mut out);
        }
        out
    }

    fn next_due(&self) -> Option<Instant> {
        let session = match self.session {
            _ if self.busy() => None,
            Session::Off => None,
            Session::Waiting { next_request, .. } => Some(next_request),
            Session::Sampling {
                until, next_sample, ..
            } => Some(until.min(next_sample)),
            Session::Ended { next_repeat, .. } => Some(next_repeat),
        };
        self.turn
            .map(|t| t.end)
            .into_iter()
            .chain(self.texts.iter().map(|(at, _)| *at))
            .chain(session)
            .chain(self.next_initialising())
            .min()
    }

    fn holds_the_loop(&self) -> bool {
        self.busy()
    }

    fn heartbeat_muted_until(&self, now: Instant) -> Option<Instant> {
        self.trim_window_end(now)
    }

    /// Al riavvio tornano i valori salvati (anche quelli che una sessione
    /// fallita aveva messo a 0 e 1 in RAM) e i PreArm che ne vengono; la
    /// scheda accesa calibra i giroscopi fermi.
    fn reboot(&mut self, s: &mut SimState) {
        if let Some(stored) = self.stored.take() {
            for (name, value) in stored {
                set_param(&mut s.params, &name, value);
            }
            if !self.needed_before_failure {
                s.prearm.retain(|t| *t != ACCEL_NEEDED);
            }
        }
        self.gyros_ok = true;
        self.turn = None;
        self.texts.clear();
        self.session = Session::Off;
        self.samples.clear();
        self.last_request = None;
        self.snoop = true;
        // Dopo l'accensione l'attesa del livello la dà l'orologio della
        // scheda (`level_refused`).
        self.last_level = None;
        // `last_5s` riparte da 0 all'accensione.
        self.last_initialising = None;
    }
}

/// La gravità che misura la scheda adesso, in mG (forza specifica, z in
/// basso), dal movimento simulato.
fn gravity(s: &SimState) -> V3 {
    pose_at(&s.motion, s.t).accel_mg()
}

/// Due campioni troppo vicini (`AccelCalibrator::accept_sample`): la corda
/// fra i due vettori, in mG, sotto `2·g·sin(θ/2)` con θ = 45° per sei
/// campioni (`_min_sample_dist`, 7,506 m/s², circa 765 mG). È la corda e non
/// l'angolo: due campioni di modulo diverso (uno sbavato dal movimento)
/// possono essere più lontani di 45° e troppo vicini lo stesso.
fn too_close(a: V3, b: V3) -> bool {
    let min_mg = 2.0 * 1000.0 * (MIN_SEPARATION_DEG.to_radians() / 2.0).sin();
    let chord = a
        .iter()
        .zip(b)
        .map(|(x, y)| (x - y) * (x - y))
        .sum::<f64>()
        .sqrt();
    chord < min_mg
}

/// Il drone si muove: i giroscopi non convergono.
fn tumbling(s: &SimState) -> bool {
    matches!(s.motion, SimMotion::Tumble { .. })
}

/// L'annuncio di un parametro cambiato (`AP_Param::notify`): PARAM_VALUE con
/// l'indice 65535. Offset e scale sono `float`.
pub(super) fn notify(name: &str, value: f32, count: u16) -> MavMessage {
    MavMessage::PARAM_VALUE(PARAM_VALUE_DATA {
        param_value: value,
        param_count: count,
        param_index: u16::MAX,
        param_id: CharArray::from(name),
        param_type: MavParamType::MAV_PARAM_TYPE_REAL32,
    })
}

/// Il trim (rollio, beccheggio, in gradi) dalla gravità `g`, se sta entro
/// `MAX_TRIM_DEG`.
fn trim_within_limit(g: V3) -> Option<(f64, f64)> {
    let (roll, pitch) = trim_preview_deg(g);
    (roll.abs() <= MAX_TRIM_DEG && pitch.abs() <= MAX_TRIM_DEG).then_some((roll, pitch))
}

/// Scrive `AHRS_TRIM_X/Y` (radianti) da rollio e beccheggio in gradi.
fn set_trim(s: &mut SimState, roll_deg: f64, pitch_deg: f64) {
    set_param(&mut s.params, "AHRS_TRIM_X", roll_deg.to_radians() as f32);
    set_param(&mut s.params, "AHRS_TRIM_Y", pitch_deg.to_radians() as f32);
}

/// Il testo del trim riuscito (`_calculate_trim`): gradi con due decimali,
/// campi separati da uno spazio, l'imbardata sempre 0 qui.
fn trim_ok(roll_deg: f64, pitch_deg: f64) -> MavMessage {
    text(
        MavSeverity::MAV_SEVERITY_INFO,
        &format!("Trim OK: roll={roll_deg:.2} pitch={pitch_deg:.2} yaw=0.00"),
    )
}

/// I parametri e il testo di rifiuto all'armo dopo una calibrazione
/// riuscita (`AP_InertialSensor::_acal_save_calibrations`); torna il testo
/// del trim, se c'è. Con `INS_TRIM_OPTION` = 1 (il default del firmware,
/// anche senza il parametro) il trim viene dalla posa in piano `level`, con
/// «Trim OK: …»; oltre 10° il trim va a zero, con «trim over maximum of 10
/// degrees» (il firmware azzera il trim prima di calcolarlo e lo applica
/// comunque). Con 0 resta com'è. Il valore 2 non è emulato: con 2, e con ogni
/// altro valore, il trim resta com'è e non c'è testo.
fn save_calibration(s: &mut SimState, level: Option<V3>) -> Option<MavMessage> {
    for (name, value) in CALIBRATION {
        set_param(&mut s.params, name, value);
    }
    let option = s
        .params
        .iter()
        .find(|(n, _)| n == "INS_TRIM_OPTION")
        .map_or(1.0, |(_, v)| *v);
    let trim = if option == 1.0 {
        level.map(|g| match trim_within_limit(g) {
            Some((roll, pitch)) => {
                set_trim(s, roll, pitch);
                trim_ok(roll, pitch)
            }
            None => {
                set_trim(s, 0.0, 0.0);
                text(MavSeverity::MAV_SEVERITY_INFO, TRIM_OVER_LIMIT)
            }
        })
    } else {
        None
    };
    match s.prearm.iter().position(|t| *t == ACCEL_NEEDED) {
        Some(i) => s.prearm[i] = ACCEL_REBOOT,
        None if !s.prearm.contains(&ACCEL_REBOOT) => s.prearm.insert(0, ACCEL_REBOOT),
        None => {}
    }
    trim
}

/// La richiesta della scheda: `MAV_CMD_ACCELCAL_VEHICLE_POS` con `param1`, a
/// sistema e componente 0 e `confirmation` 0, come
/// `GCS_MAVLINK::send_accelcal_vehicle_position`.
fn request(param1: f32) -> MavMessage {
    MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
        command: MavCmd::MAV_CMD_ACCELCAL_VEHICLE_POS,
        param1,
        ..COMMAND_LONG_DATA::DEFAULT
    })
}

pub(super) fn text(severity: MavSeverity, s: &str) -> MavMessage {
    MavMessage::STATUSTEXT(STATUSTEXT_DATA {
        severity,
        text: CharArray::from(s),
        ..STATUSTEXT_DATA::DEFAULT
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::calc::accel_check::AccelPrearm;
    use crate::calib::firmware::prearm;

    // Il risponditore con istanti virtuali: nessun thread, nessun orologio
    // vero, lo stesso risultato con qualunque carico.

    fn ms(n: u64) -> Duration {
        Duration::from_millis(n)
    }

    /// Da quanto è accesa la scheda all'istante 0 dei test, in secondi: oltre
    /// i 5 s in cui il firmware rifiuta il livello dopo l'accensione.
    const UP: f64 = 60.0;

    fn command(command: MavCmd, params: [f32; 7]) -> MavMessage {
        let [param1, param2, param3, param4, param5, param6, param7] = params;
        MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
            param1,
            param2,
            param3,
            param4,
            param5,
            param6,
            param7,
            command,
            ..COMMAND_LONG_DATA::DEFAULT
        })
    }

    fn preflight(params: [f32; 7]) -> MavMessage {
        command(MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION, params)
    }

    fn start_accel() -> MavMessage {
        preflight([0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0])
    }

    fn start_level() -> MavMessage {
        preflight([0.0, 0.0, 0.0, 0.0, 2.0, 0.0, 0.0])
    }

    fn start_gyro() -> MavMessage {
        preflight([1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    }

    fn echo(param1: f32) -> MavMessage {
        command(
            MavCmd::MAV_CMD_ACCELCAL_VEHICLE_POS,
            [param1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        )
    }

    /// Una scheda finta in piano, accesa da `UP` secondi, con i tempi di
    /// default (giroscopi 2 s, campionamento 0,5 s), i parametri delle
    /// calibrazioni e `INS_TRIM_OPTION` 1.
    fn board() -> (AccelResponder, SimState, Instant) {
        let params = CALIBRATION
            .iter()
            .map(|(n, _)| (n.to_string(), 0.0))
            .chain(["AHRS_TRIM_X", "AHRS_TRIM_Y", "INS_TRIM_OPTION"].map(|n| (n.to_string(), 0.0)))
            .collect();
        let mut s = SimState::new(params);
        set_param(&mut s.params, "INS_TRIM_OPTION", 1.0);
        s.motion = SimMotion::pose(AccelPose::Level);
        s.t = UP;
        let hooks = Arc::new(Mutex::new(CalHooks::default()));
        (AccelResponder::new(hooks), s, Instant::now())
    }

    /// L'orologio della scheda a `at` ms dall'istante 0 dei test.
    fn clock(s: &mut SimState, at: u64) {
        s.t = UP + at as f64 / 1000.0;
    }

    /// Quello che il risponditore manda, con un giro ogni 10 ms da `from`
    /// incluso a `to` escluso (ms da `t0`), con l'istante.
    fn run(
        r: &mut AccelResponder,
        s: &mut SimState,
        t0: Instant,
        from: u64,
        to: u64,
    ) -> Vec<(u64, MavMessage)> {
        let mut out = Vec::new();
        for at in (from..to).step_by(10) {
            clock(s, at);
            out.extend(r.due(s, t0 + ms(at)).into_iter().map(|m| (at, m)));
        }
        out
    }

    fn handle(
        r: &mut AccelResponder,
        s: &mut SimState,
        t0: Instant,
        at: u64,
        m: &MavMessage,
    ) -> Vec<MavMessage> {
        clock(s, at);
        r.handle(m, s, t0 + ms(at))
            .expect("messaggio del risponditore")
    }

    /// Gli istanti delle richieste con `param1`.
    fn requests(sent: &[(u64, MavMessage)], param1: f32) -> Vec<u64> {
        sent.iter()
            .filter(|(_, m)| matches!(m, MavMessage::COMMAND_LONG(c) if c.param1 == param1))
            .map(|(at, _)| *at)
            .collect()
    }

    fn acks(sent: &[(u64, MavMessage)]) -> Vec<(u64, MavResult)> {
        sent.iter()
            .filter_map(|(at, m)| match m {
                MavMessage::COMMAND_ACK(a) => Some((*at, a.result)),
                _ => None,
            })
            .collect()
    }

    fn text_of(m: &MavMessage) -> Option<String> {
        match m {
            MavMessage::STATUSTEXT(t) => {
                let len = t.text.iter().position(|&b| b == 0).unwrap_or(t.text.len());
                Some(String::from_utf8_lossy(&t.text[..len]).into_owned())
            }
            _ => None,
        }
    }

    /// Tutti i testi, con l'istante.
    fn all_texts(sent: &[(u64, MavMessage)]) -> Vec<(u64, String)> {
        sent.iter()
            .filter_map(|(at, m)| text_of(m).map(|t| (*at, t)))
            .collect()
    }

    /// I testi della calibrazione, senza «Initialising ArduPilot» della
    /// callback del ritardo (lo prova `the_board_says_initialising_…`).
    fn texts(sent: &[(u64, MavMessage)]) -> Vec<(u64, String)> {
        all_texts(sent)
            .into_iter()
            .filter(|(_, t)| t != INITIALISING)
            .collect()
    }

    /// Fra le risposte non c'è un ACK: il comando calibra i giroscopi e
    /// risponde alla fine (intanto può partire «Initialising ArduPilot»).
    fn no_ack(replies: &[MavMessage]) -> bool {
        !replies
            .iter()
            .any(|m| matches!(m, MavMessage::COMMAND_ACK(_)))
    }

    /// Il risultato dell'unico ACK fra le risposte.
    fn result(replies: &[MavMessage]) -> Option<MavResult> {
        let acks: Vec<MavResult> = replies
            .iter()
            .filter_map(|m| match m {
                MavMessage::COMMAND_ACK(a) => Some(a.result),
                _ => None,
            })
            .collect();
        match acks[..] {
            [r] => Some(r),
            _ => None,
        }
    }

    const ACCEPTED: MavResult = MavResult::MAV_RESULT_ACCEPTED;
    const REFUSED: MavResult = MavResult::MAV_RESULT_FAILED;
    const LATER: MavResult = MavResult::MAV_RESULT_TEMPORARILY_REJECTED;
    const PLACE_LEVEL: &str = "Place vehicle level and press any key.";

    fn param(s: &SimState, name: &str) -> Option<f32> {
        s.params.iter().find(|(n, _)| n == name).map(|p| p.1)
    }

    /// Le sei pose dall'avvio, con l'eco subito dopo la prima richiesta di
    /// ognuna e il drone nell'assetto dato da `motion` per quella posa: la
    /// richiesta dopo arriva 1,1 s dopo la prima (il campionamento, 100 ms
    /// più 500, finisce prima). Torna quello che il risponditore ha mandato e
    /// l'istante (ms) dell'ultimo eco.
    fn six_poses(
        r: &mut AccelResponder,
        s: &mut SimState,
        t0: Instant,
        motion: impl Fn(AccelPose) -> SimMotion,
    ) -> (Vec<(u64, MavMessage)>, u64) {
        handle(r, s, t0, 0, &start_accel());
        let mut sent = run(r, s, t0, 0, 2010);
        let mut at = 2000;
        for pose in AccelPose::ALL {
            assert_eq!(requests(&sent, pose.param()).first(), Some(&at), "{pose:?}");
            s.motion = motion(pose);
            assert_eq!(
                result(&handle(r, s, t0, at, &echo(pose.param()))),
                Some(ACCEPTED)
            );
            sent.extend(run(r, s, t0, at + 10, at + 1110));
            at += 1100;
        }
        (sent, at - 1100)
    }

    /// Il finto di fabbrica del simulatore è già calibrato: nessun «needed»,
    /// e rifare la calibrazione riscrive gli stessi numeri e chiede il riavvio.
    #[test]
    fn the_factory_board_is_calibrated_and_can_be_calibrated_again() {
        let (mut r, _, t0) = board();
        let mut s = SimState::new(crate::sim::simulator_params());
        s.motion = SimMotion::pose(AccelPose::Level);
        s.t = UP;
        assert!(!s.prearm.contains(&ACCEL_NEEDED));
        let before = s.params.clone();
        let (sent, _) = six_poses(&mut r, &mut s, t0, SimMotion::pose);
        assert!(!requests(&sent, SUCCESS).is_empty());
        assert_eq!(s.params, before);
        assert_eq!(s.prearm[0], ACCEL_REBOOT);
        assert!(!s.prearm.contains(&ACCEL_NEEDED));
    }

    #[test]
    fn the_prearm_texts_are_those_of_the_firmware() {
        assert_eq!(
            ACCEL_NEEDED,
            prearm(AccelPrearm::CalibrationNeeded.firmware_text())
        );
        assert_eq!(
            ACCEL_REBOOT,
            prearm(AccelPrearm::RequiresReboot.firmware_text())
        );
    }

    #[test]
    fn start_acks_after_the_gyros_then_asks_every_1_1_s() {
        let (mut r, mut s, t0) = board();
        assert!(no_ack(&handle(&mut r, &mut s, t0, 0, &start_accel())));
        assert_eq!(r.turn.map(|t| t.end), Some(t0 + ms(2000)));
        let sent = run(&mut r, &mut s, t0, 0, 4500);
        assert_eq!(acks(&sent), [(2000, ACCEPTED)]);
        // Più di 1 s dall'ultima, a passi di 100 ms: mai più spesso di 1,1 s.
        assert_eq!(requests(&sent, 1.0), [2000, 3100, 4200]);
        // Il testo solo alla prima richiesta, subito prima di lei.
        assert_eq!(texts(&sent), [(2000, PLACE_LEVEL.to_string())]);
        let first = sent
            .iter()
            .position(|(_, m)| matches!(m, MavMessage::COMMAND_LONG(_)))
            .expect("prima richiesta");
        assert!(matches!(sent[first - 1].1, MavMessage::STATUSTEXT(_)));
        // Le richieste vanno a sistema e componente 0, `confirmation` 0.
        let MavMessage::COMMAND_LONG(c) = &sent[first].1 else {
            panic!("richiesta")
        };
        assert_eq!(
            (c.target_system, c.target_component, c.confirmation),
            (0, 0, 0)
        );
    }

    #[test]
    fn requests_keep_their_cadence_across_steps() {
        let (mut r, mut s, t0) = board();
        let (sent, last_echo) = six_poses(&mut r, &mut s, t0, SimMotion::pose);
        // Ogni posa chiesta 1,1 s dopo la precedente, anche se il
        // campionamento finisce prima: nessuna richiesta di troppo.
        for (i, pose) in AccelPose::ALL.into_iter().enumerate() {
            assert_eq!(requests(&sent, pose.param()), [2000 + 1100 * i as u64]);
        }
        // Alla fine del campionamento (100 ms più 500) il «Trim OK» delle sei
        // pose (INS_TRIM_OPTION = 1, il salvataggio), un passo dopo il testo
        // della fine (`success`); la fine non prima di un altro passo.
        let end = last_echo + 600;
        let tail: Vec<(u64, String)> = texts(&sent).into_iter().rev().take(2).rev().collect();
        assert_eq!(
            tail,
            [
                (end, "Trim OK: roll=0.00 pitch=0.00 yaw=0.00".to_string()),
                (end + 100, CALIBRATION_SUCCESSFUL.to_string())
            ]
        );
        assert_eq!(requests(&sent, SUCCESS), [last_echo + 1100]);
        let later = run(&mut r, &mut s, t0, last_echo + 1110, last_echo + 4410);
        assert_eq!(
            requests(&later, SUCCESS),
            [last_echo + 2200, last_echo + 3300, last_echo + 4400]
        );
        // Durante il campionamento un secondo eco è rifiutato.
        let (mut r, mut s, t0) = board();
        handle(&mut r, &mut s, t0, 0, &start_accel());
        run(&mut r, &mut s, t0, 0, 2010);
        handle(&mut r, &mut s, t0, 2010, &echo(1.0));
        assert_eq!(
            result(&handle(&mut r, &mut s, t0, 2100, &echo(1.0))),
            Some(REFUSED)
        );
    }

    #[test]
    fn success_writes_the_calibration_and_the_trim_of_the_level_pose() {
        let (mut r, mut s, t0) = board();
        let tilted = |pose| match pose {
            AccelPose::Level => SimMotion::Still {
                roll_deg: 1.0,
                pitch_deg: -2.0,
                yaw_deg: 0.0,
            },
            other => SimMotion::pose(other),
        };
        let (sent, _) = six_poses(&mut r, &mut s, t0, tilted);
        assert!(!requests(&sent, SUCCESS).is_empty());
        for (name, want) in CALIBRATION {
            assert_eq!(param(&s, name), Some(want), "{name}");
        }
        let near =
            |got: Option<f32>, deg: f32| got.is_some_and(|v| (v - deg.to_radians()).abs() < 1e-5);
        assert!(
            near(param(&s, "AHRS_TRIM_X"), 1.0),
            "{:?}",
            param(&s, "AHRS_TRIM_X")
        );
        assert!(near(param(&s, "AHRS_TRIM_Y"), -2.0));
        assert!(texts(&sent)
            .iter()
            .any(|(_, t)| t == "Trim OK: roll=1.00 pitch=-2.00 yaw=0.00"));
        assert_eq!(s.prearm[0], ACCEL_REBOOT);
        assert!(!s.prearm.contains(&ACCEL_NEEDED));

        // Con INS_TRIM_OPTION 0, e con un valore diverso da 0 e 1 (il 2 non è
        // emulato), il trim resta quello di prima e non arriva il testo.
        for option in [0.0, 2.0] {
            let (mut r, mut s, t0) = board();
            set_param(&mut s.params, "AHRS_TRIM_X", 0.5);
            set_param(&mut s.params, "INS_TRIM_OPTION", option);
            let (sent, _) = six_poses(&mut r, &mut s, t0, tilted);
            assert_eq!(param(&s, "AHRS_TRIM_X"), Some(0.5), "{option}");
            assert_eq!(param(&s, "INS_ACCOFFS_X"), Some(-0.118), "{option}");
            assert!(
                texts(&sent)
                    .iter()
                    .all(|(_, t)| !t.starts_with("Trim OK") && t != TRIM_OVER_LIMIT),
                "{option}"
            );
        }

        // Senza il parametro vale il default del firmware, 1: il trim si
        // scrive.
        let (mut r, mut s, t0) = board();
        s.params.retain(|(n, _)| n != "INS_TRIM_OPTION");
        six_poses(&mut r, &mut s, t0, tilted);
        assert!(near(param(&s, "AHRS_TRIM_X"), 1.0));
        assert!(near(param(&s, "AHRS_TRIM_Y"), -2.0));
    }

    /// La posa in piano oltre 10°: le sei pose riescono lo stesso, il trim va
    /// a zero (il firmware lo azzera prima di calcolarlo) e arriva il testo
    /// del limite.
    #[test]
    fn a_level_pose_over_ten_degrees_zeroes_the_trim() {
        let (mut r, mut s, t0) = board();
        set_param(&mut s.params, "AHRS_TRIM_X", 0.05);
        let steep = |pose| match pose {
            AccelPose::Level => SimMotion::Still {
                roll_deg: 12.0,
                pitch_deg: 0.0,
                yaw_deg: 0.0,
            },
            other => SimMotion::pose(other),
        };
        let (sent, _) = six_poses(&mut r, &mut s, t0, steep);
        assert!(!requests(&sent, SUCCESS).is_empty());
        assert_eq!(param(&s, "AHRS_TRIM_X"), Some(0.0));
        let all = texts(&sent);
        let over = all.iter().position(|(_, t)| t == TRIM_OVER_LIMIT);
        let ok = all.iter().position(|(_, t)| t == CALIBRATION_SUCCESSFUL);
        assert!(over.is_some() && over < ok, "{all:?}");
    }

    /// Mentre la scheda calibra i giroscopi la callback del ritardo
    /// (`AP_Vehicle::scheduler_delay_callback`, ogni 20 ms dentro i `delay(5)`
    /// di `_init_gyro`) tratta i comandi subito: un livello trova
    /// `calibrating()` vero e risponde TEMPORARILY_REJECTED all'arrivo.
    #[test]
    fn a_level_during_the_gyros_is_refused_at_once() {
        for first in [start_accel(), start_gyro(), start_level()] {
            let (mut r, mut s, t0) = board();
            handle(&mut r, &mut s, t0, 0, &first);
            assert_eq!(
                result(&handle(&mut r, &mut s, t0, 100, &start_level())),
                Some(LATER)
            );
            let sent = run(&mut r, &mut s, t0, 0, 3000);
            assert_eq!(acks(&sent).len(), 1, "{first:?}");
            assert!(r.turn.is_none());
        }
    }

    /// Giroscopi o avvio mentre la scheda calibra (giroscopi in corso o
    /// sessione aperta): `_init_gyro` esce subito (`calibrating()`), e
    /// `calibrate_gyros` dà l'esito della calibrazione di prima. ACCEPTED
    /// subito, senza ricalibrare e senza fermare le richieste.
    #[test]
    fn gyros_and_start_during_a_calibration_are_answered_at_once() {
        // Durante i giroscopi di un avvio.
        let (mut r, mut s, t0) = board();
        handle(&mut r, &mut s, t0, 0, &start_accel());
        assert_eq!(
            result(&handle(&mut r, &mut s, t0, 200, &start_gyro())),
            Some(ACCEPTED)
        );
        assert_eq!(
            result(&handle(&mut r, &mut s, t0, 300, &start_accel())),
            Some(ACCEPTED)
        );
        let sent = run(&mut r, &mut s, t0, 0, 3110);
        assert_eq!(acks(&sent), [(2000, ACCEPTED)]);
        assert_eq!(requests(&sent, 1.0), [2000, 3100]);
        // Un avvio durante i giroscopi di un comando di soli giroscopi apre la
        // sessione subito; le richieste partono quando la scheda si libera.
        let (mut r, mut s, t0) = board();
        handle(&mut r, &mut s, t0, 0, &start_gyro());
        assert_eq!(
            result(&handle(&mut r, &mut s, t0, 500, &start_accel())),
            Some(ACCEPTED)
        );
        let sent = run(&mut r, &mut s, t0, 0, 2010);
        assert_eq!(acks(&sent), [(2000, ACCEPTED)]);
        assert_eq!(requests(&sent, 1.0), [2000]);
    }

    #[test]
    fn a_start_with_a_session_open_is_accepted_at_once() {
        let (mut r, mut s, t0) = board();
        handle(&mut r, &mut s, t0, 0, &start_accel());
        run(&mut r, &mut s, t0, 0, 2010);
        handle(&mut r, &mut s, t0, 2010, &echo(1.0));
        let sampled = run(&mut r, &mut s, t0, 2010, 3110);
        assert_eq!(requests(&sampled, 2.0), [3100]);
        // Alla posa 2 un altro avvio: la sessione è aperta, quindi
        // `calibrating()` è vero e `_init_gyro` esce subito; `start` trova la
        // sessione e la lascia com'è. ACCEPTED subito, il passo continua.
        assert_eq!(
            result(&handle(&mut r, &mut s, t0, 3200, &start_accel())),
            Some(ACCEPTED)
        );
        assert_eq!(
            result(&handle(&mut r, &mut s, t0, 3300, &start_gyro())),
            Some(ACCEPTED)
        );
        assert!(r.turn.is_none());
        let after = run(&mut r, &mut s, t0, 3200, 4310);
        assert!(acks(&after).is_empty());
        assert_eq!(requests(&after, 2.0), [4200]);
        assert!(requests(&after, 1.0).is_empty());
        assert!(texts(&after).is_empty());
    }

    /// Un comando finito ma non ancora visto dal ciclo (il thread del finto
    /// in ritardo) risponde prima del comando nuovo, che parte libero.
    #[test]
    fn a_command_arriving_after_the_previous_end_waits_its_full_time() {
        let (mut r, mut s, t0) = board();
        handle(&mut r, &mut s, t0, 0, &start_gyro());
        let replies = handle(&mut r, &mut s, t0, 3000, &start_gyro());
        assert_eq!(result(&replies), Some(ACCEPTED));
        let sent = run(&mut r, &mut s, t0, 3500, 6000);
        assert_eq!(acks(&sent), [(5000, ACCEPTED)]);
    }

    /// I giroscopi che non convergono (il drone mosso) rinunciano dopo 121
    /// giri da 250 ms almeno, dopo 25 ms: 30,275 s, uguale per il livello
    /// (`_init_gyro`, `calibrate_trim`). Dopo, `calibrate_gyros` è falso:
    /// anche le risposte subito sono FAILED, finché una calibrazione riesce.
    /// Il livello rinuncia insieme ai giroscopi: `calibrate_trim` risponde
    /// FAILED subito dopo `calibrate_gyros`, senza i suoi 500 ms.
    #[test]
    fn a_tumbling_board_fails_the_gyros_after_the_firmware_time() {
        assert_eq!(GYRO_CAL_GIVE_UP, ms(30_275));
        let (mut r, mut s, t0) = board();
        s.motion = SimMotion::Tumble { speed: 1.0 };
        handle(&mut r, &mut s, t0, 0, &start_gyro());
        let sent = run(&mut r, &mut s, t0, 0, 30_300);
        assert_eq!(acks(&sent), [(30_280, REFUSED)]);
        let (mut r, mut s, t0) = board();
        s.motion = SimMotion::Tumble { speed: 1.0 };
        handle(&mut r, &mut s, t0, 0, &start_level());
        let sent = run(&mut r, &mut s, t0, 0, 30_800);
        assert_eq!(acks(&sent), [(30_280, REFUSED)]);
        // I giroscopi falliti non scrivono l'attesa del livello.
        assert!(r.last_level.is_none());
        // Un avvio durante i giroscopi falliti dopo: FAILED subito.
        handle(&mut r, &mut s, t0, 31_000, &start_gyro());
        assert_eq!(
            result(&handle(&mut r, &mut s, t0, 31_100, &start_accel())),
            Some(REFUSED)
        );
        // Il gancio accorcia la rinuncia, per i test con l'orologio vero.
        let (mut r, mut s, t0) = board();
        r.hooks().gyro_fail = ms(300);
        s.motion = SimMotion::Tumble { speed: 1.0 };
        handle(&mut r, &mut s, t0, 0, &start_accel());
        let sent = run(&mut r, &mut s, t0, 0, 400);
        assert_eq!(acks(&sent), [(300, REFUSED)]);
    }

    /// Durante i giroscopi la callback del ritardo accoda «Initialising
    /// ArduPilot» (INFO) quando dall'ultimo sono passati più di 5 s, e lo
    /// manda: il primo subito (la scheda è accesa da più di 5 s), poi ogni
    /// 5 s; in una rinuncia di 30,275 s sono sette. Finiti i giroscopi non ne
    /// partono più; dopo l'accensione il primo aspetta che l'orologio della
    /// scheda passi i 5 s.
    #[test]
    fn the_board_says_initialising_every_5_s_during_the_gyros() {
        let (mut r, mut s, t0) = board();
        s.motion = SimMotion::Tumble { speed: 1.0 };
        // Accodato alla prima chiamata della callback, parte al suo
        // `update_send` dopo, più di 20 ms dopo: mai nella risposta al comando.
        let first = handle(&mut r, &mut s, t0, 0, &start_gyro());
        assert!(first.iter().filter_map(text_of).next().is_none());
        let sent = run(&mut r, &mut s, t0, 0, 40_000);
        let said: Vec<u64> = all_texts(&sent)
            .into_iter()
            .filter(|(_, t)| t == INITIALISING)
            .map(|(at, _)| at)
            .collect();
        assert_eq!(said, [30, 5040, 10_050, 15_060, 20_070, 25_080, 30_090]);
        let severity = sent.iter().find_map(|(_, m)| match m {
            MavMessage::STATUSTEXT(t) => Some(t.severity),
            _ => None,
        });
        assert_eq!(severity, Some(MavSeverity::MAV_SEVERITY_INFO));
        // Il prossimo comando ricomincia: più di 5 s dall'ultimo, quindi
        // subito.
        s.motion = SimMotion::pose(AccelPose::Level);
        handle(&mut r, &mut s, t0, 40_000, &start_gyro());
        let again = run(&mut r, &mut s, t0, 40_000, 40_100);
        assert_eq!(all_texts(&again), [(40_030, INITIALISING.to_string())]);
        // Appena accesa la scheda non lo manda finché il suo orologio non
        // passa i 5 s.
        let (mut r, mut s, t0) = board();
        r.reboot(&mut s);
        s.t = 1.0;
        r.handle(&start_gyro(), &mut s, t0);
        let out = r.due(&mut s, t0 + ms(100));
        assert!(out.iter().filter_map(text_of).next().is_none());
    }

    /// Nella finestra del trim del livello (gli ultimi 500 ms, dopo giroscopi
    /// riusciti) la scheda usa `delay(3)`, sotto la soglia della callback: non
    /// manda nemmeno l'heartbeat. Il finto lo dice al ciclo
    /// (`heartbeat_muted_until`); nei giroscopi, nei giroscopi falliti e negli
    /// altri comandi l'heartbeat continua.
    #[test]
    fn the_heartbeat_stops_in_the_trim_window_of_the_level() {
        let (mut r, mut s, t0) = board();
        handle(&mut r, &mut s, t0, 0, &start_level());
        assert_eq!(r.heartbeat_muted_until(t0 + ms(1999)), None);
        assert_eq!(r.heartbeat_muted_until(t0 + ms(2000)), Some(t0 + ms(2500)));
        assert_eq!(r.heartbeat_muted_until(t0 + ms(2499)), Some(t0 + ms(2500)));
        assert_eq!(r.heartbeat_muted_until(t0 + ms(2500)), None);
        for first in [start_gyro(), start_accel()] {
            let (mut r, mut s, t0) = board();
            handle(&mut r, &mut s, t0, 0, &first);
            assert_eq!(r.heartbeat_muted_until(t0 + ms(1990)), None);
        }
        let (mut r, mut s, t0) = board();
        s.motion = SimMotion::Tumble { speed: 1.0 };
        handle(&mut r, &mut s, t0, 0, &start_level());
        assert_eq!(r.heartbeat_muted_until(t0 + ms(30_000)), None);
    }

    /// Durante i giroscopi il ciclo della scheda è fermo dentro il gestore:
    /// la callback manda heartbeat, parametri, AUTOPILOT_VERSION e i testi,
    /// non la telemetria
    /// (`should_send_message_in_delay_callback`). Il finto lo dice al ciclo.
    #[test]
    fn the_board_loop_is_held_during_the_gyros() {
        let (mut r, mut s, t0) = board();
        assert!(!r.holds_the_loop());
        handle(&mut r, &mut s, t0, 0, &start_accel());
        assert!(r.holds_the_loop());
        run(&mut r, &mut s, t0, 0, 2010);
        assert!(!r.holds_the_loop());
    }

    /// La sessione fallita fa quello che fa `_acal_event_failure`: offset a 0
    /// e scale a 1 in RAM, annunciati con PARAM_VALUE, senza salvarli; con gli
    /// offset a zero torna «3D Accel calibration needed». Al riavvio tornano i
    /// valori salvati e i PreArm di prima.
    #[test]
    fn a_failed_session_zeroes_the_offsets_until_the_reboot() {
        let (mut r, mut s, t0) = board();
        // La riuscita di prima: valori salvati e «requires reboot».
        six_poses(&mut r, &mut s, t0, SimMotion::pose);
        assert!(s.prearm.contains(&ACCEL_REBOOT));
        // Poi una sessione fallita (due pose uguali).
        let at = 20_000;
        handle(&mut r, &mut s, t0, at, &start_accel());
        run(&mut r, &mut s, t0, at, at + 2010);
        handle(&mut r, &mut s, t0, at + 2000, &echo(1.0));
        run(&mut r, &mut s, t0, at + 2010, at + 3110);
        handle(&mut r, &mut s, t0, at + 3100, &echo(2.0));
        let sent = run(&mut r, &mut s, t0, at + 3110, at + 4300);
        // Sul filo prima gli annunci (partono subito), poi il testo della
        // fine (dalla coda dei testi), anche se `fail` chiama prima `_printf`.
        let failed = sent
            .iter()
            .position(|(_, m)| text_of(m).as_deref() == Some(CALIBRATION_FAILED))
            .expect("testo della fine");
        let first_value = sent
            .iter()
            .position(|(_, m)| matches!(m, MavMessage::PARAM_VALUE(_)))
            .expect("annunci");
        let announced: Vec<(String, f32)> = sent
            .iter()
            .filter_map(|(_, m)| match m {
                MavMessage::PARAM_VALUE(v) => Some((
                    v.param_id.to_str().unwrap_or("?").to_string(),
                    v.param_value,
                )),
                _ => None,
            })
            .collect();
        assert_eq!(announced.len(), 12, "{announced:?}");
        for (name, value) in &announced {
            let want = if name.contains("SCAL") { 1.0 } else { 0.0 };
            assert_eq!(*value, want, "{name}");
            assert_eq!(param(&s, name), Some(want), "{name}");
        }
        assert!(first_value < failed);
        assert_eq!(param(&s, "INS_ACC1_CALTEMP"), Some(38.62));
        assert!(s.prearm.contains(&ACCEL_NEEDED) && !s.prearm.contains(&ACCEL_REBOOT));
        // Il riavvio riporta i valori salvati (quelli della riuscita).
        r.reboot(&mut s);
        for (name, want) in CALIBRATION {
            assert_eq!(param(&s, name), Some(want), "{name}");
        }
        assert!(!s.prearm.contains(&ACCEL_NEEDED), "{:?}", s.prearm);

        // Senza una riuscita prima: i valori di fabbrica tornano, e il PreArm
        // della calibrazione che mancava resta.
        let (mut r, mut s, t0) = board();
        set_param(&mut s.params, "INS_ACCSCAL_X", 0.0);
        s.prearm = vec![ACCEL_NEEDED];
        handle(&mut r, &mut s, t0, 0, &start_accel());
        run(&mut r, &mut s, t0, 0, 2010);
        handle(&mut r, &mut s, t0, 2000, &echo(1.0));
        run(&mut r, &mut s, t0, 2010, 3110);
        handle(&mut r, &mut s, t0, 3100, &echo(2.0));
        run(&mut r, &mut s, t0, 3110, 4300);
        assert_eq!(param(&s, "INS_ACCSCAL_X"), Some(1.0));
        assert_eq!(s.prearm, [ACCEL_NEEDED]);
        r.reboot(&mut s);
        assert_eq!(param(&s, "INS_ACCSCAL_X"), Some(0.0));
        assert_eq!(s.prearm, [ACCEL_NEEDED]);
    }

    /// La fine non esce prima della scheda: riuscita, salvataggio al passo in
    /// cui il campione è pronto, «Calibration successful» al passo dopo e
    /// 16777215 non prima di un altro passo; fallita, testo subito e
    /// 16777216 non prima del passo dopo.
    #[test]
    fn the_end_comes_steps_after_the_last_sample() {
        let (mut r, mut s, t0) = board();
        handle(&mut r, &mut s, t0, 0, &start_accel());
        run(&mut r, &mut s, t0, 0, 2010);
        handle(&mut r, &mut s, t0, 2000, &echo(1.0));
        run(&mut r, &mut s, t0, 2010, 3110);
        // L'eco della posa 2 subito dopo la richiesta, a 3100: il campione è
        // pronto a 3700; la cadenza permetterebbe la fine solo da 4200, ma un
        // eco tardivo la porta al passo: con l'eco a 4000 il campione è a 4600
        // e la fine a 4700 almeno.
        handle(&mut r, &mut s, t0, 4000, &echo(2.0));
        let sent = run(&mut r, &mut s, t0, 4010, 5000);
        assert_eq!(texts(&sent), [(4600, CALIBRATION_FAILED.to_string())]);
        assert_eq!(requests(&sent, FAILED), [4700]);
    }

    /// La separazione si giudica sulla corda, come `accept_sample`
    /// (`(other - sample).length() < _min_sample_dist`, 2·g·sin(22,5°)):
    /// due campioni a 46° di modulo 0,9 g e 1 g sono troppo vicini.
    #[test]
    fn close_samples_are_judged_by_their_chord() {
        let a = [0.0, 0.0, -1000.0];
        let deg = 46f64.to_radians();
        let b = [0.0, 900.0 * deg.sin(), -900.0 * deg.cos()];
        assert!(too_close(a, b));
        let c = [0.0, 1000.0 * deg.sin(), -1000.0 * deg.cos()];
        assert!(!too_close(a, c));
        assert!(too_close(a, a));
    }

    #[test]
    fn a_crooked_pose_ends_in_the_numbers_not_in_a_failure() {
        let (mut r, mut s, t0) = board();
        // Il fianco sinistro a 50° invece che a 90°: lontano 50° dal piano,
        // e la scheda, che non controlla la posa, finisce con la riuscita.
        let crooked = |pose| match pose {
            AccelPose::LeftDown => SimMotion::Still {
                roll_deg: -50.0,
                pitch_deg: 0.0,
                yaw_deg: 0.0,
            },
            other => SimMotion::pose(other),
        };
        let (sent, _) = six_poses(&mut r, &mut s, t0, crooked);
        assert!(!requests(&sent, SUCCESS).is_empty());
        assert!(requests(&sent, FAILED).is_empty());
    }

    #[test]
    fn moving_during_the_sample_smears_it() {
        let (mut r, mut s, t0) = board();
        handle(&mut r, &mut s, t0, 0, &start_accel());
        run(&mut r, &mut s, t0, 0, 2010);
        handle(&mut r, &mut s, t0, 2010, &echo(1.0));
        run(&mut r, &mut s, t0, 2010, 2310);
        // A metà campionamento il drone va sul fianco sinistro.
        s.motion = SimMotion::pose(AccelPose::LeftDown);
        run(&mut r, &mut s, t0, 2310, 2620);
        let [x, y, z] = r.samples[0];
        assert!(
            x.abs() < 1e-6 && y > 300.0 && z < -300.0,
            "{:?}",
            r.samples[0]
        );
    }

    #[test]
    fn level_waits_for_the_gyros_and_5_s_after_another_level() {
        let (mut r, mut s, t0) = board();
        // Il livello comincia dai giroscopi: 2 s, poi 100 ms di attesa e
        // 400 ms di media. L'ACK prima, poi il testo (dalla coda della scheda).
        assert!(no_ack(&handle(&mut r, &mut s, t0, 0, &start_level())));
        let sent = run(&mut r, &mut s, t0, 0, 2510);
        assert_eq!(acks(&sent), [(2500, ACCEPTED)]);
        assert_eq!(
            texts(&sent),
            [(2500, "Trim OK: roll=0.00 pitch=0.00 yaw=0.00".to_string())]
        );
        let ack = sent
            .iter()
            .position(|(_, m)| matches!(m, MavMessage::COMMAND_ACK(_)));
        let trim = sent
            .iter()
            .position(|(_, m)| text_of(m).is_some_and(|t| t.starts_with("Trim OK")));
        assert!(ack < trim);
        // Entro 5 s dalla fine del livello di prima il rifiuto è subito.
        assert_eq!(
            result(&handle(&mut r, &mut s, t0, 7490, &start_level())),
            Some(LATER)
        );
        assert!(no_ack(&handle(&mut r, &mut s, t0, 7500, &start_level())));
        let sent = run(&mut r, &mut s, t0, 7500, 10_010);
        assert_eq!(acks(&sent), [(10_000, ACCEPTED)]);
    }

    /// I primi 5 s dopo l'accensione il livello è rifiutato
    /// (`last_accel_cal_ms` parte da 0); le sei pose non fanno aspettare.
    #[test]
    fn level_is_refused_for_5_s_after_boot_and_not_after_the_six_poses() {
        let (mut r, mut s, t0) = board();
        let boot = |s: &mut SimState, board_ms: u64| s.t = board_ms as f64 / 1000.0;
        boot(&mut s, 4990);
        assert_eq!(
            result(&r.handle(&start_level(), &mut s, t0).unwrap_or_default()),
            Some(LATER)
        );
        boot(&mut s, 5000);
        assert!(r
            .handle(&start_level(), &mut s, t0)
            .is_some_and(|out| no_ack(&out)));
        // Le sei pose appena riuscite: il livello parte subito.
        let (mut r, mut s, t0) = board();
        let (_, last_echo) = six_poses(&mut r, &mut s, t0, SimMotion::pose);
        let end = last_echo + 600;
        s.motion = SimMotion::pose(AccelPose::Level);
        assert!(no_ack(&handle(
            &mut r,
            &mut s,
            t0,
            end + 10,
            &start_level()
        )));
        let sent = run(&mut r, &mut s, t0, end + 10, end + 2520);
        assert_eq!(acks(&sent), [(end + 2510, ACCEPTED)]);
    }

    #[test]
    fn level_is_refused_during_the_six_poses() {
        let (mut r, mut s, t0) = board();
        handle(&mut r, &mut s, t0, 0, &start_accel());
        run(&mut r, &mut s, t0, 0, 2010);
        // In attesa della posa e durante il campionamento.
        assert_eq!(
            result(&handle(&mut r, &mut s, t0, 2010, &start_level())),
            Some(LATER)
        );
        handle(&mut r, &mut s, t0, 2020, &echo(1.0));
        assert_eq!(
            result(&handle(&mut r, &mut s, t0, 2030, &start_level())),
            Some(LATER)
        );
        assert!(r.turn.is_none());
    }

    #[test]
    fn calibration_refused_while_armed_and_failed_while_tumbling() {
        let (mut r, mut s, t0) = board();
        s.copter.armed = true;
        for m in [start_accel(), start_level(), start_gyro()] {
            let replies = handle(&mut r, &mut s, t0, 0, &m);
            assert_eq!(result(&replies), Some(REFUSED));
            // L'ACK, poi il testo della scheda.
            assert_eq!(
                text_of(&replies[1]).as_deref(),
                Some(DISARM_TO_CALIBRATE),
                "{replies:?}"
            );
        }
        assert_eq!(r.next_due(), None);
        s.copter.armed = false;
        s.motion = SimMotion::Tumble { speed: 1.0 };
        // L'avvio calibra i giroscopi, che non convergono; il livello e i
        // giroscopi arrivati intanto hanno la risposta subito (la
        // calibrazione di prima, all'accensione, era riuscita).
        handle(&mut r, &mut s, t0, 0, &start_accel());
        assert_eq!(
            result(&handle(&mut r, &mut s, t0, 0, &start_level())),
            Some(LATER)
        );
        assert_eq!(
            result(&handle(&mut r, &mut s, t0, 0, &start_gyro())),
            Some(ACCEPTED)
        );
        let sent = run(&mut r, &mut s, t0, 0, 30_300);
        assert_eq!(acks(&sent), [(30_280, REFUSED)]);
        assert!(requests(&sent, 1.0).is_empty());
        // Le altre calibrazioni non sono di questo risponditore.
        let baro = preflight([0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0]);
        assert!(r.handle(&baro, &mut s, t0).is_none());
    }

    /// Armata durante una sessione la scheda non chiede più pose
    /// (`accel_cal_update` non gira); disarmata riprende.
    #[test]
    fn armed_board_stops_asking() {
        let (mut r, mut s, t0) = board();
        handle(&mut r, &mut s, t0, 0, &start_accel());
        run(&mut r, &mut s, t0, 0, 2010);
        s.copter.armed = true;
        assert!(requests(&run(&mut r, &mut s, t0, 2010, 5000), 1.0).is_empty());
        s.copter.armed = false;
        assert_eq!(requests(&run(&mut r, &mut s, t0, 5000, 5010), 1.0), [5000]);
    }

    /// «Place vehicle…» torna con ogni sessione nuova, solo alla prima posa.
    #[test]
    fn the_place_text_comes_with_each_new_session() {
        let (mut r, mut s, t0) = board();
        let (sent, last_echo) = six_poses(&mut r, &mut s, t0, SimMotion::pose);
        let place: Vec<String> = texts(&sent)
            .into_iter()
            .map(|(_, t)| t)
            .filter(|t| t.starts_with("Place"))
            .collect();
        assert_eq!(place, [PLACE_LEVEL]);
        let at = last_echo + 2000;
        handle(&mut r, &mut s, t0, at, &start_accel());
        let sent = run(&mut r, &mut s, t0, at, at + 2010);
        assert_eq!(texts(&sent), [(at + 2000, PLACE_LEVEL.to_string())]);
    }

    #[test]
    fn reboot_forgets_everything() {
        let (mut r, mut s, t0) = board();
        handle(&mut r, &mut s, t0, 0, &start_accel());
        run(&mut r, &mut s, t0, 0, 2010);
        handle(&mut r, &mut s, t0, 2010, &start_gyro());
        r.reboot(&mut s);
        assert_eq!(r.next_due(), None);
        assert!(run(&mut r, &mut s, t0, 2010, 5000).is_empty());
        assert_eq!(
            result(&handle(&mut r, &mut s, t0, 5000, &echo(1.0))),
            Some(REFUSED)
        );
    }

    #[test]
    fn lost_ack_and_trim_text_hooks() {
        let (mut r, mut s, t0) = board();
        {
            let mut hooks = r.hooks();
            hooks.lose_next_ack = true;
            hooks.trim_text_delay = Some(ms(300));
        }
        handle(&mut r, &mut s, t0, 0, &start_level());
        let sent = run(&mut r, &mut s, t0, 0, 3000);
        // L'ACK si perde, il testo parte 300 ms dopo.
        assert!(acks(&sent).is_empty());
        let at: Vec<u64> = texts(&sent).iter().map(|(at, _)| *at).collect();
        assert_eq!(at, [2800]);
        // Con `None` il testo parte prima dell'ACK.
        r.hooks().trim_text_delay = None;
        handle(&mut r, &mut s, t0, 7600, &start_level());
        let sent = run(&mut r, &mut s, t0, 7600, 10_110);
        let kinds: Vec<&str> = sent
            .iter()
            .filter(|(_, m)| text_of(m).as_deref() != Some(INITIALISING))
            .map(|(_, m)| match m {
                MavMessage::STATUSTEXT(_) => "testo",
                MavMessage::COMMAND_ACK(_) => "ack",
                _ => "altro",
            })
            .collect();
        assert_eq!(kinds, ["testo", "ack"]);
    }
}
