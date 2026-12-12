//! Calibrazioni nel worker: controlli di sicurezza, richieste dell'interfaccia
//! e stato pubblicato in `Shared::calib`.
//!
//! Ogni comando che arriva alla scheda passa da `action_gate`, che vuole anche
//! l'identità della scheda dimostrata (`CalError::BoardUnconfirmed`): una
//! calibrazione fa salvare parametri alla scheda che risponde, come una
//! scrittura. Le azioni che restano nella GCS (conferma delle eliche, ritorno
//! a riposo dopo una fine con `AccelRequest::Clear`) non mandano niente e non
//! lo chiedono. Ogni avvio di una calibrazione passa da
//! `start_gate`, e così il riavvio (anche quello dell'annullamento, che è un
//! riavvio): al riavvio la scheda può avviare da sola
//! la calibrazione degli ESC, qualunque valore di `ESC_CALIBRATION` si sia
//! letto (vedi `ParamStore::settled`). `start_gate` vuole anche nessuna
//! scrittura dei parametri aperta (`CalError::WriteOpen`): né una calibrazione
//! né un riavvio partono con un valore non ancora confermato dalla scheda.
//! Le azioni che non fanno girare niente (per esempio "Accetta") passano da
//! `action_gate`. I controlli si fanno nel worker al momento del comando, con
//! il suo stato: non bastano quelli dell'interfaccia.
//!
//! Il protocollo di accelerometri, livello e giroscopi sta in `accel`, i testi
//! del firmware che lo riguardano in `firmware`; quello della bussola in
//! `mag`; quello della prova motori e della calibrazione degli ESC in
//! `motors`; il registro su disco delle calibrazioni degli ESC in
//! `esc_register`. L'annullamento della bussola e lo STOP dei motori non
//! passano da nessun controllo: fermano soltanto (vedi `mag` e `motors`).

pub mod accel;
pub mod esc_register;
pub mod firmware;
pub mod mag;
pub mod motors;

use std::collections::VecDeque;
use std::fmt;
use std::time::{Duration, Instant};

use mavlink::dialects::ardupilotmega::{MavCmd, MavMessage, COMMAND_LONG_DATA};

use crate::calc::motors::StartError;
use crate::calc::pose::AccelPose;
use crate::text::it_num;
use accel::{AccelRequest, AccelView};
use mag::{MagRequest, MagView};
use motors::{MotorRequest, MotorView};

/// L'età massima dell'ultimo heartbeat per cominciare o agire (scelta della
/// procedura): oltre, lo stato di armato non è garantito.
pub const CAL_HEARTBEAT_FRESH: Duration = Duration::from_secs(2);

/// Rifiuti tenuti in `CalState::refusals`.
const REFUSALS_CAP: usize = 20;

/// La frase del rapporto della bussola che aspetta la decisione: la usano il
/// rifiuto delle altre procedure (`CalError::Busy(Flow::MagReport)`) e quello
/// delle scritture dei parametri (`WriteError::CompassReportWaiting`).
pub const MAG_REPORT_WAITS: &str =
    "C'è un rapporto della bussola che aspetta: decidi nella pagina Bussola";

/// Le procedure guidate.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Flow {
    Accel,
    Level,
    Gyro,
    Mag,
    /// Un rapporto della bussola aspetta «Accetta» o «Scarta»: la scheda non
    /// calibra più, ma la sessione resta viva finché l'operatore non decide
    /// (lasciare la pagina non salva e non scarta niente).
    MagReport,
    Motors,
}

impl Flow {
    /// Il nome della procedura nelle frasi ("È già in corso la ...").
    pub fn label(self) -> &'static str {
        match self {
            Flow::Accel => "calibrazione degli accelerometri",
            Flow::Level => "calibrazione del livello",
            Flow::Gyro => "calibrazione dei giroscopi",
            Flow::Mag => "calibrazione della bussola",
            Flow::MagReport => "decisione sul rapporto della bussola",
            Flow::Motors => "prova dei motori",
        }
    }
}

/// Perché il worker non ha mandato un comando delle calibrazioni.
#[derive(Debug, Clone, PartialEq)]
pub enum CalError {
    /// Il collegamento non è `Connected`.
    NotConnected,
    /// L'identità della scheda non è dimostrata (`LinkStats::identity_confirmed`
    /// falso): AUTOPILOT_VERSION non ha ancora detto, dopo l'ultimo silenzio o
    /// riavvio, che è la stessa scheda. Una calibrazione salva parametri sulla
    /// scheda che risponde, e un riavvio può avviare la calibrazione degli ESC:
    /// nessuno dei due va a una scheda di cui non si sa chi è.
    BoardUnconfirmed,
    /// Nessun heartbeat della scheda, o l'ultimo ha più di
    /// `CAL_HEARTBEAT_FRESH`.
    NoFreshHeartbeat,
    /// L'ultimo heartbeat dà la scheda armata.
    Armed,
    /// L'operatore non ha confermato le eliche tolte.
    PropsNotConfirmed,
    /// Riavvio senza le eliche tolte confermate: al riavvio la scheda può
    /// avviare da sola la calibrazione degli ESC.
    PropsNeededForReboot,
    /// È già in corso un'altra procedura.
    Busy(Flow),
    /// I controlli erano passati ma il comando non è partito: silenzio della
    /// prova al banco o invio fallito sul collegamento.
    NotSent,
    /// Nessuna calibrazione degli accelerometri in corso: niente da
    /// confermare.
    NotRunning,
    /// La conferma non è della posa che la scheda chiede (`None`: la scheda
    /// non ne ha ancora chiesta nessuna).
    WrongPose {
        requested: Option<AccelPose>,
        got: AccelPose,
    },
    /// L'eco di questa posa è già partito.
    AlreadyConfirmed,
    /// La posa non è verificata adesso, su dati freschi di tutte e due le
    /// IMU.
    PoseNotVerified,
    /// Il livello vuole il piano controllato con la livella.
    LevelNotChecked,
    /// La scheda rifiuta il livello per 5 s dopo un altro livello e dopo
    /// l'accensione (`accel::LEVEL_AFTER_LEVEL`): mancano `wait_ms`.
    TooSoon { wait_ms: u64 },
    /// L'ultimo comando di calibrazione è finito senza ACK meno di 3 s fa
    /// (`accel::NO_ACK_QUIET`): una risposta in ritardo passerebbe per
    /// quella del comando nuovo. Mancano `wait_ms`.
    LateAckWindow { wait_ms: u64 },
    /// C'è una scrittura dei parametri aperta: si comincia quando è chiusa.
    WriteOpen,
    /// Il «Trim OK» delle sei pose appena riuscite può ancora arrivare: un
    /// livello si avvia fra `wait_ms` (`accel::TRIM_AFTER_ACK`).
    TrimPending { wait_ms: u64 },
    /// Bussola: la maschera delle bussole da calibrare è vuota. Per il
    /// firmware 0 vorrebbe dire "tutte": il comando non parte.
    NoCompass,
    /// Bussola: «Accetta» solo con il rapporto SUCCESS di ogni bussola della
    /// sessione, e una volta sola: dopo il primo il firmware ha fermato i
    /// calibratori (vedi `mag`).
    ReportNotGood,
    /// Motori: gas, tempo per motore o PWM fuori dai limiti; la frase dice
    /// quali.
    OutOfRange(&'static str),
    /// Motori: parametri non letti o in dubbio, con i nomi.
    MissingParam(String),
    /// Motori: `FRAME_CLASS` e `FRAME_TYPE` non sono il Quad X.
    NotQuadX,
    /// Motori: un motore senza uscita o su più uscite.
    MotorStart(StartError),
    /// ESC: EscMax senza la conferma «ESC spenti»: con gli ESC già accesi e
    /// calibrati i quattro motori girerebbero al massimo.
    EscNotUnpowered,
    /// ESC: `MOT_SAFE_DISARM` non vale 0. Con un altro valore, dopo lo STOP
    /// le uscite non tornano a `MOT_PWM_MIN` e la discesa degli ESC non si
    /// può fare con lo STOP.
    EscSafeDisarm,
    /// Motori: il comando vuole una fase che non è in corso.
    NotActive,
    /// Il flusso del joypad (MANUAL_CONTROL) è attivo: nessuna procedura comincia
    /// mentre il pilota comanda la scheda. Si ferma con il joypad.
    PilotStream,
}

impl fmt::Display for CalError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            CalError::NotConnected => f.write_str("Scheda non collegata: nessun comando inviato"),
            CalError::BoardUnconfirmed => f.write_str(
                "Identità della scheda non ancora confermata: aspetta che la scheda risponda \
                 con la sua versione, o ricollegati; nessun comando inviato",
            ),
            CalError::NoFreshHeartbeat => write!(
                f,
                "Nessun heartbeat dalla scheda negli ultimi {} s (scelta della procedura): \
                 nessun comando inviato",
                CAL_HEARTBEAT_FRESH.as_secs()
            ),
            CalError::Armed => f.write_str("Il drone è armato: disarma prima di cominciare"),
            CalError::PropsNotConfirmed => f.write_str(
                "Eliche tolte non confermate: togli le eliche e conferma prima di cominciare",
            ),
            CalError::PropsNeededForReboot => f.write_str(
                "Eliche tolte non confermate: al riavvio la scheda può avviare da sola la \
                 calibrazione degli ESC e far girare i motori",
            ),
            CalError::Busy(Flow::MagReport) => write!(
                f,
                "{MAG_REPORT_WAITS} («Accetta e salva» o «Scarta e riprova»)"
            ),
            CalError::Busy(flow) => {
                write!(f, "È già in corso la {}: aspetta che finisca", flow.label())
            }
            CalError::NotSent => f.write_str(
                "Comando non partito: silenzio della prova al banco in corso o invio fallito \
                 sul collegamento",
            ),
            CalError::NotRunning => f.write_str(
                "Nessuna calibrazione degli accelerometri in corso: niente da confermare",
            ),
            CalError::WrongPose {
                requested: Some(requested),
                got,
            } => write!(
                f,
                "La scheda chiede la posa «{}», non «{}»: nessuna conferma inviata",
                requested.label(),
                got.label()
            ),
            CalError::WrongPose {
                requested: None,
                got,
            } => write!(
                f,
                "La scheda non ha ancora chiesto nessuna posa: «{}» non confermata",
                got.label()
            ),
            CalError::AlreadyConfirmed => f.write_str(
                "Posa già confermata: aspetta la prossima richiesta della scheda",
            ),
            CalError::PoseNotVerified => f.write_str(
                "Posa non verificata adesso su tutte e due le IMU (tolleranze della procedura): nessuna conferma inviata",
            ),
            CalError::LevelNotChecked => f.write_str(
                "Piano non controllato con la livella: controllalo e confermalo prima del livello",
            ),
            CalError::TooSoon { wait_ms } => write!(
                f,
                "La scheda rifiuta il livello per {} s dopo un altro livello e dopo l'accensione: aspetta ancora {} s",
                accel::LEVEL_AFTER_LEVEL.as_secs(),
                it_num(*wait_ms as f32 / 1000.0)
            ),
            CalError::WriteOpen => f.write_str(
                "Scrittura dei parametri in corso: aspetta la conferma della scheda e riprova",
            ),
            CalError::TrimPending { wait_ms } => write!(
                f,
                "Il «Trim OK» della calibrazione appena riuscita può ancora arrivare: aspetta ancora {} s (scelta della procedura)",
                it_num(*wait_ms as f32 / 1000.0)
            ),
            CalError::NoCompass => f.write_str(
                "Nessuna bussola da calibrare: nessuna ha COMPASS_USE letto e diverso da 0; \
                 nessun comando inviato",
            ),
            CalError::ReportNotGood => f.write_str(
                "«Accetta» solo con la calibrazione finita e riuscita, secondo il rapporto \
                 della scheda, per ogni bussola, e una volta sola: nessun comando inviato",
            ),
            CalError::OutOfRange(what) => write!(f, "{what}: nessun comando inviato"),
            CalError::MissingParam(names) => write!(
                f,
                "Parametri non letti o in dubbio: {names}; rileggi i parametri, nessun comando \
                 inviato"
            ),
            CalError::NotQuadX => f.write_str(
                "La prova motori conosce solo il Quad X (FRAME_CLASS 1 e FRAME_TYPE 1): nessun \
                 comando inviato",
            ),
            CalError::MotorStart(e) => write!(f, "{e}"),
            CalError::EscNotUnpowered => f.write_str(
                "ESC spenti non confermati: scollega la batteria degli ESC e conferma prima di \
                 portare le uscite al massimo; nessun comando inviato",
            ),
            CalError::EscSafeDisarm => f.write_str(
                "La calibrazione degli ESC vuole MOT_SAFE_DISARM a 0: con un altro valore, dopo \
                 lo STOP le uscite non tornano a MOT_PWM_MIN; nessun comando inviato",
            ),
            CalError::NotActive => {
                f.write_str("Nessuna prova motori in corso per questo comando: niente inviato")
            }
            CalError::PilotStream => f.write_str(
                "Il joypad sta comandando la scheda: fermalo prima di cominciare; nessun comando inviato",
            ),
            CalError::LateAckWindow { wait_ms } => write!(
                f,
                "L'ultimo comando di calibrazione è rimasto senza risposta: aspetta ancora {} s, perché una risposta in ritardo non passi per quella del comando nuovo (scelta della procedura)",
                it_num(*wait_ms as f32 / 1000.0)
            ),
        }
    }
}

impl std::error::Error for CalError {}

/// Il motivo per cui una calibrazione o un riavvio non cominciano mentre il joypad
/// comanda la scheda (la riga «Joypad fermo» delle pagine delle calibrazioni).
pub const PILOT_STREAM_WHY: &str = "il joypad sta comandando la scheda: fermalo";
/// Il motivo per cui il joypad non si attiva e non arma mentre le calibrazioni
/// tengono la scheda (il blocco del runtime del pilota).
pub const CALIB_BUSY_WHY: &str = "Calibrazioni: una procedura è in corso o le eliche sono confermate tolte per le calibrazioni; chiudila prima di usare il joypad";

/// Il blocco reciproco fra le calibrazioni e il joypad, dallo stato condiviso: la sola
/// fonte dei due motivi e della loro regola. Il worker resta l'autorità sui comandi
/// (`start_gate`, `CalError::PilotStream`); le pagine delle calibrazioni
/// (`calib_ui::BoardState`) e il runtime del pilota (`flight_blockers`) dicono il
/// blocco con queste parole.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Interlock {
    /// Il flusso del joypad (MANUAL_CONTROL) è attivo nel worker
    /// (`ManualStats::last_sent`).
    pub pilot_stream: bool,
    /// Una procedura delle calibrazioni è in corso (`CalState::busy`) o le eliche
    /// sono confermate tolte (`CalState::props_removed`).
    pub calib_busy: bool,
}

impl Interlock {
    /// Il blocco dalle calibrazioni `calib` e dal flusso del joypad `manual`.
    pub fn of(calib: &CalState, manual: &crate::link::ManualStats) -> Interlock {
        Interlock {
            pilot_stream: manual.last_sent.is_some(),
            calib_busy: calib.busy().is_some() || calib.props_removed,
        }
    }

    /// Perché una calibrazione non comincia adesso per il joypad, se non comincia.
    pub fn calibration_blocker(&self) -> Option<&'static str> {
        self.pilot_stream.then_some(PILOT_STREAM_WHY)
    }

    /// Perché il joypad non si attiva adesso per le calibrazioni, se non si attiva.
    pub fn joypad_blocker(&self) -> Option<&'static str> {
        self.calib_busy.then_some(CALIB_BUSY_WHY)
    }
}

/// Lo stato da cui dipendono i controlli, preso nel worker al momento del
/// comando.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Readiness {
    /// Il collegamento è `Connected`.
    pub connected: bool,
    /// L'identità della scheda è dimostrata (`LinkStats::identity_confirmed`).
    pub identity_confirmed: bool,
    /// L'età dell'ultimo heartbeat della scheda; `None` se non ce n'è.
    pub heartbeat_age: Option<Duration>,
    /// L'ultimo heartbeat dà la scheda armata.
    pub armed: bool,
    /// La conferma "eliche tolte" (`CalState::props_removed`).
    pub props_removed: bool,
    /// C'è una scrittura dei parametri aperta (`ParamStore::pending`): la
    /// scheda può non averla ancora applicata.
    pub writes_open: bool,
    /// Il flusso di MANUAL_CONTROL del pilota è attivo nel worker: un messaggio è
    /// partito e il runtime non l'ha ancora fermato (`Command::ManualPause`) né un
    /// cambio di scheda l'ha chiuso.
    pub pilot_stream: bool,
}

/// Il controllo prima di ogni avvio, in quest'ordine: collegamento, identità
/// della scheda dimostrata, heartbeat fresco, disarmo, nessun flusso del joypad
/// attivo, eliche tolte, nessuna scrittura dei parametri
/// aperta (una calibrazione o un riavvio non cominciano mai con un valore in
/// volo).
pub fn start_gate(r: &Readiness) -> Result<(), CalError> {
    action_gate(r)?;
    if r.pilot_stream {
        return Err(CalError::PilotStream);
    }
    if !r.props_removed {
        return Err(CalError::PropsNotConfirmed);
    }
    if r.writes_open {
        return Err(CalError::WriteOpen);
    }
    Ok(())
}

/// Il controllo prima di un'azione che non fa girare niente (per esempio
/// "Accetta"): quello di `start_gate` senza le eliche. Anche una conferma di
/// posa vuole l'identità dimostrata: completa una calibrazione che la scheda
/// salva.
pub fn action_gate(r: &Readiness) -> Result<(), CalError> {
    if !r.connected {
        return Err(CalError::NotConnected);
    }
    if !r.identity_confirmed {
        return Err(CalError::BoardUnconfirmed);
    }
    if !r.heartbeat_age.is_some_and(|a| a <= CAL_HEARTBEAT_FRESH) {
        return Err(CalError::NoFreshHeartbeat);
    }
    if r.armed {
        return Err(CalError::Armed);
    }
    Ok(())
}

/// Un COMMAND_LONG per il bersaglio (sistema, componente), con i sette
/// parametri in ordine e `confirmation` 0.
pub fn command_long(target: (u8, u8), command: MavCmd, params: [f32; 7]) -> MavMessage {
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
        target_system: target.0,
        target_component: target.1,
        ..COMMAND_LONG_DATA::DEFAULT
    })
}

/// MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN con param1 = 1: riavvia l'autopilota.
pub fn reboot_command(target: (u8, u8)) -> MavMessage {
    command_long(
        target,
        MavCmd::MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN,
        [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    )
}

/// Le richieste delle pagine di calibrazione al worker (`Command::Calib`).
#[derive(Debug, Clone, PartialEq)]
pub enum CalRequest {
    /// La conferma "eliche tolte" (`true`) o il suo ritiro (`false`). Vale
    /// solo a collegamento `Connected`: fuori resta falsa, e la conferma è
    /// rifiutata (`NotConnected`).
    PropsRemoved(bool),
    /// La conferma «ESC spenti» (`true`: la batteria degli ESC è scollegata)
    /// o il suo ritiro (`false`), voluta da `MotorRequest::EscMax`. Vale come
    /// `PropsRemoved`, e un avvio di EscMax la consuma.
    EscUnpowered(bool),
    /// Riavvia la scheda, se passa `start_gate` (eliche tolte comprese).
    Reboot,
    /// Accelerometri, livello e giroscopi.
    Accel(AccelRequest),
    /// Bussola.
    Mag(MagRequest),
    /// Prova motori e calibrazione degli ESC.
    Motor(MotorRequest),
}

/// Un comando non mandato, con il motivo.
#[derive(Debug, Clone, PartialEq)]
pub struct Refusal {
    pub at: Instant,
    pub error: CalError,
}

/// L'ultimo riavvio chiesto da G-Controller e il ritorno della scheda.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct RebootTrack {
    /// Quando è partito il comando; `None` senza riavvio chiesto, e dopo un
    /// `Connect`, un `Disconnect` o un collegamento UDP fallito, che possono
    /// cambiare scheda.
    pub sent_at: Option<Instant>,
    /// La scheda è tornata dopo `sent_at`: il worker ha riconosciuto il
    /// riavvio dal `time_boot_ms`, o il collegamento è tornato `Connected`
    /// dopo `Lost`, e poi AUTOPILOT_VERSION ha confermato che è la stessa
    /// scheda. Un ritorno non ancora confermato non lo segna.
    pub back: bool,
}

/// Lo stato delle calibrazioni, pubblicato in `Shared::calib`.
#[derive(Debug, Clone, Default)]
pub struct CalState {
    /// La conferma "eliche tolte". Torna falsa a ogni uscita da `Connected`
    /// (Lost, Disconnect, Connect, Failed), a ogni riavvio della scheda
    /// riconosciuto (anche con il collegamento rimasto `Connected`) e con
    /// `PropsRemoved(false)`.
    pub props_removed: bool,
    /// La conferma «ESC spenti» (`CalRequest::EscUnpowered`). Torna falsa
    /// negli stessi casi di `props_removed` e a ogni avvio di EscMax.
    pub esc_unpowered: bool,
    /// Gli ultimi rifiuti, dal più vecchio: al massimo 20.
    pub refusals: VecDeque<Refusal>,
    pub reboot: RebootTrack,
    /// Accelerometri, livello e giroscopi.
    pub accel: AccelView,
    /// Bussola.
    pub mag: MagView,
    /// Prova motori e calibrazione degli ESC.
    pub motors: MotorView,
}

impl CalState {
    /// La procedura guidata in corso, che blocca l'avvio delle altre
    /// (`CalError::Busy`): quella degli accelerometri, del livello, dei
    /// giroscopi, della bussola o dei motori (anche con i motori che possono
    /// girare dopo un collegamento caduto).
    pub fn busy(&self) -> Option<Flow> {
        self.accel
            .phase
            .flow()
            .or(self.mag.phase.flow())
            .or(self.motors.busy())
    }

    /// Registra un rifiuto; oltre i 20 cade il più vecchio.
    pub(crate) fn refuse(&mut self, at: Instant, error: CalError) {
        if self.refusals.len() >= REFUSALS_CAP {
            self.refusals.pop_front();
        }
        self.refusals.push_back(Refusal { at, error });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ready() -> Readiness {
        Readiness {
            connected: true,
            identity_confirmed: true,
            heartbeat_age: Some(Duration::from_millis(1900)),
            armed: false,
            props_removed: true,
            writes_open: false,
            pilot_stream: false,
        }
    }

    /// Il blocco reciproco dice i due motivi dalle stesse fonti del worker: il flusso
    /// del joypad, una procedura in corso o le eliche confermate tolte.
    #[test]
    fn the_interlock_reads_both_sides() {
        let mut calib = CalState::default();
        let mut manual = crate::link::ManualStats::default();
        let free = Interlock::of(&calib, &manual);
        assert_eq!(free, Interlock::default());
        assert_eq!(
            (free.calibration_blocker(), free.joypad_blocker()),
            (None, None)
        );
        calib.props_removed = true;
        let props = Interlock::of(&calib, &manual);
        assert_eq!(props.joypad_blocker(), Some(CALIB_BUSY_WHY));
        assert_eq!(props.calibration_blocker(), None);
        calib.props_removed = false;
        manual.last_sent = Some(Instant::now());
        let pad = Interlock::of(&calib, &manual);
        assert_eq!(pad.calibration_blocker(), Some(PILOT_STREAM_WHY));
        assert_eq!(pad.joypad_blocker(), None);
    }

    #[test]
    fn start_gate_order() {
        let r = Readiness {
            connected: false,
            identity_confirmed: false,
            heartbeat_age: None,
            armed: true,
            props_removed: false,
            writes_open: true,
            pilot_stream: true,
        };
        assert_eq!(start_gate(&r), Err(CalError::NotConnected));
        let r = Readiness {
            connected: true,
            ..r
        };
        assert_eq!(start_gate(&r), Err(CalError::BoardUnconfirmed));
        assert_eq!(action_gate(&r), Err(CalError::BoardUnconfirmed));
        let r = Readiness {
            identity_confirmed: true,
            heartbeat_age: Some(Duration::from_millis(2100)),
            ..r
        };
        assert_eq!(start_gate(&r), Err(CalError::NoFreshHeartbeat));
        let r = Readiness {
            heartbeat_age: Some(Duration::from_millis(1900)),
            ..r
        };
        assert_eq!(start_gate(&r), Err(CalError::Armed));
        let r = Readiness { armed: false, ..r };
        assert_eq!(start_gate(&r), Err(CalError::PilotStream));
        // Il flusso del joypad non ferma le azioni («Accetta», una posa).
        assert_eq!(action_gate(&r), Ok(()));
        let r = Readiness {
            pilot_stream: false,
            ..r
        };
        assert_eq!(start_gate(&r), Err(CalError::PropsNotConfirmed));
        let open = Readiness {
            props_removed: true,
            ..r
        };
        assert_eq!(start_gate(&open), Err(CalError::WriteOpen));
        // Una scrittura aperta non ferma le azioni.
        assert_eq!(action_gate(&open), Ok(()));
        assert_eq!(start_gate(&ready()), Ok(()));
        // Le azioni che non fanno girare niente non chiedono le eliche.
        assert_eq!(action_gate(&r), Ok(()));
    }

    #[test]
    fn action_gate_checks_link_heartbeat_and_arming() {
        let r = Readiness {
            props_removed: false,
            ..ready()
        };
        let not = |r: Readiness| action_gate(&r).unwrap_err();
        assert_eq!(
            not(Readiness {
                connected: false,
                ..r
            }),
            CalError::NotConnected
        );
        assert_eq!(
            not(Readiness {
                identity_confirmed: false,
                ..r
            }),
            CalError::BoardUnconfirmed
        );
        assert_eq!(
            not(Readiness {
                heartbeat_age: None,
                ..r
            }),
            CalError::NoFreshHeartbeat
        );
        assert_eq!(not(Readiness { armed: true, ..r }), CalError::Armed);
    }

    #[test]
    fn heartbeat_of_exactly_two_seconds_is_fresh() {
        let r = Readiness {
            heartbeat_age: Some(CAL_HEARTBEAT_FRESH),
            ..ready()
        };
        assert_eq!(start_gate(&r), Ok(()));
    }

    #[test]
    fn reboot_command_restarts_the_autopilot() {
        let MavMessage::COMMAND_LONG(c) = reboot_command((1, 1)) else {
            panic!("atteso COMMAND_LONG")
        };
        assert_eq!(c.command, MavCmd::MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN);
        assert_eq!((c.target_system, c.target_component), (1, 1));
        assert_eq!(
            [c.param1, c.param2, c.param3, c.param4, c.param5, c.param6, c.param7],
            [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        );
    }

    #[test]
    fn command_long_carries_the_seven_params() {
        let params = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0];
        let m = command_long((7, 9), MavCmd::MAV_CMD_DO_MOTOR_TEST, params);
        let MavMessage::COMMAND_LONG(c) = m else {
            panic!("atteso COMMAND_LONG")
        };
        assert_eq!(c.command, MavCmd::MAV_CMD_DO_MOTOR_TEST);
        assert_eq!((c.target_system, c.target_component), (7, 9));
        assert_eq!(
            [c.param1, c.param2, c.param3, c.param4, c.param5, c.param6, c.param7],
            params
        );
        assert_eq!(c.confirmation, 0);
    }

    #[test]
    fn refusals_keep_the_last_twenty() {
        let mut s = CalState::default();
        let t0 = Instant::now();
        for i in 0..25 {
            s.refuse(t0 + Duration::from_millis(i), CalError::Armed);
        }
        assert_eq!(s.refusals.len(), 20);
        assert_eq!(s.refusals[0].at, t0 + Duration::from_millis(5));
        assert_eq!(s.refusals[19].at, t0 + Duration::from_millis(24));
        assert_eq!(s.busy(), None);
    }

    #[test]
    fn busy_follows_the_accel_phase() {
        let mut s = CalState::default();
        s.accel.phase = accel::AccelPhase::Gyro {
            since: Instant::now(),
        };
        assert_eq!(s.busy(), Some(Flow::Gyro));
        s.accel.phase = accel::AccelPhase::WaitingFirstPose;
        assert_eq!(s.busy(), Some(Flow::Accel));
        s.accel.phase = accel::AccelPhase::Finished(accel::AccelOutcome::NoAck);
        assert_eq!(s.busy(), None);
    }

    #[test]
    fn accel_errors_read_in_italian() {
        assert_eq!(
            CalError::WrongPose {
                requested: Some(AccelPose::Level),
                got: AccelPose::Back
            }
            .to_string(),
            "La scheda chiede la posa «In piano», non «A pancia in su»: nessuna conferma inviata"
        );
        assert_eq!(
            CalError::WrongPose {
                requested: None,
                got: AccelPose::Level
            }
            .to_string(),
            "La scheda non ha ancora chiesto nessuna posa: «In piano» non confermata"
        );
        assert_eq!(
            CalError::TooSoon { wait_ms: 100 }.to_string(),
            "La scheda rifiuta il livello per 5 s dopo un altro livello e dopo l'accensione: \
             aspetta ancora 0,1 s"
        );
        assert_eq!(
            CalError::PoseNotVerified.to_string(),
            "Posa non verificata adesso su tutte e due le IMU (tolleranze della procedura): \
             nessuna conferma inviata"
        );
        assert_eq!(
            CalError::LateAckWindow { wait_ms: 2500 }.to_string(),
            "L'ultimo comando di calibrazione è rimasto senza risposta: aspetta ancora 2,5 s, perché una risposta in ritardo non passi per quella del comando nuovo (scelta della procedura)"
        );
        assert_eq!(
            CalError::WriteOpen.to_string(),
            "Scrittura dei parametri in corso: aspetta la conferma della scheda e riprova"
        );
        assert_eq!(
            CalError::TrimPending { wait_ms: 1500 }.to_string(),
            "Il «Trim OK» della calibrazione appena riuscita può ancora arrivare: aspetta ancora 1,5 s (scelta della procedura)"
        );
        for e in [
            CalError::NotRunning,
            CalError::AlreadyConfirmed,
            CalError::LevelNotChecked,
        ] {
            assert!(!e.to_string().is_empty());
        }
    }

    #[test]
    fn busy_follows_the_mag_phase() {
        let mut s = CalState::default();
        s.mag.phase = mag::MagPhase::Running;
        assert_eq!(s.busy(), Some(Flow::Mag));
        // Il rapporto che aspetta la decisione blocca le altre procedure, e il
        // rifiuto dice dove decidere.
        s.mag.phase = mag::MagPhase::Reported;
        assert_eq!(s.busy(), Some(Flow::MagReport));
        let refusal = CalError::Busy(Flow::MagReport).to_string();
        assert!(refusal.contains("decidi nella pagina Bussola"), "{refusal}");
        s.mag.phase = mag::MagPhase::Finished(mag::MagOutcome::Cancelled { accept_sent: false });
        assert_eq!(s.busy(), None);
    }

    #[test]
    fn mag_errors_read_in_italian() {
        assert_eq!(
            CalError::ReportNotGood.to_string(),
            "«Accetta» solo con la calibrazione finita e riuscita, secondo il rapporto della \
             scheda, per ogni bussola, e una volta sola: nessun comando inviato"
        );
        for e in [CalError::NoCompass, CalError::ReportNotGood] {
            assert!(!e.to_string().is_empty());
        }
    }

    #[test]
    fn busy_follows_the_motors() {
        let mut s = CalState::default();
        s.motors.phase = motors::MotorPhase::EscMin;
        assert_eq!(s.busy(), Some(Flow::Motors));
        s.motors.phase = motors::MotorPhase::Stopped(motors::StopReason::LinkLost);
        assert_eq!(s.busy(), None);
        s.motors.spin_unknown = true;
        assert_eq!(s.busy(), Some(Flow::Motors));
    }

    #[test]
    fn motor_errors_read_in_italian() {
        use crate::calc::motors::Letter;
        assert_eq!(
            CalError::MotorStart(StartError::MotorWithoutOutput {
                letter: Letter::B,
                motor: 4
            })
            .to_string(),
            "Il motore B non ha un'uscita: nessun SERVOn_FUNCTION vale 36."
        );
        assert_eq!(
            CalError::MissingParam("MOT_PWM_MIN, RC3_TRIM".to_string()).to_string(),
            "Parametri non letti o in dubbio: MOT_PWM_MIN, RC3_TRIM; rileggi i parametri, \
             nessun comando inviato"
        );
    }

    /// Tutte le varianti di `CalError`: il `match` senza `_` non compila se
    /// ne manca una, così la lista sotto resta completa.
    fn every_error() -> Vec<CalError> {
        use crate::calc::motors::Letter;
        use crate::calc::pose::AccelPose;
        let mut all = vec![
            CalError::NotConnected,
            CalError::BoardUnconfirmed,
            CalError::NoFreshHeartbeat,
            CalError::Armed,
            CalError::PropsNotConfirmed,
            CalError::PropsNeededForReboot,
            CalError::NotSent,
            CalError::NotRunning,
            CalError::WrongPose {
                requested: None,
                got: AccelPose::Level,
            },
            CalError::WrongPose {
                requested: Some(AccelPose::Level),
                got: AccelPose::LeftDown,
            },
            CalError::AlreadyConfirmed,
            CalError::PoseNotVerified,
            CalError::LevelNotChecked,
            CalError::TooSoon { wait_ms: 2500 },
            CalError::LateAckWindow { wait_ms: 2500 },
            CalError::WriteOpen,
            CalError::TrimPending { wait_ms: 1500 },
            CalError::NoCompass,
            CalError::ReportNotGood,
            CalError::OutOfRange("Gas"),
            CalError::MissingParam("MOT_PWM_MIN".to_string()),
            CalError::NotQuadX,
            CalError::MotorStart(StartError::MotorWithoutOutput {
                letter: Letter::A,
                motor: 1,
            }),
            CalError::MotorStart(StartError::MotorOnSeveralOutputs {
                letter: Letter::A,
                motor: 1,
                outputs: vec![1, 2],
            }),
            CalError::EscNotUnpowered,
            CalError::EscSafeDisarm,
            CalError::NotActive,
            CalError::PilotStream,
        ];
        all.extend(
            [
                Flow::Accel,
                Flow::Level,
                Flow::Gyro,
                Flow::Mag,
                Flow::MagReport,
                Flow::Motors,
            ]
            .map(CalError::Busy),
        );
        for e in &all {
            match e {
                CalError::NotConnected
                | CalError::BoardUnconfirmed
                | CalError::NoFreshHeartbeat
                | CalError::Armed
                | CalError::PropsNotConfirmed
                | CalError::PropsNeededForReboot
                | CalError::Busy(_)
                | CalError::NotSent
                | CalError::NotRunning
                | CalError::WrongPose { .. }
                | CalError::AlreadyConfirmed
                | CalError::PoseNotVerified
                | CalError::LevelNotChecked
                | CalError::TooSoon { .. }
                | CalError::LateAckWindow { .. }
                | CalError::WriteOpen
                | CalError::TrimPending { .. }
                | CalError::NoCompass
                | CalError::ReportNotGood
                | CalError::OutOfRange(_)
                | CalError::MissingParam(_)
                | CalError::NotQuadX
                | CalError::MotorStart(_)
                | CalError::EscNotUnpowered
                | CalError::EscSafeDisarm
                | CalError::NotActive
                | CalError::PilotStream => {}
            }
        }
        all
    }

    #[test]
    fn no_error_text_has_double_spaces() {
        for e in every_error() {
            let text = e.to_string();
            assert!(!text.is_empty(), "{e:?}");
            // Una riga spezzata senza `\` lascia gli spazi del rientro.
            assert!(!text.contains("  "), "spazi doppi in {text:?}");
        }
    }

    #[test]
    fn errors_read_in_italian() {
        assert_eq!(
            CalError::Armed.to_string(),
            "Il drone è armato: disarma prima di cominciare"
        );
        assert_eq!(
            CalError::Busy(Flow::Mag).to_string(),
            "È già in corso la calibrazione della bussola: aspetta che finisca"
        );
        assert_eq!(Flow::Motors.label(), "prova dei motori");
        assert_eq!(
            CalError::PropsNeededForReboot.to_string(),
            "Eliche tolte non confermate: al riavvio la scheda può avviare da sola la \
             calibrazione degli ESC e far girare i motori"
        );
        assert_eq!(
            CalError::BoardUnconfirmed.to_string(),
            "Identità della scheda non ancora confermata: aspetta che la scheda risponda con \
             la sua versione, o ricollegati; nessun comando inviato"
        );
        assert_eq!(
            CalError::NotSent.to_string(),
            "Comando non partito: silenzio della prova al banco in corso o invio fallito sul \
             collegamento"
        );
    }
}
