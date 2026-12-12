//! Thread «gc-pilot»: il giro a 50 Hz che unisce lettura del joypad, sagomatura, gesti,
//! controlli prima del volo, supervisore e invio (spec, «Architettura»; piano, task 18).
//!
//! Il thread non chiama mai SDL (legge solo `PadSlot`) e non legge mai l'interfaccia: la
//! sua uscita è `PilotStatus`, che l'interfaccia copia con `PilotHandle::status`, e la sua
//! entrata sono gli intenti del canale. Ogni giro, a scadenze assolute (`next_deadline`):
//!
//! 1. fotografia del joypad scelto (una fotografia di un altro joypad vale come joypad
//!    assente), fronti dei pulsanti, salute;
//! 2. intenti dello schermo e comandi già mandati dalla maniglia;
//! 3. una lettura di `Shared` che copia quello che serve (collegamento, HEARTBEAT,
//!    parametri del cancello, eco, conti del flusso, esiti dei comandi, testi, segno
//!    dell'arresto non confermato); fuori dal lucchetto la sagomatura, l'eco, i controlli
//!    prima del volo e i blocchi dell'attivazione e dell'armamento;
//! 4. configurazione del joypad scelto (ricaricata quando cambia la scelta o con
//!    `Intent::ConfigChanged`), con lo stato d'armamento di questo giro;
//! 5. gesti: riconosciuti a joypad vivo e attivato o nella prova a secco; nella prova a
//!    secco non agiscono mai (né comandi, né cronologia della prova al banco), e il motore
//!    si azzera all'entrata e all'uscita;
//! 6. supervisore (`safety::Supervisor`);
//! 7. invii al worker: MANUAL_CONTROL, `ManualPause` a ogni fermata, comandi, silenzi
//!    della prova al banco; vibrazione;
//! 8. cronologia della prova al banco (`BenchObs`) e stato pubblicato.
//!
//! Sicurezza, oltre al supervisore:
//! - niente parte prima di un'attivazione accettata dal supervisore, e l'attivazione
//!   vuole i controlli 1-4 superati, l'identità della scheda confermata, la
//!   configurazione caricata, nessuna calibrazione in corso e la scheda che non scarta
//!   MANUAL_CONTROL;
//! - da attivato, a scheda disarmata, il cancello dei parametri e l'identità si guardano
//!   a ogni giro: una voce letta sbagliata disattiva il joypad; una voce in dubbio o
//!   l'identità da riconfermare danno levette neutre finché non tornano a posto. Con la
//!   scheda armata il flusso continua e il pilota ne ha l'avviso;
//! - la scheda che si rivela un'altra (`LinkStats::board_changes`, o un'identità
//!   confermata diversa da quella dell'attivazione) spegne il joypad in ogni stato: la
//!   scheda nuova non è passata dal cancello;
//! - un joypad la cui mappa di SDL (o il cui GUID) cambia da attivato: a scheda disarmata
//!   si disattiva, armata o d'armamento ignoto vale come perso finché la mappa non torna
//!   quella dell'attivazione (decisione 29);
//! - «RC overrides cleared by pilot input» della scheda vale come joypad perso fino al
//!   riavvio della scheda (spec, livello 2, punto 5); i pulsanti del joypad, vivo, danno
//!   ancora «Spegni i motori», che la scheda prende come COMMAND_LONG;
//! - durante una calibrazione (o con le eliche confermate tolte) cadono, con l'avviso, solo
//!   le azioni del joypad che possono avviare i motori: Arm, decollo, funzioni ausiliarie;
//! - un flusso che il worker non fa arrivare alla scheda (scheda non nota, trasporto
//!   chiuso, identità da confermare, errori d'invio) è detto al pilota subito
//!   (`PilotStatus::stream_blocked`);
//! - «Spegni i motori», «Disarma», «Atterra» e i modi della fascia partono dalla maniglia,
//!   senza aspettare il giro: arrivano al worker anche con il thread in ritardo o fermo; i
//!   modi del selettore «Modo» partono anche loro dalla maniglia, ma solo se il selettore
//!   vale per l'ultimo giro (task 36), quindi mai con il thread fermo;
//! - un panico dentro un giro ferma il thread: il flusso si ferma, lo stato lo dice
//!   (`PilotStatus::fault`) e interviene il failsafe della scheda (livello 3 della spec),
//!   che il cancello vuole acceso. Continuare con uno stato rotto potrebbe mandare levette
//!   sbagliate: fermarsi è il lato sicuro. «Spegni i motori», «Disarma», «Atterra» e i modi
//!   della fascia continuano a partire, e lo stato copia dal worker il segno dell'arresto e
//!   i comandi.
//!
//! Il segno dell'arresto non confermato (`Shared::kill_unconfirmed`) resta del worker: lo
//! tolgono solo un arresto più nuovo accettato o la presa visione (`acknowledge_kill`). Il
//! runtime lo copia nello stato e ci aggiunge quello che l'HEARTBEAT della stessa scheda
//! dice dopo (`KillFollowUp`): motori spenti, arresto rimandato o perché non si rimanda.
//! Regole del rinvio (piano, task 18, «Rinvio dell'arresto dopo un'interruzione», con i
//! minori m-i … m-l del giro 5 della revisione dell'unione 0.1.4):
//! - si rimandano solo le cause di una strada persa (`LinkLost`, `LinkReopened`,
//!   `NoAnswer`) dopo un ritorno visto (l'identità tornata da confermare e poi
//!   confermata), alla stessa scheda con lo stesso UID (un UID noto: una scheda che non lo
//!   dà non si dimostra la stessa), che il primo HEARTBEAT dopo il ritorno dice armata,
//!   entro `KILL_RESEND_MAX_AGE` dalla pressione (l'ora della pressione, presa quando la
//!   maniglia lo manda, non quella del giro che lo vede né `KillUnconfirmed::at`, che è
//!   l'ora del segno) e senza un'altra azione del pilota dopo, mandata o tentata (un
//!   cambio di modo dal joypad o dallo schermo, Arma / disarma, la ripresa del comando, un
//!   altro «Spegni i motori»);
//! - `Refused` (la scheda l'ha rifiutato), `BoardChanged` e `UserReset` (Collega o Scollega
//!   da qui) non si rimandano mai e non hanno seguito: si mostra il segno com'è, anche se
//!   l'HEARTBEAT dice già lo stato;
//! - un rinvio è una volta sola: un rinvio non confermato non si rimanda di nuovo;
//! - un ACCEPTED arrivato tardi non toglie il segno (worker): la verità è l'HEARTBEAT.

use std::borrow::Cow;
use std::cell::RefCell;
use std::collections::{HashMap, VecDeque};
use std::panic::{self, AssertUnwindSafe};
use std::path::PathBuf;
use std::sync::atomic::{AtomicU32, AtomicU64, Ordering};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::thread;
use std::time::{Duration, Instant};

use crossbeam_channel::{Receiver, Sender};
use mavlink::dialects::ardupilotmega::{MavParamType, MavState};

use crate::checks::{Doubt, ParamLookup};
use crate::link::{
    BoardIdentity, BoardUid, Command, CommandRecord, Gcs, KillCause, KillUnconfirmed, LinkState,
    ManualStats, Mute, Shared,
};
use crate::params::Download;
use crate::sim::DebugLog;
use crate::vehicle::{BeatArrival, EchoArrival};

use super::bench::{can_record_pass, raw_still, BenchObs, BenchStep, OVERRIDES_CLEARED};
use super::bench_run::BenchIdentity;
use super::board::{BoardModel, FirstLive};
use super::config::{
    fingerprint, BenchPass, BenchSteps, ConfigError, InstallFacts, PadConfig, PadStore, PassFacts,
    StepProgress, BENCH_WITHDRAWN, BENCH_WITHDRAWN_IN_FILE,
};
use super::gestures::{GestureEngine, GestureProgress};
use super::input::PadSlot;
use super::preflight::{
    activation_blockers, arm_blockers, echo_verdict, gate, identity_item, preflight, BenchState,
    CheckId, CheckItem, EchoInputs, EchoVerdict, EchoWindow, GateItem, InstallState,
    PreflightInputs,
};
use super::safety::{
    next_command_id, ArmedEntry, FallbackKind, SafetyInputs, SafetyState, Supervisor, VehicleFacts,
    NOT_ACTIVE, SCREEN_TAKEOFF_OVERRIDDEN,
};
use super::shaping::{axes_finite, to_units, Shaper, ShapingConfig};
use super::{
    pad_health, Action, Activation, ButtonMap, CommandId, CommandResult, DriveMode, FlightMode,
    Intent, Interruption, ManualControl, PadButton, PadHealth, PadInfo, PadSnapshot, Sticks,
    VehicleCommand, ARMED_FRESH, AXES, BENCH_MUTE_MAX, GUIDED_MODE, LIFE_SILENCE, SEND_PERIOD,
};

/// Avvisi tenuti nello stato, i più recenti.
pub const NOTICES_KEPT: usize = 20;
/// Comandi mostrati nello stato, gli ultimi.
pub const COMMANDS_SHOWN: usize = 10;
/// La cronologia della prova al banco tiene almeno questo tempo: una voce esce solo più
/// vecchia di tanto (scelta della procedura).
pub const TIMELINE_SPAN: Duration = Duration::from_secs(30);
/// Un «Spegni i motori» non confermato si rimanda solo se la pressione è di al più questo
/// tempo prima (scelta della procedura).
pub const KILL_RESEND_MAX_AGE: Duration = Duration::from_secs(5);
/// La vibrazione del supervisore: forza dei due motori e durata (scelte della procedura).
const RUMBLE_STRENGTH: f32 = 0.6;
const RUMBLE_FOR: Duration = Duration::from_millis(300);
/// RC_CHANNELS vale per l'eco se arrivato da non più di tanto (`bench::ECHO_RECENT`).
const ECHO_FRESH: Duration = super::bench::ECHO_RECENT;
/// Pressioni di «Spegni i motori» ricordate per il rinvio.
const KILLS_KEPT: usize = 8;
/// `MAV_STATE_CRITICAL`: un failsafe attivo.
const CRITICAL: u8 = MavState::MAV_STATE_CRITICAL as u8;

/// La frase di `bench_blockers` con la mappa di SDL vuota.
pub const NO_SDL_MAPPING: &str = "Il joypad non ha una mappa di SDL valida (il motivo è \
     nell'avviso del lettore): la prova al banco non si potrebbe registrare";
/// L'avviso della decisione 29, a scheda disarmata.
pub const MAPPING_CHANGED: &str = "La mappa del joypad è cambiata: rifai la prova al banco";
/// Il blocco del joypad finto con un collegamento che non è il simulatore: mai il joypad
/// finto verso una scheda vera.
pub const FAKE_PAD_SIM_ONLY: &str =
    "Il joypad finto comanda solo il simulatore: collegati al simulatore";
/// I motivi di «Attiva» e «Disattiva» che non valgono con il thread del pilota fermo.
pub const PILOT_STOPPED: &str = "Pilota fermo: riavvia G-Controller";
/// Il motivo di «Attiva» prima del primo giro del pilota: nessun blocco è ancora noto.
pub const PILOT_STARTING: &str = "Il pilota non ha ancora fatto il primo giro";
/// La coda dell'avviso di «Arma» o «Decolla» premuti mentre il pilota era fermo
/// (`late_intent`).
pub const INTENT_LATE: &str = "non preso: il pilota era fermo, premi di nuovo";
/// Il joypad scelto non si cambia a joypad attivato: con la scheda armata il cambio
/// varrebbe come un joypad perso (decisione 29). Il testo dice per cosa è attivato.
pub const PAD_CHANGE_BENCH: &str =
    "Joypad attivato per la prova al banco: disattivalo per cambiarlo";
/// Il joypad scelto non si cambia con il joypad attivato per il volo.
pub const PAD_CHANGE_FLIGHT: &str = "Joypad attivato per il volo: disattivalo per cambiarlo";
/// Il rifiuto della prova al banco fatta con il joypad finto.
pub const FAKE_PAD_PASS: &str = "La prova fatta con il joypad finto non vale per il joypad vero";
/// Il rifiuto della prova al banco fatta con il simulatore.
pub const SIMULATOR_PASS: &str = "La prova fatta con il simulatore non vale per la scheda vera";
/// Il rifiuto della prova al banco quando il joypad, la sua configurazione, la scheda o la
/// revisione di sicurezza non sono più quelli fissati all'avvio della prova.
pub const BENCH_CHANGED: &str = "Il joypad, la sua configurazione, la scheda o la revisione di \
     sicurezza non sono più quelli dell'inizio della prova: rifalla dal passo 1";
/// Perché non si sa per che cosa varrebbe la prova: nessun joypad scelto.
pub const BENCH_NO_PAD: &str = "Nessun joypad scelto";
/// Perché non si sa per che cosa varrebbe la prova: la configurazione non si legge.
pub const BENCH_NO_CONFIG: &str = "La configurazione del joypad non si legge";
/// Perché non si sa per che cosa varrebbe la prova: la scheda non è riconosciuta.
pub const BENCH_NO_BOARD: &str = "La scheda non ha ancora confermato la sua identità \
     (AUTOPILOT_VERSION e un HEARTBEAT dopo)";

/// Come si avvia il runtime.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RuntimeOptions {
    /// Avvio con `--sim`: il controllo 11 (installazione) non si fa.
    pub sim: bool,
    /// Le funzioni ausiliarie permesse (`Profile.aux`).
    pub aux: Vec<u16>,
    /// Il joypad è quello finto (`--sim` senza `--sdl`): si attiva solo con il
    /// collegamento al simulatore (`LinkStats::simulator`), lo spegne un collegamento che
    /// non lo è, e nessuna prova al banco si registra con lui.
    pub fake_pad: bool,
}

/// Quello che l'HEARTBEAT della stessa scheda dice dopo un «Spegni i motori» non
/// confermato, e cosa ne ha fatto il runtime. La fascia (task 19) lo mostra con il segno.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum KillFollowUp {
    /// La stessa scheda si dice disarmata: i motori sono spenti. `after_return`: dopo
    /// un'interruzione del collegamento.
    MotorsOff { after_return: bool },
    /// Rimandato alla stessa scheda tornata armata, come comando nuovo con questo numero.
    Resent(CommandId),
    /// Non rimandato, con il perché.
    NotResent(&'static str),
}

impl KillFollowUp {
    /// Il testo per l'interfaccia.
    pub fn text(&self) -> String {
        match self {
            KillFollowUp::MotorsOff { after_return: true } => {
                "Motori spenti dopo il ritorno della scheda".into()
            }
            KillFollowUp::MotorsOff {
                after_return: false,
            } => "Motori spenti: l'HEARTBEAT della scheda la dice disarmata".into(),
            KillFollowUp::Resent(_) => {
                "«Spegni i motori» rimandato alla stessa scheda, tornata armata".into()
            }
            KillFollowUp::NotResent(why) => format!("«Spegni i motori» non rimandato: {why}"),
        }
    }
}

/// Perché un arresto non si rimanda.
const NOT_RESENT_STALE: &str = "la pressione è di più di 5 s fa (scelta della procedura)";
const NOT_RESENT_SUPERSEDED: &str = "dopo la pressione hai dato un altro comando";
const NOT_RESENT_BOARD_CHANGED: &str = "la scheda è cambiata";
const NOT_RESENT_NO_RETURN: &str =
    "la scheda risponde ed è armata, ma non ha confermato: premi di nuovo «Spegni i motori»";
const NOT_RESENT_AGAIN: &str = "era già un rinvio";
const NOT_RESENT_NO_UID: &str =
    "la scheda non dà un UID, e non si può dimostrare che sia la stessa";

/// L'ultimo gesto riconosciuto dal motore: l'azione, l'ora del giro e se era nella prova
/// a secco, dove il gesto si riconosce e non agisce mai.
#[derive(Debug, Clone, PartialEq)]
pub struct LastGesture {
    pub action: Action,
    pub at: Instant,
    pub dry: bool,
}

/// Lo stato pubblicato dal thread, a ogni giro.
#[derive(Debug, Clone)]
pub struct PilotStatus {
    pub state: SafetyState,
    pub activation: Option<Activation>,
    pub countdown: Option<Duration>,
    pub health: PadHealth,
    pub snapshot: Option<PadSnapshot>,
    pub pads: Vec<PadInfo>,
    pub reader_error: Option<String>,
    pub shaped: Sticks,
    pub sent: Option<ManualControl>,
    pub drive: DriveMode,
    pub drive_blend: f32,
    pub progress: Vec<GestureProgress>,
    pub last_gesture: Option<LastGesture>,
    /// I pulsanti giù che il motore dei gesti ignora finché non si rilasciano
    /// (`GestureEngine::muted`): già giù quando ha cominciato a riconoscere i gesti
    /// (attivazione, entrata o uscita dalla prova a secco, ripresa dopo un buco, mappa
    /// nuova) o resi muti da una perdita. Vuoto quando i gesti non si riconoscono.
    pub muted: Vec<PadButton>,
    pub dry_run: bool,
    pub props_off: bool,
    /// Le voci del cancello dei parametri, più «Identità della scheda confermata».
    pub gate: Vec<GateItem>,
    pub preflight: Vec<CheckItem>,
    pub flight_blockers: Vec<String>,
    pub bench_blockers: Vec<String>,
    /// I blocchi dell'armamento che il supervisore ha ricevuto nel giro (gli stessi del
    /// gesto «Arma / disarma»: i controlli prima del volo, quelli comuni come una
    /// calibrazione in corso, e gli override scartati); vuoto: il gesto arma.
    pub arm_blockers: Vec<String>,
    /// Perché l'attivazione per il volo adesso non varrebbe, a parole
    /// (`Supervisor::activate_blocker`, con gli ingressi del giro): il pilota fermo, il
    /// joypad già attivato, il primo di `flight_blockers`, il joypad senza segnale di vita.
    /// `None`: l'intento passa.
    pub activate_blocker: Option<String>,
    /// Quello che l'attivazione per il volo farebbe oltre a far partire il flusso
    /// (`Supervisor::activate_effect`; le parole sono `ArmedEntry::text`): con la scheda
    /// armata o d'armamento ignoto Loiter se serve, il disarmo normale e il ripiego dopo
    /// l'attesa. `None` senza effetto o con l'attivazione bloccata. La pagina lo rimanda
    /// nell'intento (`Intent::Activate`) come l'effetto confermato.
    pub activate_effect: Option<ArmedEntry>,
    /// Come `activate_blocker`, per l'attivazione per la prova al banco
    /// (`Activation::Bench`, con gli stessi controlli dell'intento): la scheda «Prova al
    /// banco» lo mostra accanto a «Attiva per la prova».
    pub bench_activate_blocker: Option<String>,
    /// Come `activate_effect`, per l'attivazione per la prova al banco.
    pub bench_activate_effect: Option<ArmedEntry>,
    /// Perché la disattivazione adesso non varrebbe, a parole
    /// (`Supervisor::deactivate_blocker`); `None`: l'intento passa.
    pub deactivate_blocker: Option<String>,
    /// Perché «Arma» della schermata di volo adesso non varrebbe, a parole
    /// (`Supervisor::screen_arm_refusal`, o una calibrazione in corso, o gli override
    /// scartati dalla scheda: `Pilot::screen_block`); `None`: l'intento `Intent::Arm` passa.
    pub screen_arm_blocker: Option<String>,
    /// Come `screen_arm_blocker`, per «Decolla» (`Supervisor::screen_takeoff_refusal`).
    pub screen_takeoff_blocker: Option<String>,
    /// Perché il selettore «Modo» della schermata di volo adesso non varrebbe, a parole
    /// (`Supervisor::screen_mode_refusal`, il controllo del gesto del modo); `None`: un modo
    /// dallo schermo vale. Il modo parte dalla maniglia (`Intent::SetMode`), come la fascia.
    pub screen_mode_blocker: Option<String>,
    /// I modi del selettore «Modo»: quelli della mappa dei pulsanti in uso
    /// (`ButtonMap::modes`), una lista sola con il joypad; vuota senza una configurazione
    /// caricata.
    pub screen_modes: Vec<FlightMode>,
    /// L'ultimo cambio di modo (un modo o il Guided, da chiunque) accettato che l'HEARTBEAT
    /// fresco ha poi mostrato (task 36, I3): da lì la pagina non dice più «chiesto» né «in
    /// attesa dell'HEARTBEAT», anche se la scheda cambia modo da sola (un failsafe).
    pub mode_confirmed: Option<CommandId>,
    /// Perché la prova a secco adesso non si accenderebbe, a parole
    /// (`Supervisor::dry_run_blocker`, con gli ingressi del giro); `None`: l'intento
    /// `DryRun(true)` passa.
    pub dry_run_blocker: Option<String>,
    pub echo: EchoVerdict,
    /// L'uscita che `echo` ha confrontato (`EchoInputs::sent`): la tabella dell'eco della
    /// scheda «Levette» mostra il confronto con i suoi stessi ingressi.
    pub echo_sent: Option<ManualControl>,
    /// RC_CHANNELS 1-4 che `echo` ha confrontato, solo se recenti (`ECHO_FRESH`); `None`
    /// senza RC_CHANNELS o con l'ultimo troppo vecchio.
    pub echo_rc: Option<[u16; 4]>,
    /// Gli invii di MANUAL_CONTROL partiti dal worker, letti in questo giro.
    pub manual: ManualStats,
    pub board: Option<BoardModel>,
    pub bench_valid: Option<bool>,
    /// Perché la prova al banco salvata non vale (`PadConfig::bench_invalid`), a parole;
    /// `None` se vale o se non si sa.
    pub bench_invalid: Option<String>,
    /// La scheda è la SITL (ha parametri `SIM_*`); `None` finché lo scaricamento dei
    /// parametri non è completo: fino ad allora non si sa.
    pub board_is_sitl: Option<bool>,
    /// Gli ultimi `NOTICES_KEPT` avvisi, con l'ora.
    pub notices: VecDeque<(Instant, String)>,
    /// Gli ultimi `COMMANDS_SHOWN` comandi al veicolo con il loro esito.
    pub commands: Vec<CommandRecord>,
    /// La cronologia della prova al banco: almeno `TIMELINE_SPAN`.
    pub timeline: VecDeque<BenchObs>,
    /// Voci registrate dall'avvio: la prima voce di `timeline` è la n. `timeline_seq − len`.
    pub timeline_seq: u64,
    /// Lo stato di prima della cronologia: per ogni tipo di voce che il giro registra solo
    /// quando cambia e che un giudice nuovo riceve come stato di prima (salute, levette
    /// sagomate, assi grezzi, guida), la più
    /// recente già uscita da `timeline`, con il suo istante, in ordine di istanti. Una prova
    /// che parte con lo stato fermo da oltre `TIMELINE_SPAN` lo riceve da qui
    /// (`BenchRun::seed`): senza, la guida e la salute restavano ignote e il passo 1 non
    /// partiva mai.
    pub timeline_base: Vec<BenchObs>,
    /// La configurazione del joypad scelto non si carica (decisione 25): il testo con
    /// `Display`.
    pub config_error: Option<ConfigError>,
    /// Decisione 29: la mappa (o il GUID) del joypad attivato è cambiata con la scheda
    /// armata o d'armamento ignoto; il joypad vale come perso finché non torna.
    pub mapping_changed: bool,
    pub ticks: u64,
    pub late_ticks: u64,
    /// Lo stato d'armamento letto dal runtime: `None` con l'HEARTBEAT più vecchio di
    /// `ARMED_FRESH`, il collegamento non `Connected` o un Arm del supervisore in attesa.
    pub armed: Option<bool>,
    /// Il segno dell'arresto non confermato del worker, copiato al giro in cui compare: la
    /// fascia (task 19) lo mostra finché c'è, con `KillUnconfirmed::text`.
    pub kill_unconfirmed: Option<KillUnconfirmed>,
    /// Quello che il runtime sa dopo il segno (motori spenti, rinvio), per il suo `id`.
    pub kill_follow_up: Option<(CommandId, KillFollowUp)>,
    /// Un parametro del cancello è incerto (`Doubt::Uncertain`): la pagina offre «Rileggi i
    /// parametri» (`PilotHandle::reread_params`).
    pub reread_params: bool,
    /// Il thread del pilota si è fermato per un errore interno: il flusso non parte più e
    /// interviene il failsafe della scheda.
    pub fault: Option<String>,
    /// Il ripiego che partirà allo scadere di `countdown` (`Supervisor::planned_fallback`):
    /// `None` senza un conto alla rovescia e con il collegamento non `Connected`.
    pub planned_fallback: Option<FallbackKind>,
    /// Il collegamento è il simulatore (`LinkStats::simulator`).
    pub on_simulator: bool,
    /// Il flusso del joypad parte ma il worker non lo fa arrivare alla scheda, con il
    /// motivo: la fascia lo mostra finché il flusso non torna a passare.
    pub stream_blocked: Option<String>,
    /// A scheda disarmata le levette vanno neutre, con il motivo (una voce del cancello in
    /// dubbio, l'identità della scheda da riconfermare): tornano vive appena passa.
    pub neutral_hold: Option<String>,
    /// Il modello della scheda con cui la forma compensa le zone morte (l'ultimo noto
    /// della scheda seguita; `None`: nessuna compensazione, [`NO_COMPENSATION`]).
    pub compensation: Option<BoardModel>,
    /// Vero se la forma toglie l'expo dall'imbardata perché la scheda ne applica già una
    /// (`PILOT_Y_EXPO` ≠ 0, l'ultimo noto della scheda seguita).
    pub board_yaw_expo: bool,
}

impl PilotStatus {
    fn new() -> PilotStatus {
        PilotStatus {
            state: SafetyState::Off,
            activation: None,
            countdown: None,
            planned_fallback: None,
            on_simulator: false,
            health: PadHealth::Absent,
            snapshot: None,
            pads: Vec::new(),
            reader_error: None,
            shaped: NEUTRAL_STICKS,
            sent: None,
            drive: DriveMode::Normal,
            drive_blend: 0.0,
            progress: Vec::new(),
            last_gesture: None,
            muted: Vec::new(),
            dry_run: false,
            props_off: false,
            gate: Vec::new(),
            preflight: Vec::new(),
            flight_blockers: Vec::new(),
            arm_blockers: Vec::new(),
            bench_blockers: Vec::new(),
            activate_blocker: Some(PILOT_STARTING.into()),
            activate_effect: None,
            bench_activate_blocker: Some(PILOT_STARTING.into()),
            bench_activate_effect: None,
            deactivate_blocker: Some(NOT_ACTIVE.into()),
            screen_arm_blocker: Some(PILOT_STARTING.into()),
            screen_takeoff_blocker: Some(PILOT_STARTING.into()),
            screen_mode_blocker: Some(PILOT_STARTING.into()),
            screen_modes: Vec::new(),
            mode_confirmed: None,
            dry_run_blocker: Some(PILOT_STARTING.into()),
            echo: EchoVerdict::default(),
            echo_sent: None,
            echo_rc: None,
            manual: ManualStats::default(),
            board: None,
            bench_valid: None,
            bench_invalid: None,
            board_is_sitl: None,
            notices: VecDeque::new(),
            commands: Vec::new(),
            timeline: VecDeque::new(),
            timeline_seq: 0,
            timeline_base: Vec::new(),
            config_error: None,
            mapping_changed: false,
            ticks: 0,
            late_ticks: 0,
            armed: None,
            kill_unconfirmed: None,
            kill_follow_up: None,
            reread_params: false,
            fault: None,
            stream_blocked: None,
            neutral_hold: None,
            compensation: None,
            board_yaw_expo: false,
        }
    }

    /// Perché il joypad scelto adesso non si cambia; `None` se si può.
    pub fn pad_change_blocker(&self) -> Option<&'static str> {
        if self.fault.is_some() {
            Some(PILOT_STOPPED)
        } else {
            match self.activation {
                Some(Activation::Bench) => Some(PAD_CHANGE_BENCH),
                Some(Activation::Flight) => Some(PAD_CHANGE_FLIGHT),
                None => None,
            }
        }
    }

    /// Perché la configurazione adesso non si cambia (lo stesso controllo delle scritture
    /// di `PilotHandle`): `PilotStopped` con il thread fermo, `Armed` con la scheda armata
    /// o d'armamento ignoto; `None` se si può.
    pub fn config_blocker(&self) -> Option<ConfigError> {
        if self.fault.is_some() {
            Some(ConfigError::PilotStopped)
        } else if self.armed != Some(false) {
            Some(ConfigError::Armed)
        } else {
            None
        }
    }

    /// Perché la configurazione adesso non si salva (`PilotHandle::save_config`): quello di
    /// `config_blocker` e, in più, `Active` con il joypad attivato, perché la forma del
    /// flusso non cambia mentre si manda; `None` se si può. La registrazione della prova al
    /// banco non lo usa: si registra proprio a joypad attivato per il banco.
    pub fn config_edit_blocker(&self) -> Option<ConfigError> {
        self.config_blocker()
            .or_else(|| self.activation.is_some().then_some(ConfigError::Active))
    }

    /// Il thread del pilota fermo per `text`: niente si attiva né si disattiva più.
    fn stop(&mut self, text: String) {
        self.fault = Some(text);
        self.activate_blocker = Some(PILOT_STOPPED.into());
        self.activate_effect = None;
        self.bench_activate_blocker = Some(PILOT_STOPPED.into());
        self.bench_activate_effect = None;
        self.deactivate_blocker = Some(PILOT_STOPPED.into());
        self.dry_run_blocker = Some(PILOT_STOPPED.into());
    }

    fn notice(&mut self, now: Instant, text: String) {
        if self.notices.len() >= NOTICES_KEPT {
            self.notices.pop_front();
        }
        self.notices.push_back((now, text));
    }

    fn record(&mut self, o: BenchObs) {
        self.timeline_seq += 1;
        self.timeline.push_back(o);
    }

    /// Toglie le voci più vecchie di `TIMELINE_SPAN` a `now`; quelle di stato restano in
    /// `timeline_base`, la più recente per tipo.
    fn prune(&mut self, now: Instant) {
        while let Some(o) = self
            .timeline
            .pop_front_if(|o| now.saturating_duration_since(o.at()) > TIMELINE_SPAN)
        {
            if is_state(&o) {
                let kind = std::mem::discriminant(&o);
                match self
                    .timeline_base
                    .iter_mut()
                    .find(|b| std::mem::discriminant(*b) == kind)
                {
                    Some(b) if b.at() <= o.at() => *b = o,
                    Some(_) => {}
                    None => self.timeline_base.push(o),
                }
                self.timeline_base.sort_by_key(BenchObs::at);
            }
        }
    }
}

/// Una voce di stato: il giro la registra solo quando cambia, e vale finché non ne arriva
/// un'altra dello stesso tipo.
fn is_state(o: &BenchObs) -> bool {
    matches!(
        o,
        BenchObs::Health { .. }
            | BenchObs::Shaped { .. }
            | BenchObs::Raw { .. }
            | BenchObs::Drive { .. }
    )
}

/// Le levette ferme.
const NEUTRAL_STICKS: Sticks = Sticks {
    pitch: 0.0,
    roll: 0.0,
    climb: 0.0,
    yaw: 0.0,
};

/// La prossima scadenza del giro: `prev + period`; se è già passata a `now`, il primo
/// multiplo di `period` da `prev` dopo `now`. I giri persi non si recuperano a raffica.
pub fn next_deadline(prev: Instant, now: Instant, period: Duration) -> Instant {
    let next = prev + period;
    if next > now || period.is_zero() {
        return next;
    }
    let behind = now.saturating_duration_since(prev).as_nanos();
    let step = period.as_nanos();
    let periods = u32::try_from(behind / step + 1).unwrap_or(u32::MAX);
    prev + period.saturating_mul(periods)
}

/// I giri saltati fra la scadenza `prev` e la prossima `next`.
fn missed_ticks(prev: Instant, next: Instant, period: Duration) -> u32 {
    let gap = next.saturating_duration_since(prev).as_nanos();
    let step = period.as_nanos().max(1);
    u32::try_from(gap / step)
        .unwrap_or(u32::MAX)
        .saturating_sub(1)
}

/// Un messaggio al thread.
enum Msg {
    /// Un intento, con l'ora della pressione (`Inner::press_time`): «Arma» e «Decolla»
    /// vecchi cadono (`late_intent`).
    Intent(Intent, Instant),
    /// Un comando che la maniglia ha già mandato al worker (`PilotHandle::send`): il giro
    /// lo segue come i suoi (esiti, avvisi, regole del rinvio dell'arresto). L'ora è quella
    /// della pressione, non quella del giro che lo vede.
    Sent(CommandId, VehicleCommand, Instant),
    /// Un modo del selettore non partito, con il perché (`PilotHandle::direct`).
    ModeRefused(FlightMode, &'static str),
}

/// Quello che sta sotto il lucchetto dei comandi diretti (`Inner::directs`).
struct Directs {
    /// I comandi diretti mandati: il giro li conta con i messaggi.
    sent: u64,
    /// Perché il selettore «Modo» della schermata non vale (`None`: vale), scritto dal giro
    /// prima dei suoi invii e letto da `PilotHandle::direct` per `Intent::ScreenMode`
    /// (task 36, m1): un modo del selettore va al worker prima dei comandi del giro che ha
    /// cambiato lo stato (un ripiego li segue sul filo e vince) o non parte.
    screen_mode: Option<&'static str>,
}

/// Lo stato condiviso fra il thread e le maniglie.
struct Inner {
    status: Mutex<PilotStatus>,
    /// Il registro di debug del simulatore, se c'è (`PilotHandle::set_debug_log`).
    debug: Mutex<Option<DebugLog>>,
    tx: Sender<Msg>,
    store: Arc<Mutex<PadStore>>,
    gcs: Gcs,
    slot: Arc<PadSlot>,
    /// I numeri dei comandi, condivisi con il supervisore del thread.
    ids: Arc<AtomicU32>,
    /// I comandi diretti mandati dalla maniglia (`PilotHandle::direct`). Il lucchetto
    /// tiene insieme l'invio al worker e il messaggio al giro: il giro legge i messaggi
    /// e il conto sotto lo stesso lucchetto (`turn`), e lo riprende per mandare il Guided
    /// del decollo dallo schermo, che non parte se intanto è arrivato un comando diretto
    /// (task 32, giro 3, M2). Tiene anche il motivo del selettore «Modo» (task 36).
    directs: Mutex<Directs>,
    /// Il joypad è quello finto (`RuntimeOptions::fake_pad`).
    fake_pad: bool,
    /// Cresce a ogni `Intent::ConfigChanged` (dopo ogni salvataggio della configurazione
    /// da G-Controller): il runtime ricarica la configurazione solo allora.
    config_version: AtomicU64,
    /// L'ultima impronta calcolata da `PilotHandle::bench_identity`, per non rileggere il
    /// file della configurazione a ogni fotogramma (m-4 della ri-revisione del task 25).
    print: Mutex<Option<PrintCache>>,
    /// Le prove smentite, condivise con il thread: vedi `Disproved`.
    disproved: Disproved,
    /// L'ora virtuale delle prove a passi (`PilotStepper::set_clock`): senza, vale quella
    /// vera.
    #[cfg(feature = "test-hooks")]
    clock: Mutex<Option<Instant>>,
}

/// Le prove al banco smentite dopo il salvataggio, come GUID del joypad e impronta della
/// prova ([`Disproof`], n3-1 della ri-revisione 3 del task 25): `PilotHandle::withdraw_bench_pass`
/// le segna prima di scrivere il file, e il thread non fa valere una prova con quella coppia
/// (`BENCH_WITHDRAWN`) anche se il file non si è potuto scrivere o è cambiato da fuori. Solo
/// un `record_bench_pass` riuscito per la stessa coppia la toglie. Vale finché G-Controller
/// resta aperto.
type Disproved = Arc<Mutex<Vec<Disproof>>>;

/// Una prova smentita: il GUID del joypad, l'impronta della prova e se il file la tiene
/// ancora (l'ultima rimozione non è riuscita: n4-3 della ri-revisione 4 del task 25). Con
/// il file che la può tenere «Volo» dice che al prossimo avvio potrebbe valere di nuovo
/// (`BENCH_WITHDRAWN_IN_FILE`).
#[derive(Debug, Clone, PartialEq, Eq)]
struct Disproof {
    guid: String,
    print: u64,
    in_file: bool,
}

impl Disproof {
    fn is(&self, guid: &str, print: u64) -> bool {
        self.guid == guid && self.print == print
    }
}

/// L'impronta della configurazione salvata del joypad `guid` (con il nome `name`) e della
/// mappa di SDL `mapping`, calcolata alla versione `version` della configurazione; `None`
/// se la configurazione non si caricava.
struct PrintCache {
    guid: String,
    name: String,
    mapping: String,
    version: u64,
    print: Option<u64>,
}

impl Inner {
    /// L'ora di una pressione dallo schermo: adesso, non l'ora del giro che la vedrà.
    fn press_time(&self) -> Instant {
        #[cfg(feature = "test-hooks")]
        if let Some(t) = *lock(&self.clock) {
            return t;
        }
        Instant::now()
    }
}

fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(PoisonError::into_inner)
}

/// La maniglia del runtime: l'interfaccia legge lo stato e manda intenti. Nessun metodo
/// aspetta il thread del pilota.
#[derive(Clone)]
pub struct PilotHandle {
    inner: Arc<Inner>,
}

impl PilotHandle {
    /// L'ultimo stato pubblicato. Con il thread fermo (`PilotStatus::fault`) il segno
    /// dell'arresto non confermato e i comandi si leggono dal worker, che li tiene ancora:
    /// la fascia non resta con quelli di prima del panico.
    pub fn status(&self) -> PilotStatus {
        let mut s = lock(&self.inner.status).clone();
        if s.fault.is_some() {
            let (mark, shown) = self.inner.gcs.read(|sh| {
                let skip = sh.commands.len().saturating_sub(COMMANDS_SHOWN);
                (
                    sh.kill_unconfirmed,
                    sh.commands.iter().skip(skip).cloned().collect::<Vec<_>>(),
                )
            });
            s.kill_unconfirmed = mark;
            s.commands = shown;
        }
        s
    }

    /// Il registro di debug del simulatore (`FakeVehicle::debug_log`): con `Some` ogni
    /// intento mandato si scrive; con `None` (un'altra scheda) niente.
    pub fn set_debug_log(&self, log: Option<DebugLog>) {
        *lock(&self.inner.debug) = log;
    }

    /// Un intento dallo schermo. «Spegni i motori», «Disarma» e i cambi di modo partono subito
    /// verso il worker, da qui: non aspettano il giro e partono anche con il thread fermo (il
    /// giro li segue per gli esiti e per il rinvio dell'arresto). Gli altri li tratta il
    /// prossimo giro; con il thread fermo lo stato lo dice già (`PilotStatus::fault`).
    pub fn send(&self, i: Intent) {
        self.dispatch(i);
        // Il registro dopo l'invio, mai prima: l'osservazione non ritarda un comando. La
        // maniglia si copia fuori dal lucchetto, così la scrittura su disco non lo tiene.
        let log = lock(&self.inner.debug).clone();
        if let Some(log) = log {
            log.event(&format!("intento mandato dallo schermo: {i:?}"));
        }
    }

    fn dispatch(&self, i: Intent) {
        match i {
            Intent::Kill => self.direct(VehicleCommand::ForceDisarm, false),
            Intent::SetMode(m) => self.direct(VehicleCommand::SetMode(m), false),
            Intent::ScreenMode(m) => self.direct(VehicleCommand::SetMode(m), true),
            Intent::Disarm => self.direct(VehicleCommand::Disarm, false),
            other => {
                if matches!(other, Intent::ConfigChanged) {
                    self.inner.config_version.fetch_add(1, Ordering::SeqCst);
                }
                let at = self.inner.press_time();
                let _ = self.inner.tx.send(Msg::Intent(other, at));
            }
        }
    }

    /// Manda `cmd` al worker con un numero nuovo e lo dice al giro, sotto il lucchetto
    /// dei comandi diretti (`Inner::directs`). Un modo del selettore (`gated`) parte solo se
    /// il selettore vale per l'ultimo giro (`Directs::screen_mode`, sotto lo stesso
    /// lucchetto); altrimenti niente parte e il giro lo dice (`Msg::ModeRefused`).
    fn direct(&self, cmd: VehicleCommand, gated: bool) {
        let at = self.inner.press_time();
        let mut d = lock(&self.inner.directs);
        if let (true, Some(why), VehicleCommand::SetMode(m)) = (gated, d.screen_mode, cmd) {
            let _ = self.inner.tx.send(Msg::ModeRefused(m, why));
            return;
        }
        let id = next_command_id(&self.inner.ids);
        self.inner.gcs.send(Command::Vehicle { id, cmd });
        let _ = self.inner.tx.send(Msg::Sent(id, cmd, at));
        d.sent += 1;
    }

    /// Sceglie il joypad (`None`: nessuno). La configurazione si carica al prossimo giro.
    pub fn select_pad(&self, guid: Option<String>) {
        self.inner.slot.select(guid);
    }

    /// La configurazione del joypad scelto, come sta nell'archivio; `None` senza un joypad
    /// scelto o con la configurazione che non si carica (`PilotStatus::config_error`).
    pub fn config(&self) -> Option<PadConfig> {
        let (guid, name) = self.selected_pad()?;
        lock(&self.inner.store).load(&guid, &name).ok()
    }

    /// Salva la configurazione: `Armed` con la scheda armata o d'armamento ignoto,
    /// `PilotStopped` con il thread fermo, `Active` con il joypad attivato
    /// (`PilotStatus::config_edit_blocker`), e gli errori di `PadStore::save`, che rifiuta
    /// con il motivo ogni valore fuori dai limiti della procedura. Salvata, il runtime la
    /// ricarica.
    pub fn save_config(&self, c: PadConfig) -> Result<(), ConfigError> {
        if let Some(e) = self.status().config_edit_blocker() {
            return Err(e);
        }
        lock(&self.inner.store).save(&c)?;
        self.send(Intent::ConfigChanged);
        Ok(())
    }

    /// Salva solo la forma delle levette sopra la configurazione che sta ADESSO
    /// nell'archivio (letta qui, sotto il blocco dell'archivio): la prova al banco, i
    /// pulsanti o altro registrati dopo l'apertura di una bozza non si perdono e non
    /// tornano indietro. Stessi rifiuti di `save_config`; `NoSdlMapping` senza un joypad
    /// scelto.
    pub fn save_shaping(&self, shaping: ShapingConfig) -> Result<(), ConfigError> {
        self.save_part(|c| c.shaping = shaping)
    }

    /// Salva solo la mappa dei pulsanti, come `save_shaping`: sopra la configurazione che
    /// sta ADESSO nell'archivio, con gli stessi rifiuti; `PadStore::save` la rivalida con
    /// `gestures::validate`.
    pub fn save_buttons(&self, buttons: ButtonMap) -> Result<(), ConfigError> {
        self.save_part(|c| c.buttons = buttons)
    }

    /// Cambia con `change` la configurazione che sta adesso nell'archivio (letta qui, sotto
    /// il blocco dell'archivio) e la salva: i rifiuti di `save_config`, `NoSdlMapping` senza
    /// un joypad scelto.
    fn save_part(&self, change: impl FnOnce(&mut PadConfig)) -> Result<(), ConfigError> {
        if let Some(e) = self.status().config_edit_blocker() {
            return Err(e);
        }
        let (guid, name) = self.selected_pad().ok_or(ConfigError::NoSdlMapping)?;
        let mut store = lock(&self.inner.store);
        let mut c = store.load(&guid, &name)?;
        change(&mut c);
        store.save(&c)?;
        drop(store);
        self.send(Intent::ConfigChanged);
        Ok(())
    }

    /// Registra la prova al banco superata sul joypad in uso: `BenchPass::for_config` sulla
    /// configurazione salvata e sulla mappa di SDL del joypad scelto (`NoSdlMapping` se è
    /// vuota). Mai con la scheda armata o d'armamento ignoto, mai con la SITL, mai prima
    /// che i parametri siano tutti letti (fino ad allora non si sa se è la SITL), mai con
    /// il joypad finto (`FAKE_PAD_PASS`) e mai con il collegamento al simulatore
    /// (`SIMULATOR_PASS`): una prova registrata è del joypad vero su una scheda vera. Mai,
    /// infine, se il joypad, la sua configurazione, la scheda o la revisione di adesso non
    /// sono quelli di `tested`, fissati all'avvio della prova (`BENCH_CHANGED`, o il perché
    /// di adesso non si sa).
    pub fn record_bench_pass(
        &self,
        facts: PassFacts,
        tested: &BenchIdentity,
    ) -> Result<(), ConfigError> {
        let status = self.disarmed()?;
        let sitl = status.board_is_sitl.ok_or(ConfigError::NotRecordable(
            "I parametri della scheda non sono ancora tutti letti: non si sa se è la SITL",
        ))?;
        can_record_pass(sitl).map_err(ConfigError::NotRecordable)?;
        if self.inner.fake_pad {
            return Err(ConfigError::NotRecordable(FAKE_PAD_PASS));
        }
        if self.inner.gcs.read(|s| s.link.simulator) {
            return Err(ConfigError::NotRecordable(SIMULATOR_PASS));
        }
        let (guid, name) = self.selected_pad().ok_or(ConfigError::NoSdlMapping)?;
        let mapping = mapping_of(&status, &guid);
        let board = self.confirmed_board();
        let mut store = lock(&self.inner.store);
        let mut c = store.load(&guid, &name)?;
        let pass = BenchPass::for_config(&c, &mapping, facts)?;
        let now = BenchIdentity::new(&guid, pass.fingerprint(), board?);
        if tested.change(&now).is_some() {
            return Err(ConfigError::NotRecordable(BENCH_CHANGED));
        }
        let print = pass.fingerprint();
        c.bench = Some(pass);
        // La prova intera tiene i passi: quelli salvati uno per uno non servono più.
        c.steps = None;
        store.save(&c)?;
        drop(store);
        // Una prova nuova, salvata, per la stessa coppia: la smentita di prima non vale più.
        lock(&self.inner.disproved).retain(|d| !d.is(&guid, print));
        self.send(Intent::ConfigChanged);
        Ok(())
    }

    /// Salva i passi superati di una prova non finita sul joypad in uso (09/12/2026), così
    /// la prova li riprende alla riapertura di G-Controller: con `progress` senza passi
    /// superati li toglie. Le stesse regole di `record_bench_pass` (mai con la SITL, prima che
    /// i parametri siano letti, con il joypad finto o con il simulatore, mai se il joypad, la
    /// sua configurazione, la scheda o la revisione non sono quelli di `tested`), ma anche a
    /// scheda armata: un passo si supera anche armati, e i passi salvati non cambiano niente
    /// di quello che il runtime applica. Per questo nemmeno `Intent::ConfigChanged`.
    pub fn record_bench_steps(
        &self,
        progress: StepProgress,
        tested: &BenchIdentity,
    ) -> Result<(), ConfigError> {
        let status = self.status();
        let sitl = status.board_is_sitl.ok_or(ConfigError::NotRecordable(
            "I parametri della scheda non sono ancora tutti letti: non si sa se è la SITL",
        ))?;
        can_record_pass(sitl).map_err(ConfigError::NotRecordable)?;
        if self.inner.fake_pad {
            return Err(ConfigError::NotRecordable(FAKE_PAD_PASS));
        }
        if self.inner.gcs.read(|s| s.link.simulator) {
            return Err(ConfigError::NotRecordable(SIMULATOR_PASS));
        }
        let (guid, name) = self.selected_pad().ok_or(ConfigError::NoSdlMapping)?;
        let mapping = mapping_of(&status, &guid);
        if mapping.trim().is_empty() {
            return Err(ConfigError::NoSdlMapping);
        }
        let board = self.confirmed_board();
        let mut store = lock(&self.inner.store);
        let mut c = store.load(&guid, &name)?;
        let print = fingerprint(&c, &mapping);
        let now = BenchIdentity::new(&guid, print, board?);
        if tested.change(&now).is_some() {
            return Err(ConfigError::NotRecordable(BENCH_CHANGED));
        }
        c.steps = (!progress.passed.is_empty()).then(|| BenchSteps::new(progress, print));
        store.save(&c)
    }

    /// I passi superati salvati per `tested` (`record_bench_steps`), se valgono ancora: stesso
    /// joypad, stessa impronta, stessa revisione di sicurezza. `None` se non ce ne sono.
    pub fn bench_steps(&self, tested: &BenchIdentity) -> Result<Option<StepProgress>, ConfigError> {
        let c = lock(&self.inner.store).load(&tested.guid, "")?;
        Ok(c.steps
            .and_then(|s| s.progress_for(tested.fingerprint))
            .filter(|p| !p.passed.is_empty()))
    }

    /// Toglie dal file la prova al banco salvata per `tested`, quando un passo superato è
    /// tornato in dubbio dopo il salvataggio (n-1 della ri-revisione 2 del task 25): una
    /// voce della cronologia arrivata in ritardo lo può smentire, e una prova che non vale
    /// non resta «superata». Tocca solo la prova del joypad di `tested` con l'impronta di
    /// `tested` (quella provata): un'altra prova nel file non è di questa corsa e resta.
    /// `Ok(true)` se l'ha tolta, `Ok(false)` se nel file non c'era. Mai bloccata dalla
    /// scheda armata: togliere una prova è la direzione sicura, e con il joypad attivato e
    /// la scheda armata il runtime ricarica la configurazione solo a scheda disarmata.
    ///
    /// Prima di toccare il file segna la coppia GUID e impronta come smentita (n3-1 della
    /// ri-revisione 3 del task 25): dal giro dopo il thread non fa valere quella prova
    /// (`BENCH_WITHDRAWN`) in ogni caso, anche con il file che non si scrive (`Err`) o che è
    /// cambiato da fuori (`Ok(false)`, il thread tiene in memoria la configurazione con la
    /// prova finché G-Controller non salva).
    ///
    /// Il segno dice anche se il file la tiene ancora (n4-3 della ri-revisione 4 del task
    /// 25): sì fino a una rimozione riuscita (`Ok`), così con `Err` «Volo» dice che al
    /// prossimo avvio la prova potrebbe valere di nuovo (`BENCH_WITHDRAWN_IN_FILE`). Chi chiama
    /// ritenta finché non riesce.
    pub fn withdraw_bench_pass(&self, tested: &BenchIdentity) -> Result<bool, ConfigError> {
        self.mark_disproved(tested, true);
        let r = self.remove_bench_pass(tested);
        if r.is_ok() {
            self.mark_disproved(tested, false);
        }
        r
    }

    /// Segna come smentita la prova di `tested`, con il file che la tiene (`in_file`) o no.
    fn mark_disproved(&self, tested: &BenchIdentity, in_file: bool) {
        let mut d = lock(&self.inner.disproved);
        match d
            .iter_mut()
            .find(|m| m.is(&tested.guid, tested.fingerprint))
        {
            Some(m) => m.in_file = in_file,
            None => d.push(Disproof {
                guid: tested.guid.clone(),
                print: tested.fingerprint,
                in_file,
            }),
        }
    }

    /// Toglie dal file la prova di `tested` (`withdraw_bench_pass`, senza il segno).
    fn remove_bench_pass(&self, tested: &BenchIdentity) -> Result<bool, ConfigError> {
        let mut store = lock(&self.inner.store);
        let mut c = store.load(&tested.guid, "")?;
        if c.bench
            .as_ref()
            .is_none_or(|p| p.fingerprint() != tested.fingerprint)
        {
            return Ok(false);
        }
        c.bench = None;
        store.save(&c)?;
        drop(store);
        self.send(Intent::ConfigChanged);
        Ok(true)
    }

    /// Il joypad scelto, l'impronta della sua configurazione salvata con la mappa di SDL di
    /// `status` e la scheda con l'identità confermata: quello per cui varrebbe una prova al
    /// banco fatta adesso. Se non si sa, il perché a parole. L'impronta si ricalcola solo
    /// quando cambiano joypad, mappa o configurazione (a ogni `Intent::ConfigChanged`, come
    /// la ricarica del runtime): la pagina la chiede a ogni fotogramma. Un file cambiato da
    /// fuori non si guarda finché G-Controller non salva; `record_bench_pass` rilegge
    /// comunque il file e rifiuta se l'impronta non è più quella.
    pub fn bench_identity(&self, status: &PilotStatus) -> Result<BenchIdentity, &'static str> {
        let (guid, name) = self.selected_pad().ok_or(BENCH_NO_PAD)?;
        let mapping = mapping_of(status, &guid);
        if mapping.trim().is_empty() {
            return Err(NO_SDL_MAPPING);
        }
        // La versione prima della lettura: un salvataggio a metà la fa ricalcolare dopo.
        let version = self.inner.config_version.load(Ordering::SeqCst);
        let print = {
            let mut cache = lock(&self.inner.print);
            match cache.as_ref().filter(|p| {
                p.version == version && p.guid == guid && p.name == name && p.mapping == mapping
            }) {
                Some(p) => p.print,
                None => {
                    let print = lock(&self.inner.store)
                        .load(&guid, &name)
                        .ok()
                        .map(|c| fingerprint(&c, &mapping));
                    *cache = Some(PrintCache {
                        guid: guid.clone(),
                        name: name.clone(),
                        mapping: mapping.clone(),
                        version,
                        print,
                    });
                    print
                }
            }
        };
        let print = print.ok_or(BENCH_NO_CONFIG)?;
        let board = self.confirmed_board().map_err(|_| BENCH_NO_BOARD)?;
        Ok(BenchIdentity::new(&guid, print, board))
    }

    /// La scheda seguita, con l'identità confermata e l'UID noto.
    fn confirmed_board(&self) -> Result<BoardIdentity, ConfigError> {
        self.inner
            .gcs
            .read(|g| {
                g.link
                    .board
                    .filter(|b| g.link.identity_confirmed && b.uid != BoardUid::Unknown)
            })
            .ok_or(ConfigError::NotRecordable(BENCH_NO_BOARD))
    }

    /// «Riparti dai valori predefiniti» per il joypad scelto (`PadStore::set_aside_and_reset`):
    /// `Armed` con la scheda armata o d'armamento ignoto, `PilotStopped` con il thread fermo.
    pub fn reset_config(&self) -> Result<Option<PathBuf>, ConfigError> {
        self.disarmed()?;
        let guid = self
            .inner
            .slot
            .selected()
            .ok_or_else(|| ConfigError::BadGuid(String::new()))?;
        let copy = lock(&self.inner.store).set_aside_and_reset(&guid)?;
        self.send(Intent::ConfigChanged);
        Ok(copy)
    }

    /// I fatti dell'installazione (`PadStore::install`).
    pub fn install(&self) -> Result<InstallFacts, ConfigError> {
        lock(&self.inner.store).install()
    }

    /// Conferma, alla data `date` (`AAAA-MM-GG`, la dà `gc-app`), che il risparmio
    /// energetico del Wi-Fi del Pi è spento. Un'altra forma dà `Invalid`.
    pub fn confirm_pi_wifi(&self, date: &str) -> Result<(), ConfigError> {
        let facts = InstallFacts {
            pi_wifi_powersave_off: Some(date.to_string()),
        };
        lock(&self.inner.store).save_install(&facts)?;
        self.send(Intent::ConfigChanged);
        Ok(())
    }

    /// La fotografia condivisa con il lettore del joypad.
    pub fn slot(&self) -> &Arc<PadSlot> {
        &self.inner.slot
    }

    /// «Ho visto» della fascia (task 19): toglie il segno dell'arresto non confermato
    /// `id`, se è ancora quello e se quell'arresto non è più aperto (vedi il worker).
    pub fn acknowledge_kill(&self, id: CommandId) {
        self.inner.gcs.send(Command::AcknowledgeKill(id));
    }

    /// «Rileggi i parametri», offerto con un parametro del cancello incerto
    /// (`PilotStatus::reread_params`; la scheda «Scheda» della pagina del joypad).
    pub fn reread_params(&self) {
        self.inner.gcs.send(Command::RequestParams);
    }

    /// Il joypad scelto, con il nome se è collegato.
    fn selected_pad(&self) -> Option<(String, String)> {
        let guid = self.inner.slot.selected()?;
        let name = self
            .inner
            .slot
            .pads()
            .into_iter()
            .find(|p| p.guid.eq_ignore_ascii_case(&guid))
            .map(|p| p.name)
            .unwrap_or_default();
        Some((guid, name))
    }

    /// Lo stato, se la scheda è disarmata (letto dal runtime, con nessun Arm in attesa);
    /// `PilotStopped` con il thread fermo, `Armed` altrimenti.
    fn disarmed(&self) -> Result<PilotStatus, ConfigError> {
        let status = self.status();
        match status.config_blocker() {
            Some(e) => Err(e),
            None => Ok(status),
        }
    }
}

/// Le levette con la salita mai oltre il centro: la discesa e gli altri assi restano.
fn no_climb(mc: ManualControl) -> ManualControl {
    let n = ManualControl::NEUTRAL;
    ManualControl::new(
        i32::from(mc.x()),
        i32::from(mc.y()),
        i32::from(mc.z().min(n.z())),
        i32::from(mc.r()),
    )
}

/// La mappa di SDL del joypad `guid` nello stato.
fn mapping_of(status: &PilotStatus, guid: &str) -> String {
    status
        .snapshot
        .as_ref()
        .and_then(|s| s.pad.clone())
        .into_iter()
        .chain(status.pads.iter().cloned())
        .find(|p| p.guid.eq_ignore_ascii_case(guid))
        .map(|p| p.sdl_mapping)
        .unwrap_or_default()
}

/// Una maniglia debole del runtime (`PilotHandle::downgrade`): non tiene vivo il thread
/// «gc-pilot», che finisce quando cade l'ultima maniglia vera. La usa chi legge lo stato
/// da un altro thread, come l'allarme del guscio.
#[derive(Clone)]
pub struct WeakPilot {
    inner: std::sync::Weak<Inner>,
}

impl WeakPilot {
    /// La maniglia vera, finché ce n'è almeno un'altra.
    pub fn upgrade(&self) -> Option<PilotHandle> {
        self.inner.upgrade().map(|inner| PilotHandle { inner })
    }
}

impl PilotHandle {
    /// La maniglia debole di questo runtime.
    pub fn downgrade(&self) -> WeakPilot {
        WeakPilot {
            inner: Arc::downgrade(&self.inner),
        }
    }
}

/// Il runtime del pilota.
pub struct PilotRuntime;

impl PilotRuntime {
    /// Avvia il thread «gc-pilot». Il thread finisce quando cade l'ultima maniglia.
    pub fn start(
        gcs: Gcs,
        slot: Arc<PadSlot>,
        store: PadStore,
        opts: RuntimeOptions,
    ) -> PilotHandle {
        let (inner, rx, mut pilot) = Self::parts(gcs.clone(), slot, store, opts);
        let shared = Arc::downgrade(&inner);
        let spawned = thread::Builder::new()
            .name("gc-pilot".into())
            .spawn(move || run(&mut pilot, &gcs, &rx, &shared));
        if let Err(e) = spawned {
            lock(&inner.status).stop(format!(
                "impossibile avviare il thread del pilota: {e}; il joypad non si attiva"
            ));
        }
        PilotHandle { inner }
    }

    /// Gancio dei test: il runtime senza il thread. Ogni giro lo fa `PilotStepper::step`
    /// all'ora data, con lo stesso codice del thread: le prove con i gesti e i tempi non
    /// dipendono dal carico della macchina.
    #[cfg(feature = "test-hooks")]
    pub fn stepped(
        gcs: Gcs,
        slot: Arc<PadSlot>,
        store: PadStore,
        opts: RuntimeOptions,
    ) -> (PilotHandle, PilotStepper) {
        let (inner, rx, pilot) = Self::parts(gcs.clone(), slot, store, opts);
        let stepper = PilotStepper {
            pilot,
            gcs,
            rx,
            inner: Arc::clone(&inner),
            deadline: None,
            crash: false,
            stopped: false,
        };
        (PilotHandle { inner }, stepper)
    }

    fn parts(
        gcs: Gcs,
        slot: Arc<PadSlot>,
        store: PadStore,
        opts: RuntimeOptions,
    ) -> (Arc<Inner>, Receiver<Msg>, Pilot) {
        let (tx, rx) = crossbeam_channel::unbounded();
        let ids = Arc::new(AtomicU32::new(1));
        let inner = Arc::new(Inner {
            status: Mutex::new(PilotStatus::new()),
            debug: Mutex::new(None),
            tx,
            store: Arc::new(Mutex::new(store)),
            gcs,
            slot: Arc::clone(&slot),
            ids: Arc::clone(&ids),
            directs: Mutex::new(Directs {
                sent: 0,
                screen_mode: Some(PILOT_STARTING),
            }),
            fake_pad: opts.fake_pad,
            config_version: AtomicU64::new(0),
            print: Mutex::new(None),
            disproved: Arc::default(),
            #[cfg(feature = "test-hooks")]
            clock: Mutex::new(None),
        });
        let pilot = Pilot::new(
            slot,
            Arc::clone(&inner.store),
            Arc::clone(&inner.disproved),
            opts,
            ids,
        );
        (inner, rx, pilot)
    }
}

/// Gancio dei test: il runtime fatto girare a passi, con l'ora data (`PilotRuntime::stepped`).
#[cfg(feature = "test-hooks")]
pub struct PilotStepper {
    pilot: Pilot,
    gcs: Gcs,
    rx: Receiver<Msg>,
    inner: Arc<Inner>,
    deadline: Option<Instant>,
    crash: bool,
    stopped: bool,
}

#[cfg(feature = "test-hooks")]
impl PilotStepper {
    /// Un giro all'ora `now`, che non torna indietro: lo stesso giro del thread, con i giri
    /// saltati contati sulla griglia di `SEND_PERIOD` (`LateTick`). Dopo un panico non fa
    /// più niente e dà `false`, come il thread che si ferma.
    pub fn step(&mut self, now: Instant) -> bool {
        self.step_between(now, || {})
    }

    /// Come `step`, con `between` fatto girare dentro il giro, dopo la lettura dello stato
    /// condiviso e prima degli invii: le prove ci mettono quello che succede intanto nel
    /// worker (un cambio di scheda), nell'ordine esatto che il thread incontra di rado.
    pub fn step_between(&mut self, now: Instant, between: impl FnOnce()) -> bool {
        if self.stopped {
            return false;
        }
        let deadline = *self.deadline.get_or_insert(now);
        let crash = std::mem::take(&mut self.crash);
        let ok = turn(
            &mut self.pilot,
            &self.gcs,
            &self.rx,
            &self.inner,
            now,
            || {
                if crash {
                    panic!("panico chiesto dal test");
                }
            },
            between,
        );
        if !ok {
            self.stopped = true;
            return false;
        }
        self.deadline = Some(pace(&self.inner, deadline, now, now));
        true
    }

    /// Il prossimo giro va in panico.
    pub fn crash_next(&mut self) {
        self.crash = true;
    }

    /// L'ora virtuale per le pressioni dallo schermo, anche senza un giro.
    pub fn set_clock(&self, now: Instant) {
        *lock(&self.inner.clock) = Some(now);
    }

    /// Le ore di pressione ricordate per gli «Spegni i motori» mandati dal runtime.
    pub fn kill_press_times(&self) -> Vec<Instant> {
        self.pilot.kills.iter().map(|(_, k)| k.at).collect()
    }
}

/// Il ciclo del thread: un giro per scadenza, finché c'è una maniglia.
fn run(pilot: &mut Pilot, gcs: &Gcs, rx: &Receiver<Msg>, inner: &std::sync::Weak<Inner>) {
    let mut deadline = Instant::now();
    loop {
        let wait = deadline.saturating_duration_since(Instant::now());
        if !wait.is_zero() {
            thread::sleep(wait);
        }
        let Some(shared) = inner.upgrade() else {
            return;
        };
        let now = Instant::now();
        if !turn(pilot, gcs, rx, &shared, now, || {}, || {}) {
            return;
        }
        deadline = pace(&shared, deadline, now, Instant::now());
    }
}

/// Un giro all'ora `now` con i messaggi in coda; `before` gira dentro la guardia del
/// panico, prima del giro, e `between` dentro il giro, fra la lettura e gli invii (i
/// ganci delle prove; il thread passa due chiusure vuote). `false` se il giro è andato in panico:
/// il flusso si ferma, nessun invio dopo questo punto, e la scheda, senza MANUAL_CONTROL, va nel
/// suo failsafe radio (il cancello lo vuole acceso). Lo stato lo dice, a joypad spento.
fn turn(
    pilot: &mut Pilot,
    gcs: &Gcs,
    rx: &Receiver<Msg>,
    shared: &Inner,
    now: Instant,
    before: impl FnOnce(),
    between: impl FnOnce(),
) -> bool {
    // I messaggi e il conto dei comandi diretti sotto lo stesso lucchetto: ogni comando
    // diretto contato ha il suo messaggio fra questi.
    let (msgs, directs): (Vec<Msg>, u64) = {
        let d = lock(&shared.directs);
        (rx.try_iter().collect(), d.sent)
    };
    let ok = panic::catch_unwind(AssertUnwindSafe(|| {
        before();
        pilot.tick(gcs, shared, now, msgs, directs, between);
    }))
    .is_ok();
    if !ok {
        // Il thread è fermo: il selettore «Modo» non vale più (task 36, m1).
        lock(&shared.directs).screen_mode = Some(PILOT_STOPPED);
        let mut status = lock(&shared.status);
        let text = "errore interno del thread del pilota: il flusso del joypad è fermo e \
                    interviene il failsafe della scheda. «Spegni i motori», «Atterra», \
                    «Disarma» e i modi della fascia partono ancora"
            .to_string();
        status.stop(text.clone());
        status.state = SafetyState::Off;
        status.activation = None;
        status.countdown = None;
        status.planned_fallback = None;
        status.sent = None;
        status.armed = None;
        status.progress.clear();
        status.muted.clear();
        status.neutral_hold = None;
        status.stream_blocked = None;
        status.notice(now, text);
    }
    ok
}

/// Il modo che un comando chiede: il suo numero di ArduCopter (`None` se non è un modo).
fn asked_mode(cmd: &VehicleCommand) -> Option<u32> {
    match cmd {
        VehicleCommand::SetMode(m) => Some(m.number()),
        VehicleCommand::Guided => Some(GUIDED_MODE),
        _ => None,
    }
}

/// La conferma dei cambi di modo (task 36, I3 e giro 2, R5): l'ultimo confermato e
/// l'ultimo accettato che il runtime ha visto, con l'ora dell'HEARTBEAT di allora.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
struct ModeWatch {
    confirmed: Option<CommandId>,
    acked: Option<(CommandId, Option<Instant>)>,
}

impl ModeWatch {
    /// Un giro: l'ultimo cambio di modo fra `shown`, accettato, è confermato quando
    /// l'HEARTBEAT fresco (`mode`) lo mostra, o quando arriva un HEARTBEAT fresco
    /// (`heartbeat`, la sua ora) dopo quello del giro in cui l'ACK è stato visto,
    /// qualunque modo dica: per ArduCopter l'ACK accettato vuol dire il modo già cambiato
    /// (`Copter::set_mode`), e dopo può averlo lasciato da sola (un failsafe).
    fn step(&mut self, shown: &[CommandRecord], mode: Option<u32>, heartbeat: Option<Instant>) {
        let Some(c) = shown.iter().rev().find(|c| asked_mode(&c.cmd).is_some()) else {
            return;
        };
        if c.result != Some(CommandResult::Accepted) || self.confirmed == Some(c.id) {
            return;
        }
        let shows = mode.is_some() && mode == asked_mode(&c.cmd);
        let newer = match self.acked {
            Some((id, seen)) if id == c.id => mode.is_some() && heartbeat > seen,
            _ => {
                self.acked = Some((c.id, heartbeat));
                false
            }
        };
        if shows || newer {
            self.confirmed = Some(c.id);
        }
    }
}

/// La scadenza dopo il giro della scadenza `deadline`, fatto a `now` e finito a `after`; i
/// giri saltati vanno nello stato (`LateTick`).
fn pace(shared: &Inner, deadline: Instant, now: Instant, after: Instant) -> Instant {
    let next = next_deadline(deadline, after, SEND_PERIOD);
    let missed = missed_ticks(deadline, next, SEND_PERIOD);
    if missed > 0 {
        let mut status = lock(&shared.status);
        status.late_ticks += 1;
        status.record(BenchObs::LateTick { at: now, missed });
    }
    next
}

/// Un «Spegni i motori» mandato dal runtime, per le regole del rinvio.
#[derive(Debug, Clone, Copy)]
struct KillPress {
    /// L'ora della pressione (`PilotHandle::send`) o, per un rinvio, del giro che l'ha mandato.
    at: Instant,
    /// La scheda a cui è andato, con l'identità confermata.
    board: Option<BoardIdentity>,
    /// I cambi di scheda visti allora.
    board_changes: u32,
    /// Le riprese dell'HEARTBEAT dopo un silenzio e i riavvii visti allora
    /// (`LinkStats::resumed_after_gap`, `LinkStats::reboots`).
    resumes: (u32, u32),
    /// È un rinvio del runtime.
    resent: bool,
    /// Dopo la pressione il collegamento è caduto, l'HEARTBEAT è tornato dopo un
    /// silenzio o l'identità è tornata da confermare. La conferma di nuovo può arrivare
    /// fra due giri (la risposta alla versione), e per questo contano anche i conti del
    /// collegamento, non solo l'identità vista da confermare.
    returned: bool,
    /// Il seguito è deciso.
    settled: bool,
}

/// Un comando mandato, seguito nei record del worker.
#[derive(Debug, Clone, Copy)]
struct Tracked {
    cmd: VehicleCommand,
    attempts: u8,
    closed: bool,
    /// Un comando della procedura di perdita: i suoi fallimenti li dice il supervisore.
    procedure: bool,
    /// L'istante dell'ordine: la pressione sullo schermo, o il giro che l'ha mandato al
    /// worker. Il primo invio va nella cronologia a quest'ora, non a quella del giro che lo
    /// vede nei record (n-2 della ri-revisione 2 del task 25).
    ordered: Instant,
}

/// Lo stato del thread.
struct Pilot {
    slot: Arc<PadSlot>,
    store: Arc<Mutex<PadStore>>,
    /// Le prove smentite (`PilotHandle::withdraw_bench_pass`), lette a ogni giro.
    disproved: Disproved,
    opts: RuntimeOptions,
    sup: Supervisor,
    shaper: Shaper,
    gestures: GestureEngine,
    /// Il GUID di cui è caricata la configurazione (o l'errore).
    cfg_guid: Option<String>,
    cfg: Option<PadConfig>,
    config_error: Option<ConfigError>,
    /// Una configurazione cambiata con la scheda non disarmata: si ricarica appena si può.
    reload_pending: bool,
    install_ok: bool,
    props_off: bool,
    /// Lo stato d'armamento letto all'ultimo giro (`None` con un Arm in attesa).
    armed: Option<bool>,
    /// Al giro scorso il motore riconosceva i gesti (joypad attivato o prova a secco).
    recognising: bool,
    /// Al giro scorso la prova a secco era accesa: al cambio il motore si azzera.
    was_dry: bool,
    edges_lost: u64,
    /// L'ora del giro di prima: un giro più lontano di `LIFE_SILENCE` non ha osservato i
    /// pulsanti, e i fronti arrivati intanto non danno gesti.
    last_tick: Option<Instant>,
    /// Il joypad (GUID e mappa di SDL) all'attivazione (decisione 29).
    activated_pad: Option<(String, String)>,
    /// La scheda all'attivazione (l'attivazione vuole l'identità confermata).
    activated_board: Option<BoardIdentity>,
    /// La generazione del flusso di MANUAL_CONTROL letta all'attivazione, con la scheda
    /// dell'attivazione (`LinkStats::manual_stream`): va in ogni `Command::Manual`. Dopo
    /// un cambio di scheda il worker fa cadere ogni messaggio che la porta, anche quello
    /// di un giro che il cambio non l'aveva ancora visto; solo un'attivazione nuova, dal
    /// cancello dell'identità, ne prende una buona.
    activated_stream: Option<u64>,
    mapping_changed: bool,
    /// «RC overrides cleared by pilot input» visto: i riavvii e i cambi di scheda di
    /// allora. Vale finché la scheda non riparte.
    overrides_cleared: Option<(u32, u32)>,
    last_board: Option<BoardModel>,
    /// L'ultimo `PILOT_Y_EXPO` noto della scheda seguita: un valore in dubbio durante una
    /// rilettura non cambia la sagomatura in volo.
    yaw_expo: Option<bool>,
    /// L'ultima scheda con l'identità confermata, con i cambi di scheda di allora: un
    /// «Spegni i motori» premuto mentre l'identità si riconferma è di quella scheda.
    confirmed_board: Option<(BoardIdentity, u32)>,
    /// I nomi dei parametri che i conti del giro leggono: si copiano sotto il lucchetto di
    /// `Shared`, e i conti si fanno fuori.
    param_names: Vec<String>,
    /// Il motivo già detto per cui il cancello non passa più con il joypad attivato.
    gate_noticed: Option<String>,
    /// Le levette neutre a scheda disarmata, con il motivo (`PilotStatus::neutral_hold`).
    neutral_hold: Option<String>,
    /// I MANUAL_CONTROL caduti nel worker per motivo (`DROP_WORDS`) e quelli partiti, letti
    /// al giro di prima; e il motivo già detto (`PilotStatus::stream_blocked`).
    manual_counts: Option<([u64; 6], u64)>,
    stream_blocked: Option<String>,
    /// La conferma dei cambi di modo (`PilotStatus::mode_confirmed`), tenuta fra i giri.
    modes: ModeWatch,
    last_manual: Option<ManualControl>,
    /// L'attesa dell'eco (`EchoWindow`): `None` senza flusso, così il primo invio dopo una
    /// fermata comincia un'attesa nuova.
    echo_window: Option<EchoWindow>,
    tracked: HashMap<u32, Tracked>,
    kills: Vec<(CommandId, KillPress)>,
    /// L'ultima azione del pilota che toglie il rinvio di un arresto di prima.
    last_pilot_action: Option<Instant>,
    /// Il prossimo «Spegni i motori» del supervisore è un rinvio.
    resend_next: bool,
    /// Un Arm del giro non è partito perché dalla lettura era arrivato un comando diretto
    /// (invii): il giro dopo, che legge quel comando, lo dice (`ARM_OVERRIDDEN`).
    arm_held: bool,
    noticed_mark: Option<CommandId>,
    follow_up: Option<(CommandId, KillFollowUp)>,
    texts_seen: HashMap<(String, u8, std::time::SystemTime), u32>,
    last_heartbeat_at: Option<Instant>,
    /// Gli HEARTBEAT e gli RC_CHANNELS già nella cronologia, per conto
    /// (`Arrivals::beat_count`, `echo_count`); `None` prima del primo giro, che prende
    /// solo l'ultimo arrivato, come fosse appena arrivato.
    beats_logged: Option<u64>,
    echoes_logged: Option<u64>,
    last_board_changes: Option<u32>,
    last_health: Option<PadHealth>,
    last_shaped: Option<Sticks>,
    last_drive: Option<DriveMode>,
    last_sent_obs: Option<Option<ManualControl>>,
    sent_after_health: bool,
    last_raw: Option<[f32; AXES]>,
    last_raw_taken: Option<Instant>,
    last_gesture: Option<LastGesture>,
}

/// Un parametro copiato: valore, tipo, dubbio.
type ParamEntry = (Option<f32>, Option<MavParamType>, Option<Doubt>);

/// I parametri che servono ai conti del giro, copiati da `Shared` sotto il suo lucchetto. Un
/// nome chiesto e non copiato si ricorda in `missed`: il chiamante lo copia e rifà il conto,
/// così un nome nuovo non vale mai «non letto» per sbaglio.
#[derive(Default)]
struct ParamCopy {
    entries: HashMap<String, ParamEntry>,
    all_read: bool,
    missed: RefCell<Vec<String>>,
}

impl ParamCopy {
    fn add(&mut self, p: &dyn ParamLookup, names: &[String]) {
        self.all_read = p.all_read();
        for n in names {
            self.entries
                .insert(n.clone(), (p.value(n), p.kind(n), p.doubt(n)));
        }
    }

    fn get(&self, name: &str) -> Option<&ParamEntry> {
        let e = self.entries.get(name);
        if e.is_none() {
            let mut missed = self.missed.borrow_mut();
            if !missed.iter().any(|m| m == name) {
                missed.push(name.to_string());
            }
        }
        e
    }

    fn take_missed(&self) -> Vec<String> {
        std::mem::take(&mut *self.missed.borrow_mut())
    }
}

impl ParamLookup for ParamCopy {
    fn value(&self, name: &str) -> Option<f32> {
        self.get(name).and_then(|e| e.0)
    }

    fn kind(&self, name: &str) -> Option<MavParamType> {
        self.get(name).and_then(|e| e.1)
    }

    fn all_read(&self) -> bool {
        self.all_read
    }

    fn doubt(&self, name: &str) -> Option<Doubt> {
        self.get(name).and_then(|e| e.2)
    }
}

/// Quello che si copia da `Shared` in un giro, sotto il suo lucchetto.
struct Seen {
    connected: bool,
    simulator: bool,
    target: Option<(u8, u8)>,
    loss_percent: f32,
    identity_confirmed: bool,
    board: Option<BoardIdentity>,
    board_changes: u32,
    manual_stream: u64,
    reboots: u32,
    resumes: u32,
    heartbeat_at: Option<Instant>,
    armed_flag: bool,
    mode: Option<u32>,
    /// `system_status` dell'ultimo HEARTBEAT (scade con il suo gruppo, `vehicle`).
    system_status: Option<u8>,
    gps_good: bool,
    rc: Option<[u16; 4]>,
    rc_at: Option<Instant>,
    /// Gli HEARTBEAT e gli RC_CHANNELS arrivati dal giro prima, tutti.
    beats: Vec<BeatArrival>,
    echoes: Vec<EchoArrival>,
    params: ParamCopy,
    params_complete: bool,
    sitl: bool,
    /// Il blocco reciproco fra le calibrazioni e il joypad.
    interlock: crate::calib::Interlock,
    manual: ManualStats,
    records: Vec<CommandRecord>,
    shown: Vec<CommandRecord>,
    texts: Vec<(Instant, String)>,
    kill_mark: Option<KillUnconfirmed>,
}

/// I conti che leggono solo i parametri (fatti fuori dal lucchetto).
struct ParamFacts {
    gate: Vec<GateItem>,
    board_model: Option<BoardModel>,
    yaw_expo: Option<bool>,
    takeoff_alt_m: Option<f32>,
}

impl ParamFacts {
    fn of(p: &dyn ParamLookup) -> ParamFacts {
        ParamFacts {
            gate: gate(p),
            board_model: BoardModel::from_params(p).ok(),
            yaw_expo: p.value("PILOT_Y_EXPO").map(|e| e != 0.0),
            takeoff_alt_m: p.value("PILOT_TKO_ALT_M"),
        }
    }
}

/// Quello che si legge in `Shared` in un giro, con i conti che vogliono i parametri.
struct Observed {
    connected: bool,
    simulator: bool,
    identity_confirmed: bool,
    board: Option<BoardIdentity>,
    board_changes: u32,
    manual_stream: u64,
    reboots: u32,
    resumes: u32,
    heartbeat_at: Option<Instant>,
    armed_flag: bool,
    armed: Option<bool>,
    mode: Option<u32>,
    /// Il `system_status` dell'HEARTBEAT fresco, come `armed` (`VehicleFacts::system_status`).
    system_status: Option<u8>,
    gps_good: bool,
    takeoff_alt_m: Option<f32>,
    beats: Vec<BeatArrival>,
    echoes: Vec<EchoArrival>,
    board_model: Option<BoardModel>,
    /// La scheda della compensazione e l'expo della scheda sull'imbardata usate dalla forma
    /// di questo giro.
    compensation: Option<BoardModel>,
    board_yaw_expo: bool,
    board_is_sitl: Option<bool>,
    gate: Vec<GateItem>,
    /// Le voci del cancello lette sbagliate (o assenti sulla scheda), a parametri tutti letti.
    gate_wrong: Vec<String>,
    /// Le voci del cancello in dubbio, non ancora lette o con l'identità da riconfermare.
    gate_unsure: Vec<String>,
    reread: bool,
    preflight: Vec<CheckItem>,
    echo: EchoVerdict,
    /// Gli ingressi di `echo`: l'uscita e RC_CHANNELS 1-4 se recenti.
    echo_sent: Option<ManualControl>,
    echo_rc: Option<[u16; 4]>,
    flight_blockers: Vec<String>,
    bench_blockers: Vec<String>,
    arm_blockers: Vec<String>,
    arm_blockers_except_sticks: Vec<String>,
    calib_busy: bool,
    sticks: Sticks,
    shaped: ManualControl,
    bench_valid: Option<bool>,
    bench_invalid: Option<String>,
    manual: ManualStats,
    records: Vec<CommandRecord>,
    shown: Vec<CommandRecord>,
    texts: Vec<(Instant, String)>,
    kill_mark: Option<KillUnconfirmed>,
}

/// La salute, la fotografia e il joypad scelto in un giro.
struct PadView {
    snapshot: Option<PadSnapshot>,
    health: PadHealth,
    guid: Option<String>,
    info: Option<PadInfo>,
    mapping: String,
}

/// I motivi dei MANUAL_CONTROL caduti nel worker, nell'ordine di `ManualStats`.
const DROP_WORDS: [&str; 6] = [
    "la scheda non è nota",
    "il collegamento non è aperto",
    "il worker è in ritardo e scarta levette vecchie",
    "le levette sono di un flusso finito con un cambio di scheda",
    "l'identità della scheda non è ancora confermata",
    "il trasporto rifiuta l'invio",
];

/// «Arma» e «Decolla» dello schermo con gli override scartati dalla scheda.
pub const SCREEN_OVERRIDES_CLEARED: &str = "la scheda scarta i comandi del joypad";
/// «Arma» e «Decolla» dello schermo durante una calibrazione.
pub const SCREEN_CALIBRATING: &str = "calibrazione in corso";
/// L'inizio dell'avviso di un Arm («Arma» dello schermo, il gesto «Arma / disarma») fatto
/// cadere da un comando diretto del pilota premuto dopo; segue quale
/// (`Interruption::words`, task 32, giro 3).
pub const ARM_OVERRIDDEN: &str = "Armamento annullato: dopo la richiesta di armare hai chiesto";

/// «Arma» e «Decolla» dello schermo premuti a `at` e visti dal giro di `now`: la stessa
/// regola dei gesti del joypad (una pressione fatta nel buco non scatta in ritardo). Cadono
/// se sono più vecchi di `LIFE_SILENCE` o se il giro viene dopo un buco (`gap`), con
/// l'avviso da dire; gli altri intenti passano sempre (`None`).
fn late_intent(i: Intent, at: Instant, now: Instant, gap: bool) -> Option<String> {
    let name = match i {
        Intent::Arm => "Arma",
        Intent::GuidedTakeoff { .. } => "Decolla",
        _ => return None,
    };
    (gap || now.saturating_duration_since(at) > LIFE_SILENCE)
        .then(|| format!("{name} {INTENT_LATE}"))
}

/// Il motivo dei blocchi con gli override scartati dalla scheda («RC overrides cleared»).
fn overrides_cleared_blocker() -> String {
    format!("La scheda scarta MANUAL_CONTROL («{OVERRIDES_CLEARED}») fino al suo riavvio")
}

/// I blocchi dallo stato del collegamento che valgono per l'attivazione e per l'armamento
/// (`observe`): una calibrazione in corso o le eliche tolte (`Interlock::joypad_blocker`),
/// il joypad finto fuori dal simulatore (`fake_pad_off_sim`), gli override scartati dalla
/// scheda. La calibrazione qui è la guardia dell'armamento durante una calibrazione anche
/// quando il runtime lascia passare «Arma / disarma» (`starts_motors` con l'Arm in attesa).
fn link_blockers(
    interlock: crate::calib::Interlock,
    fake_pad_off_sim: bool,
    overrides_cleared: bool,
) -> Vec<String> {
    let mut out = Vec::new();
    if let Some(why) = interlock.joypad_blocker() {
        out.push(why.into());
    }
    if fake_pad_off_sim {
        out.push(FAKE_PAD_SIM_ONLY.into());
    }
    if overrides_cleared {
        out.push(overrides_cleared_blocker());
    }
    out
}

/// I blocchi dell'armamento di `observe`: quelli dei controlli prima del volo più i blocchi
/// comuni (configurazione del joypad e `link_blockers`, quindi anche la calibrazione in
/// corso). Vale per l'elenco intero e per quello senza le levette.
fn with_common(mut own: Vec<String>, common: &[String]) -> Vec<String> {
    own.extend(common.iter().cloned());
    own
}

/// I blocchi dell'armamento che il supervisore riceve nel giro. Con gli override scartati
/// (`overrides_cleared`) c'è sempre il loro motivo: `observe` lo mette già dal giro dopo il
/// testo della scheda, e nel giro del testo manca (lo stato si imposta dopo `observe`),
/// quindi si aggiunge qui solo se manca. Così «Arma / disarma», che con gli override
/// scartati arriva al supervisore solo per disarmare, non arma nemmeno se nel giro del
/// supervisore l'Arm in attesa si chiude e la scheda risulta disarmata.
fn gesture_arm_blockers(overrides_cleared: bool, arm_blockers: &[String]) -> Cow<'_, [String]> {
    if !overrides_cleared {
        return Cow::Borrowed(arm_blockers);
    }
    let why = overrides_cleared_blocker();
    if arm_blockers.contains(&why) {
        Cow::Borrowed(arm_blockers)
    } else {
        let mut all = arm_blockers.to_vec();
        all.push(why);
        Cow::Owned(all)
    }
}

/// Le azioni del joypad che possono avviare i motori: cadono durante una calibrazione.
/// «Arma / disarma» lo è solo a scheda disarmata (allora arma). Con l'Arm in attesa
/// (`armed` è `None`) il gesto passa, perché può solo disarmare; se nel giro del
/// supervisore l'attesa si chiude con la scheda disarmata, non arma lo stesso: la
/// calibrazione è fra i blocchi dell'armamento (`Interlock::joypad_blocker` in `observe`,
/// letto con lo stesso `calib_busy`).
fn starts_motors(a: &Action, armed: Option<bool>) -> bool {
    match a {
        Action::ArmDisarm => armed == Some(false),
        Action::Takeoff | Action::Aux { .. } => true,
        _ => false,
    }
}

impl Pilot {
    fn new(
        slot: Arc<PadSlot>,
        store: Arc<Mutex<PadStore>>,
        disproved: Disproved,
        opts: RuntimeOptions,
        ids: Arc<AtomicU32>,
    ) -> Pilot {
        let install_ok = install_confirmed(&store);
        Pilot {
            slot,
            store,
            disproved,
            opts,
            sup: Supervisor::with_ids(ids),
            shaper: Shaper::new(),
            gestures: GestureEngine::new(super::gestures::default_map()),
            cfg_guid: None,
            cfg: None,
            config_error: None,
            reload_pending: false,
            install_ok,
            props_off: false,
            armed: None,
            recognising: false,
            was_dry: false,
            edges_lost: 0,
            last_tick: None,
            activated_pad: None,
            activated_board: None,
            activated_stream: None,
            mapping_changed: false,
            overrides_cleared: None,
            last_board: None,
            yaw_expo: None,
            confirmed_board: None,
            param_names: Vec::new(),
            gate_noticed: None,
            neutral_hold: None,
            manual_counts: None,
            stream_blocked: None,
            modes: ModeWatch::default(),
            last_manual: None,
            echo_window: None,
            tracked: HashMap::new(),
            kills: Vec::new(),
            last_pilot_action: None,
            resend_next: false,
            arm_held: false,
            noticed_mark: None,
            follow_up: None,
            texts_seen: HashMap::new(),
            last_heartbeat_at: None,
            beats_logged: None,
            echoes_logged: None,
            last_board_changes: None,
            last_health: None,
            last_shaped: None,
            last_drive: None,
            last_sent_obs: None,
            sent_after_health: false,
            last_raw: None,
            last_raw_taken: None,
            last_gesture: None,
        }
    }

    /// Carica la configurazione del joypad `guid` (decisione 25: i valori predefiniti
    /// solo per il file che non c'è; un errore lascia il joypad non attivabile).
    fn load_config(&mut self, guid: Option<&str>, name: &str, now: Instant) {
        self.cfg_guid = guid.map(str::to_string);
        self.reload_pending = false;
        self.install_ok = install_confirmed(&self.store);
        let Some(guid) = guid else {
            self.cfg = None;
            self.config_error = None;
            return;
        };
        match lock(&self.store).load(guid, name) {
            Ok(c) => {
                self.gestures.set_map(c.buttons.clone(), now);
                self.cfg = Some(c);
                self.config_error = None;
            }
            Err(e) => {
                self.cfg = None;
                self.config_error = Some(e);
            }
        }
    }

    /// La fotografia del joypad scelto. Una fotografia di un altro joypad (il lettore non
    /// ha ancora letto quello scelto adesso) vale come nessuna: joypad assente, levette
    /// neutre.
    fn pad_view(&self, now: Instant) -> PadView {
        let guid = self.slot.selected();
        let snapshot = self.slot.latest().filter(|s| match (&s.pad, &guid) {
            (Some(p), Some(g)) => p.guid.eq_ignore_ascii_case(g),
            (Some(_), None) => false,
            (None, _) => true,
        });
        let mut health = pad_health(snapshot.as_ref(), now);
        // Una lettura con un asse non finito non vale come segno di vita.
        if health == PadHealth::Alive && snapshot.as_ref().is_some_and(|s| !axes_finite(&s.axes)) {
            health = PadHealth::Silent;
        }
        let info = guid.as_ref().and_then(|g| {
            snapshot
                .as_ref()
                .and_then(|s| s.pad.clone())
                .filter(|p| p.guid.eq_ignore_ascii_case(g))
                .or_else(|| {
                    self.slot
                        .pads()
                        .into_iter()
                        .find(|p| p.guid.eq_ignore_ascii_case(g))
                })
        });
        let mapping = info
            .as_ref()
            .map(|p| p.sdl_mapping.clone())
            .unwrap_or_default();
        PadView {
            snapshot,
            health,
            guid,
            info,
            mapping,
        }
    }

    /// Un giro del thread (vedi il commento del modulo). `directs`: il conto dei comandi
    /// diretti letto con `msgs` (`Inner::directs`).
    fn tick(
        &mut self,
        gcs: &Gcs,
        shared: &Inner,
        now: Instant,
        msgs: Vec<Msg>,
        directs: u64,
        between: impl FnOnce(),
    ) {
        let out = &shared.status;
        let mut notices: Vec<String> = Vec::new();
        let mut obs: Vec<BenchObs> = Vec::new();

        // 1. Joypad.
        let pad = self.pad_view(now);
        let edges = self.slot.drain_edges();
        let lost = self.slot.edges_lost();
        if lost != self.edges_lost {
            // Fronti persi: il motore dei gesti non sa più che cosa è premuto.
            self.edges_lost = lost;
            self.gestures.reset(now);
        }
        // Un giro lontano dal precedente (il thread fermato dal PC) non ha osservato i
        // pulsanti: i fronti arrivati intanto nascono muti (`GestureEngine::tick` su un
        // buco), e una pressione breve fatta nel buco non scatta in ritardo. Lo stesso per
        // «Arma» e «Decolla» dello schermo (`late_intent`).
        let gap = self
            .last_tick
            .is_none_or(|t| now.saturating_duration_since(t) > LIFE_SILENCE);
        self.last_tick = Some(now);

        // 2. Intenti e comandi già mandati dalla maniglia.
        let mut config_changed = false;
        let mut sup_intents: Vec<Intent> = Vec::new();
        let mut direct: Vec<(CommandId, VehicleCommand, Instant)> = Vec::new();
        for m in msgs {
            match m {
                Msg::Intent(Intent::ConfirmPropsOff(b), _) => self.props_off = b,
                Msg::Intent(Intent::ConfigChanged, _) => config_changed = true,
                Msg::ModeRefused(m, why) => {
                    notices.push(format!("Modo {} non mandato: {why}", m.name()))
                }
                Msg::Intent(i, at) => match late_intent(i, at, now, gap) {
                    Some(notice) => notices.push(notice),
                    None => sup_intents.push(i),
                },
                Msg::Sent(id, cmd, at) => {
                    // Un comando diretto premuto dopo «Decolla», «Arma» o «Arma fuori
                    // centro» del banco vince: l'intento letto prima di lui nello stesso giro
                    // cade (task 32, giro 3, M2; giro 4, m1).
                    if let Some(what) = Interruption::of(&cmd) {
                        sup_intents.retain(|i| {
                            let head = match i {
                                Intent::GuidedTakeoff { .. } => SCREEN_TAKEOFF_OVERRIDDEN,
                                Intent::Arm | Intent::BenchArmOffCentre => ARM_OVERRIDDEN,
                                _ => return true,
                            };
                            notices.push(format!("{head} {}", what.words()));
                            false
                        });
                    }
                    direct.push((id, cmd, at.min(now)));
                }
            }
        }

        // 3. Lo stato del collegamento: una copia sotto il lucchetto, i conti fuori.
        let o = self.observe(gcs, now, &pad);
        let armed = if self.sup.arm_pending() {
            None
        } else {
            o.armed
        };
        self.armed = armed;
        // Il primo comando diretto letto in questo giro: fa cadere l'Arm del gesto di questo
        // giro (passo 5) e dice perché l'Arm del giro prima non è partito.
        let overriding = direct
            .iter()
            .find_map(|&(_, cmd, _)| Interruption::of(&cmd));
        if let Some(what) = overriding.filter(|_| std::mem::take(&mut self.arm_held)) {
            notices.push(format!("{ARM_OVERRIDDEN} {}", what.words()));
        }
        for &(id, cmd, at) in &direct {
            self.track(id, cmd, at);
            self.last_pilot_action = Some(at);
            // Un modo, un disarmo o «Spegni i motori» dallo schermo sono una decisione del
            // pilota: il decollo dallo schermo fra Guided e NAV_TAKEOFF cade, con l'avviso.
            if let Some(what) = Interruption::of(&cmd) {
                let guided = o.mode == Some(GUIDED_MODE) && o.system_status.is_some();
                notices.extend(self.sup.drop_screen_takeoff(what, guided));
            }
            if cmd == VehicleCommand::ForceDisarm {
                self.remember_kill(id, at, &o, false);
            }
        }

        // 4. Configurazione, con lo stato d'armamento di questo giro. Con il joypad
        // attivato e la scheda non disarmata resta quella in uso (anche per un altro
        // joypad scelto: quello vale come perso, decisione 29); la nuova vale dal giro dopo.
        // Lo stato pubblica l'errore con cui sono stati fatti i conti di questo giro: la
        // configurazione ricaricata adesso vale, e si vede, dal giro dopo.
        let config_error = self.config_error.clone();
        let activated = self.sup.activation().is_some();
        let reload = pad.guid.as_deref() != self.cfg_guid.as_deref()
            || self.reload_pending
            || config_changed;
        if reload {
            if activated && armed != Some(false) {
                if !self.reload_pending {
                    notices.push(
                        "Configurazione del joypad cambiata: si applica quando la scheda è \
                         disarmata"
                            .into(),
                    );
                }
                self.reload_pending = true;
            } else {
                let same_pad = pad.guid.as_deref() == self.cfg_guid.as_deref();
                let name = pad
                    .info
                    .as_ref()
                    .map(|p| p.name.clone())
                    .unwrap_or_default();
                let before = self.cfg.clone();
                self.load_config(pad.guid.as_deref(), &name, now);
                let changed = self.cfg.as_ref().map(PadConfig::controls)
                    != before.as_ref().map(PadConfig::controls);
                if same_pad && activated && changed {
                    // A scheda disarmata e senza Arm in attesa: la disattivazione passa. Solo
                    // per i comandi cambiati: la prova al banco si registra a joypad attivato.
                    sup_intents.push(Intent::Deactivate);
                    notices.push(
                        "Configurazione del joypad cambiata: attiva di nuovo il joypad".into(),
                    );
                }
            }
        }

        // La scheda scarta MANUAL_CONTROL fino al riavvio: «RC overrides cleared».
        if let Some((reboots, changes)) = self.overrides_cleared {
            if o.reboots != reboots || o.board_changes != changes {
                self.overrides_cleared = None;
            }
        }
        for (_, t) in &o.texts {
            if t.contains(OVERRIDES_CLEARED) {
                self.overrides_cleared = Some((o.reboots, o.board_changes));
                notices.push(format!(
                    "La scheda dice «{OVERRIDES_CLEARED}»: da adesso scarta ogni MANUAL_CONTROL, \
                     fino al suo riavvio. Il joypad vale come perso; dal joypad funzionano \
                     ancora «Spegni i motori» e il disarmo di «Arma / disarma»"
                ));
            }
        }

        // La scheda è un'altra: il cambio contato dal worker, o un'identità confermata
        // diversa da quella dell'attivazione (un Collega verso un'altra scheda).
        let changed_count = self
            .last_board_changes
            .is_some_and(|c| c != o.board_changes);
        self.last_board_changes = Some(o.board_changes);
        let changed_identity = o.identity_confirmed
            && self
                .activated_board
                .is_some_and(|b| o.board != Some(b) && activated);
        if changed_count || changed_identity {
            self.forget_board();
            if self.sup.activation().is_some() {
                self.sup.board_changed();
                self.gestures.reset(now);
                notices.push(
                    "La scheda è cambiata (un altro sistema o un altro UID): joypad spento, il \
                     flusso è fermo. Riattivalo dopo i controlli sulla scheda nuova"
                        .into(),
                );
            } else {
                notices.push("La scheda è cambiata: un altro sistema o un altro UID".into());
            }
        }
        if o.identity_confirmed {
            if let Some(b) = o.board {
                self.confirmed_board = Some((b, o.board_changes));
            }
        }

        // Decisione 29: il joypad attivato deve restare quello (GUID e mappa di SDL).
        let current_pad = pad.guid.clone().map(|g| (g, pad.mapping.clone()));
        match (&self.activated_pad, self.sup.activation()) {
            (_, None) => {
                self.activated_pad = None;
                self.activated_board = None;
                self.activated_stream = None;
                self.mapping_changed = false;
            }
            (Some(at_activation), Some(_)) => {
                if current_pad.as_ref() == Some(at_activation) {
                    self.mapping_changed = false;
                } else if armed == Some(false) {
                    sup_intents.push(Intent::Deactivate);
                    if !self.mapping_changed {
                        notices.push(MAPPING_CHANGED.into());
                    }
                    self.mapping_changed = false;
                } else {
                    if !self.mapping_changed {
                        notices.push(format!(
                            "{MAPPING_CHANGED}. Con la scheda armata il joypad vale come perso \
                             finché la mappa non torna quella dell'attivazione"
                        ));
                    }
                    self.mapping_changed = true;
                }
            }
            // Di norma si fissa dopo il supervisore, al giro dell'attivazione; qui solo se
            // mancasse.
            (None, Some(_)) => self.activated_pad = current_pad.clone(),
        }

        // Il cancello e l'identità, a ogni giro da attivato.
        let shaped = self.follow_gate(&o, armed, &mut sup_intents, &mut notices);
        // Al banco la scheda armata (o d'armamento ignoto) non riceve mai salita: in AltHold
        // basta un tocco della levetta per il decollo e, senza spinta, la scheda resta «in
        // volo» e rifiuta il disarmo normale (prova al banco del 09/12).
        let bench_armed = self.sup.activation() == Some(Activation::Bench) && armed != Some(false);
        let shaped = if bench_armed {
            no_climb(shaped)
        } else {
            shaped
        };

        // Il joypad visto dal supervisore: perso anche quando la scheda scarta gli override
        // o la mappa è cambiata.
        let sup_health = if self.mapping_changed || self.overrides_cleared.is_some() {
            PadHealth::Silent
        } else {
            pad.health
        };
        // Il joypad visto dai gesti: con la mappa cambiata i pulsanti possono stare altrove
        // e non valgono; con gli override spenti dalla scheda il joypad vivo dà ancora
        // «Spegni i motori» e il disarmo di «Arma / disarma» (sotto).
        let gesture_health = if self.mapping_changed {
            PadHealth::Silent
        } else {
            pad.health
        };

        // 5. Gesti: riconosciuti a joypad attivato o nella prova a secco; il motore vede da
        // sé il silenzio del joypad (`tick`), poi con il joypad non vivo si azzera. Nella
        // prova a secco i gesti si riconoscono (avanzamento e ultimo gesto, segnato «a
        // secco») e non agiscono mai: le azioni si svuotano qui, prima del supervisore e dei
        // comandi, e gli eventi di «Spegni i motori» non entrano nella cronologia della prova
        // al banco. All'entrata e all'uscita il motore si azzera: un gesto tenuto oltre il
        // cambio non si completa dall'altra parte, e i suoi pulsanti restano muti fino al
        // rilascio.
        let mut actions: Vec<Action> = Vec::new();
        let dry = self.sup.dry_run();
        // Il giro che chiede la prova a secco: il supervisore la accende dopo (passo 6), ma
        // il motore si azzera già qui, prima del riconoscimento, così in questo giro non si
        // completa niente. Dopo un azzeramento nessun gesto scatta nello stesso giro (le
        // tenute e le combinazioni vogliono un tempo, le pressioni il «giù» visto).
        let entering = !dry
            && sup_intents
                .iter()
                .any(|i| matches!(i, Intent::DryRun(true)));
        if entering || dry != self.was_dry {
            self.gestures.reset(now);
            // Gli annullamenti dell'azzeramento sono della parte che si lascia.
            let left = self.gestures.drain_kill_events();
            if !self.was_dry {
                obs.extend(
                    left.into_iter()
                        .map(|(at, gesture)| BenchObs::Kill { at, gesture }),
                );
            }
            // Una richiesta rifiutata dal supervisore torna indietro al giro dopo, con un
            // altro azzeramento.
            self.was_dry = dry || entering;
        }
        let recognising = dry || self.sup.activation().is_some();
        let gesturing = recognising && gesture_health == PadHealth::Alive;
        let life_at = pad.snapshot.as_ref().and_then(|s| s.life_at);
        if recognising && (!self.recognising || gap) {
            // Il primo giro che riconosce i gesti, o il primo dopo un buco: il motore non
            // osservava, e i pulsanti premuti fin qui nascono muti fino al rilascio.
            self.gestures.tick(now, now);
        }
        self.recognising = recognising;
        if recognising {
            for e in &edges {
                actions.extend(self.gestures.feed(e));
            }
            let alive_until = life_at.map_or(now, |t| t.min(now));
            actions.extend(self.gestures.tick(now, alive_until));
        }
        if !gesturing {
            actions.clear();
            self.gestures.reset(now);
        }
        let kill_events = self.gestures.drain_kill_events();
        let muted = if gesturing {
            let moved: Vec<PadButton> = edges.iter().map(|e| e.button).collect();
            let down = pad.snapshot.as_ref().map_or(0, |s| s.buttons);
            self.gestures.muted(down, &moved)
        } else {
            Vec::new()
        };
        if dry {
            let last = actions.pop();
            actions.clear();
            if let Some(a) = last {
                self.last_gesture = Some(LastGesture {
                    action: a,
                    at: now,
                    dry: true,
                });
            }
        } else {
            for (at, gesture) in kill_events {
                obs.push(BenchObs::Kill { at, gesture });
            }
        }
        let mut sup_actions = Vec::new();
        for a in actions {
            obs.push(BenchObs::Gesture {
                at: now,
                action: a.clone(),
            });
            self.last_gesture = Some(LastGesture {
                action: a.clone(),
                at: now,
                dry: false,
            });
            // La scheda scarta gli override: valgono solo «Spegni i motori» e «Arma /
            // disarma» con la scheda non disarmata, che disarma (due COMMAND_LONG, che la
            // scheda prende): il disarmo si deve sempre poter dare (decisione del
            // proprietario, 07/12/2026). «Arma / disarma» a scheda disarmata armerebbe, e
            // cade come le altre.
            let disarms = a == Action::ArmDisarm && armed != Some(false);
            if self.overrides_cleared.is_some() && a != Action::Kill && !disarms {
                notices.push(format!(
                    "{}: la scheda scarta i comandi del joypad («{OVERRIDES_CLEARED}»)",
                    a.name()
                ));
                continue;
            }
            if a == Action::DriveToggle {
                self.shaper.toggle(now);
                continue;
            }
            // Una calibrazione in corso blocca solo ciò che può avviare i motori: disarmo,
            // modi, ripresa del comando e «Spegni i motori» passano sempre.
            if o.calib_busy && starts_motors(&a, armed) {
                notices.push(format!("{}: non durante una calibrazione", a.name()));
                continue;
            }
            // Il gesto che arma e un comando diretto letti nello stesso giro: l'ordine fra
            // la tenuta e il clic non si sa, e vince il comando del pilota, che manda di
            // meno (task 32, giro 3).
            if let Some(what) =
                overriding.filter(|_| a == Action::ArmDisarm && armed == Some(false))
            {
                notices.push(format!("{ARM_OVERRIDDEN} {}", what.words()));
                continue;
            }
            if matches!(
                a,
                Action::ArmDisarm | Action::Resume | Action::Kill | Action::Mode(_)
            ) {
                self.last_pilot_action = Some(now);
            }
            sup_actions.push(a);
        }
        // «Arma» e «Decolla» dello schermo avviano i motori: cadono come i gesti con gli
        // override scartati dalla scheda e durante una calibrazione.
        let screen_block = self.screen_block(&o);
        sup_intents.retain(|i| {
            let what = match i {
                Intent::Arm => "Arma",
                Intent::GuidedTakeoff { .. } => "Decolla",
                _ => return true,
            };
            match screen_block {
                Some(why) => {
                    notices.push(format!("{what} rifiutato: {why}"));
                    false
                }
                None => true,
            }
        });
        for i in &sup_intents {
            if matches!(
                i,
                Intent::Kill
                    | Intent::BenchArmOffCentre
                    | Intent::Resume
                    | Intent::Arm
                    | Intent::GuidedTakeoff { .. }
            ) {
                self.last_pilot_action = Some(now);
            }
        }

        // Il segno dell'arresto non confermato e il suo seguito.
        self.follow_kill(&o, now, &mut sup_intents, &mut notices);

        // 6. Supervisore. Il joypad finto attivato con un collegamento che non è il
        // simulatore si spegne prima di ogni invio: mai il joypad finto verso una scheda vera.
        if self.opts.fake_pad && !o.simulator && self.sup.activation().is_some() {
            self.sup.switch_off_now();
            notices.push(FAKE_PAD_SIM_ONLY.into());
        }
        let outcomes = self.outcomes(&o, now, &mut obs, &mut notices);
        let before = *self.sup.state();
        let was_active = self.sup.activation().is_some();
        let vehicle = VehicleFacts {
            link_up: o.connected,
            armed: o.armed,
            mode: o.mode,
            gps_good: o.gps_good,
            takeoff_alt_m: o.takeoff_alt_m,
            system_status: o.system_status,
        };
        let centred = o.shaped == ManualControl::NEUTRAL;
        // Con gli override scartati «Arma / disarma» arriva al supervisore solo per disarmare
        // (passo 5): se nel suo giro l'Arm in attesa si chiude e la scheda risulta
        // disarmata, il motivo fra i blocchi dell'armamento fa sì che il gesto non armi.
        let arm_blockers = gesture_arm_blockers(self.overrides_cleared.is_some(), &o.arm_blockers);
        let inputs = SafetyInputs {
            now,
            health: sup_health,
            shaped,
            centred,
            vehicle,
            actions: &sup_actions,
            intents: &sup_intents,
            outcomes: &outcomes,
            flight_blockers: &o.flight_blockers,
            bench_blockers: &o.bench_blockers,
            arm_blockers: &arm_blockers,
            arm_blockers_except_sticks: &o.arm_blockers_except_sticks,
            aux_allowed: &self.opts.aux,
        };
        let result = self.sup.tick(&inputs);
        // I motivi e l'effetto dei pulsanti, con lo stato del supervisore dopo il giro e gli
        // stessi ingressi: quelli che l'intento del prossimo clic troverà.
        let activate_blocker = self.sup.activate_blocker(Activation::Flight, &inputs);
        let activate_effect = self.sup.activate_effect(Activation::Flight, &inputs);
        let bench_activate_blocker = self.sup.activate_blocker(Activation::Bench, &inputs);
        let bench_activate_effect = self.sup.activate_effect(Activation::Bench, &inputs);
        let deactivate_blocker = self.sup.deactivate_blocker(&inputs).map(str::to_string);
        let screen_arm_blocker = screen_block
            .or_else(|| self.sup.screen_arm_refusal(&inputs))
            .map(str::to_string);
        let screen_takeoff_blocker = screen_block
            .or_else(|| self.sup.screen_takeoff_refusal(&inputs))
            .map(str::to_string);
        let screen_mode_blocker = self.sup.screen_mode_refusal().map(str::to_string);
        let dry_run_blocker = self.sup.dry_run_blocker(&inputs).map(str::to_string);
        if matches!(self.sup.state(), SafetyState::Ramp { .. })
            && !matches!(before, SafetyState::Ramp { .. })
        {
            self.last_pilot_action = Some(now);
        }
        if !was_active && self.sup.activation().is_some() {
            // Decisione 29: il joypad dell'attivazione, con la sua mappa di SDL; e la
            // scheda dell'attivazione, con l'identità confermata.
            self.activated_pad = current_pad;
            self.activated_board = o.board.filter(|_| o.identity_confirmed);
            self.activated_stream = Some(o.manual_stream);
        }
        between();
        notices.extend(result.notices.iter().cloned());

        // 7. Invii. Prima il selettore «Modo» con lo stato di questo giro (task 36, m1): un
        // modo del selettore arrivato prima va al worker prima di questi comandi, uno dopo
        // trova il motivo di adesso.
        lock(&shared.directs).screen_mode = self.sup.screen_mode_refusal();
        for &(id, cmd) in &result.commands {
            if matches!(cmd, VehicleCommand::Guided | VehicleCommand::Arm) {
                // Il Guided del decollo dallo schermo e l'Arm (dello schermo o del gesto)
                // partono solo se dalla lettura non è arrivato nessun comando diretto, e il
                // lucchetto resta preso fino all'invio: un comando diretto premuto dopo
                // «Decolla» o «Arma» non viene mai scavalcato. Se è arrivato, non partono:
                // il giro dopo legge il comando, fa cadere il decollo e dice tutti e due,
                // con l'avviso (task 32, giro 3, M2).
                let sent = lock(&shared.directs);
                if sent.sent != directs {
                    if cmd == VehicleCommand::Arm {
                        self.sup.forget_arm(id);
                        self.arm_held = true;
                    } else {
                        self.sup.hold_guided(id);
                    }
                    continue;
                }
                gcs.send(Command::Vehicle { id, cmd });
                drop(sent);
                self.track(id, cmd, now);
                continue;
            }
            gcs.send(Command::Vehicle { id, cmd });
            self.track(id, cmd, now);
            if cmd == VehicleCommand::ForceDisarm {
                let resent = std::mem::take(&mut self.resend_next);
                if resent {
                    self.follow_up = self.noticed_mark.map(|m| (m, KillFollowUp::Resent(id)));
                }
                self.remember_kill(id, now, &o, resent);
            }
        }
        // Senza la generazione dell'attivazione non parte niente: fra due letture, quella
        // che manda di meno.
        match result.manual.zip(self.activated_stream) {
            Some((mc, stream)) => {
                gcs.send(Command::Manual { mc, stream });
                // L'attesa dell'eco riparte solo quando l'uscita esce dalla tolleranza
                // dell'àncora, in PWM con il modello della scheda dell'eco, o quando il
                // modello cambia: il tremolio di una levetta vera non la azzera a ogni giro.
                self.echo_window = Some(EchoWindow::after_send(
                    self.echo_window,
                    mc,
                    o.board_model,
                    now,
                ));
            }
            None if self.last_manual.is_some() => {
                // Una fermata voluta: il prossimo inizio passa dal cancello dell'identità.
                gcs.send(Command::ManualPause);
                obs.push(BenchObs::StreamStopped { at: now });
                self.echo_window = None;
            }
            None => self.echo_window = None,
        }
        self.follow_stream(&o, result.manual.is_some(), &mut notices);
        self.last_manual = result.manual;
        let bench = self.sup.activation() == Some(Activation::Bench);
        for i in &sup_intents {
            let (step, what) = match i {
                Intent::BenchStopStream => (BenchStep::StopStream, "Ferma l'invio"),
                Intent::BenchMuteAll => (BenchStep::MuteAll, "Silenzia tutto"),
                Intent::BenchStallReader => (BenchStep::StallReader, "Blocca la lettura"),
                _ => continue,
            };
            if !bench {
                notices.push(format!("{what}: solo con il joypad attivato al banco"));
                continue;
            }
            let at = match step {
                BenchStep::StopStream => {
                    gcs.send(Command::BenchMute(Mute::ManualOnly));
                    now
                }
                BenchStep::MuteAll => {
                    gcs.send(Command::BenchMute(Mute::All));
                    now
                }
                _ => {
                    let taken = pad.snapshot.as_ref().map_or(now, |s| s.taken_at);
                    self.slot.stall_at(now, BENCH_MUTE_MAX);
                    taken
                }
            };
            obs.push(BenchObs::Trigger { at, step });
        }
        if result.rumble {
            self.slot
                .rumble(RUMBLE_STRENGTH, RUMBLE_STRENGTH, RUMBLE_FOR);
        }

        // 8. Cronologia e stato.
        self.observe_timeline(&o, &pad, now, result.manual, &mut obs);
        let mut st = lock(out);
        for n in notices {
            st.notice(now, n);
        }
        for e in obs {
            st.record(e);
        }
        st.prune(now);
        st.state = *self.sup.state();
        st.activation = self.sup.activation();
        st.countdown = self.sup.countdown(now);
        st.planned_fallback = self.sup.planned_fallback();
        st.on_simulator = o.simulator;
        st.health = pad.health;
        st.snapshot = pad.snapshot.clone();
        st.pads = self.slot.pads();
        st.reader_error = self.slot.error();
        st.shaped = o.sticks;
        st.sent = result.manual;
        st.drive = self.shaper.drive();
        st.drive_blend = self.shaper.blend(now);
        st.progress = if gesturing {
            self.gestures.progress(life_at.map_or(now, |t| t.min(now)))
        } else {
            Vec::new()
        };
        st.last_gesture = self.last_gesture.clone();
        st.muted = muted;
        st.dry_run = self.sup.dry_run();
        st.props_off = self.props_off;
        st.gate = o.gate;
        st.preflight = o.preflight;
        st.flight_blockers = o.flight_blockers;
        st.bench_blockers = o.bench_blockers;
        st.activate_blocker = activate_blocker;
        st.activate_effect = activate_effect;
        st.bench_activate_blocker = bench_activate_blocker;
        st.bench_activate_effect = bench_activate_effect;
        st.deactivate_blocker = deactivate_blocker;
        st.arm_blockers = arm_blockers.into_owned();
        st.screen_arm_blocker = screen_arm_blocker;
        st.screen_takeoff_blocker = screen_takeoff_blocker;
        st.screen_mode_blocker = screen_mode_blocker;
        st.screen_modes = self
            .cfg
            .as_ref()
            .map(|c| c.buttons.screen_modes())
            .unwrap_or_default();
        st.dry_run_blocker = dry_run_blocker;
        st.echo = o.echo;
        st.echo_sent = o.echo_sent;
        st.echo_rc = o.echo_rc;
        st.manual = o.manual;
        st.board = o.board_model;
        st.compensation = o.compensation;
        st.board_yaw_expo = o.board_yaw_expo;
        st.bench_valid = o.bench_valid;
        st.bench_invalid = o.bench_invalid;
        st.board_is_sitl = o.board_is_sitl;
        let fresh_mode = o.mode.filter(|_| o.system_status.is_some());
        self.modes.step(&o.shown, fresh_mode, o.heartbeat_at);
        st.mode_confirmed = self.modes.confirmed;
        st.commands = o.shown;
        st.config_error = config_error;
        st.mapping_changed = self.mapping_changed;
        st.ticks += 1;
        st.armed = armed;
        st.kill_unconfirmed = o.kill_mark;
        st.kill_follow_up = self
            .follow_up
            .filter(|(id, _)| o.kill_mark.is_some_and(|k| k.id == *id));
        st.reread_params = o.reread;
        st.stream_blocked = self.stream_blocked.clone();
        st.neutral_hold = self.neutral_hold.clone();
    }

    /// Perché «Arma» e «Decolla» dello schermo non passano in questo giro, prima del
    /// supervisore: gli override scartati dalla scheda («RC overrides cleared by pilot
    /// input», il joypad vale perso) e una calibrazione in corso, come per i gesti.
    fn screen_block(&self, o: &Observed) -> Option<&'static str> {
        if self.overrides_cleared.is_some() {
            Some(SCREEN_OVERRIDES_CLEARED)
        } else if o.calib_busy {
            Some(SCREEN_CALIBRATING)
        } else {
            None
        }
    }

    /// Segue un comando mandato (dal supervisore o dalla maniglia) nei record del worker.
    fn track(&mut self, id: CommandId, cmd: VehicleCommand, ordered: Instant) {
        self.tracked.insert(
            id.0,
            Tracked {
                cmd,
                attempts: 0,
                closed: false,
                procedure: self.sup.procedure_command(id),
                ordered,
            },
        );
    }

    /// Dimentica quello che il runtime sapeva della scheda di prima.
    fn forget_board(&mut self) {
        self.last_board = None;
        self.yaw_expo = None;
        self.overrides_cleared = None;
        self.confirmed_board = None;
        self.activated_board = None;
        self.activated_stream = None;
        self.activated_pad = None;
        self.mapping_changed = false;
    }

    /// Il cancello dei parametri e l'identità della scheda con il joypad attivato (la
    /// scheda nuova o un parametro cambiato dopo l'attivazione non passano mai da soli). A
    /// scheda disarmata una voce letta sbagliata disattiva il joypad, e una voce in dubbio,
    /// non ancora letta o l'identità da riconfermare danno levette neutre (un buco del
    /// Wi-Fi a terra non disattiva). Con la scheda armata o d'armamento ignoto il flusso non
    /// cambia mai, e il pilota ne ha l'avviso. Restituisce le levette per il supervisore.
    fn follow_gate(
        &mut self,
        o: &Observed,
        armed: Option<bool>,
        intents: &mut Vec<Intent>,
        notices: &mut Vec<String>,
    ) -> ManualControl {
        let active = self.sup.activation().is_some() && !self.sup.dry_run();
        if !active {
            self.gate_noticed = None;
            self.neutral_hold = None;
            return o.shaped;
        }
        let mut unsure = o.gate_unsure.clone();
        if !o.identity_confirmed {
            unsure.push(identity_item(false).text());
        }
        if armed != Some(false) {
            self.neutral_hold = None;
            let problems: Vec<String> = o.gate_wrong.iter().chain(&unsure).cloned().collect();
            if problems.is_empty() {
                self.gate_noticed = None;
            } else {
                let text = format!(
                    "Il cancello della scheda non è più superato: {}. Con la scheda armata il \
                     joypad resta attivo",
                    problems.join("; ")
                );
                if self.gate_noticed.as_ref() != Some(&text) {
                    notices.push(text.clone());
                    self.gate_noticed = Some(text);
                }
            }
            return o.shaped;
        }
        if !o.gate_wrong.is_empty() {
            intents.push(Intent::Deactivate);
            self.neutral_hold = None;
            self.gate_noticed = None;
            notices.push(format!(
                "Il cancello della scheda non è più superato: {}; joypad disattivato",
                o.gate_wrong.join("; ")
            ));
            return ManualControl::NEUTRAL;
        }
        self.gate_noticed = None;
        if unsure.is_empty() {
            if self.neutral_hold.take().is_some() {
                notices.push("Cancello della scheda di nuovo superato: levette vive".into());
            }
            return o.shaped;
        }
        let text = unsure.join("; ");
        if self.neutral_hold.as_ref() != Some(&text) {
            notices.push(format!(
                "Levette neutre finché il cancello della scheda non torna superato: {text}"
            ));
            self.neutral_hold = Some(text);
        }
        ManualControl::NEUTRAL
    }

    /// Il flusso partito arriva alla scheda? Il worker conta ogni MANUAL_CONTROL che fa
    /// cadere, con il motivo (`ManualStats`; i silenzi della prova al banco no, sono voluti):
    /// se i conti crescono mentre il flusso c'è, il pilota lo sa subito, una volta per
    /// episodio, e la fascia lo mostra finché gli invii non tornano a crescere senza cadute.
    fn follow_stream(&mut self, o: &Observed, streaming: bool, notices: &mut Vec<String>) {
        let m = &o.manual;
        let drops = [
            m.dropped_no_target,
            m.dropped_no_link,
            m.dropped_stale,
            m.dropped_old_stream,
            m.refused_unconfirmed,
            m.send_errors,
        ];
        let before = self.manual_counts.replace((drops, m.sent));
        if !streaming {
            self.stream_blocked = None;
            return;
        }
        let Some((drops_before, sent_before)) = before else {
            return;
        };
        let why = drops
            .iter()
            .zip(drops_before)
            .zip(DROP_WORDS)
            .find(|((n, b), _)| **n > *b)
            .map(|(_, w)| w);
        match why {
            Some(why) => {
                let text = format!(
                    "Il flusso del joypad non arriva alla scheda: {why}. Se è armata interviene \
                     il suo failsafe radio"
                );
                if self.stream_blocked.as_ref() != Some(&text) {
                    notices.push(text.clone());
                    self.stream_blocked = Some(text);
                }
            }
            None if self.stream_blocked.is_some() && m.sent > sent_before => {
                self.stream_blocked = None;
                notices.push("Il flusso del joypad arriva di nuovo alla scheda".into());
            }
            None => {}
        }
    }

    /// Copia da `Shared`, sotto il suo lucchetto, quello che serve al giro, e fa i conti
    /// fuori. I parametri si copiano per nome (`ParamCopy`): un nome che un conto chiede e
    /// non era copiato si copia e il conto si rifà.
    fn observe(&mut self, gcs: &Gcs, now: Instant, pad: &PadView) -> Observed {
        let names = self.param_names.clone();
        let mut seen = gcs.read(|s| self.copy_shared(s, &names));
        let facts = loop {
            let facts = ParamFacts::of(&seen.params);
            let missed = seen.params.take_missed();
            if missed.is_empty() {
                break facts;
            }
            self.param_names.extend(missed.iter().cloned());
            gcs.read(|s| seen.params.add(&s.params, &missed));
        };
        self.compute(seen, facts, gcs, now, pad)
    }

    /// La copia di `Shared` del giro.
    fn copy_shared(&mut self, s: &Shared, names: &[String]) -> Seen {
        let link = &s.link;
        let v = &s.vehicle;
        let mut params = ParamCopy::default();
        params.add(&s.params, names);
        let records: Vec<CommandRecord> = s
            .commands
            .iter()
            .filter(|r| self.tracked.contains_key(&r.id.0))
            .cloned()
            .collect();
        let skip = s.commands.len().saturating_sub(COMMANDS_SHOWN);
        Seen {
            connected: link.state == LinkState::Connected,
            simulator: link.simulator,
            target: link.target,
            loss_percent: link.loss_percent,
            identity_confirmed: link.identity_confirmed,
            board: link.board,
            board_changes: link.board_changes,
            manual_stream: link.manual_stream,
            reboots: link.reboots,
            resumes: link.resumed_after_gap,
            heartbeat_at: v.heartbeat_at,
            armed_flag: v.armed,
            mode: v.custom_mode,
            system_status: v.system_status,
            gps_good: v.gps_good(),
            rc: v
                .rc
                .map(|r| [r.channels[0], r.channels[1], r.channels[2], r.channels[3]]),
            rc_at: v.rc_at,
            beats: Self::new_arrivals(&mut self.beats_logged, v.arrivals.beat_count, |seen| {
                v.arrivals.beats_after(seen)
            }),
            echoes: Self::new_arrivals(&mut self.echoes_logged, v.arrivals.echo_count, |seen| {
                v.arrivals.echoes_after(seen)
            }),
            params,
            params_complete: matches!(s.params.state(), Download::Complete),
            sitl: s.params.iter().any(|q| q.name.starts_with("SIM_")),
            interlock: crate::calib::Interlock::of(&s.calib, &s.manual),
            manual: s.manual.clone(),
            records,
            shown: s.commands.iter().skip(skip).cloned().collect(),
            texts: self.new_texts(v),
            kill_mark: s.kill_unconfirmed,
        }
    }

    /// I conti del giro sulla copia di `Shared`, fuori dal lucchetto.
    fn compute(
        &mut self,
        mut seen: Seen,
        facts: ParamFacts,
        gcs: &Gcs,
        now: Instant,
        pad: &PadView,
    ) -> Observed {
        let heartbeat_age = seen.heartbeat_at.map(|t| now.saturating_duration_since(t));
        let fresh = heartbeat_age.is_some_and(|a| a <= ARMED_FRESH);
        let armed = (seen.connected && fresh).then_some(seen.armed_flag);
        // La compensazione delle zone morte e l'expo dell'imbardata: gli ultimi noti della
        // scheda seguita (i suoi parametri non cambiano rileggendoli; un cambio di scheda li
        // dimentica).
        if facts.board_model.is_some() {
            self.last_board = facts.board_model;
        }
        if facts.yaw_expo.is_some() {
            self.yaw_expo = facts.yaw_expo;
        }
        let yaw_expo = self.yaw_expo.unwrap_or(false);
        let board_is_sitl = seen.params_complete.then_some(seen.sitl);
        let reread = facts.gate.iter().any(|g| g.doubt == Some(Doubt::Uncertain));
        // Le voci sbagliate valgono solo a parametri tutti letti: durante uno scaricamento
        // (anche «Rileggi i parametri») una voce senza valore è da leggere, non sbagliata.
        let mut gate_wrong = Vec::new();
        let mut gate_unsure = Vec::new();
        for g in facts.gate.iter().filter(|g| !g.ok) {
            if g.doubt.is_none() && seen.params_complete {
                gate_wrong.push(g.text());
            } else {
                gate_unsure.push(g.text());
            }
        }
        let mut gate_items = facts.gate;
        gate_items.push(identity_item(seen.identity_confirmed));

        let first_live = self.last_board.map_or(NO_COMPENSATION, |b| b.first_live());
        let (sticks, shaped) = match (&self.cfg, &pad.snapshot) {
            (Some(c), Some(snap)) if snap.pad.is_some() => {
                let sticks = self.shaper.shape(&snap.axes, &c.shaping, yaw_expo, now);
                (sticks, to_units(&sticks, &first_live))
            }
            _ => (NEUTRAL_STICKS, ManualControl::NEUTRAL),
        };

        let rc_fresh = seen
            .rc_at
            .is_some_and(|t| now.saturating_duration_since(t) <= ECHO_FRESH);
        let echo = echo_verdict(&EchoInputs {
            sent: self.last_manual,
            stable_for: EchoWindow::stable_for(
                self.echo_window.as_ref(),
                facts.board_model.as_ref(),
                now,
            ),
            rc: seen.rc,
            rc_fresh,
            board: facts.board_model,
        });

        let bench_invalid = self.cfg.as_ref().map(|c| {
            c.bench_invalid(&pad.mapping).or_else(|| {
                // n3-1: una prova smentita non vale, qualunque cosa dica il file; n4-3: e
                // se il file la tiene ancora, lo dice.
                let guid = self.cfg_guid.as_deref()?;
                let print = c.bench.as_ref()?.fingerprint();
                let in_file = lock(&self.disproved)
                    .iter()
                    .find(|m| m.is(guid, print))
                    .map(|m| m.in_file)?;
                Some(
                    if in_file {
                        BENCH_WITHDRAWN_IN_FILE
                    } else {
                        BENCH_WITHDRAWN
                    }
                    .to_owned(),
                )
            })
        });
        let bench_valid = bench_invalid.as_ref().map(Option::is_none);
        let bench = match (&pad.guid, bench_valid) {
            (None, _) => BenchState::NoPad,
            (Some(_), Some(true)) => BenchState::Passed,
            (Some(_), _) => BenchState::NotPassed,
        };
        let snap = pad.snapshot.as_ref().filter(|s| s.pad.is_some());
        let install = if self.opts.sim {
            InstallState::Sim
        } else {
            InstallState::Real {
                sdl_ok: self.slot.error().is_none(),
                pi_wifi_confirmed: self.install_ok,
            }
        };

        // Blocchi che non sono voci dei controlli prima del volo: valgono per l'attivazione
        // al banco e in volo e per l'armamento.
        let mut common = Vec::new();
        if let Some(e) = &self.config_error {
            common.push(format!("Configurazione del joypad: {e}"));
        } else if pad.guid.is_some()
            && (self.cfg.is_none() || pad.guid.as_deref() != self.cfg_guid.as_deref())
        {
            common.push("Configurazione del joypad non ancora caricata".into());
        }
        common.extend(link_blockers(
            seen.interlock,
            self.opts.fake_pad && !seen.simulator,
            self.overrides_cleared.is_some(),
        ));
        let mut activation_extra = common.clone();
        if !seen.identity_confirmed {
            activation_extra.push(identity_item(false).text());
        }

        // I controlli leggono i parametri: con un nome non copiato, si copia e si rifà.
        let (items, flight, bench_b, arm, arm_except) = loop {
            let inputs = PreflightInputs {
                heartbeat_age,
                target: seen.target,
                params_fresh: seen.params_complete,
                params: &seen.params,
                bench,
                activation: self.sup.activation(),
                props_off: self.props_off,
                health: pad.health,
                life_hz: snap.map_or(0.0, |s| s.life_hz),
                twins: snap.is_some_and(|s| s.twins),
                battery: snap.map(|s| s.battery),
                echo: echo.clone(),
                shaped,
                mode: seen.mode,
                gps_good: seen.gps_good,
                loss_percent: seen.loss_percent,
                install,
            };
            let items = preflight(&inputs);
            let flight = activation_blockers(&inputs, Activation::Flight);
            let bench_b = activation_blockers(&inputs, Activation::Bench);
            let arm = arm_blockers(&items);
            let not_neutral: Vec<CheckItem> = items
                .iter()
                .filter(|c| c.id != CheckId::Neutral)
                .cloned()
                .collect();
            let arm_except = arm_blockers(&not_neutral);
            let missed = seen.params.take_missed();
            if missed.is_empty() {
                break (items, flight, bench_b, arm, arm_except);
            }
            self.param_names.extend(missed.iter().cloned());
            gcs.read(|s| seen.params.add(&s.params, &missed));
        };
        let mut flight_blockers = flight;
        flight_blockers.extend(activation_extra.iter().cloned());
        let mut bench_blockers = bench_b;
        if pad.guid.is_some() && pad.mapping.trim().is_empty() {
            bench_blockers.push(NO_SDL_MAPPING.into());
        }
        bench_blockers.extend(activation_extra);
        let arm = with_common(arm, &common);
        let arm_except = with_common(arm_except, &common);

        Observed {
            connected: seen.connected,
            simulator: seen.simulator,
            identity_confirmed: seen.identity_confirmed,
            board: seen.board,
            board_changes: seen.board_changes,
            manual_stream: seen.manual_stream,
            reboots: seen.reboots,
            resumes: seen.resumes,
            heartbeat_at: seen.heartbeat_at,
            armed_flag: seen.armed_flag,
            armed,
            mode: seen.mode,
            system_status: armed.and(seen.system_status),
            gps_good: seen.gps_good,
            takeoff_alt_m: facts.takeoff_alt_m,
            beats: seen.beats,
            echoes: seen.echoes,
            board_model: facts.board_model,
            compensation: self.last_board,
            board_yaw_expo: yaw_expo,
            board_is_sitl,
            gate: gate_items,
            gate_wrong,
            gate_unsure,
            reread,
            preflight: items,
            echo,
            echo_sent: self.last_manual,
            echo_rc: seen.rc.filter(|_| rc_fresh),
            flight_blockers,
            bench_blockers,
            arm_blockers: arm,
            arm_blockers_except_sticks: arm_except,
            calib_busy: seen.interlock.calib_busy,
            sticks,
            shaped,
            bench_valid,
            bench_invalid: bench_invalid.flatten(),
            manual: seen.manual,
            records: seen.records,
            shown: seen.shown,
            texts: seen.texts,
            kill_mark: seen.kill_mark,
        }
    }

    /// Gli arrivi dopo i primi `logged` di `count` (tutti quelli ancora tenuti), e il
    /// conto aggiornato. Al primo giro solo l'ultimo. Un conto più basso del giro prima
    /// (un worker nuovo) li prende tutti. Oltre `ARRIVALS_KEPT` arrivi fra due giri i
    /// più vecchi non ci sono più e la cronologia non li ha: succede solo con un giro
    /// fermo per più di 12 s, che la cronologia segna già come giri saltati (`LateTick`).
    fn new_arrivals<'a, T: Copy + 'a, I: Iterator<Item = &'a T>>(
        logged: &mut Option<u64>,
        count: u64,
        after: impl Fn(u64) -> I,
    ) -> Vec<T> {
        let from = match *logged {
            None => count.saturating_sub(1),
            Some(n) if n > count => 0,
            Some(n) => n,
        };
        *logged = Some(count);
        after(from).copied().collect()
    }

    /// Le occorrenze nuove dei testi della scheda, con l'istante d'arrivo: due testi uguali
    /// sono due occorrenze (`StatusText::count`).
    fn new_texts(&mut self, v: &crate::vehicle::Vehicle) -> Vec<(Instant, String)> {
        let mut seen = HashMap::new();
        let mut out = Vec::new();
        for t in &v.texts {
            let key = (t.text.clone(), t.severity, t.first_at);
            let before = self.texts_seen.get(&key).copied().unwrap_or(0);
            for _ in before..t.count {
                out.push((t.arrived, t.text.clone()));
            }
            seen.insert(key, t.count);
        }
        self.texts_seen = seen;
        out
    }

    /// Gli esiti nuovi dei comandi mandati, per il supervisore, con gli invii e le risposte
    /// nella cronologia.
    fn outcomes(
        &mut self,
        o: &Observed,
        now: Instant,
        obs: &mut Vec<BenchObs>,
        notices: &mut Vec<String>,
    ) -> Vec<(CommandId, CommandResult)> {
        let mut out = Vec::new();
        for r in &o.records {
            let Some(t) = self.tracked.get_mut(&r.id.0) else {
                continue;
            };
            // Il primo invio all'istante dell'ordine (il worker lo manda appena lo riceve:
            // non prima, e di norma entro il giro), gli altri al giro che li vede.
            for n in t.attempts..r.attempts {
                obs.push(BenchObs::CommandSent {
                    at: if n == 0 { t.ordered.min(now) } else { now },
                    cmd: t.cmd,
                });
            }
            t.attempts = t.attempts.max(r.attempts);
            if let (Some(result), false) = (r.result, t.closed) {
                t.closed = true;
                out.push((r.id, result));
                // Un comando del pilota fermato da G-Controller (armamento, decollo, funzioni
                // ausiliarie, un modo da un gesto o dallo schermo): l'avviso è qui. I modi
                // della procedura di perdita li dice il supervisore.
                if let (CommandResult::Refused(why), false) = (result, t.procedure) {
                    notices.push(format!(
                        "{} rifiutato da G-Controller: {}",
                        command_name(&t.cmd),
                        why.reason()
                    ));
                }
                // All'arrivo della risposta, come gli HEARTBEAT: non al giro che la legge,
                // che può essere dopo l'HEARTBEAT che mostra già il suo effetto.
                obs.push(BenchObs::Ack {
                    at: r.answered_at.map_or(now, |a| a.min(now)),
                    cmd: t.cmd,
                    result,
                });
            }
        }
        // Un comando chiuso non ha più tentativi: non serve più seguirlo.
        self.tracked.retain(|_, t| !t.closed);
        out
    }

    /// Ricorda un «Spegni i motori» mandato adesso.
    fn remember_kill(&mut self, id: CommandId, now: Instant, o: &Observed, resent: bool) {
        if self.kills.len() >= KILLS_KEPT {
            self.kills.remove(0);
        }
        self.kills.push((
            id,
            KillPress {
                at: now,
                // Con l'identità da riconfermare (dopo un silenzio breve, quando il pilota
                // preme di più) vale l'ultima confermata, se la scheda non è cambiata dopo.
                board: o.board.filter(|_| o.identity_confirmed).or_else(|| {
                    self.confirmed_board
                        .filter(|(_, changes)| *changes == o.board_changes)
                        .map(|(b, _)| b)
                }),
                board_changes: o.board_changes,
                resumes: (o.resumes, o.reboots),
                resent,
                returned: false,
                settled: false,
            },
        ));
    }

    /// Il segno dell'arresto non confermato: un avviso alla prima comparsa, e il seguito
    /// che l'HEARTBEAT della stessa scheda permette (vedi il commento del modulo).
    fn follow_kill(
        &mut self,
        o: &Observed,
        now: Instant,
        intents: &mut Vec<Intent>,
        notices: &mut Vec<String>,
    ) {
        let new_heartbeat = o.heartbeat_at.is_some() && o.heartbeat_at != self.last_heartbeat_at;
        // Il collegamento caduto, l'identità da confermare, una ripresa dell'HEARTBEAT dopo
        // un silenzio o un riavvio: un ritorno, per ogni arresto ricordato.
        let away = !o.connected || !o.identity_confirmed;
        for (_, k) in &mut self.kills {
            k.returned |= away || k.resumes != (o.resumes, o.reboots);
        }
        let Some(mark) = o.kill_mark else {
            return;
        };
        if self.noticed_mark != Some(mark.id) {
            self.noticed_mark = Some(mark.id);
            notices.push(mark.text().into());
        }
        let last_action = self.last_pilot_action;
        let Some((_, press)) = self.kills.iter_mut().find(|(id, _)| *id == mark.id) else {
            return;
        };
        if press.settled {
            return;
        }
        let follow = |f: KillFollowUp| (mark.id, f);
        if !matches!(
            mark.cause,
            KillCause::LinkLost | KillCause::LinkReopened | KillCause::NoAnswer
        ) {
            // Rifiutato, scheda cambiata, collegamento rifatto da qui: si mostra com'è.
            press.settled = true;
            return;
        }
        if o.board_changes != press.board_changes {
            press.settled = true;
            self.follow_up = Some(follow(KillFollowUp::NotResent(NOT_RESENT_BOARD_CHANGED)));
            notices.push(KillFollowUp::NotResent(NOT_RESENT_BOARD_CHANGED).text());
            return;
        }
        let Some(board) = press
            .board
            .filter(|b| matches!(b.uid, BoardUid::Known { .. }))
        else {
            press.settled = true;
            self.follow_up = Some(follow(KillFollowUp::NotResent(NOT_RESENT_NO_UID)));
            notices.push(KillFollowUp::NotResent(NOT_RESENT_NO_UID).text());
            return;
        };
        // Il primo HEARTBEAT della stessa scheda, confermata, dopo il segno.
        let same = o.identity_confirmed && o.connected && o.board == Some(board);
        let after_mark = o.heartbeat_at.is_some_and(|t| t > mark.at);
        if !(new_heartbeat && same && after_mark) {
            return;
        }
        press.settled = true;
        let f = if !o.armed_flag {
            KillFollowUp::MotorsOff {
                after_return: press.returned,
            }
        } else if press.resent {
            KillFollowUp::NotResent(NOT_RESENT_AGAIN)
        } else if !press.returned {
            KillFollowUp::NotResent(NOT_RESENT_NO_RETURN)
        } else if now.saturating_duration_since(press.at) > KILL_RESEND_MAX_AGE {
            KillFollowUp::NotResent(NOT_RESENT_STALE)
        } else if last_action.is_some_and(|t| t > press.at) {
            KillFollowUp::NotResent(NOT_RESENT_SUPERSEDED)
        } else {
            // Rinvio: un «Spegni i motori» nuovo del supervisore, che non aspetta niente.
            self.resend_next = true;
            intents.push(Intent::Kill);
            notices.push(
                "«Spegni i motori» non confermato: la stessa scheda è tornata armata, si \
                 rimanda"
                    .into(),
            );
            return;
        };
        notices.push(f.text());
        self.follow_up = Some(follow(f));
    }

    /// Le voci della cronologia che vengono dallo stato letto e dal giro.
    fn observe_timeline(
        &mut self,
        o: &Observed,
        pad: &PadView,
        now: Instant,
        sent: Option<ManualControl>,
        obs: &mut Vec<BenchObs>,
    ) {
        // Uno per arrivo, anche più d'uno fra due giri (un giro in ritardo).
        for b in &o.beats {
            obs.push(BenchObs::Vehicle {
                at: b.at,
                armed: b.armed,
                mode: b.mode,
                critical: b.system_status == CRITICAL,
            });
        }
        self.last_heartbeat_at = o.heartbeat_at;
        for e in &o.echoes {
            obs.push(BenchObs::Echo { at: e.at, ch: e.ch });
        }
        for (at, text) in &o.texts {
            obs.push(BenchObs::Text {
                at: *at,
                text: text.clone(),
            });
        }
        if self.last_health != Some(pad.health) {
            self.last_health = Some(pad.health);
            self.sent_after_health = true;
            obs.push(BenchObs::Health {
                at: now,
                health: pad.health,
                life_at: pad.snapshot.as_ref().and_then(|s| s.life_at),
            });
        }
        if self.last_shaped != Some(o.sticks) {
            self.last_shaped = Some(o.sticks);
            obs.push(BenchObs::Shaped {
                at: now,
                sticks: o.sticks,
            });
        }
        let drive = self.shaper.drive();
        if self.last_drive != Some(drive) {
            self.last_drive = Some(drive);
            obs.push(BenchObs::Drive {
                at: now,
                mode: drive,
            });
        }
        if let Some(mc) = sent {
            if self.sent_after_health || self.last_sent_obs != Some(Some(mc)) {
                obs.push(BenchObs::Sent { at: now, mc });
                self.sent_after_health = false;
            }
        }
        self.last_sent_obs = Some(sent);
        if let Some(snap) = pad.snapshot.as_ref().filter(|s| s.pad.is_some()) {
            if self.last_raw_taken != Some(snap.taken_at) {
                self.last_raw_taken = Some(snap.taken_at);
                let half = raw_still(self.cfg.as_ref().and_then(|c| c.shaping.rest_noise)) / 2.0;
                let moved = self.last_raw.is_none_or(|last| {
                    last.iter()
                        .zip(snap.axes.iter())
                        .any(|(a, b)| (a - b).abs() > half)
                });
                if moved {
                    self.last_raw = Some(snap.axes);
                    obs.push(BenchObs::Raw {
                        at: snap.taken_at,
                        axes: snap.axes,
                    });
                }
            }
        }
    }
}

/// Il nome di un comando al veicolo, per gli avvisi.
fn command_name(c: &VehicleCommand) -> String {
    match c {
        VehicleCommand::SetMode(m) => format!("Modo {}", m.name()),
        VehicleCommand::Guided => "Modo Guided".into(),
        VehicleCommand::Arm => "Arm".into(),
        VehicleCommand::Disarm => "Disarmo".into(),
        VehicleCommand::ForceDisarm => "«Spegni i motori»".into(),
        VehicleCommand::Takeoff { .. } => "Decollo".into(),
        VehicleCommand::Aux { function, .. } => format!("Funzione ausiliaria {function}"),
    }
}

/// Nessuna compensazione delle zone morte della scheda: senza i suoi canali letti.
pub const NO_COMPENSATION: FirstLive = FirstLive {
    roll: (0, 0),
    pitch: (0, 0),
    yaw: (0, 0),
    climb_up: 500,
    climb_down: 500,
    descent_end: 500,
    climb_end: 500,
};

/// Il risparmio energetico del Wi-Fi del Pi è confermato spento (controllo 11). Un file
/// illeggibile vale «niente confermato».
fn install_confirmed(store: &Mutex<PadStore>) -> bool {
    lock(store)
        .install()
        .is_ok_and(|f| f.pi_wifi_powersave_off.is_some())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::calib::Interlock;

    /// Al banco da armati la salita si ferma al centro; discesa e altri assi passano.
    #[test]
    fn the_bench_never_sends_climb() {
        let n = ManualControl::NEUTRAL;
        let up = ManualControl::new(900, -300, 1000, 200);
        let capped = no_climb(up);
        assert_eq!(
            (capped.x(), capped.y(), capped.z(), capped.r()),
            (900, -300, n.z(), 200)
        );
        let down = ManualControl::new(0, 0, 0, 0);
        assert_eq!(no_climb(down).z(), 0);
    }

    /// Task 36, I3 e giro 2 (R5): un cambio di modo accettato è confermato quando
    /// l'HEARTBEAT fresco lo mostra, o al primo HEARTBEAT fresco arrivato dopo che il runtime
    /// ha visto l'ACK, qualunque modo dica (la scheda può averlo già lasciato per un
    /// failsafe); poi lo resta. Uno non accettato no; il Guided vale come un modo.
    #[test]
    fn a_mode_is_confirmed_once_the_heartbeat_shows_it() {
        let rec = |id, cmd, result| CommandRecord {
            id: CommandId(id),
            cmd,
            attempts: 1,
            result,
            answered_at: None,
        };
        let t0 = Instant::now();
        let t = |ms| Some(t0 + Duration::from_millis(ms));
        let loiter = VehicleCommand::SetMode(FlightMode::Loiter);
        let accepted = [rec(3, loiter, Some(CommandResult::Accepted))];
        let mut w = ModeWatch::default();
        w.step(&accepted, None, t(0));
        assert_eq!(w.confirmed, None);
        w.step(&accepted, Some(5), t(0));
        assert_eq!(w.confirmed, Some(CommandId(3)));
        w.step(&accepted, Some(6), t(1000));
        assert_eq!(w.confirmed, Some(CommandId(3)));
        // R5: Loiter accettato e lasciato per RTL prima del suo HEARTBEAT.
        let mut w = ModeWatch::default();
        w.step(&accepted, Some(6), t(0));
        assert_eq!(w.confirmed, None, "l'HEARTBEAT di prima dell'ACK");
        w.step(&accepted, Some(6), t(0));
        assert_eq!(w.confirmed, None);
        w.step(&accepted, Some(6), t(1000));
        assert_eq!(
            w.confirmed,
            Some(CommandId(3)),
            "il primo HEARTBEAT dopo l'ACK"
        );
        // In corso: niente, nemmeno con HEARTBEAT nuovi.
        let pending = [rec(4, loiter, None)];
        let mut w = ModeWatch::default();
        w.step(&pending, Some(6), t(0));
        w.step(&pending, Some(6), t(1000));
        assert_eq!(w.confirmed, None);
        let guided = [
            rec(3, loiter, Some(CommandResult::Accepted)),
            rec(5, VehicleCommand::Guided, Some(CommandResult::Accepted)),
            rec(6, VehicleCommand::Arm, None),
        ];
        let mut w = ModeWatch::default();
        w.step(&guided, Some(GUIDED_MODE), t(0));
        assert_eq!(w.confirmed, Some(CommandId(5)));
    }

    #[test]
    fn next_deadline_skips_missed_ticks() {
        let t0 = Instant::now();
        let p = Duration::from_millis(20);
        let ms = Duration::from_millis;
        assert_eq!(next_deadline(t0, t0 + ms(5), p), t0 + ms(20));
        assert_eq!(next_deadline(t0, t0 + ms(75), p), t0 + ms(80));
        // Una scadenza che cade esattamente adesso è già passata.
        assert_eq!(next_deadline(t0, t0 + ms(20), p), t0 + ms(40));
        assert_eq!(missed_ticks(t0, t0 + ms(20), p), 0);
        assert_eq!(missed_ticks(t0, t0 + ms(120), p), 5);
    }

    /// Con gli override scartati il supervisore ha sempre il loro motivo fra i blocchi
    /// dell'armamento, una volta sola: aggiunto nel giro del testo, quando `observe` non
    /// l'ha ancora, e non ripetuto dal giro dopo, quando c'è già.
    #[test]
    fn the_overrides_motive_blocks_the_arm_once() {
        let other = vec!["Batteria del joypad".to_string()];
        assert!(matches!(
            gesture_arm_blockers(false, &other),
            Cow::Borrowed(b) if b == other.as_slice()
        ));
        let first_tick = gesture_arm_blockers(true, &other);
        assert_eq!(
            first_tick.as_ref(),
            [other[0].clone(), overrides_cleared_blocker()].as_slice()
        );
        let observed = link_blockers(Interlock::default(), false, true);
        assert_eq!(observed, vec![overrides_cleared_blocker()]);
        let later = gesture_arm_blockers(true, &observed);
        assert_eq!(later.as_ref(), observed.as_slice(), "motivo ripetuto");
    }

    /// Una calibrazione in corso è fra i blocchi dell'armamento che `observe` dà al
    /// supervisore, letta con lo stesso `calib_busy` del filtro dei gesti: con l'Arm in
    /// attesa il gesto passa il filtro (`starts_motors` con `None`), e se nel giro l'attesa
    /// si chiude con la scheda disarmata il supervisore non arma lo stesso.
    #[test]
    fn a_calibration_is_an_arm_blocker() {
        let busy = Interlock {
            pilot_stream: false,
            calib_busy: true,
        };
        assert!(!starts_motors(&Action::ArmDisarm, None));
        assert_eq!(
            link_blockers(busy, false, false),
            vec![crate::calib::CALIB_BUSY_WHY.to_string()]
        );
        assert!(link_blockers(Interlock::default(), false, false).is_empty());
        // Il passaggio di `observe`: i blocchi del collegamento finiscono in coda a quelli
        // dei controlli, sia nell'elenco intero sia in quello senza le levette.
        let own = vec!["Levette non al centro".to_string()];
        let arm = with_common(own.clone(), &link_blockers(busy, false, false));
        assert_eq!(
            arm,
            vec![own[0].clone(), crate::calib::CALIB_BUSY_WHY.to_string()]
        );
        assert_eq!(
            with_common(Vec::new(), &link_blockers(busy, false, false)),
            vec![crate::calib::CALIB_BUSY_WHY.to_string()]
        );
    }

    /// Revisione A del task 18, I2: durante una calibrazione cadono solo le azioni che
    /// possono avviare i motori.
    #[test]
    fn only_motor_starting_actions_stop_for_a_calibration() {
        use super::super::{AuxPosition, FlightMode};
        let aux = Action::Aux {
            function: 41,
            position: AuxPosition::High,
        };
        for a in [Action::Takeoff, aux.clone()] {
            for armed in [Some(true), Some(false), None] {
                assert!(starts_motors(&a, armed), "{a:?}");
            }
        }
        assert!(starts_motors(&Action::ArmDisarm, Some(false)));
        for armed in [Some(true), None] {
            assert!(
                !starts_motors(&Action::ArmDisarm, armed),
                "il disarmo passa"
            );
        }
        for a in [
            Action::Kill,
            Action::Resume,
            Action::Mode(FlightMode::Rtl),
            Action::Mode(FlightMode::Land),
            Action::DriveToggle,
        ] {
            assert!(!starts_motors(&a, Some(false)), "{a:?}");
        }
    }

    /// Revisione A del task 18, m8: la copia dei parametri ricorda i nomi chiesti e non
    /// copiati, una volta, e dopo la copia risponde come l'originale.
    #[test]
    fn the_param_copy_reports_missing_names() {
        struct Two;
        impl ParamLookup for Two {
            fn value(&self, name: &str) -> Option<f32> {
                (name == "A").then_some(1.0)
            }
            fn kind(&self, _name: &str) -> Option<MavParamType> {
                None
            }
            fn all_read(&self) -> bool {
                true
            }
            fn doubt(&self, name: &str) -> Option<Doubt> {
                (name == "B").then_some(Doubt::Uncertain)
            }
        }
        let mut copy = ParamCopy::default();
        assert_eq!(copy.value("A"), None);
        assert_eq!(copy.doubt("A"), None);
        assert_eq!(copy.value("B"), None);
        assert_eq!(copy.take_missed(), ["A", "B"]);
        assert!(copy.take_missed().is_empty());
        copy.add(&Two, &["A".to_string(), "B".to_string()]);
        assert_eq!(copy.value("A"), Some(1.0));
        assert_eq!(copy.doubt("B"), Some(Doubt::Uncertain));
        assert!(copy.all_read());
        assert!(copy.take_missed().is_empty());
    }

    #[test]
    fn follow_up_texts() {
        assert_eq!(
            KillFollowUp::MotorsOff { after_return: true }.text(),
            "Motori spenti dopo il ritorno della scheda"
        );
        assert!(KillFollowUp::NotResent(NOT_RESENT_STALE)
            .text()
            .starts_with("«Spegni i motori» non rimandato: "));
    }

    #[test]
    fn the_timeline_keeps_thirty_seconds() {
        let t0 = Instant::now();
        let mut s = PilotStatus::new();
        for k in 0..40u64 {
            s.record(BenchObs::StreamStopped {
                at: t0 + Duration::from_secs(k),
            });
        }
        s.prune(t0 + Duration::from_secs(39));
        assert_eq!(s.timeline_seq, 40);
        assert_eq!(s.timeline.len(), 31);
        assert_eq!(
            s.timeline.front().map(BenchObs::at),
            Some(t0 + Duration::from_secs(9))
        );
    }

    /// Le voci di stato registrate solo quando cambiano (guida, salute, levette sagomate,
    /// assi grezzi) che escono dalla cronologia restano in `timeline_base`, la più
    /// recente per tipo e con il suo istante vero: una prova che parte dopo 30 s di stato
    /// fermo sa la guida e la salute. Una voce di stato più vecchia non toglie una più
    /// recente; le voci che sono eventi (lo stop del flusso, l'uscita mandata) non ci vanno.
    #[test]
    fn pruned_state_entries_stay_in_the_base() {
        let t0 = Instant::now();
        let s1 = |k: u64| t0 + Duration::from_secs(k);
        let mut s = PilotStatus::new();
        s.record(BenchObs::Drive {
            at: s1(0),
            mode: DriveMode::Cine,
        });
        s.record(BenchObs::Health {
            at: s1(1),
            health: PadHealth::Alive,
            life_at: Some(s1(1)),
        });
        s.record(BenchObs::Drive {
            at: s1(2),
            mode: DriveMode::Normal,
        });
        s.record(BenchObs::Sent {
            at: s1(3),
            mc: ManualControl::NEUTRAL,
        });
        s.record(BenchObs::StreamStopped { at: s1(4) });
        s.record(BenchObs::Shaped {
            at: s1(40),
            sticks: NEUTRAL_STICKS,
        });
        s.prune(s1(40));
        assert_eq!(s.timeline.len(), 1);
        let kinds: Vec<_> = s.timeline_base.iter().map(BenchObs::at).collect();
        assert_eq!(kinds, [s1(1), s1(2)], "{:?}", s.timeline_base);
        assert!(s.timeline_base.iter().any(|o| matches!(
            o,
            BenchObs::Drive {
                mode: DriveMode::Normal,
                ..
            }
        )));
        // La voce sagomata ancora in cronologia non è nella base.
        assert!(!s
            .timeline_base
            .iter()
            .any(|o| matches!(o, BenchObs::Shaped { .. })));
    }
}
