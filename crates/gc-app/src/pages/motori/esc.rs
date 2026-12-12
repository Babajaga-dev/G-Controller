//! La calibrazione degli ESC (scheda «Calibrazione ESC» della pagina), con la
//! prova motori in modo PWM (`Docs/Calibrazione_ESC.md`, «Calibrazione con la
//! prova motori in modo PWM»): otto passi a schermo, sotto lo stesso STOP e la
//! stessa sicurezza della prova motori.
//!
//! La sequenza delle mani dell'operatore è il cuore della pagina: batteria
//! degli ESC staccata, uscite al massimo, batteria collegata e confermata con
//! «Batteria collegata», poi la discesa al minimo che G-Controller dà da solo
//! dopo [`DESCENT_AFTER`] (come la calibrazione automatica di ArduPilot, a
//! tempo fisso: l'operatore non deve reagire ai bip), e alla fine la sola
//! domanda «Calibrazione ok?». La pagina va avanti solo con i fatti del worker
//! (`MotorView`) più la conferma esplicita dell'operatore.
//! Ogni conferma è un controllo voluto: solo il clic del puntatore, mai Invio,
//! la barra spaziatrice (che è sempre lo STOP) o il secondo clic di un doppio
//! clic, con la guardia del suo posto
//! (`app::button_guard`); un passo dopo non si può premere prima del suo
//! momento, perché i suoi pulsanti non ci sono.
//!
//! Il ripiego con `ESC_CALIBRATION` = 3 e il riavvio non c'è: lascia la scheda
//! cieca fino allo spegnimento (`Docs/Calibrazione_ESC.md`, «Ripiego»).

use std::path::PathBuf;
use std::time::{Duration, Instant, SystemTime};

use eframe::egui::{self, vec2, Button, Label, RichText, Ui};
use gc_core::calc::motors::esc_need;
use gc_core::calc::motors::{EscNeed, EscRecord, Letter};
use gc_core::calib::esc_register::{self, board_key, EscRegister, RegisterError};
use gc_core::calib::motors::{MotorPhase, MotorRequest, MotorView, StopReason, ESC_MAX_HOLD};
use gc_core::calib::CalRequest;
use gc_core::checks::{esc_without_value, EscRegisterFact, ParamLookup};
use gc_core::link::{BoardUid, Command, LinkState, Shared};

use super::safety::{live, reason_text};
use super::test::{self, line, num_cell, quad_panel, seconds_left, Body};
use super::{Actions, MotorSnapshot};
use crate::calib_ui::{
    conditions_panel, messages_panel, refusal_line, start_response, unfocus, Condition, TagKind,
};
use crate::fmt::{num, MISSING};
use crate::quad::OutputMode;
use crate::theme::{Face, Tokens};
use crate::widgets::{self, Icon};

/// Il registro senza la cartella dei dati dell'utente.
pub const NO_APPDATA: &str = "cartella dei dati non disponibile (APPDATA non impostata)";

/// Il registro delle calibrazioni degli ESC della pagina: dove sta e come è
/// stato letto all'avvio (o dopo l'ultima aggiunta). Un registro rifiutato
/// resta rifiutato, con il motivo, e il file com'è.
#[derive(Debug)]
pub struct EscStore {
    path: Option<PathBuf>,
    state: Result<EscRegister, RegisterError>,
}

impl EscStore {
    /// `%APPDATA%\G-Controller\calibrazioni\esc.json`, accanto alla cartella del
    /// joypad (`PadStore::default_dir`); `None` senza `APPDATA`.
    pub fn default_path() -> Option<PathBuf> {
        std::env::var_os("APPDATA").map(|d| {
            PathBuf::from(d)
                .join("G-Controller")
                .join("calibrazioni")
                .join("esc.json")
        })
    }

    /// Il registro in `path` (`esc_register::load`); senza `path` «non
    /// disponibile», con il motivo.
    pub fn load(path: Option<PathBuf>) -> EscStore {
        let state = match &path {
            Some(p) => esc_register::load(p),
            None => Err(RegisterError::Io(NO_APPDATA.to_string())),
        };
        EscStore { path, state }
    }

    /// La scheda collegata come la tiene il registro (`board_of`), per
    /// chiedere poi `fact` fuori dal blocco dei dati condivisi.
    pub fn board_of(s: &Shared) -> Result<String, NoBoard> {
        board_of(s)
    }

    /// Quello che il registro dice della scheda `board`: la sua ultima voce,
    /// il registro rifiutato o non disponibile, oppure perché le calibrazioni
    /// passate non si leggono (il simulatore `simulated`, la scheda non nota).
    /// Mai le voci di un'altra scheda.
    pub fn fact(&self, board: Result<&str, NoBoard>, simulated: bool) -> EscRegisterFact<'_> {
        if simulated {
            return EscRegisterFact::NotRead(SIM_REGISTER);
        }
        let register = match &self.state {
            Ok(register) => register,
            Err(e) => return EscRegisterFact::Refused(e),
        };
        match board {
            Ok(board) => EscRegisterFact::Latest(register.latest_for(board)),
            Err(why) => EscRegisterFact::NotRead(why.need_text()),
        }
    }

    /// Serve calibrare la scheda `board`? Dall'ultima voce della scheda e dai
    /// parametri (`esc_need`), con la sua data; oppure perché le calibrazioni
    /// passate non si leggono (`fact`).
    pub fn need(
        &self,
        board: Result<&str, NoBoard>,
        simulated: bool,
        params: &dyn ParamLookup,
    ) -> (NeedView, Option<String>) {
        match self.fact(board, simulated) {
            EscRegisterFact::NotRead(why) => (NeedView::NotRead(why), None),
            EscRegisterFact::Refused(e) => (NeedView::Refused(e.to_string()), None),
            EscRegisterFact::Latest(record) => {
                let need = match esc_need(record, params) {
                    // Un parametro senza valore dice il suo caso (non letto,
                    // in dubbio, assente): le parole sono quelle del pezzo.
                    EscNeed::Unread(names) => NeedView::Unread(esc_without_value(params, &names).1),
                    EscNeed::NoRecord => NeedView::NoRecord,
                    EscNeed::Changed(changes) => NeedView::Changed(changes),
                    EscNeed::UpToDate => NeedView::UpToDate,
                };
                (need, record.map(|r| r.date.clone()))
            }
        }
    }

    /// Aggiunge `record` (`esc_register::append`) e tiene il registro scritto.
    /// Un registro rifiutato resta com'è, anche sul disco.
    pub fn append(&mut self, record: EscRecord) -> Result<(), RegisterError> {
        let Some(path) = &self.path else {
            return Err(RegisterError::Io(NO_APPDATA.to_string()));
        };
        let register = esc_register::append(path, record)?;
        self.state = Ok(register);
        Ok(())
    }
}

/// La data locale di oggi, `AAAA-MM-GG`.
pub fn today() -> String {
    chrono::Local::now().format("%Y-%m-%d").to_string()
}

/// La registrazione di una calibrazione riuscita.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Saved {
    /// Registrata, con la data.
    Date(String),
    /// Non registrata: il motivo per cui la voce non si costruisce o non si
    /// scrive.
    Failed(String),
    /// Fatta con il simulatore: il registro è degli ESC veri, e una voce finta
    /// direbbe «non serve» alla scheda vera. L'esito resta a schermo.
    Simulator,
}

/// Registra la calibrazione riuscita con i parametri di adesso, la data `date`
/// e la scheda `board` (`session_board`: il perché, se non si sa); con il
/// simulatore (`simulated`) il registro non si tocca, e senza la scheda non si
/// scrive.
pub fn save(
    store: &mut EscStore,
    params: &dyn ParamLookup,
    date: &str,
    board: Result<String, String>,
    simulated: bool,
) -> Saved {
    if simulated {
        return Saved::Simulator;
    }
    let written = board
        .and_then(|board| EscRecord::from_params(params, date, &board).map_err(|e| e.to_string()))
        .and_then(|record| store.append(record).map_err(|e| e.to_string()));
    match written {
        Ok(()) => Saved::Date(date.to_string()),
        Err(why) => Saved::Failed(why),
    }
}

/// Perché il registro non sa di quale scheda si tratta.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NoBoard {
    /// Scheda non collegata, o la sua identità (AUTOPILOT_VERSION seguita da un
    /// heartbeat, `LinkStats::identity_confirmed`) non è confermata.
    Unconfirmed,
    /// La scheda non fornisce un UID (`BoardUid::NotReported`).
    NoUid,
}

impl NoBoard {
    /// Il passo 1: le calibrazioni passate non si leggono, e perché.
    pub fn need_text(self) -> &'static str {
        match self {
            NoBoard::Unconfirmed => BOARD_UNCONFIRMED,
            NoBoard::NoUid => BOARD_NO_UID,
        }
    }

    /// L'esito: perché la calibrazione non si registra.
    pub fn save_text(self) -> &'static str {
        match self {
            NoBoard::Unconfirmed => "identità della scheda non confermata",
            NoBoard::NoUid => "la scheda non fornisce un UID",
        }
    }
}

/// La registrazione con la scheda cambiata fra l'inizio della calibrazione e
/// l'esito.
pub const BOARD_CHANGED: &str = "scheda cambiata durante la calibrazione: la voce sarebbe di \
                                 un'altra scheda";
/// La registrazione senza la scheda dell'inizio della calibrazione.
pub const BOARD_AT_START_UNKNOWN: &str = "scheda dell'inizio della calibrazione non nota";

/// La scheda della registrazione: quella presa all'inizio della sessione
/// (`start`, quando la pagina ha mandato `EscMax`), se è ancora quella
/// collegata adesso (`now`); altrimenti il perché, a parole.
pub fn session_board(
    start: Option<&Result<String, NoBoard>>,
    now: Result<String, NoBoard>,
) -> Result<String, String> {
    let start = match start {
        None => return Err(BOARD_AT_START_UNKNOWN.to_string()),
        Some(Err(why)) => return Err(why.save_text().to_string()),
        Some(Ok(board)) => board,
    };
    let now = now.map_err(|why| why.save_text().to_string())?;
    if now == *start {
        Ok(now)
    } else {
        Err(BOARD_CHANGED.to_string())
    }
}

/// La scheda del registro (`esc_register::board_key`), solo collegata e con
/// l'identità confermata; altrimenti perché non si sa.
pub fn board_of(s: &Shared) -> Result<String, NoBoard> {
    if s.link.state != LinkState::Connected || !s.link.identity_confirmed {
        return Err(NoBoard::Unconfirmed);
    }
    match s.link.board.map(|b| b.uid) {
        Some(BoardUid::NotReported) => Err(NoBoard::NoUid),
        uid => uid.and_then(board_key).ok_or(NoBoard::Unconfirmed),
    }
}

/// Serve calibrare? Dal registro e dai parametri (`esc_need`), o il motivo per
/// cui il registro non si usa.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum NeedView {
    /// Nessuna calibrazione registrata per la scheda.
    NoRecord,
    /// I parametri cambiati dall'ultima calibrazione.
    Changed(Vec<String>),
    /// I parametri sono quelli dell'ultima calibrazione.
    UpToDate,
    /// Almeno uno dei quattro parametri non ha un valore noto: la frase che
    /// dice per ognuno il suo caso (`checks::esc_without_value`).
    Unread(String),
    /// Il registro è rifiutato o non disponibile: il motivo.
    Refused(String),
    /// Le calibrazioni passate non si leggono: il simulatore o la scheda non
    /// nota. Mai «non serve».
    NotRead(&'static str),
}

/// Quello che la scheda «Calibrazione ESC» legge in un giro, oltre alla prova.
#[derive(Debug, Clone, PartialEq)]
pub struct EscSnap {
    /// La conferma «ESC spenti» del worker (`CalState::esc_unpowered`).
    pub unpowered: bool,
    /// I parametri come letti (`None` se non letti o in dubbio).
    pub pwm_type: Option<f32>,
    pub rc_speed: Option<f32>,
    pub safe_disarm: Option<f32>,
    pub esc_calibration: Option<f32>,
    /// Il PWM dei motori armati al minimo (`calc::motors::spin_arm_pwm`).
    pub spin_arm_pwm: Option<u16>,
    pub need: NeedView,
    /// La data dell'ultima calibrazione registrata della scheda; `None` anche
    /// quando il registro non si legge (`NeedView` lo dice).
    pub last_date: Option<String>,
    /// La scheda del registro adesso (`board_of`).
    pub board: Result<String, NoBoard>,
}

/// Gli otto passi, nell'ordine.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EscStep {
    Need,
    Safety,
    Protocol,
    Max,
    /// Batteria degli ESC collegata e, dopo `DESCENT_AFTER`, la discesa.
    Battery,
    Outcome,
    Verify,
    Protect,
}

impl EscStep {
    pub const ALL: [EscStep; 8] = [
        EscStep::Need,
        EscStep::Safety,
        EscStep::Protocol,
        EscStep::Max,
        EscStep::Battery,
        EscStep::Outcome,
        EscStep::Verify,
        EscStep::Protect,
    ];

    /// Il numero del passo, da 1.
    pub fn number(self) -> usize {
        EscStep::ALL.iter().position(|s| *s == self).unwrap_or(0) + 1
    }

    pub fn name(self) -> &'static str {
        match self {
            EscStep::Need => "Serve davvero?",
            EscStep::Safety => "Sicurezza",
            EscStep::Protocol => "Protocollo",
            EscStep::Max => "Uscite al massimo",
            EscStep::Battery => "Batteria collegata",
            EscStep::Outcome => "Esito",
            EscStep::Verify => "Verifica",
            EscStep::Protect => "Protezione",
        }
    }
}

/// Un arresto della calibrazione prima della discesa: il motivo del worker, se
/// il worker aveva già visto le quattro uscite al massimo
/// (`MotorView::esc_max_since`: la batteria degli ESC può essere stata
/// collegata), e i secondi «circa» dopo una perdita.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EscStop {
    pub reason: StopReason,
    pub max_reached: bool,
    pub remaining: Option<f32>,
}

/// Lo stato della calibrazione che resta fra un giro e l'altro: le risposte
/// dell'operatore e quello che la pagina ha visto della sessione degli ESC.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct EscLocal {
    /// «Ho un ESC nuovo, riprogrammato o azzerato» (osservazione).
    pub new_esc: bool,
    /// «Avanti» del passo 1.
    pub need_ok: bool,
    /// «Nessuno è vicino al drone» (osservazione).
    pub nobody_near: bool,
    /// Le conferme del worker, copiate a ogni giro: eliche tolte, ESC spenti.
    pub props: bool,
    pub esc_off: bool,
    /// «Avanti» del passo 3.
    pub protocol_ok: bool,
    /// La sessione del worker vista per ultima (`MotorView::started_at`).
    pub session: Option<SystemTime>,
    /// Quella sessione è una calibrazione degli ESC.
    pub esc_session: bool,
    /// La pagina ha mandato `EscMax` e il worker non l'ha ancora mostrato.
    pub asked_esc: bool,
    /// La scheda del registro quando la pagina ha mandato `EscMax`: la
    /// registrazione vuole la stessa (`session_board`).
    pub board: Option<Result<String, NoBoard>>,
    /// La sessione ha visto le quattro uscite al massimo
    /// (`MotorView::esc_max_since`): resta anche quando il worker chiude la
    /// sessione e lo azzera.
    pub max_seen: bool,
    /// La discesa è partita in questa sessione.
    pub descent: bool,
    /// «Batteria collegata»: da qui, dopo `DESCENT_AFTER`, la discesa.
    pub powered_at: Option<Instant>,
    /// La discesa è stata chiesta al worker.
    pub descent_asked: bool,
    /// «Calibrazione ok?» dopo la discesa (osservazione dell'operatore).
    pub calibration_ok: Option<bool>,
    /// L'ultima calibrazione fermata prima della discesa.
    pub stop: Option<EscStop>,
    /// La registrazione, quando ha un esito.
    pub saved: Option<Saved>,
    /// La registrazione è stata chiesta e non ha ancora un esito.
    pub save_asked: bool,
    /// «Avanti» dell'esito, del passo 7.
    pub outcome_done: bool,
    pub verified: bool,
    /// «Girano tutti in modo regolare?» (osservazione).
    pub regular: Option<bool>,
}

/// Il passo a schermo: dalla fase del worker quando una procedura gira, poi da
/// quello che l'operatore ha confermato.
pub fn esc_step(view: &MotorView, local: &EscLocal) -> EscStep {
    match view.phase {
        MotorPhase::EscMax { at_max: false, .. } => return EscStep::Max,
        MotorPhase::EscMax { at_max: true, .. } => return EscStep::Battery,
        MotorPhase::EscMin => return EscStep::Outcome,
        MotorPhase::Ramp { .. } => return EscStep::Verify,
        _ => {}
    }
    if local.verified {
        EscStep::Protect
    } else if local.outcome_done {
        EscStep::Verify
    } else if local.descent {
        EscStep::Outcome
    } else if !local.need_ok {
        EscStep::Need
    } else if !(local.props && local.esc_off && local.nobody_near) {
        EscStep::Safety
    } else if !local.protocol_ok {
        EscStep::Protocol
    } else {
        EscStep::Max
    }
}

impl EscLocal {
    /// Segue il worker: una sessione nuova degli ESC azzera quello che la
    /// pagina ne sa, conferme dell'operatore della sicurezza comprese (si
    /// danno di nuovo a ogni tentativo); la discesa e un arresto prima della
    /// discesa si ricordano. Una sessione chiusa dal worker (cambio o riavvio
    /// della scheda, collegamento riaperto: `started_at` torna `None`) resta
    /// quella di prima, con quello che la pagina ne sa. `refused`: l'ultimo
    /// avvio della pagina è stato rifiutato.
    pub fn follow(&mut self, view: &MotorView, s: &MotorSnapshot, refused: bool) {
        self.props = s.board.props_removed;
        self.esc_off = s.esc.unpowered;
        if refused {
            self.asked_esc = false;
        }
        if view.started_at != self.session {
            let closed = view.started_at.is_none();
            self.session = view.started_at;
            if !closed {
                self.esc_session = self.asked_esc
                    || matches!(view.phase, MotorPhase::EscMax { .. } | MotorPhase::EscMin);
                self.asked_esc = false;
                if self.esc_session {
                    *self = EscLocal {
                        new_esc: self.new_esc,
                        need_ok: self.need_ok,
                        props: self.props,
                        esc_off: self.esc_off,
                        protocol_ok: self.protocol_ok,
                        session: self.session,
                        esc_session: true,
                        board: self.board.take(),
                        ..EscLocal::default()
                    };
                }
            }
        }
        if !self.esc_session {
            return;
        }
        self.max_seen |= view.esc_max_since.is_some();
        match view.phase {
            MotorPhase::EscMin => self.descent = true,
            MotorPhase::Stopped(reason) if !self.descent && self.stop.is_none() => {
                self.stop = Some(EscStop {
                    reason,
                    max_reached: self.max_seen,
                    remaining: view.remaining_after_loss,
                });
            }
            _ => {}
        }
    }

    /// «Rifai la calibrazione» e «Nuova calibrazione»: di nuovo dal passo 2,
    /// con le risposte del passo 1 e del protocollo.
    fn redo(&mut self) {
        *self = EscLocal {
            new_esc: self.new_esc,
            need_ok: self.need_ok,
            protocol_ok: self.protocol_ok,
            props: self.props,
            esc_off: self.esc_off,
            session: self.session,
            ..EscLocal::default()
        };
    }
}

/// Dopo un arresto prima della discesa: come possono essere rimasti gli ESC e
/// che cosa fare.
pub const LEFT_POWERED: &str =
    "La batteria degli ESC può essere collegata e gli ESC possono avere \
                                imparato estremi sbagliati o essere in programmazione: stacca la \
                                batteria degli ESC, poi rifai la calibrazione.";
pub const LEFT_UNPOWERED: &str = "Se la batteria degli ESC è rimasta staccata, gli ESC non hanno \
                                  imparato niente; se l'hai collegata, staccala. Poi riprova.";
/// Dopo una discesa non confermata o un suono non sentito.
pub const NOT_CONFIRMED: &str = "Calibrazione non confermata: gli ESC possono non avere imparato \
                                 il minimo. Stacca la batteria degli ESC e rifai la calibrazione.";
/// La discesa senza le uscite al minimo viste.
pub const MIN_NOT_SEEN: &str = "Le uscite al minimo non si sono viste in SERVO_OUTPUT_RAW.";
/// La sessione chiusa dal worker dopo la discesa e prima della registrazione.
pub const CLOSED: &str = "La scheda è cambiata, si è riavviata o è stata ricollegata: la \
                          procedura è chiusa e niente è stato registrato. Stacca la batteria \
                          degli ESC e rifai la calibrazione.";
/// «No» a «Calibrazione ok?»: non calibrato, mai registrato.
pub const NOT_CALIBRATED: &str = "Non calibrato: stacca la batteria degli ESC e rifai la \
                                  calibrazione. Niente è stato registrato.";
/// Il passo 4: la batteria degli ESC collegata troppo presto.
pub const TOO_EARLY: &str = "Se hai collegato la batteria degli ESC prima che le quattro uscite \
                             fossero al massimo, premi STOP e staccala: un ESC acceso con la sua \
                             uscita al minimo si arma, e gira a tutto gas quando l'uscita sale.";
/// Dopo «Batteria collegata», il tempo dopo cui G-Controller porta da solo le
/// uscite al minimo (scelta della procedura). I due bip arrivano circa 2 s dopo
/// l'accensione con il segnale al massimo e il minimo va dato entro circa 2 s
/// dai bip, prima della programmazione (manuale EMAX BLHeli, sezioni C2 e G, in
/// `Docs/Calibrazione_ESC.md`): con il clic dato appena collegata la batteria,
/// 2,5 s cadono fra i bip e la programmazione.
pub const DESCENT_AFTER: Duration = Duration::from_millis(2500);
/// Il passo 5, con le uscite aggiornate: collegare e confermare subito.
pub const CONNECT_NOW: &str = "Collega adesso la batteria degli ESC e premi subito «Batteria \
                               collegata»: dopo 2,5 s G-Controller porta da solo le uscite al \
                               minimo. Non devi reagire ai bip.";
/// Il passo 5 con le uscite non aggiornate: niente «Collega».
pub const NOT_FRESH: &str = "Non collegare la batteria degli ESC: uscite non aggiornate. Aspetta \
                             che SERVO_OUTPUT_RAW torni, o premi STOP.";
/// L'esito con il simulatore.
pub const SIM_NOT_SAVED: &str = "Simulatore: calibrazione non registrata (il registro è degli ESC \
                                 veri).";
/// Il passo 1 con il registro rifiutato o non disponibile.
pub const REGISTER_HOW: &str = "Senza registro non si sa se serve: se vuoi calibrare, premi \
                                «Calibra lo stesso». L'esito non si registrerà finché il registro \
                                resta com'è.";
/// Il passo 1 senza la scheda confermata.
pub const BOARD_UNCONFIRMED: &str = "Calibrazioni passate non lette: l'identità della scheda non \
                                     è confermata.";
/// Il passo 1 con una scheda senza UID.
pub const BOARD_NO_UID: &str = "Calibrazioni passate non lette: la scheda non fornisce un UID, e \
                                il registro le tiene per scheda.";
/// Il passo 1 con il simulatore.
pub const SIM_REGISTER: &str = "Calibrazioni passate non lette: con il simulatore il registro \
                                degli ESC veri non si legge e non si scrive.";
/// Il passo 1 quando le calibrazioni passate non si leggono.
pub const NOT_READ_HOW: &str = "Senza le calibrazioni passate non si sa se serve: se vuoi \
                                calibrare, premi «Calibra lo stesso».";
/// Il passo 1 quando non serve.
pub const NOT_NEEDED: &str =
    "La calibrazione resta negli ESC (verificato il 01/12): non serve rifarla.";
/// La nota del passo 2.
pub const NO_SENSOR: &str = "G-Controller non può accorgersi dell'accensione degli ESC: il \
                             sensore di corrente non vede il ramo degli ESC.";
/// Il protocollo sbagliato.
pub const WRONG_PROTOCOL: &str =
    "Calibra con lo stesso protocollo con cui voli: imposta prima MOT_PWM_TYPE e RC_SPEED";
/// Il protocollo di volo del profilo (consigliati di `seacontroller.toml`).
const FLIGHT_PWM_TYPE: f32 = 2.0;
const FLIGHT_RC_SPEED: f32 = 1600.0;
/// I pulsanti dei passi.
pub const START_MAX: &str = "Porta le uscite al massimo";
pub const BATTERY: &str = "Batteria collegata";
/// La domanda dell'esito, la sola dopo la discesa.
pub const CALIBRATION_OK: &str = "Calibrazione ok?";
/// La domanda della verifica, dopo le rampe.
pub const RUN_SMOOTHLY: &str = "Girano tutti in modo regolare?";
/// Quanto possono differire i PWM di partenza dei quattro motori per dirsi
/// simili, in % della corsa `MOT_PWM_MAX − MOT_PWM_MIN` (scelta della
/// procedura): tre passi della rampa, che comprende la reazione al «Gira».
pub const START_SPREAD_PCT: f32 = 3.0;
pub const NEXT: &str = "Avanti";
pub const REDO: &str = "Rifai la calibrazione";
pub const NEW_CALIBRATION: &str = "Nuova calibrazione";
pub const CALIBRATE_ANYWAY: &str = "Calibra lo stesso";
pub const RETRY_SAVE: &str = "Riprova a registrare";
pub const SPINNING: &str = "Gira";
pub const PROTECT: &str = "Imposta ESC_CALIBRATION = 9";
/// Il valore di `ESC_CALIBRATION` che spegne la calibrazione degli ESC all'avvio.
const PROTECT_VALUE: f32 = 9.0;
/// La spiegazione del passo 8, dal firmware (master, `ArduCopter/esc_calibration.cpp`,
/// `esc_calibration_startup_check`).
pub const PROTECT_WHY: &str = "Con 9 il firmware non entra più nella calibrazione degli ESC se \
                               si accende con il gas alto (ArduCopter/esc_calibration.cpp): con \
                               il joypad è una protezione in più.";
/// I secondi più larghi dei tempi dei passi, per le celle fisse: il massimo
/// dura al più `ESC_MAX_HOLD`.
const WIDEST_SECONDS: &str = "88,8 s";

/// Il confronto dei PWM di partenza letti con «Gira», quando ci sono tutti e
/// quattro e la corsa `MOT_PWM_MIN`..`MOT_PWM_MAX` è nota: `true` se stanno
/// entro `START_SPREAD_PCT` della corsa, con la frase da mostrare (che, se
/// sono diversi, nomina il più lontano dalla mediana).
pub fn start_spread_text(
    start: &[Option<u16>; 4],
    pwm_min: Option<f32>,
    pwm_max: Option<f32>,
) -> Option<(bool, String)> {
    let [Some(a), Some(b), Some(c), Some(d)] = *start else {
        return None;
    };
    let (min, max) = (pwm_min?, pwm_max?);
    if !(min.is_finite() && max.is_finite() && max > min) {
        return None;
    }
    let all = [a, b, c, d];
    let lo = all.iter().copied().min()?;
    let hi = all.iter().copied().max()?;
    let spread = hi - lo;
    let limit = (max - min) * START_SPREAD_PCT / 100.0;
    if f32::from(spread) <= limit {
        return Some((
            true,
            format!(
                "Partenze simili: da {lo} a {hi} µs, {spread} µs di differenza (entro il {} % \
                 della corsa).",
                num(Some(f64::from(START_SPREAD_PCT)), 0)
            ),
        ));
    }
    let mut sorted = all;
    sorted.sort_unstable();
    let middle = (u32::from(sorted[1]) + u32::from(sorted[2])) / 2;
    let far = Letter::ALL
        .iter()
        .zip(all)
        .max_by_key(|(_, v)| u32::from(*v).abs_diff(middle))
        .map(|(l, _)| *l)?;
    Some((
        false,
        format!(
            "Partenze diverse: da {lo} a {hi} µs, {spread} µs di differenza (oltre il {} % della \
             corsa); il più lontano è il motore {}. Rifai la calibrazione; se resta, controlla \
             il suo ESC.",
            num(Some(f64::from(START_SPREAD_PCT)), 0),
            far.name()
        ),
    ))
}

/// Che cosa c'è nel passo 1.
fn need_line(n: &NeedView) -> (Option<bool>, String) {
    match n {
        NeedView::NoRecord => (
            Some(true),
            "Nessuna calibrazione registrata: serve.".to_string(),
        ),
        NeedView::Changed(changes) => (
            Some(true),
            format!(
                "Parametri cambiati dall'ultima calibrazione ({}): serve rifarla.",
                changes.join(", ")
            ),
        ),
        NeedView::UpToDate => (Some(false), NOT_NEEDED.to_string()),
        NeedView::Unread(text) => (None, format!("{text}.")),
        NeedView::Refused(why) => (
            None,
            format!("Registro delle calibrazioni non usato: {why}. Il file resta com'è."),
        ),
        NeedView::NotRead(why) => (None, (*why).to_string()),
    }
}

/// Le condizioni della calibrazione: quelle della prova motori, poi gli ESC
/// spenti, nessuno vicino, `MOT_SAFE_DISARM` a 0 e il protocollo di volo.
pub fn conditions(s: &MotorSnapshot, local: &EscLocal) -> Vec<Condition> {
    let mut rows = test::conditions(s);
    let observed = |ok: bool, label: &str| Condition {
        ok: Some(ok),
        label: label.to_string(),
        value: if ok { "confermato" } else { "da confermare" }.to_string(),
        source: "osservazione dell'operatore",
        note: None,
        advice: false,
    };
    rows.push(observed(
        local.esc_off,
        "ESC spenti (batteria degli ESC staccata)",
    ));
    rows.push(observed(local.nobody_near, "Nessuno vicino al drone"));
    let param =
        |v: Option<f32>| v.map_or_else(|| "non letto".to_string(), |v| num(Some(f64::from(v)), 0));
    rows.push(Condition {
        ok: Some(s.esc.safe_disarm == Some(0.0)),
        label: "MOT_SAFE_DISARM a 0".to_string(),
        value: param(s.esc.safe_disarm),
        source: "parametri della scheda",
        note: Some("dopo lo STOP le uscite tornano a MOT_PWM_MIN"),
        advice: false,
    });
    rows.push(Condition {
        ok: Some(protocol_ok(&s.esc)),
        label: "Protocollo di volo".to_string(),
        value: format!(
            "MOT_PWM_TYPE {} · RC_SPEED {}",
            param(s.esc.pwm_type),
            param(s.esc.rc_speed)
        ),
        source: "parametri della scheda",
        note: Some("consigliati del profilo: 2 e 1600"),
        advice: false,
    });
    rows
}

fn protocol_ok(e: &EscSnap) -> bool {
    e.pwm_type == Some(FLIGHT_PWM_TYPE) && e.rc_speed == Some(FLIGHT_RC_SPEED)
}

/// Secondi con un decimale, «—» senza istante.
fn since_text(from: Option<Instant>, now: Instant) -> String {
    from.map_or_else(
        || MISSING.to_string(),
        |at| seconds_left(now.saturating_duration_since(at).as_secs_f32()),
    )
}

/// I secondi che mancano a `limit` da `from`, «—» senza istante.
fn left_text(from: Option<Instant>, limit: std::time::Duration, now: Instant) -> String {
    from.map_or_else(
        || MISSING.to_string(),
        |at| {
            seconds_left(
                limit
                    .saturating_sub(now.saturating_duration_since(at))
                    .as_secs_f32(),
            )
        },
    )
}

/// Un pulsante che fa: solo il clic del puntatore (`calib_ui::start_response`),
/// e con la guardia del suo posto (`app::button_guard`): spostato sotto il
/// puntatore, il clic vale solo se la pressione comincia dopo la guardia.
fn deliberate(ui: &mut Ui, t: &Tokens, label: &str, blocked: Option<&str>) -> bool {
    let response = start_response(ui, t, label, None, blocked);
    guarded(ui, t, label, &response)
}

/// Il clic `response` vale: del puntatore, non il secondo di un doppio clic, e
/// con la guardia del posto del pulsante `key`. Il secondo clic di un doppio
/// clic scartato lo dicono le parole della guardia (`banner::REFUSED`). Lo STOP
/// non passa di qui.
fn guarded(ui: &Ui, t: &Tokens, key: &str, response: &egui::Response) -> bool {
    unfocus(response);
    let clicked = response.clicked_by(egui::PointerButton::Primary);
    let id = egui::Id::NULL.with(("motori, esc", key));
    let guard = crate::app::button_guard(ui.ctx(), t, id, response.rect);
    if clicked && response.double_clicked_by(egui::PointerButton::Primary) {
        guard.refuse(ui.ctx());
        return false;
    }
    guard.take(ui.ctx(), clicked)
}

/// Il pulsante grande di un passo («Batteria collegata»): alto come lo STOP.
fn big_button(ui: &mut Ui, t: &Tokens, label: &str) -> bool {
    let text = RichText::new(label)
        .font(Face::Semibold.font(15.0))
        .color(t.acc_ink);
    let button = Button::new(text)
        .fill(t.acc)
        .stroke(egui::Stroke::NONE)
        .min_size(vec2(0.0, crate::calib_ui::STOP_HEIGHT));
    let response = ui.add(button);
    guarded(ui, t, label, &response)
}

/// Una casella di conferma dell'operatore, con la guardia del suo posto:
/// `Some(nuovo valore)` quando cambia.
fn confirm_box(ui: &mut Ui, t: &Tokens, enabled: bool, value: bool, label: &str) -> Option<bool> {
    let mut v = value;
    let text = RichText::new(label)
        .font(Face::Semibold.font(13.0))
        .color(t.tx);
    let response = ui.add_enabled(enabled, egui::Checkbox::new(&mut v, text));
    (guarded(ui, t, label, &response) && v != value).then_some(v)
}

/// Una riga con un simbolo e le parole: lo stato mai dal solo colore.
fn marked(ui: &mut Ui, t: &Tokens, icon: Icon, color: egui::Color32, text: &str) {
    ui.horizontal_top(|ui| {
        ui.spacing_mut().item_spacing.x = 8.0;
        widgets::icon(ui, icon, 14.0, color);
        ui.add(
            Label::new(
                RichText::new(text)
                    .font(Face::Semibold.font(13.5))
                    .color(t.tx),
            )
            .wrap(),
        );
    });
}

/// La calibrazione degli ESC: la scheda della pagina.
#[derive(Debug, Default)]
pub struct EscCal {
    pub local: EscLocal,
}

impl EscCal {
    /// La colonna principale: il Quad X (nel modo degli ESC; nella verifica in
    /// quello della prova motori), poi il passo di adesso.
    pub fn main(&mut self, ui: &mut Ui, t: &Tokens, b: &Body, out: &mut Actions) {
        let s = b.snap;
        self.local.follow(&s.view, s, b.refusal.is_some());
        let step = esc_step(&s.view, &self.local);
        let mode = if matches!(step, EscStep::Verify | EscStep::Protect) {
            OutputMode::MotorTest
        } else {
            OutputMode::EscCalibration
        };
        let asked = match s.view.phase {
            MotorPhase::Ramp { letter, .. } => Some(letter),
            _ => None,
        };
        let drawn = quad_panel(ui, t, b, mode, asked);
        #[cfg(test)]
        {
            out.drawn = drawn;
        }
        let title = format!(
            "Passo {} di {}: {}",
            step.number(),
            EscStep::ALL.len(),
            step.name()
        );
        widgets::titled_panel(
            ui,
            t,
            &title,
            "calibrazione degli ESC",
            |_| {},
            |ui| {
                widgets::panel_body(ui, 16, |ui| {
                    ui.spacing_mut().item_spacing.y = 10.0;
                    self.step_body(ui, t, b, step, drawn, out);
                });
            },
        );
    }

    /// La colonna di supporto: i passi, le condizioni, i messaggi della scheda.
    pub fn side(&self, ui: &mut Ui, t: &Tokens, s: &MotorSnapshot) {
        let now = esc_step(&s.view, &self.local);
        widgets::titled_panel(
            ui,
            t,
            "I passi",
            "",
            |_| {},
            |ui| {
                widgets::panel_body(ui, 14, |ui| {
                    ui.spacing_mut().item_spacing.y = 4.0;
                    for step in EscStep::ALL {
                        let (icon, color, word) = match step.number().cmp(&now.number()) {
                            std::cmp::Ordering::Less => (Icon::Check, t.ok, "fatto"),
                            std::cmp::Ordering::Equal => (Icon::Primary, t.tgt, "adesso"),
                            std::cmp::Ordering::Greater => (Icon::Dash, t.tx3, "dopo"),
                        };
                        marked(
                            ui,
                            t,
                            icon,
                            color,
                            &format!("{}. {} · {word}", step.number(), step.name()),
                        );
                    }
                });
            },
        );
        conditions_panel(ui, t, "Prima di cominciare", &conditions(s, &self.local));
        let texts: Vec<_> = s.texts.iter().collect();
        messages_panel(ui, t, &texts);
    }

    fn step_body(
        &mut self,
        ui: &mut Ui,
        t: &Tokens,
        b: &Body,
        step: EscStep,
        drawn: bool,
        out: &mut Actions,
    ) {
        let s = b.snap;
        if let Some(stop) = self
            .local
            .stop
            .filter(|_| matches!(step, EscStep::Safety | EscStep::Protocol | EscStep::Max))
        {
            let advice = if stop.max_reached {
                LEFT_POWERED
            } else {
                LEFT_UNPOWERED
            };
            widgets::notice(
                ui,
                t,
                t.warn,
                Icon::Alert,
                &format!(
                    "Calibrazione fermata: {} {advice}",
                    reason_text(stop.reason, stop.remaining)
                ),
                false,
            );
        }
        match step {
            EscStep::Need => self.need(ui, t, s),
            EscStep::Safety => self.safety(ui, t, s, out),
            EscStep::Protocol => self.protocol(ui, t, s),
            EscStep::Max => self.max(ui, t, b, drawn, out),
            EscStep::Battery => self.battery(ui, t, b, out),
            EscStep::Outcome => self.outcome(ui, t, s, out),
            EscStep::Verify => self.verify(ui, t, b, drawn, out),
            EscStep::Protect => self.protect(ui, t, s, out),
        }
    }

    fn need(&mut self, ui: &mut Ui, t: &Tokens, s: &MotorSnapshot) {
        let (needed, text) = need_line(&s.esc.need);
        let (icon, color) = match needed {
            Some(true) => (Icon::Alert, t.warn),
            Some(false) => (Icon::Check, t.ok),
            None => (Icon::Dash, t.tx3),
        };
        marked(ui, t, icon, color, &text);
        let last = match (&s.esc.need, &s.esc.last_date) {
            (
                NeedView::NoRecord
                | NeedView::Changed(_)
                | NeedView::UpToDate
                | NeedView::Unread(_),
                Some(date),
            ) => date.clone(),
            (
                NeedView::NoRecord
                | NeedView::Changed(_)
                | NeedView::UpToDate
                | NeedView::Unread(_),
                None,
            ) => "nessuna".to_string(),
            _ => "non letta".to_string(),
        };
        line(
            ui,
            t,
            &format!("Ultima calibrazione registrata: {last}"),
            false,
        );
        line(
            ui,
            t,
            "Si ricalibra dopo aver cambiato MOT_PWM_TYPE, RC_SPEED, MOT_PWM_MIN o MOT_PWM_MAX, o \
             dopo aver sostituito, riprogrammato o azzerato un ESC.",
            false,
        );
        if let Some(v) = confirm_box(
            ui,
            t,
            true,
            self.local.new_esc,
            "Ho un ESC nuovo, riprogrammato o azzerato",
        ) {
            self.local.new_esc = v;
        }
        line(
            ui,
            t,
            &format!("La dichiarazione è un'{}.", TagKind::Operator.text()),
            false,
        );
        let how = match s.esc.need {
            NeedView::NoRecord
            | NeedView::Changed(_)
            | NeedView::UpToDate
            | NeedView::Unread(_) => None,
            NeedView::Refused(_) => Some(REGISTER_HOW),
            NeedView::NotRead(_) => Some(NOT_READ_HOW),
        };
        if let Some(how) = how.filter(|_| !self.local.new_esc) {
            line(ui, t, how, false);
            if deliberate(ui, t, CALIBRATE_ANYWAY, None) {
                self.local.need_ok = true;
            }
            return;
        }
        let blocked = match (needed, self.local.new_esc) {
            (_, true) | (Some(true), _) => None,
            (Some(false), false) => Some("Non serve: la calibrazione resta negli ESC"),
            (None, false) => Some("Non si può dire se serve"),
        };
        if deliberate(ui, t, NEXT, blocked) {
            self.local.need_ok = true;
        }
    }

    fn safety(&mut self, ui: &mut Ui, t: &Tokens, s: &MotorSnapshot, out: &mut Actions) {
        let enabled = s.board.connected && !live(&s.view);
        line(
            ui,
            t,
            "Prima di portare le uscite al massimo: eliche tolte, batteria degli ESC staccata, \
             nessuno vicino.",
            true,
        );
        if let Some(on) = confirm_box(ui, t, enabled, self.local.props, "Ho tolto le eliche") {
            out.commands
                .push(Command::Calib(CalRequest::PropsRemoved(on)));
        }
        if let Some(on) = confirm_box(
            ui,
            t,
            enabled,
            self.local.esc_off,
            "Gli ESC sono spenti: la batteria degli ESC è staccata",
        ) {
            out.commands
                .push(Command::Calib(CalRequest::EscUnpowered(on)));
        }
        if let Some(on) = confirm_box(
            ui,
            t,
            true,
            self.local.nobody_near,
            "Nessuno è vicino al drone",
        ) {
            self.local.nobody_near = on;
        }
        if !s.board.connected {
            line(
                ui,
                t,
                "Le prime due conferme vogliono la scheda collegata.",
                false,
            );
        }
        line(
            ui,
            t,
            &format!(
                "Ogni conferma è un'{}: vale per questo tentativo, e dopo un arresto si \
                 dà di nuovo. {NO_SENSOR}",
                TagKind::Operator.text()
            ),
            false,
        );
    }

    fn protocol(&mut self, ui: &mut Ui, t: &Tokens, s: &MotorSnapshot) {
        let e = &s.esc;
        let value = |v: Option<f32>| num(v.map(f64::from), 0);
        let ok = protocol_ok(e);
        let (icon, color) = if ok {
            (Icon::Check, t.ok)
        } else {
            (Icon::Cross, t.bad)
        };
        marked(
            ui,
            t,
            icon,
            color,
            &format!(
                "MOT_PWM_TYPE {} (consigliato 2, OneShot125) · RC_SPEED {} (consigliato 1600)",
                value(e.pwm_type),
                value(e.rc_speed)
            ),
        );
        line(
            ui,
            t,
            &format!(
                "Gli ESC impareranno MOT_PWM_MIN {} µs e MOT_PWM_MAX {} µs.",
                value(s.pwm_min),
                value(s.pwm_max)
            ),
            true,
        );
        line(
            ui,
            t,
            "Gli ESC si calibrano con lo stesso protocollo con cui volano: calibrati in un altro, \
             all'accensione fanno due bip e non girano.",
            false,
        );
        let blocked = (!ok).then_some(WRONG_PROTOCOL);
        if deliberate(ui, t, NEXT, blocked) {
            self.local.protocol_ok = true;
        }
    }

    fn max(&mut self, ui: &mut Ui, t: &Tokens, b: &Body, drawn: bool, out: &mut Actions) {
        let s = b.snap;
        line(
            ui,
            t,
            "Le uscite salgono a MOT_PWM_MAX una lettera alla volta, ciascuna dopo aver visto la \
             precedente al massimo in SERVO_OUTPUT_RAW. La batteria degli ESC resta staccata.",
            true,
        );
        if let MotorPhase::EscMax { letter, .. } = s.view.phase {
            line(
                ui,
                t,
                &format!("Salita: comandata la lettera {} di 4.", letter.name()),
                true,
            );
            marked(ui, t, Icon::Alert, t.warn, TOO_EARLY);
        }
        let rows = conditions(s, &self.local);
        let blocked = test::start_blocked(s, &rows, drawn);
        let blocked = blocked.or_else(|| b.pending.then(|| test::RUNNING.to_string()));
        if deliberate(ui, t, START_MAX, blocked.as_deref()) {
            out.requests.push(MotorRequest::EscMax);
            out.start = true;
            self.local.asked_esc = true;
            self.local.board = Some(s.esc.board.clone());
        }
        refusal_line(ui, t, b.refusal);
    }

    /// Il passo della batteria: le uscite al massimo, la batteria da collegare
    /// e «Batteria collegata»; da quel clic, dopo `DESCENT_AFTER`, la discesa la
    /// chiede la pagina da sola. Il pulsante prende il primo clic: solo la
    /// guardia del suo posto.
    fn battery(&mut self, ui: &mut Ui, t: &Tokens, b: &Body, out: &mut Actions) {
        let s = b.snap;
        ui.horizontal_wrapped(|ui| {
            ui.spacing_mut().item_spacing.x = 6.0;
            line(ui, t, "Le quattro uscite sono al massimo da", true);
            num_cell(
                ui,
                t,
                &since_text(s.view.esc_max_since, b.now),
                WIDEST_SECONDS,
            );
            line(ui, t, "· STOP automatico fra", true);
            num_cell(
                ui,
                t,
                &left_text(s.view.esc_max_since, ESC_MAX_HOLD, b.now),
                WIDEST_SECONDS,
            );
        });
        if let Some(at) = self.local.powered_at {
            ui.horizontal_wrapped(|ui| {
                ui.spacing_mut().item_spacing.x = 6.0;
                line(ui, t, "Batteria collegata: uscite al minimo fra", true);
                num_cell(
                    ui,
                    t,
                    &left_text(Some(at), DESCENT_AFTER, b.now),
                    WIDEST_SECONDS,
                );
            });
            if !self.local.descent_asked && b.now.saturating_duration_since(at) >= DESCENT_AFTER {
                self.local.descent_asked = true;
                out.requests.push(MotorRequest::EscDescend);
            }
        } else {
            let fresh = s.servo.is_some_and(|(_, at)| {
                b.now.saturating_duration_since(at) <= crate::quad::OUTPUTS_MAX_AGE
            });
            if fresh {
                line(ui, t, CONNECT_NOW, true);
                if big_button(ui, t, BATTERY) {
                    self.local.powered_at = Some(b.now);
                }
            } else {
                marked(ui, t, Icon::Alert, t.warn, NOT_FRESH);
            }
            line(
                ui,
                t,
                &format!(
                    "Senza «{BATTERY}» lo STOP parte da solo dopo {} s al massimo (scelta della \
                     procedura).",
                    ESC_MAX_HOLD.as_secs()
                ),
                false,
            );
        }
        refusal_line(ui, t, b.refusal);
    }

    fn outcome(&mut self, ui: &mut Ui, t: &Tokens, s: &MotorSnapshot, out: &mut Actions) {
        // Registrata (o fatta con il simulatore), resta: una chiusura della
        // sessione dopo non la toglie.
        let recorded = matches!(self.local.saved, Some(Saved::Date(_) | Saved::Simulator));
        match s.view.phase {
            MotorPhase::Stopped(StopReason::EscAtMin) => {}
            _ if recorded => {}
            MotorPhase::Stopped(reason) => {
                let what = if reason == StopReason::EscMinNotSeen {
                    MIN_NOT_SEEN.to_string()
                } else {
                    reason_text(reason, s.view.remaining_after_loss)
                };
                marked(
                    ui,
                    t,
                    Icon::Cross,
                    t.bad,
                    &format!("{what} {NOT_CONFIRMED}"),
                );
                self.redo_button(ui, t);
                return;
            }
            MotorPhase::EscMin | MotorPhase::Stopping { .. } => {
                line(
                    ui,
                    t,
                    "Uscite verso il minimo: si aspettano SERVO_OUTPUT_RAW e la conferma della \
                     scheda.",
                    true,
                );
                return;
            }
            // Il worker ha chiuso la sessione (`started_at` a `None`): niente
            // da aspettare.
            _ => {
                marked(ui, t, Icon::Cross, t.bad, CLOSED);
                self.redo_button(ui, t);
                return;
            }
        }
        marked(
            ui,
            t,
            Icon::Check,
            t.ok,
            "Uscite al minimo viste in SERVO_OUTPUT_RAW, prova chiusa dalla scheda.",
        );
        match self.local.calibration_ok {
            None => {
                line(ui, t, CALIBRATION_OK, true);
                ui.horizontal_wrapped(|ui| {
                    ui.spacing_mut().item_spacing.x = 10.0;
                    if deliberate(ui, t, "Sì", None) {
                        self.local.calibration_ok = Some(true);
                    }
                    if deliberate(ui, t, "No", None) {
                        self.local.calibration_ok = Some(false);
                    }
                });
                return;
            }
            Some(false) => {
                marked(ui, t, Icon::Cross, t.bad, NOT_CALIBRATED);
                self.redo_button(ui, t);
                return;
            }
            Some(true) => {}
        }
        match &self.local.saved {
            Some(Saved::Simulator) => {
                marked(ui, t, Icon::Check, t.ok, "Calibrazione riuscita.");
                marked(ui, t, Icon::Alert, t.warn, SIM_NOT_SAVED);
                if deliberate(ui, t, NEXT, None) {
                    self.local.outcome_done = true;
                }
            }
            None => {
                if !self.local.save_asked {
                    self.local.save_asked = true;
                    out.save = true;
                }
                line(ui, t, "Registrazione della calibrazione…", false);
            }
            Some(Saved::Date(date)) => {
                marked(
                    ui,
                    t,
                    Icon::Check,
                    t.ok,
                    &format!("Calibrazione riuscita, registrata il {date}."),
                );
                line(
                    ui,
                    t,
                    "Lascia la batteria degli ESC collegata e le eliche tolte per la verifica.",
                    false,
                );
                if deliberate(ui, t, NEXT, None) {
                    self.local.outcome_done = true;
                }
            }
            Some(Saved::Failed(why)) => {
                marked(
                    ui,
                    t,
                    Icon::Alert,
                    t.warn,
                    &format!("Calibrazione riuscita ma non registrata: {why}"),
                );
                ui.horizontal_wrapped(|ui| {
                    ui.spacing_mut().item_spacing.x = 10.0;
                    if deliberate(ui, t, RETRY_SAVE, None) {
                        self.local.saved = None;
                        self.local.save_asked = true;
                        out.save = true;
                    }
                    if deliberate(ui, t, NEXT, None) {
                        self.local.outcome_done = true;
                    }
                });
            }
        }
    }

    fn redo_button(&mut self, ui: &mut Ui, t: &Tokens) {
        if deliberate(ui, t, REDO, None) {
            self.local.redo();
        }
    }

    fn verify(&mut self, ui: &mut Ui, t: &Tokens, b: &Body, drawn: bool, out: &mut Actions) {
        let s = b.snap;
        line(
            ui,
            t,
            "Per ogni motore una rampa dal minimo, un passo dell'1 % ogni mezzo secondo fino al \
             20 %: premi «Gira» appena il motore parte. Batteria degli ESC collegata, eliche \
             tolte.",
            false,
        );
        let arm = s
            .esc
            .spin_arm_pwm
            .map_or_else(|| MISSING.to_string(), |p| p.to_string());
        line(
            ui,
            t,
            &format!("MOT_SPIN_ARM, per confronto: {arm} µs (informazione)"),
            false,
        );
        let rows = test::conditions(s);
        let blocked = test::start_blocked(s, &rows, drawn)
            .or_else(|| b.pending.then(|| test::RUNNING.to_string()));
        let ramping = match s.view.phase {
            MotorPhase::Ramp { letter, .. } => Some(letter),
            _ => None,
        };
        for letter in Letter::ALL {
            let pwm = s.view.start_pwm[letter.index()]
                .map_or_else(|| MISSING.to_string(), |p| p.to_string());
            ui.horizontal_wrapped(|ui| {
                ui.spacing_mut().item_spacing.x = 10.0;
                line(ui, t, &format!("Motore {}: parte a", letter.name()), true);
                num_cell(ui, t, &format!("{pwm} µs"), "8888 µs");
                if ramping == Some(letter) {
                    if deliberate(ui, t, SPINNING, None) {
                        out.requests.push(MotorRequest::Spinning);
                    }
                } else if deliberate(
                    ui,
                    t,
                    &format!("Rampa {}", letter.name()),
                    blocked.as_deref(),
                ) {
                    out.requests.push(MotorRequest::Ramp { letter });
                    out.start = true;
                }
            });
        }
        refusal_line(ui, t, b.refusal);
        if let Some(text) = start_spread_text(&s.view.start_pwm, s.pwm_min, s.pwm_max) {
            let (icon, color) = if text.0 {
                (Icon::Check, t.ok)
            } else {
                (Icon::Alert, t.warn)
            };
            marked(ui, t, icon, color, &text.1);
        }
        line(ui, t, RUN_SMOOTHLY, true);
        ui.horizontal_wrapped(|ui| {
            ui.spacing_mut().item_spacing.x = 10.0;
            if deliberate(ui, t, "Sì", None) {
                self.local.regular = Some(true);
            }
            if deliberate(ui, t, "No", None) {
                self.local.regular = Some(false);
            }
            let answer = match self.local.regular {
                Some(true) => "Risposta: «Sì»",
                Some(false) => "Risposta: «No»",
                None => "Nessuna risposta",
            };
            line(
                ui,
                t,
                &format!("{answer} · {}", TagKind::Operator.text()),
                false,
            );
        });
        if self.local.regular == Some(false) {
            line(
                ui,
                t,
                "Rifai la calibrazione; se resta, controlla l'ESC del motore che gira male.",
                true,
            );
        }
        if deliberate(ui, t, NEXT, ramping.map(|_| test::RUNNING)) {
            self.local.verified = true;
        }
    }

    fn protect(&mut self, ui: &mut Ui, t: &Tokens, s: &MotorSnapshot, out: &mut Actions) {
        let value = s.esc.esc_calibration;
        let done = value == Some(PROTECT_VALUE);
        let (icon, color) = if done {
            (Icon::Check, t.ok)
        } else {
            (Icon::Dash, t.tx3)
        };
        marked(
            ui,
            t,
            icon,
            color,
            &format!(
                "ESC_CALIBRATION vale {} (letto dalla scheda){}",
                num(value.map(f64::from), 0),
                if done { ": fatto." } else { "." }
            ),
        );
        line(ui, t, PROTECT_WHY, false);
        let blocked = if !s.board.connected {
            Some("Serve la scheda collegata")
        } else if s.board.writes_open == Some(true) {
            Some("Una scrittura dei parametri è aperta")
        } else if done {
            Some("ESC_CALIBRATION vale già 9")
        } else {
            None
        };
        if deliberate(ui, t, PROTECT, blocked) {
            out.commands.push(Command::SetParam {
                name: "ESC_CALIBRATION".to_string(),
                value: PROTECT_VALUE,
            });
        }
        line(
            ui,
            t,
            "Per calibrare di nuovo (un altro ESC, un tentativo in più) torna alla sicurezza.",
            false,
        );
        if deliberate(ui, t, NEW_CALIBRATION, None) {
            self.local.redo();
        }
    }
}
