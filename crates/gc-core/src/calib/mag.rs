//! Bussola: la macchina del protocollo della calibrazione di bordo
//! (`MagCal`, senza I/O, con istanti espliciti) e la lettura tollerante di
//! MAG_CAL_REPORT (`decode_mag_cal_report`).
//!
//! G-Controller avvia la calibrazione (`MAV_CMD_DO_START_MAG_CAL`, preceduto
//! da un `MAV_CMD_DO_CANCEL_MAG_CAL` della stessa maschera), segue
//! MAG_CAL_PROGRESS e MAG_CAL_REPORT per bussola, e chiede il salvataggio solo
//! con l'«Accetta» esplicito (`MAV_CMD_DO_ACCEPT_MAG_CAL`), con autosave 0.
//!
//! I fatti del firmware dietro questo modulo sono letti su ArduPilot `master`
//! (4.8.0-dev, la versione della scheda), in
//! `libraries/AP_Compass/AP_Compass_Calibration.cpp`,
//! `libraries/AP_Compass/CompassCalibrator.cpp` e
//! `libraries/AP_Arming/AP_Arming.cpp`:
//! - `handle_mag_cal_command` risponde subito, senza lavoro lungo prima
//!   dell'ACK. START è FAILED da armato, con un `param1` fuori da 0-255 o se
//!   una bussola della maschera non parte (allora annulla tutta la maschera).
//!   `_start_calibration` scrive anche `COMPASS_LEARN` = 0.
//! - `MAV_CMD_DO_CANCEL_MAG_CAL` **ferma e basta**: `_cancel_calibration`
//!   chiama `stop()` e azzera `_cal_saved`; non avvia e non salva niente,
//!   FAILED solo con un `param1` fuori da 0-255. Per questo non passa da
//!   nessun controllo (come lo STOP dei motori): da armato, senza identità
//!   dimostrata, sempre.
//! - `stop()` è **differito**: scrive la richiesta, la applica il prossimo
//!   `update()` del calibratore. E `CompassCalibrator::start` non riparte su
//!   un calibratore in corso (`_running()`), ma `_start_calibration` rende
//!   vero lo stesso: un secondo START durante una calibrazione ha ACK
//!   ACCEPTED e non ricomincia. Così CANCEL e START dell'avvio, arrivati
//!   nello stesso giro su una calibrazione in corso, possono dare START
//!   ACCEPTED e poi nessuna calibrazione (la vista resta in `Running` senza
//!   avanzamenti e diventa `stale`). Su un calibratore in uno stato finale,
//!   fino al prossimo `update()` il rapporto è ancora quello vecchio, e può
//!   partire dopo l'ACK dello START: per questo un rapporto conta solo dopo
//!   un avanzamento della stessa bussola in questa sessione (ogni sessione
//!   passa da WAITING_TO_START, che manda avanzamenti, per almeno
//!   `START_DELAY_S`).
//! - `_accept_calibration_mask` chiama `_accept_calibration` e poi `stop()`
//!   su **ogni** bussola della maschera, qualunque sia l'esito: dopo un
//!   «Accetta» non c'è più niente da accettare. `_accept_calibration` salva,
//!   solo con il rapporto SUCCESS e nell'istanza dietro la priorità, offset
//!   (`save_offsets`, che salva anche `COMPASS_DEV_ID*` con l'ID rilevato),
//!   diagonali e fuori diagonale (se compilate), scala, e la rotazione solo
//!   per una bussola esterna con `COMPASS_AUTO_ROT` ≥ 2; non scrive
//!   `COMPASS_PRIOn_ID`. Rende vero **senza salvare** per un calibratore già
//!   salvato o fermo (NOT_STARTED). Quindi FAILED vuol dire "almeno una non
//!   salvata, le altre forse sì", e ACCEPTED vuol dire "nessun errore", non
//!   "salvato": lo dicono solo i parametri riletti (`SAVED_PARAMS`,
//!   `save_check`). `_start_calibration` scrive `COMPASS_LEARN` = 0: alla
//!   fine di ogni sessione che ha mandato START si rilegge (`LEARN_PARAM`).
//! - MAG_CAL_PROGRESS parte solo per gli stati 1-3, MAG_CAL_REPORT solo per
//!   4-10, ripetuto finché il calibratore non si ferma; `cal_mask` ha il bit
//!   di ogni calibratore non in NOT_STARTED (`_get_cal_mask`).
//! - Il calibratore non ha timeout: senza un CANCEL, a collegamento perso,
//!   continua per sempre. Armare durante la calibrazione è impedito
//!   (`compass_checks`, «Compass calibration running», non saltabile con
//!   `ARMING_SKIPCHK`); se la scheda è già armata `cal_update` non fa
//!   niente: la calibrazione si sospende. Un riavvio la perde.
//!
//! **L'esito viene dai valori del protocollo, mai dai testi:** gli ACK di
//! START e ACCEPT, `cal_status` dei rapporti e i parametri riletti. I numeri
//! del rapporto sono quelli della scheda, per bussola; un rapporto che non è
//! arrivato non c'è (`MagView::reports` senza la voce), e un rapporto o un
//! avanzamento di una bussola fuori dalla maschera della sessione si ignora.

use std::collections::BTreeMap;
use std::time::{Duration, Instant, SystemTime};

use mavlink::dialects::ardupilotmega::{
    MagCalStatus, MavCmd, MavMessage, MavResult, COMMAND_ACK_DATA, MAG_CAL_PROGRESS_DATA,
};

use super::{command_long, CalError, Flow};
use crate::calc::compass::{compass_slots, MagReport};
use crate::checks::ParamLookup;
use crate::link::BoardIdentity;
use crate::streams::{default_interval_command, interval_command};

/// Ritardo dell'avvio della calibrazione (param4 di START), in s: il tempo
/// per prendere in mano il drone (scelta della procedura, dentro i 3-5 s
/// della spec).
pub const START_DELAY_S: f32 = 4.0;

/// Frequenza chiesta per MAG_CAL_PROGRESS (191) durante la calibrazione
/// (scelta della procedura, decisione 9 del piano): la sfera si aggiorna
/// cinque volte al secondo. Torna quella della scheda (`restore_rates`) a ogni
/// fine vista da G-Controller: avvio rifiutato o senza ACK, «Annulla» (anche
/// quello di «Collega»/«Scollega» a sessione in corso), «Accetta» con
/// risposta o senza entro `ACK_WAIT`. Si chiede di nuovo quando la sessione
/// torna `Reported` dopo un «Accetta» non eseguito. Resta chiesta, senza
/// danno, solo quando G-Controller non può più parlare con quella scheda o
/// l'invio non parte: un riavvio (la scheda dimentica da sé gli intervalli
/// chiesti), un'altra scheda, il collegamento UDP caduto, un invio fallito o
/// fermato dal silenzio della prova al banco (anche a metà dell'avvio).
/// Gli intervalli di SET_MESSAGE_INTERVAL non si salvano e costano pochi
/// messaggi brevi al secondo.
pub const PROGRESS_HZ: f32 = 5.0;

/// Frequenza chiesta per MAG_CAL_REPORT (192) durante la calibrazione
/// (scelta della procedura, decisione 9 del piano): il firmware lo ripete
/// finché il calibratore non si ferma, uno al secondo basta. Torna quella
/// della scheda come `PROGRESS_HZ`, con le stesse eccezioni.
pub const REPORT_HZ: f32 = 1.0;

/// Attesa dell'ACK di START e di ACCEPT (scelta della procedura). Il fatto:
/// `handle_mag_cal_command` risponde appena ha avviato o accettato, senza
/// lavoro lungo prima (master 4.8.0-dev; da misurare al banco). La scelta:
/// un ACK che non arriva in 5 s si è perso.
pub const ACK_WAIT: Duration = Duration::from_secs(5);

/// In `Running`, un ultimo avanzamento più vecchio di 3 s a collegamento
/// vivo fa dire che la calibrazione sembra ferma (`MagView::stale`; scelta
/// della procedura). Il fatto: MAG_CAL_PROGRESS viaggia nel flusso EXTRA3,
/// qui chiesto a `PROGRESS_HZ`; la scelta: quindici avanzamenti persi di
/// fila, o il flusso a zero.
pub const STALE_AFTER: Duration = Duration::from_secs(3);

/// I parametri che `_accept_calibration` può scrivere (master 4.8.0-dev),
/// per le tre istanze, `INSTANCE_PARAMS` nomi ciascuna e in quest'ordine:
/// offset X/Y/Z, diagonale X/Y/Z e fuori diagonale X/Y/Z (se compilate),
/// scala, rotazione (solo bussola esterna con `COMPASS_AUTO_ROT` ≥ 2) e
/// `COMPASS_DEV_ID*` (`save_offsets`). `COMPASS_PRIOn_ID` l'«Accetta» non li
/// scrive. Dopo ogni risposta all'«Accetta», e quando la risposta non arriva,
/// il worker li rilegge (quelli che la scheda ha nel suo elenco), e i valori
/// arrivati dopo vanno in `MagView::params_after`: dicono che cosa la scheda
/// tiene adesso (`save_check`).
pub const SAVED_PARAMS: [&str; 36] = [
    "COMPASS_OFS_X",
    "COMPASS_OFS_Y",
    "COMPASS_OFS_Z",
    "COMPASS_DIA_X",
    "COMPASS_DIA_Y",
    "COMPASS_DIA_Z",
    "COMPASS_ODI_X",
    "COMPASS_ODI_Y",
    "COMPASS_ODI_Z",
    "COMPASS_SCALE",
    "COMPASS_ORIENT",
    "COMPASS_DEV_ID",
    "COMPASS_OFS2_X",
    "COMPASS_OFS2_Y",
    "COMPASS_OFS2_Z",
    "COMPASS_DIA2_X",
    "COMPASS_DIA2_Y",
    "COMPASS_DIA2_Z",
    "COMPASS_ODI2_X",
    "COMPASS_ODI2_Y",
    "COMPASS_ODI2_Z",
    "COMPASS_SCALE2",
    "COMPASS_ORIENT2",
    "COMPASS_DEV_ID2",
    "COMPASS_OFS3_X",
    "COMPASS_OFS3_Y",
    "COMPASS_OFS3_Z",
    "COMPASS_DIA3_X",
    "COMPASS_DIA3_Y",
    "COMPASS_DIA3_Z",
    "COMPASS_ODI3_X",
    "COMPASS_ODI3_Y",
    "COMPASS_ODI3_Z",
    "COMPASS_SCALE3",
    "COMPASS_ORIENT3",
    "COMPASS_DEV_ID3",
];

/// I nomi di `SAVED_PARAMS` per istanza.
const INSTANCE_PARAMS: usize = 12;
/// Di ogni istanza, quelli che `save_check` confronta con il rapporto:
/// offset, diagonale, fuori diagonale, scala.
const COMPARED: usize = 10;
/// La posizione di `COMPASS_DEV_ID*` nel blocco di un'istanza.
const DEV_ID_AT: usize = 11;
/// La posizione di `COMPASS_ORIENT*` nel blocco di un'istanza.
const ORIENT_AT: usize = 10;

/// `COMPASS_LEARN`, che `_start_calibration` scrive a 0 (master): si rilegge
/// alla fine di ogni sessione che ha mandato START.
pub const LEARN_PARAM: &str = "COMPASS_LEARN";

const MAG_CAL_PROGRESS_ID: u32 = 191;
const MAG_CAL_REPORT_ID: u32 = 192;

/// La lunghezza del payload di MAG_CAL_REPORT con le estensioni di
/// `common.xml`.
const REPORT_LEN: usize = 54;

/// Le richieste della pagina della bussola al worker (`CalRequest::Mag`).
#[derive(Debug, Clone, PartialEq)]
pub enum MagRequest {
    /// Avvia la calibrazione delle bussole di `mask` (il bit della priorità,
    /// `calc::compass::cal_mask`). Passa da `start_gate`; con 0 è rifiutata
    /// (`CalError::NoCompass`).
    Start { mask: u8 },
    /// Chiede il salvataggio: passa da `action_gate`, solo con tutti i
    /// rapporti SUCCESS.
    Accept,
    /// Annulla: mai bloccato da nessun controllo.
    Cancel,
    /// Rimette `Idle` dopo una fine; rifiutata mentre la sessione è in corso.
    Clear,
}

/// Come è finita una sessione. `accept_sent`: un «Accetta» era partito
/// senza risposta, e la scheda può aver salvato.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum MagOutcome {
    /// L'ACK ACCEPTED dell'«Accetta»: per il firmware "nessun errore"; che
    /// cosa ha salvato lo dicono i parametri riletti.
    Accepted,
    /// L'ACK FAILED dell'«Accetta»: la scheda ha fermato tutte le bussole;
    /// quelle di `maybe_saved` possono essere già salvate. Gli altri risultati
    /// non chiudono la sessione (vedi `MagCal::on_ack`).
    AcceptFailed { maybe_saved: u8 },
    /// Nessun ACK dell'«Accetta» entro `ACK_WAIT`: non si sa se ha salvato le
    /// bussole di `maybe_saved`. Un ACK in ritardo chiude la sessione con il
    /// suo esito.
    AcceptUnknown { maybe_saved: u8 },
    /// G-Controller ha mandato l'annullamento.
    Cancelled { accept_sent: bool },
    /// La scheda ha rifiutato l'avvio con questo risultato.
    Refused(MavResult),
    /// Nessun ACK dell'avvio entro `ACK_WAIT`, e nessun avanzamento: il
    /// worker ha mandato CANCEL, perché la scheda può calibrare senza fine.
    NoAck,
    /// La scheda è ripartita, o si è rivelata un'altra.
    Interrupted { accept_sent: bool },
    /// La scheda si è armata con il rapporto che aspettava la decisione: il
    /// worker ha mandato CANCEL (`MagCal::on_armed`), niente salvato.
    Armed,
}

/// La frase del rapporto scartato all'armamento: la fine della sessione
/// (`MagOutcome::Armed`) e l'avviso del guscio sulle altre pagine.
pub const REPORT_DISCARDED_ARMED: &str =
    "Rapporto della bussola scartato: la scheda è stata armata";

/// Le bussole di `mask` in parole: "0 e 2".
fn compass_list(mask: u8) -> String {
    let ids: Vec<String> = (0..8u8)
        .filter(|id| mask & (1 << id) != 0)
        .map(|id| id.to_string())
        .collect();
    match ids.split_last() {
        None => "nessuna".to_string(),
        Some((last, [])) => last.clone(),
        Some((last, rest)) => format!("{} e {last}", rest.join(", ")),
    }
}

/// La frase per chi ha mandato un «Accetta» senza risposta.
const MAYBE_SAVED: &str = "un «Accetta» era partito senza risposta: la scheda che lo ha \
     ricevuto può aver salvato. Rileggi i parametri della bussola prima di volare";

impl MagOutcome {
    /// L'esito per l'utente (la pagina del task 21).
    pub fn text(self) -> String {
        match self {
            MagOutcome::Accepted => "La scheda ha risposto ACCEPTED all'«Accetta»: che cosa ha \
                 salvato lo dicono i parametri della bussola riletti dalla scheda"
                .to_string(),
            MagOutcome::AcceptFailed { maybe_saved } => format!(
                "La scheda ha risposto FAILED all'«Accetta» e ha fermato tutte le bussole: le \
                 bussole {} possono essere già state salvate, le altre no. Rileggi i parametri \
                 della bussola prima di volare; per rifare la calibrazione, avviala di nuovo",
                compass_list(maybe_saved)
            ),
            MagOutcome::AcceptUnknown { maybe_saved } => format!(
                "Nessuna risposta della scheda all'«Accetta» entro {} s (scelta della \
                 procedura): non si sa se ha salvato le bussole {}. I parametri della bussola \
                 si rileggono dalla scheda: se non coincidono con il rapporto, rifai la \
                 calibrazione",
                ACK_WAIT.as_secs(),
                compass_list(maybe_saved)
            ),
            MagOutcome::Cancelled { accept_sent: false } => {
                "Calibrazione annullata: niente salvato".to_string()
            }
            MagOutcome::Cancelled { accept_sent: true } => {
                format!("Calibrazione annullata, ma {MAYBE_SAVED}")
            }
            MagOutcome::Refused(r) => {
                format!("La scheda ha rifiutato l'avvio ({r:?}): leggi i messaggi della scheda")
            }
            MagOutcome::NoAck => format!(
                "Nessuna risposta della scheda all'avvio entro {} s (scelta della procedura): \
                 calibrazione annullata sulla scheda",
                ACK_WAIT.as_secs()
            ),
            MagOutcome::Interrupted { accept_sent: false } => {
                "Calibrazione interrotta: la scheda è ripartita o è un'altra; niente salvato"
                    .to_string()
            }
            MagOutcome::Interrupted { accept_sent: true } => format!(
                "Calibrazione interrotta (la scheda è ripartita o è un'altra), e {MAYBE_SAVED}"
            ),
            MagOutcome::Armed => format!(
                "{REPORT_DISCARDED_ARMED}; niente salvato. Per calibrare, disarma e avvia di nuovo"
            ),
        }
    }
}

/// La fase della sessione.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub enum MagPhase {
    #[default]
    Idle,
    /// Avvio mandato, in attesa dell'ACK.
    Starting {
        since: Instant,
    },
    /// La scheda calibra: arrivano gli avanzamenti.
    Running,
    /// Ogni bussola della maschera ha un rapporto con uno stato finale.
    Reported,
    /// «Accetta» mandato, in attesa dell'ACK.
    Accepting {
        since: Instant,
    },
    Finished(MagOutcome),
}

impl MagPhase {
    /// La procedura in corso in questa fase, che blocca l'avvio delle altre.
    pub fn flow(&self) -> Option<Flow> {
        match self {
            MagPhase::Starting { .. } | MagPhase::Running | MagPhase::Accepting { .. } => {
                Some(Flow::Mag)
            }
            MagPhase::Reported => Some(Flow::MagReport),
            MagPhase::Idle | MagPhase::Finished(_) => None,
        }
    }
}

/// L'ultimo MAG_CAL_PROGRESS di una bussola, arrivato ad `at`.
#[derive(Debug, Clone, PartialEq)]
pub struct MagProgress {
    pub status: MagCalStatus,
    /// Il contatore dei tentativi della scheda.
    pub attempt: u8,
    /// Conta i campioni, non la copertura.
    pub completion_pct: u8,
    /// Gli 80 settori di `calc::geodesic`, un bit ciascuno.
    pub completion_mask: [u8; 10],
    pub at: Instant,
}

/// Quello che si sa dell'ultimo «Accetta».
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum AcceptState {
    /// Partito, senza ACK.
    InFlight,
    /// ACK ACCEPTED (vedi `MagOutcome::Accepted`).
    Accepted,
    /// ACK FAILED (vedi `MagOutcome::AcceptFailed`).
    Failed,
    /// ACK con un altro risultato: il gestore della scheda non è stato
    /// raggiunto, niente fermato né salvato (vedi `MagCal::on_ack`).
    NotExecuted(MavResult),
    /// L'ACK non può più arrivare (la scheda è ripartita, o il collegamento
    /// è ricominciato): non si sa.
    Unknown,
}

/// L'ultimo «Accetta» mandato. Resta oltre «Annulla», «Pulisci» e un nuovo
/// avvio, finché non parte un altro «Accetta»: un ACK in ritardo dice lo
/// stesso la verità su un salvataggio possibile. Senza una risposta
/// conclusiva resta anche oltre «Collega», «Scollega» e il collegamento UDP
/// caduto (`MagView::earlier_accept`, poi `MagCal::on_board_confirmed`). Si
/// toglie con un'altra scheda.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AcceptRecord {
    pub state: AcceptState,
    /// Le bussole che possono essere state salvate: quelle con il rapporto
    /// SUCCESS all'invio, più quelle di un «Accetta» di prima rimasto senza
    /// risposta (`merged`).
    pub maybe_saved: u8,
    pub sent_at: Instant,
    /// La scheda a cui è partito, con l'identità dimostrata.
    pub board: BoardIdentity,
    /// Comprende un «Accetta» di prima rimasto senza risposta conclusiva.
    pub merged: bool,
    /// Le bussole di quell'«Accetta» di prima (0 senza `merged`): restano
    /// «non si sa se salvate» anche se il nuovo non viene eseguito.
    pub earlier_saved: u8,
}

impl AcceptRecord {
    /// Senza risposta conclusiva: la scheda può aver salvato.
    pub fn unresolved(&self) -> bool {
        matches!(self.state, AcceptState::InFlight | AcceptState::Unknown)
    }

    /// L'avviso per la pagina (task 21) quando la fase della sessione non lo
    /// dice già: un «Accetta» senza risposta conclusiva, o non eseguito.
    /// `None` dopo ACCEPTED o FAILED, che dice `MagOutcome::text`.
    pub fn warning(&self) -> Option<String> {
        let merged = if self.merged {
            " (comprese quelle di un «Accetta» di prima senza risposta)"
        } else {
            ""
        };
        match self.state {
            AcceptState::InFlight | AcceptState::Unknown => Some(format!(
                "Un «Accetta» è rimasto senza risposta: le bussole {}{merged} possono essere \
                 state salvate. Rileggi i parametri della bussola prima di volare",
                compass_list(self.maybe_saved)
            )),
            AcceptState::NotExecuted(r) => Some(format!(
                "La scheda ha risposto {r:?} all'«Accetta» senza eseguirlo: niente fermato né \
                 salvato, il rapporto resta e si può accettare di nuovo"
            )),
            AcceptState::Accepted | AcceptState::Failed => None,
        }
    }
}

/// L'avviso per un «Accetta» di un collegamento di prima
/// (`MagView::earlier_accept`), finché l'identità della scheda di adesso non
/// è confermata: non riguarda per forza questa scheda.
pub const EARLIER_ACCEPT_WARNING: &str = "Un «Accetta» di un collegamento di prima è rimasto \
     senza risposta: se questa scheda è la stessa può aver salvato. Lo si saprà quando la sua \
     identità sarà confermata";

/// Lo stato della bussola pubblicato in `CalState::mag`.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct MagView {
    pub phase: MagPhase,
    /// La maschera della sessione (il bit della priorità di ogni bussola).
    pub mask: u8,
    /// L'ultimo avanzamento per `compass_id`, solo delle bussole di `mask`.
    pub progress: BTreeMap<u8, MagProgress>,
    /// L'ultimo rapporto per `compass_id`, solo delle bussole di `mask` e solo
    /// dopo un avanzamento della stessa bussola in questa sessione; una
    /// bussola senza voce non ha (ancora) mandato il suo.
    pub reports: BTreeMap<u8, MagReport>,
    /// La sessione è stata ripresa da un avanzamento arrivato senza un avvio
    /// di G-Controller.
    pub reattached: bool,
    /// In `Running` l'ultimo avanzamento (o l'ACK dell'avvio) ha più di
    /// `STALE_AFTER`, contati a collegamento vivo. Senza nessun avanzamento
    /// la scheda può non aver avviato la calibrazione (vedi il commento del
    /// modulo).
    pub stale: bool,
    /// Quando è cominciata la sessione (avvio o ripresa), sull'ora di sistema
    /// data da chi la avvia.
    pub started_at: Option<SystemTime>,
    /// L'ultimo «Accetta» a questa scheda.
    pub accept: Option<AcceptRecord>,
    /// Un «Accetta» senza risposta conclusiva di un collegamento di prima:
    /// non riguarda la scheda di adesso finché la sua identità non è
    /// confermata (`EARLIER_ACCEPT_WARNING`); con la stessa scheda diventa
    /// `accept`, con un'altra si toglie.
    pub earlier_accept: Option<AcceptRecord>,
    /// I valori di `SAVED_PARAMS` arrivati dalla scheda dopo l'ultima
    /// richiesta di rilettura: quello che la scheda tiene adesso.
    pub params_after: BTreeMap<String, f32>,
}

/// La macchina del protocollo, senza I/O: ogni metodo che manda qualcosa
/// restituisce i messaggi, e chi li manda, se l'invio fallisce, rimette lo
/// stato di prima (la macchina si copia).
#[derive(Debug, Clone, Default)]
pub struct MagCal {
    view: MagView,
    /// Il bersaglio dell'avvio: dove vanno CANCEL e frequenze se l'ACK manca.
    target: Option<(u8, u8)>,
    /// L'ACK dello START è arrivato (un avanzamento può aver già portato a
    /// `Running`: un FAILED dopo vale ancora).
    start_acked: bool,
    /// Il silenzio degli avanzamenti in `Running`, contato solo a
    /// collegamento vivo.
    silence: Duration,
    /// L'ultimo `tick` o l'ultimo avanzamento, da cui si conta il silenzio.
    last_tick: Option<Instant>,
    /// I parametri che il worker deve rileggere (`take_reread`).
    reread_due: Vec<&'static str>,
    /// I valori di `SAVED_PARAMS` che arrivano si tengono: è partita una
    /// rilettura per l'ultimo «Accetta».
    rereading: bool,
    /// Questa sessione ha mandato START: alla sua fine si rilegge
    /// `COMPASS_LEARN`, che `_start_calibration` scrive.
    start_sent: bool,
    /// Le bussole a cui abbiamo mandato CANCEL (`cancel`, la fine `NoAck`):
    /// i loro calibratori sono in arresto, e la scheda può mandare ancora
    /// avanzamenti della corsa annullata (il gestore risponde prima che
    /// `stop()` sia applicato al giro dopo del calibratore). Sopravvive a
    /// `clear`; si svuota con il nostro `start`, un collegamento nuovo, il
    /// riavvio della scheda o un'altra scheda. Nessuna finestra di tempo e
    /// non l'ACK del CANCEL: un avanzamento può seguire l'ACK.
    stopping: u8,
    /// L'ultimo avanzamento visto di ogni bussola di `stopping`: da qui si
    /// riconosce una corsa nuova (`new_run`).
    stopped_last: BTreeMap<u8, MagProgress>,
}

impl MagCal {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn view(&self) -> MagView {
        self.view.clone()
    }

    /// La procedura in corso, che blocca l'avvio delle altre.
    pub fn busy(&self) -> Option<Flow> {
        self.view.phase.flow()
    }

    /// Avvia la calibrazione di `mask`, in quest'ordine: MAG_CAL_PROGRESS a
    /// `PROGRESS_HZ`, MAG_CAL_REPORT a `REPORT_HZ`, CANCEL e START (param1 =
    /// maschera, retry 0, autosave 0, ritardo `START_DELAY_S`, riavvio
    /// automatico 0). Con maschera 0 nessun comando: per il firmware vorrebbe
    /// dire "tutte" (`CalError::NoCompass`). `wall` è l'ora di sistema
    /// dell'avvio.
    pub fn start(
        &mut self,
        target: (u8, u8),
        mask: u8,
        now: Instant,
        wall: SystemTime,
    ) -> Result<Vec<MavMessage>, CalError> {
        if let Some(flow) = self.busy() {
            return Err(CalError::Busy(flow));
        }
        if mask == 0 {
            return Err(CalError::NoCompass);
        }
        self.begin(MagPhase::Starting { since: now }, mask, wall);
        // CANCEL e START partono insieme: da qui gli avanzamenti sono della
        // sessione nostra.
        self.forget_stopping();
        self.target = Some(target);
        self.start_sent = true;
        let mut out = procedure_rates(target);
        out.extend([
            cancel_command(target, mask),
            mag_command(
                target,
                MavCmd::MAV_CMD_DO_START_MAG_CAL,
                mask,
                [0.0, 0.0, START_DELAY_S, 0.0],
            ),
        ]);
        Ok(out)
    }

    /// «Accetta» alla scheda `board` (l'identità dimostrata che risponde
    /// adesso): solo in `Reported` con il rapporto SUCCESS di ogni bussola
    /// della maschera (`ReportNotGood` altrimenti), mentre si aspetta un ACK
    /// `Busy`. Manda ACCEPT con param1 = maschera. Dopo ACCEPTED, FAILED o
    /// nessuna risposta la sessione finisce: il firmware ha fermato i
    /// calibratori, e un secondo ACCEPT avrebbe ACCEPTED senza salvare niente.
    /// Un «Accetta» di prima ancora senza risposta (`InFlight` o `Unknown`)
    /// non si perde: le sue bussole entrano in `maybe_saved` (`merged`), e
    /// un suo ACK in ritardo non si distingue da quello di adesso.
    pub fn accept(
        &mut self,
        target: (u8, u8),
        board: BoardIdentity,
        now: Instant,
    ) -> Result<MavMessage, CalError> {
        match self.view.phase {
            MagPhase::Starting { .. } | MagPhase::Accepting { .. } => {
                return Err(CalError::Busy(Flow::Mag))
            }
            MagPhase::Reported if self.all_success() => {}
            MagPhase::Idle | MagPhase::Running | MagPhase::Reported | MagPhase::Finished(_) => {
                return Err(CalError::ReportNotGood)
            }
        }
        self.view.phase = MagPhase::Accepting { since: now };
        let earlier = self.view.accept.filter(|r| r.unresolved());
        self.view.accept = Some(AcceptRecord {
            state: AcceptState::InFlight,
            maybe_saved: self.success_mask() | earlier.map_or(0, |r| r.maybe_saved),
            sent_at: now,
            board,
            merged: earlier.is_some(),
            earlier_saved: earlier.map_or(0, |r| r.maybe_saved),
        });
        self.target = Some(target);
        self.view.params_after.clear();
        self.rereading = false;
        Ok(mag_command(
            target,
            MavCmd::MAV_CMD_DO_ACCEPT_MAG_CAL,
            self.view.mask,
            [0.0; 4],
        ))
    }

    /// Annulla: CANCEL con param1 = maschera, poi le frequenze di 191 e 192
    /// tornano quelle della scheda. Mai bloccato. Una sessione in corso finisce
    /// `Cancelled` (con il segno di un «Accetta» senza risposta). Dopo una
    /// fine il comando parte lo stesso (la scheda può calibrare ancora: un
    /// ACK di avvio perso, un'altra GCS) e la fine resta com'è; niente in
    /// `Idle` e dopo una risposta all'«Accetta», che ha già fermato tutto.
    pub fn cancel(&mut self, target: (u8, u8)) -> Vec<MavMessage> {
        match self.view.phase {
            MagPhase::Idle
            | MagPhase::Finished(MagOutcome::Accepted | MagOutcome::AcceptFailed { .. }) => {
                return Vec::new()
            }
            MagPhase::Finished(_) => {}
            MagPhase::Starting { .. }
            | MagPhase::Running
            | MagPhase::Reported
            | MagPhase::Accepting { .. } => {
                let accept_sent = self.accept_in_flight();
                self.finish(MagOutcome::Cancelled { accept_sent });
            }
        }
        self.mark_stopping();
        let mut out = vec![cancel_command(target, self.view.mask)];
        out.extend(restore_rates(target));
        out
    }

    /// La scheda è armata. Con un rapporto che aspetta la decisione la
    /// sessione finisce `Armed` e partono CANCEL e le frequenze della scheda.
    /// CANCEL va con maschera 0, cioè a tutti i calibratori
    /// (`cancel_calibration_all` in `Compass::handle_mag_cal_command`, che
    /// non guarda l'armato): da armata la scheda non ne fa partire nessuno
    /// (START rifiutato, `cal_update` fermo) e non si arma con uno in corso
    /// (`Compass::is_calibrating`), quindi ferma solo quelli finiti. Il
    /// rapporto non resta ad aspettare attraverso un armamento: l'«Accetta»
    /// scriverebbe gli offset in un veicolo armato. L'armamento non si
    /// ritarda e non si blocca: si chiude soltanto la sessione.
    pub fn on_armed(&mut self, target: (u8, u8)) -> Vec<MavMessage> {
        if self.view.phase != MagPhase::Reported {
            return Vec::new();
        }
        self.finish(MagOutcome::Armed);
        self.mark_stopping();
        let mut out = vec![cancel_command(target, 0)];
        out.extend(restore_rates(target));
        out
    }

    /// Un MAG_CAL_PROGRESS della scheda, arrivato a `now` (`wall` sull'ora di
    /// sistema). Durante `Starting` vale come ACK perso; in `Idle` riaggancia
    /// la sessione con la maschera di `cal_mask`. Un avanzamento di una
    /// bussola fuori dalla maschera si ignora; in `Reported` uno della
    /// maschera vuol dire che quella bussola calibra di nuovo (avviata da
    /// altri): il suo rapporto non vale più.
    pub fn on_progress(&mut self, p: &MAG_CAL_PROGRESS_DATA, now: Instant, wall: SystemTime) {
        match self.view.phase {
            MagPhase::Idle if p.cal_mask != 0 => {
                if self.continues_cancelled_run(p, now) {
                    return;
                }
                self.begin(MagPhase::Running, p.cal_mask, wall);
                self.view.reattached = true;
                // Nessun avvio di G-Controller da confermare.
                self.start_acked = true;
            }
            MagPhase::Idle | MagPhase::Finished(_) => return,
            MagPhase::Starting { .. }
            | MagPhase::Running
            | MagPhase::Reported
            | MagPhase::Accepting { .. } => {}
        }
        if !self.in_mask(p.compass_id) {
            return;
        }
        match self.view.phase {
            MagPhase::Starting { .. } => self.view.phase = MagPhase::Running,
            MagPhase::Reported => {
                self.view.reports.remove(&p.compass_id);
                self.view.phase = MagPhase::Running;
            }
            _ => {}
        }
        self.view.progress.insert(
            p.compass_id,
            MagProgress {
                status: p.cal_status,
                attempt: p.attempt,
                completion_pct: p.completion_pct,
                completion_mask: p.completion_mask,
                at: now,
            },
        );
        self.silence = Duration::ZERO;
        self.last_tick = Some(now);
        self.view.stale = false;
    }

    /// Un MAG_CAL_REPORT della scheda, già letto (grezzo con
    /// `decode_mag_cal_report` o tipizzato con `MagReport::from`). Il
    /// rapporto ripetuto sostituisce il precedente della stessa bussola.
    /// Quando ogni bussola della maschera ne ha uno con uno stato finale la
    /// fase è `Reported`. Si ignorano: un rapporto fuori dalla maschera; uno
    /// di una bussola di cui in questa sessione non è arrivato nessun
    /// avanzamento (il rapporto vecchio che il firmware può mandare ancora
    /// dopo l'ACK dello START, vedi il commento del modulo); uno in `Idle` o
    /// dopo una fine (di una sessione che G-Controller non segue: solo un
    /// avanzamento la riaggancia).
    pub fn on_report(&mut self, r: MagReport) {
        match self.view.phase {
            MagPhase::Starting { .. }
            | MagPhase::Running
            | MagPhase::Reported
            | MagPhase::Accepting { .. } => {}
            MagPhase::Idle | MagPhase::Finished(_) => return,
        }
        if !self.in_mask(r.compass_id) || !self.view.progress.contains_key(&r.compass_id) {
            return;
        }
        self.view.reports.insert(r.compass_id, r);
        if self.view.phase == MagPhase::Running && self.all_final() {
            self.view.phase = MagPhase::Reported;
            self.view.stale = false;
        }
    }

    /// Un ACK per G-Controller: di START o di ACCEPT (quello di CANCEL non
    /// cambia niente). `MAV_RESULT_IN_PROGRESS` non chiude niente.
    /// Restituisce i messaggi da mandare: le frequenze di 191 e 192 che
    /// tornano quelle della scheda alla fine (avvio rifiutato, risposta
    /// all'«Accetta»), o di nuovo quelle della procedura quando la sessione
    /// torna `Reported`.
    ///
    /// Le risposte all'«Accetta», su master: il gestore
    /// (`handle_mag_cal_command`, raggiunto da `handle_command_int_packet` solo
    /// con `COMPASS_CAL_ENABLED`) dà soltanto ACCEPTED o FAILED. Ogni altro
    /// risultato vuol dire che il gestore non è stato raggiunto
    /// (UNSUPPORTED senza la calibrazione compilata, COMMAND_INT_ONLY,
    /// DENIED o TEMPORARILY_REJECTED che master non dà per questo comando):
    /// niente fermato, niente salvato, i calibratori come prima
    /// (`AcceptState::NotExecuted`), e la sessione torna `Reported`. Con un
    /// «Accetta» di prima senza risposta (`merged`) il segno resta `Unknown`
    /// per le sue sole bussole, e i parametri si rileggono: un possibile
    /// salvataggio non si nasconde.
    pub fn on_ack(
        &mut self,
        a: &COMMAND_ACK_DATA,
        target: (u8, u8),
        now: Instant,
    ) -> Vec<MavMessage> {
        if a.result == MavResult::MAV_RESULT_IN_PROGRESS {
            return Vec::new();
        }
        match a.command {
            MavCmd::MAV_CMD_DO_START_MAG_CAL => self.on_start_ack(a.result, target, now),
            MavCmd::MAV_CMD_DO_ACCEPT_MAG_CAL => self.on_accept_ack(a.result, target),
            _ => Vec::new(),
        }
    }

    /// La risposta all'«Accetta» in volo (vedi `on_ack`). Dopo un riavvio o
    /// un collegamento nuovo (`Unknown`) non può più arrivarne una valida.
    fn on_accept_ack(&mut self, result: MavResult, target: (u8, u8)) -> Vec<MavMessage> {
        let Some(record) = self.view.accept.as_mut() else {
            return Vec::new();
        };
        if record.state != AcceptState::InFlight {
            return Vec::new();
        }
        let maybe_saved = record.maybe_saved;
        // La sessione di questo «Accetta» prende l'esito: anche dopo l'attesa
        // scaduta o un annullamento. Una sessione nuova no: il segno resta in
        // `MagView::accept`, e le sue frequenze restano quelle chieste per lei.
        let ours = matches!(
            self.view.phase,
            MagPhase::Accepting { .. }
                | MagPhase::Finished(
                    MagOutcome::AcceptUnknown { .. } | MagOutcome::Cancelled { accept_sent: true }
                )
        );
        let outcome = match result {
            MavResult::MAV_RESULT_ACCEPTED => {
                record.state = AcceptState::Accepted;
                MagOutcome::Accepted
            }
            MavResult::MAV_RESULT_FAILED => {
                record.state = AcceptState::Failed;
                MagOutcome::AcceptFailed { maybe_saved }
            }
            other => {
                // Il nuovo «Accetta» non è stato eseguito, ma uno di prima
                // senza risposta può aver salvato: il segno resta «non si sa»
                // per le sue bussole e i parametri si rileggono (N10).
                if record.merged {
                    record.state = AcceptState::Unknown;
                    record.maybe_saved = record.earlier_saved;
                    self.ask_reread();
                } else {
                    record.state = AcceptState::NotExecuted(other);
                }
                return match self.view.phase {
                    MagPhase::Accepting { .. } => {
                        self.view.phase = MagPhase::Reported;
                        Vec::new()
                    }
                    // Le frequenze erano tornate quelle della scheda: il
                    // rapporto si ripete e si chiede di nuovo.
                    MagPhase::Finished(MagOutcome::AcceptUnknown { .. }) => {
                        self.view.phase = MagPhase::Reported;
                        procedure_rates(target)
                    }
                    MagPhase::Finished(MagOutcome::Cancelled { accept_sent: true }) => {
                        self.finish(MagOutcome::Cancelled { accept_sent: false });
                        Vec::new()
                    }
                    _ => Vec::new(),
                };
            }
        };
        self.ask_reread();
        if ours {
            self.finish(outcome);
            return restore_rates(target);
        }
        Vec::new()
    }

    /// L'ACK dello START: vale in `Starting` e in `Running` finché non è
    /// arrivato (un avanzamento può averlo preceduto).
    fn on_start_ack(
        &mut self,
        result: MavResult,
        target: (u8, u8),
        now: Instant,
    ) -> Vec<MavMessage> {
        if self.start_acked {
            return Vec::new();
        }
        let accepted = result == MavResult::MAV_RESULT_ACCEPTED;
        match self.view.phase {
            MagPhase::Starting { .. } if accepted => {
                self.start_acked = true;
                self.view.phase = MagPhase::Running;
                self.silence = Duration::ZERO;
                self.last_tick = Some(now);
                Vec::new()
            }
            MagPhase::Running if accepted => {
                self.start_acked = true;
                Vec::new()
            }
            MagPhase::Starting { .. } | MagPhase::Running => {
                self.start_acked = true;
                self.finish(MagOutcome::Refused(result));
                restore_rates(target)
            }
            _ => Vec::new(),
        }
    }

    /// La scheda è ripartita: la sessione in corso è interrotta; un «Accetta»
    /// senza risposta diventa `AcceptState::Unknown` (la risposta non può più
    /// arrivare) e i parametri si rileggono. I calibratori ripartono da capo:
    /// nessuna corsa annullata da riconoscere.
    pub fn on_board_restart(&mut self) {
        self.forget_stopping();
        let accept_sent = self.accept_in_flight();
        if accept_sent {
            if let Some(record) = self.view.accept.as_mut() {
                record.state = AcceptState::Unknown;
            }
            self.ask_reread();
        }
        if self.busy().is_some()
            || matches!(
                self.view.phase,
                MagPhase::Finished(
                    MagOutcome::AcceptUnknown { .. } | MagOutcome::Cancelled { accept_sent: true }
                )
            )
        {
            self.finish(MagOutcome::Interrupted { accept_sent });
        }
    }

    /// Il collegamento ricomincia («Collega», «Scollega», UDP caduto): la
    /// sessione finisce e si torna a riposo, ma il segno di un «Accetta» senza
    /// risposta conclusiva (`InFlight` o `Unknown`) resta, come `Unknown`
    /// (un ACK su un collegamento nuovo non vale più), in
    /// `MagView::earlier_accept`: non riguarda la scheda di adesso finché la
    /// sua identità non è confermata (`on_board_confirmed`). Uno già tenuto
    /// resta, se non ce n'è uno più nuovo.
    pub fn on_link_reset(&mut self) {
        let earlier = self
            .view
            .accept
            .filter(|r| r.unresolved())
            .map(|r| AcceptRecord {
                state: AcceptState::Unknown,
                ..r
            })
            .or(self.view.earlier_accept);
        *self = MagCal::default();
        self.view.earlier_accept = earlier;
    }

    /// L'identità della scheda che risponde è dimostrata (`board`). Il segno
    /// di un collegamento di prima (`earlier_accept`): con la stessa scheda
    /// torna l'ultimo «Accetta» (`accept`), la fine lo dice a riposo
    /// (`Interrupted { accept_sent: true }`) e i parametri si rileggono; con
    /// un'altra si toglie.
    pub fn on_board_confirmed(&mut self, board: BoardIdentity) {
        let Some(earlier) = self.view.earlier_accept.take() else {
            return;
        };
        if earlier.board != board {
            return;
        }
        self.view.accept = Some(earlier);
        if self.view.phase == MagPhase::Idle {
            self.finish(MagOutcome::Interrupted { accept_sent: true });
        }
        self.ask_reread();
    }

    /// La scheda si è rivelata un'altra: niente di quella di prima si mostra
    /// né si applica alla nuova. Una sessione in corso, o un «Accetta» senza
    /// risposta, finisce `Interrupted` senza i dati di prima; altrimenti si
    /// torna a riposo.
    pub fn on_board_changed(&mut self) {
        let accept_sent = self.accept_in_flight();
        let ends = self.busy().is_some() || accept_sent;
        *self = MagCal::default();
        if ends {
            self.view.phase = MagPhase::Finished(MagOutcome::Interrupted { accept_sent });
        }
    }

    /// Il tempo che passa:
    /// - l'attesa dell'ACK di START: fine `NoAck`, con CANCEL della maschera
    ///   (la scheda può calibrare: l'ACK può essersi perso, e il calibratore
    ///   non ha timeout) e le frequenze che tornano quelle della scheda;
    /// - l'attesa dell'ACK di ACCEPT: fine `AcceptUnknown`, con la rilettura
    ///   dei parametri e le frequenze che tornano quelle della scheda;
    /// - il silenzio degli avanzamenti in `Running` (`stale`), contato solo a
    ///   collegamento vivo (`connected`): fuori da `Connected` riparte da 0.
    pub fn tick(&mut self, now: Instant, connected: bool) -> Vec<MavMessage> {
        match self.view.phase {
            MagPhase::Starting { since } if now.saturating_duration_since(since) >= ACK_WAIT => {
                self.finish(MagOutcome::NoAck);
                self.mark_stopping();
                let Some(target) = self.target else {
                    return Vec::new();
                };
                let mut out = vec![cancel_command(target, self.view.mask)];
                out.extend(restore_rates(target));
                return out;
            }
            MagPhase::Accepting { since } if now.saturating_duration_since(since) >= ACK_WAIT => {
                let maybe_saved = self.view.accept.map_or(0, |r| r.maybe_saved);
                self.finish(MagOutcome::AcceptUnknown { maybe_saved });
                self.ask_reread();
                return self.target.map(restore_rates).unwrap_or_default();
            }
            MagPhase::Running => {
                if !connected {
                    self.silence = Duration::ZERO;
                } else if let Some(last) = self.last_tick {
                    self.silence += now.saturating_duration_since(last);
                }
                self.last_tick = Some(now);
                self.view.stale = self.silence > STALE_AFTER;
            }
            _ => {}
        }
        Vec::new()
    }

    /// Rimette `Idle` dopo una fine; mentre la sessione è in corso è
    /// rifiutata (`Busy`): la scheda continuerebbe da sola. L'ultimo
    /// «Accetta» e i parametri riletti restano.
    pub fn clear(&mut self) -> Result<(), CalError> {
        if let Some(flow) = self.busy() {
            return Err(CalError::Busy(flow));
        }
        let old = std::mem::take(self);
        self.view.accept = old.view.accept;
        self.view.earlier_accept = old.view.earlier_accept;
        self.view.params_after = old.view.params_after;
        self.reread_due = old.reread_due;
        self.rereading = old.rereading;
        self.stopping = old.stopping;
        self.stopped_last = old.stopped_last;
        Ok(())
    }

    /// Un PARAM_VALUE della scheda: un valore di `SAVED_PARAMS` arrivato
    /// dopo una richiesta di rilettura va in `MagView::params_after`.
    pub fn on_param_value(&mut self, name: &str, value: f32) {
        if self.rereading && SAVED_PARAMS.contains(&name) {
            self.view.params_after.insert(name.to_string(), value);
        }
    }

    /// I parametri che il worker deve rileggere, una volta per richiesta:
    /// `SAVED_PARAMS` dopo un «Accetta», `COMPASS_LEARN` alla fine di una
    /// sessione che ha mandato START.
    pub(crate) fn take_reread(&mut self) -> Vec<&'static str> {
        std::mem::take(&mut self.reread_due)
    }

    /// Le bussole della maschera ricevono CANCEL: si ricordano, con il loro
    /// ultimo avanzamento.
    fn mark_stopping(&mut self) {
        self.stopping |= self.view.mask;
        for id in self.compasses().collect::<Vec<_>>() {
            match self.view.progress.get(&id) {
                Some(p) => {
                    self.stopped_last.insert(id, p.clone());
                }
                None => {
                    self.stopped_last.remove(&id);
                }
            }
        }
    }

    fn forget_stopping(&mut self) {
        self.stopping = 0;
        self.stopped_last.clear();
    }

    /// `p`, arrivato a riposo, continua la corsa annullata della sua bussola:
    /// si ignora, e diventa l'ultimo visto. Una corsa chiaramente nuova
    /// (`new_run`) toglie la bussola dal ricordo e si riaggancia; una corsa
    /// d'altri che non sembra nuova resta non vista fino alla sua fine (il
    /// costo scritto in `new_run`).
    fn continues_cancelled_run(&mut self, p: &MAG_CAL_PROGRESS_DATA, now: Instant) -> bool {
        let bit = 1u8.checked_shl(u32::from(p.compass_id)).unwrap_or(0);
        if self.stopping & bit == 0 {
            return false;
        }
        if self
            .stopped_last
            .get(&p.compass_id)
            .is_some_and(|last| new_run(last, p))
        {
            self.stopping &= !bit;
            self.stopped_last.remove(&p.compass_id);
            return false;
        }
        self.stopped_last.insert(
            p.compass_id,
            MagProgress {
                status: p.cal_status,
                attempt: p.attempt,
                completion_pct: p.completion_pct,
                completion_mask: p.completion_mask,
                at: now,
            },
        );
        true
    }

    /// Un «Accetta» è partito e non ha avuto risposta.
    fn accept_in_flight(&self) -> bool {
        self.view
            .accept
            .is_some_and(|r| r.state == AcceptState::InFlight)
    }

    /// Chiede la rilettura di `SAVED_PARAMS`: i valori che arrivano da qui
    /// in poi sono quelli che la scheda tiene adesso.
    fn ask_reread(&mut self) {
        for name in SAVED_PARAMS {
            if !self.reread_due.contains(&name) {
                self.reread_due.push(name);
            }
        }
        self.rereading = true;
        self.view.params_after.clear();
    }

    /// Una sessione nuova con la maschera `mask`, cominciata a `wall`: la
    /// storia di prima si dimentica, tranne gli «Accetta» (`accept`,
    /// `earlier_accept`), i parametri riletti per loro e le riletture da
    /// fare.
    fn begin(&mut self, phase: MagPhase, mask: u8, wall: SystemTime) {
        self.view = MagView {
            phase,
            mask,
            started_at: Some(wall),
            accept: self.view.accept,
            earlier_accept: self.view.earlier_accept,
            params_after: std::mem::take(&mut self.view.params_after),
            ..MagView::default()
        };
        self.target = None;
        self.start_acked = false;
        self.start_sent = false;
        self.silence = Duration::ZERO;
        self.last_tick = None;
    }

    /// La fine della sessione: se ha mandato START, `COMPASS_LEARN` si
    /// rilegge (`_start_calibration` lo scrive a 0).
    fn finish(&mut self, outcome: MagOutcome) {
        self.view.phase = MagPhase::Finished(outcome);
        self.view.stale = false;
        if std::mem::take(&mut self.start_sent) && !self.reread_due.contains(&LEARN_PARAM) {
            self.reread_due.push(LEARN_PARAM);
        }
    }

    fn in_mask(&self, compass_id: u8) -> bool {
        1u8.checked_shl(u32::from(compass_id))
            .is_some_and(|bit| self.view.mask & bit != 0)
    }

    /// Le bussole della maschera.
    fn compasses(&self) -> impl Iterator<Item = u8> + '_ {
        (0..8u8).filter(|&id| self.in_mask(id))
    }

    /// Ogni bussola della maschera ha un rapporto con uno stato finale.
    fn all_final(&self) -> bool {
        self.compasses().all(|id| {
            self.view
                .reports
                .get(&id)
                .is_some_and(|r| is_final(r.status))
        })
    }

    /// Ogni bussola della maschera ha un rapporto SUCCESS.
    fn all_success(&self) -> bool {
        self.success_mask() == self.view.mask
    }

    /// Le bussole della maschera con il rapporto SUCCESS.
    fn success_mask(&self) -> u8 {
        self.compasses()
            .filter(|id| {
                self.view
                    .reports
                    .get(id)
                    .is_some_and(|r| r.status == MagCalStatus::MAG_CAL_SUCCESS)
            })
            .fold(0, |mask, id| mask | (1 << id))
    }
}

/// Il confronto fra il rapporto di una bussola e quello che la scheda tiene
/// dopo l'«Accetta» (`save_check`).
#[derive(Debug, Clone, PartialEq)]
pub enum SaveVerdict {
    /// Ogni valore confrontato, riletto, è uguale a quello del rapporto: la
    /// scheda tiene la calibrazione del rapporto.
    Saved,
    /// Questi valori riletti sono diversi dal rapporto: la scheda non tiene
    /// quella calibrazione. Basta un valore.
    Differs(Vec<&'static str>),
    /// Mancano ancora questi valori riletti (per l'istanza, i
    /// `COMPASS_DEV_ID*`): nessun verdetto, «non riletto».
    NotReread(Vec<&'static str>),
    /// La priorità del rapporto non ha un `COMPASS_PRIOn_ID` nell'elenco, o
    /// nessun `COMPASS_DEV_ID*` riletto è uguale al suo: l'istanza non si sa.
    NoInstance,
}

/// `save_check`: il verdetto, l'istanza e i parametri saltati.
#[derive(Debug, Clone, PartialEq)]
pub struct SaveCheck {
    /// L'istanza (0…2) dietro la priorità del rapporto.
    pub instance: Option<u8>,
    pub verdict: SaveVerdict,
    /// I parametri assenti dall'elenco completo della scheda (diagonali non
    /// compilate): non confrontati, e da dire.
    pub skipped: Vec<&'static str>,
}

/// Il parametro `name` manca dall'elenco completo della scheda: il firmware
/// non lo ha. Un elenco non completo, o un valore in dubbio, non lo dice.
fn absent(listed: &dyn ParamLookup, name: &str) -> bool {
    listed.all_read() && listed.value(name).is_none() && listed.doubt(name).is_none()
}

/// La scheda tiene la calibrazione di `report`? Per la pagina (task 21).
///
/// - **Istanza:** `_accept_calibration` salva nell'istanza dietro la
///   priorità `compass_id`: quella il cui `COMPASS_DEV_ID*` riletto
///   (`reread`, cioè `MagView::params_after`) è uguale al
///   `COMPASS_PRIOn_ID` della priorità, dall'elenco della scheda `listed`
///   (con i buchi chiusi come `compass_slots`; l'«Accetta» non scrive
///   `PRIOn_ID`). Un `DEV_ID*` dell'elenco non ancora riletto dà
///   `NotReread`; nessuno uguale dà `NoInstance`.
/// - **Valori:** `COMPASS_OFS*_X/Y/Z` contro `ofs` (mGauss tutti e due),
///   `COMPASS_DIA*` contro `diag` e `COMPASS_ODI*` contro `offdiag`
///   (adimensionali), `COMPASS_SCALE*` contro `scale_factor`
///   (adimensionale). L'uguaglianza è quella esatta dei `f32`: il firmware
///   salva gli stessi `float` che manda nel rapporto, e PARAM_VALUE li porta
///   senza conversione. La rotazione (`COMPASS_ORIENT*`) non entra: si scrive
///   solo per una bussola esterna con `COMPASS_AUTO_ROT` ≥ 2, e la pagina la
///   mostra solo se cambiata.
/// - **Assenti:** un nome che manca dall'elenco completo della scheda
///   (diagonali non compilate) si salta (`skipped`).
/// - **Verdetto:** un valore diverso basta per `Differs`; altrimenti un
///   valore non ancora riletto dà `NotReread`; altrimenti `Saved`.
pub fn save_check(
    report: &MagReport,
    listed: &dyn ParamLookup,
    reread: &BTreeMap<String, f32>,
) -> SaveCheck {
    let none = |verdict| SaveCheck {
        instance: None,
        verdict,
        skipped: Vec::new(),
    };
    let Some(slot) = compass_slots(listed)
        .into_iter()
        .find(|s| s.priority == report.compass_id)
    else {
        return none(SaveVerdict::NoInstance);
    };
    // Lo stesso `f32` da cui `compass_slots` ha letto l'ID.
    let prio_id = slot.dev_id as f32;
    let mut dev_missing = Vec::new();
    let mut instance = None;
    for (i, block) in (0u8..).zip(SAVED_PARAMS.chunks(INSTANCE_PARAMS)) {
        let Some(&dev_name) = block.get(DEV_ID_AT) else {
            continue;
        };
        match reread.get(dev_name) {
            Some(&v) if v == prio_id => {
                instance = Some(i);
                break;
            }
            Some(_) => {}
            None if absent(listed, dev_name) => {}
            None => dev_missing.push(dev_name),
        }
    }
    let Some(i) = instance else {
        return none(if dev_missing.is_empty() {
            SaveVerdict::NoInstance
        } else {
            SaveVerdict::NotReread(dev_missing)
        });
    };
    let (mut differs, mut missing, mut skipped) = (Vec::new(), Vec::new(), Vec::new());
    for (name, want) in compared_values(report, i) {
        match reread.get(name) {
            Some(&got) if got == want => {}
            Some(_) => differs.push(name),
            None if absent(listed, name) => skipped.push(name),
            None => missing.push(name),
        }
    }
    let verdict = if !differs.is_empty() {
        SaveVerdict::Differs(differs)
    } else if !missing.is_empty() {
        SaveVerdict::NotReread(missing)
    } else {
        SaveVerdict::Saved
    };
    SaveCheck {
        instance: Some(i),
        verdict,
        skipped,
    }
}

/// I nomi dell'istanza `instance` (0…2) che `save_check` confronta con il
/// rapporto, nell'ordine di `SAVED_PARAMS` (offset, diagonale, fuori
/// diagonale, scala), ognuno con il valore di `report`; vuoto per un'altra
/// istanza. La pagina della bussola (task 21) li mostra accanto ai riletti.
pub fn compared_values(report: &MagReport, instance: u8) -> Vec<(&'static str, f32)> {
    let Some(block) = SAVED_PARAMS
        .chunks(INSTANCE_PARAMS)
        .nth(usize::from(instance))
    else {
        return Vec::new();
    };
    let [ox, oy, oz] = report.ofs;
    let [dx, dy, dz] = report.diag;
    let [fx, fy, fz] = report.offdiag;
    let values = [ox, oy, oz, dx, dy, dz, fx, fy, fz, report.scale_factor];
    block.iter().take(COMPARED).copied().zip(values).collect()
}

/// `COMPASS_ORIENT*` dell'istanza `instance` (0…2); `None` per un'altra.
pub fn orient_param(instance: u8) -> Option<&'static str> {
    SAVED_PARAMS
        .chunks(INSTANCE_PARAMS)
        .nth(usize::from(instance))
        .and_then(|block| block.get(ORIENT_AT))
        .copied()
}

/// Le frequenze di MAG_CAL_PROGRESS e MAG_CAL_REPORT chieste per la
/// procedura (`PROGRESS_HZ`, `REPORT_HZ`).
fn procedure_rates(target: (u8, u8)) -> Vec<MavMessage> {
    vec![
        interval_command(target, MAG_CAL_PROGRESS_ID, PROGRESS_HZ),
        interval_command(target, MAG_CAL_REPORT_ID, REPORT_HZ),
    ]
}

/// Le frequenze di MAG_CAL_PROGRESS e MAG_CAL_REPORT che tornano quelle della
/// scheda (intervallo 0).
pub fn restore_rates(target: (u8, u8)) -> Vec<MavMessage> {
    vec![
        default_interval_command(target, MAG_CAL_PROGRESS_ID),
        default_interval_command(target, MAG_CAL_REPORT_ID),
    ]
}

/// `p` è una corsa nuova rispetto all'ultimo avanzamento `last` della stessa
/// bussola: il tentativo o la percentuale tornano indietro, o la bussola
/// aspetta di nuovo l'avvio dopo aver calibrato. Una corsa annullata non fa
/// niente di questo: la scheda la ferma e basta. Il costo della regola: una
/// corsa avviata da un altro strumento dopo il nostro CANCEL, il cui primo
/// avanzamento visto non torna indietro (annullata a 0-2 %, o i suoi
/// WAITING_TO_START persi), resta ignorata fino alla sua fine, o fino al
/// nostro avvio, a un collegamento nuovo, al riavvio della scheda o a
/// un'altra scheda. Alla scheda non parte niente per questo, e il nostro
/// avvio la prende con CANCEL e START.
fn new_run(last: &MagProgress, p: &MAG_CAL_PROGRESS_DATA) -> bool {
    let was_running = matches!(
        last.status,
        MagCalStatus::MAG_CAL_RUNNING_STEP_ONE | MagCalStatus::MAG_CAL_RUNNING_STEP_TWO
    );
    p.attempt < last.attempt
        || p.completion_pct < last.completion_pct
        || (was_running && p.cal_status == MagCalStatus::MAG_CAL_WAITING_TO_START)
}

/// `MAV_CMD_DO_CANCEL_MAG_CAL` per le bussole di `mask` (0: tutte).
fn cancel_command(target: (u8, u8), mask: u8) -> MavMessage {
    mag_command(target, MavCmd::MAV_CMD_DO_CANCEL_MAG_CAL, mask, [0.0; 4])
}

/// Un comando della bussola con param1 = maschera e i param2-5 `rest`.
fn mag_command(target: (u8, u8), command: MavCmd, mask: u8, rest: [f32; 4]) -> MavMessage {
    let [p2, p3, p4, p5] = rest;
    command_long(target, command, [f32::from(mask), p2, p3, p4, p5, 0.0, 0.0])
}

/// Gli stati finali di un calibratore, quelli per cui il firmware manda
/// MAG_CAL_REPORT (4-10).
fn is_final(status: MagCalStatus) -> bool {
    use MagCalStatus::*;
    match status {
        MAG_CAL_SUCCESS
        | MAG_CAL_FAILED
        | MAG_CAL_FAILED_ORIENTATION
        | MAG_CAL_FAILED_RADIUS
        | MAG_CAL_FAILED_OFFSETS
        | MAG_CAL_FAILED_DIAG_SCALING
        | MAG_CAL_FAILED_RESIDUALS_HIGH => true,
        MAG_CAL_NOT_STARTED
        | MAG_CAL_WAITING_TO_START
        | MAG_CAL_RUNNING_STEP_ONE
        | MAG_CAL_RUNNING_STEP_TWO => false,
    }
}

/// `MAG_CAL_STATUS` dal suo numero; `None` per un numero che il crate non
/// conosce.
fn mag_cal_status(v: u8) -> Option<MagCalStatus> {
    use MagCalStatus::*;
    Some(match v {
        0 => MAG_CAL_NOT_STARTED,
        1 => MAG_CAL_WAITING_TO_START,
        2 => MAG_CAL_RUNNING_STEP_ONE,
        3 => MAG_CAL_RUNNING_STEP_TWO,
        4 => MAG_CAL_SUCCESS,
        5 => MAG_CAL_FAILED,
        6 => MAG_CAL_FAILED_ORIENTATION,
        7 => MAG_CAL_FAILED_RADIUS,
        8 => MAG_CAL_FAILED_OFFSETS,
        9 => MAG_CAL_FAILED_DIAG_SCALING,
        10 => MAG_CAL_FAILED_RESIDUALS_HIGH,
        _ => return None,
    })
}

/// Il `f32` little-endian del payload a partire da `at`.
fn f32_at(p: &[u8; REPORT_LEN], at: usize) -> Option<f32> {
    let bytes: [u8; 4] = p.get(at..at + 4)?.try_into().ok()?;
    Some(f32::from_le_bytes(bytes))
}

/// MAG_CAL_REPORT dal payload grezzo, senza il parser del crate, che scarta
/// il messaggio con una rotazione che non conosce (41-43). Il payload si
/// completa con zeri fino a 54 byte (troncamento di MAVLink 2); uno più lungo
/// si legge dai primi 54 e il resto si ignora, come vuole MAVLink 2 per i
/// campi che il lettore non conosce. Disposizione (i campi base ordinati per
/// dimensione, le estensioni nell'ordine di `common.xml`): dieci `f32` da 0 a
/// 39 (fitness, ofs x/y/z, diag x/y/z, offdiag x/y/z), `compass_id` 40,
/// `cal_mask` 41, `cal_status` 42, `autosaved` 43, `orientation_confidence`
/// (`f32`) 44, `old_orientation` 48, `new_orientation` 49, `scale_factor`
/// (`f32`) 50. `None` per un `cal_status` che `MagCalStatus` non conosce.
pub fn decode_mag_cal_report(payload: &[u8]) -> Option<MagReport> {
    let mut p = [0u8; REPORT_LEN];
    for (to, from) in p.iter_mut().zip(payload) {
        *to = *from;
    }
    let byte = |at: usize| p.get(at).copied();
    let v3 = |at: usize| -> Option<[f32; 3]> {
        Some([f32_at(&p, at)?, f32_at(&p, at + 4)?, f32_at(&p, at + 8)?])
    };
    Some(MagReport {
        compass_id: byte(40)?,
        status: mag_cal_status(byte(42)?)?,
        autosaved: byte(43)? != 0,
        fitness: f32_at(&p, 0)?,
        ofs: v3(4)?,
        diag: v3(16)?,
        offdiag: v3(28)?,
        orientation_confidence: f32_at(&p, 44)?,
        old_orientation: byte(48)?,
        new_orientation: byte(49)?,
        scale_factor: f32_at(&p, 50)?,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::link::BoardUid;
    use mavlink::dialects::ardupilotmega::{MavSensorOrientation, MAG_CAL_REPORT_DATA};
    use mavlink::{Message, MessageData};
    use std::collections::HashMap;

    const TARGET: (u8, u8) = (1, 1);
    const BOARD: BoardIdentity = BoardIdentity {
        system: 1,
        component: 1,
        uid: BoardUid::NotReported,
    };

    fn ms(n: u64) -> Duration {
        Duration::from_millis(n)
    }

    fn wall() -> SystemTime {
        SystemTime::UNIX_EPOCH + Duration::from_secs(1_800_000_000)
    }

    fn ack(command: MavCmd, result: MavResult) -> COMMAND_ACK_DATA {
        COMMAND_ACK_DATA {
            command,
            result,
            ..COMMAND_ACK_DATA::DEFAULT
        }
    }

    fn progress(compass_id: u8, cal_mask: u8, pct: u8) -> MAG_CAL_PROGRESS_DATA {
        MAG_CAL_PROGRESS_DATA {
            compass_id,
            cal_mask,
            cal_status: MagCalStatus::MAG_CAL_RUNNING_STEP_ONE,
            attempt: 1,
            completion_pct: pct,
            completion_mask: [0xFF, 0, 0, 0, 0, 0, 0, 0, 0, 1],
            ..MAG_CAL_PROGRESS_DATA::DEFAULT
        }
    }

    fn report(compass_id: u8, status: MagCalStatus) -> MagReport {
        MagReport::from(&MAG_CAL_REPORT_DATA {
            compass_id,
            cal_mask: 1,
            cal_status: status,
            fitness: 7.5,
            ..MAG_CAL_REPORT_DATA::DEFAULT
        })
    }

    fn long(m: &MavMessage) -> &mavlink::dialects::ardupilotmega::COMMAND_LONG_DATA {
        match m {
            MavMessage::COMMAND_LONG(c) => c,
            other => panic!("atteso COMMAND_LONG: {other:?}"),
        }
    }

    /// Comando e i primi due parametri.
    fn summary(m: &MavMessage) -> (MavCmd, f32, f32) {
        let c = long(m);
        (c.command, c.param1, c.param2)
    }

    fn summaries(out: &[MavMessage]) -> Vec<(MavCmd, f32, f32)> {
        out.iter().map(summary).collect()
    }

    const ACCEPTED: MavResult = MavResult::MAV_RESULT_ACCEPTED;
    const FAILED: MavResult = MavResult::MAV_RESULT_FAILED;
    const START: MavCmd = MavCmd::MAV_CMD_DO_START_MAG_CAL;
    const ACCEPT: MavCmd = MavCmd::MAV_CMD_DO_ACCEPT_MAG_CAL;
    const CANCEL: MavCmd = MavCmd::MAV_CMD_DO_CANCEL_MAG_CAL;
    const INTERVAL: MavCmd = MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL;
    const RESTORE: [(MavCmd, f32, f32); 2] = [(INTERVAL, 191.0, 0.0), (INTERVAL, 192.0, 0.0)];

    /// Le riletture chieste: (tutti i `SAVED_PARAMS`, `COMPASS_LEARN`).
    fn rereads(c: &mut MagCal) -> (bool, bool) {
        let names = c.take_reread();
        (
            SAVED_PARAMS.iter().all(|p| names.contains(p)),
            names.contains(&LEARN_PARAM),
        )
    }

    /// La macchina in `Running` con la maschera `mask`, all'istante `t0`, con
    /// un avanzamento di ogni bussola della maschera.
    fn running_mask(mask: u8, t0: Instant) -> MagCal {
        let mut c = MagCal::new();
        c.start(TARGET, mask, t0, wall()).unwrap();
        assert!(c.on_ack(&ack(START, ACCEPTED), TARGET, t0).is_empty());
        assert_eq!(c.view().phase, MagPhase::Running);
        for id in 0..8 {
            if mask & (1 << id) != 0 {
                c.on_progress(&progress(id, mask, 1), t0, wall());
            }
        }
        c
    }

    fn running(t0: Instant) -> MagCal {
        running_mask(1, t0)
    }

    /// La macchina in `Reported` con un rapporto SUCCESS della bussola 0.
    fn reported(t0: Instant) -> MagCal {
        let mut c = running(t0);
        c.on_report(report(0, MagCalStatus::MAG_CAL_SUCCESS));
        assert_eq!(c.view().phase, MagPhase::Reported);
        c
    }

    /// La macchina in `Accepting` dall'istante `t0`.
    fn accepting(t0: Instant) -> MagCal {
        let mut c = reported(t0);
        c.accept(TARGET, BOARD, t0).unwrap();
        c
    }

    #[test]
    fn start_sends_rates_cancel_and_start_in_order() {
        let t0 = Instant::now();
        let mut c = MagCal::new();
        let out = c.start(TARGET, 0b101, t0, wall()).unwrap();
        assert_eq!(
            summaries(&out),
            [
                (INTERVAL, 191.0, 200_000.0),
                (INTERVAL, 192.0, 1_000_000.0),
                (CANCEL, 5.0, 0.0),
                (START, 5.0, 0.0),
            ]
        );
        let s = long(&out[3]);
        assert_eq!(
            [s.param3, s.param4, s.param5, s.param6, s.param7],
            [0.0, 4.0, 0.0, 0.0, 0.0]
        );
        assert_eq!((s.target_system, s.target_component), TARGET);
        assert_eq!(c.view().phase, MagPhase::Starting { since: t0 });
        assert_eq!(c.view().mask, 0b101);
        assert_eq!(c.view().started_at, Some(wall()));
        assert_eq!(c.busy(), Some(Flow::Mag));
        assert_eq!(
            c.start(TARGET, 1, t0, wall()),
            Err(CalError::Busy(Flow::Mag))
        );
    }

    #[test]
    fn empty_mask_sends_nothing() {
        let mut c = MagCal::new();
        assert_eq!(
            c.start(TARGET, 0, Instant::now(), wall()),
            Err(CalError::NoCompass)
        );
        assert_eq!(c.view().phase, MagPhase::Idle);
    }

    #[test]
    fn refused_start_restores_the_rates() {
        let t0 = Instant::now();
        let mut c = MagCal::new();
        c.start(TARGET, 1, t0, wall()).unwrap();
        // L'ACK del CANCEL dell'avvio non è quello dello START.
        assert!(c.on_ack(&ack(CANCEL, ACCEPTED), TARGET, t0).is_empty());
        assert_eq!(c.view().phase, MagPhase::Starting { since: t0 });
        let out = c.on_ack(&ack(START, FAILED), TARGET, t0);
        assert_eq!(summaries(&out), RESTORE);
        assert_eq!(
            c.view().phase,
            MagPhase::Finished(MagOutcome::Refused(FAILED))
        );
    }

    /// Un avanzamento residuo porta a `Running` prima dell'ACK: un FAILED
    /// dello START dopo vale ancora (M1).
    #[test]
    fn start_failed_after_an_early_progress_still_counts() {
        let t0 = Instant::now();
        let mut c = MagCal::new();
        c.start(TARGET, 1, t0, wall()).unwrap();
        c.on_progress(&progress(0, 1, 2), t0, wall());
        assert_eq!(c.view().phase, MagPhase::Running);
        let out = c.on_ack(&ack(START, FAILED), TARGET, t0);
        assert_eq!(summaries(&out), RESTORE);
        assert_eq!(
            c.view().phase,
            MagPhase::Finished(MagOutcome::Refused(FAILED))
        );
        // Un ACK ACCEPTED dopo un avanzamento resta in `Running`, e un
        // secondo ACK non conta più.
        let mut c = MagCal::new();
        c.start(TARGET, 1, t0, wall()).unwrap();
        c.on_progress(&progress(0, 1, 2), t0, wall());
        assert!(c.on_ack(&ack(START, ACCEPTED), TARGET, t0).is_empty());
        assert!(c.on_ack(&ack(START, FAILED), TARGET, t0).is_empty());
        assert_eq!(c.view().phase, MagPhase::Running);
    }

    /// Senza ACK dello START: CANCEL della maschera e frequenze (I3).
    #[test]
    fn start_ack_wait_is_five_seconds_then_cancel() {
        let t0 = Instant::now();
        let mut c = MagCal::new();
        c.start(TARGET, 0b11, t0, wall()).unwrap();
        assert!(c.tick(t0 + ms(4_999), true).is_empty());
        assert_eq!(c.view().phase, MagPhase::Starting { since: t0 });
        let out = c.tick(t0 + ms(5_000), true);
        assert_eq!(
            summaries(&out),
            [(CANCEL, 3.0, 0.0), RESTORE[0], RESTORE[1]]
        );
        assert_eq!(c.view().phase, MagPhase::Finished(MagOutcome::NoAck));
        assert_eq!(c.busy(), None);
        assert!(c.tick(t0 + ms(6_000), true).is_empty());
    }

    #[test]
    fn progress_while_starting_counts_as_a_lost_ack() {
        let t0 = Instant::now();
        let mut c = MagCal::new();
        c.start(TARGET, 1, t0, wall()).unwrap();
        // Una bussola fuori dalla maschera non dice niente dell'avvio.
        c.on_progress(&progress(1, 2, 5), t0, wall());
        assert_eq!(c.view().phase, MagPhase::Starting { since: t0 });
        c.on_progress(&progress(0, 1, 5), t0 + ms(10), wall());
        assert_eq!(c.view().phase, MagPhase::Running);
        let p = &c.view().progress[&0];
        assert_eq!((p.completion_pct, p.attempt, p.at), (5, 1, t0 + ms(10)));
        assert_eq!(p.completion_mask, [0xFF, 0, 0, 0, 0, 0, 0, 0, 0, 1]);
    }

    #[test]
    fn progress_in_idle_reattaches_with_its_mask() {
        let t0 = Instant::now();
        let mut c = MagCal::new();
        c.on_progress(&progress(1, 0b11, 40), t0, wall());
        let v = c.view();
        assert_eq!(
            (v.phase, v.mask, v.reattached),
            (MagPhase::Running, 0b11, true)
        );
        assert_eq!(v.progress[&1].completion_pct, 40);
        assert_eq!(v.started_at, Some(wall()));
        // Dopo una fine non si riaggancia: un avanzamento in volo dopo
        // l'annullamento non riapre la sessione.
        c.cancel(TARGET);
        c.on_progress(&progress(1, 0b11, 41), t0, wall());
        assert_eq!(
            c.view().phase,
            MagPhase::Finished(MagOutcome::Cancelled { accept_sent: false })
        );
    }

    #[test]
    fn reported_needs_every_compass_of_the_mask() {
        let t0 = Instant::now();
        let mut c = running_mask(0b11, t0);
        c.on_report(report(0, MagCalStatus::MAG_CAL_SUCCESS));
        assert_eq!(c.view().phase, MagPhase::Running);
        c.on_report(report(1, MagCalStatus::MAG_CAL_FAILED_RADIUS));
        assert_eq!(c.view().phase, MagPhase::Reported);
        // Il rapporto ripetuto sostituisce il precedente.
        c.on_report(report(1, MagCalStatus::MAG_CAL_SUCCESS));
        assert_eq!(c.view().reports.len(), 2);
        assert_eq!(c.view().reports[&1].status, MagCalStatus::MAG_CAL_SUCCESS);
        // Un avanzamento della bussola 1: calibra di nuovo, il suo rapporto
        // non vale più.
        c.on_progress(&progress(1, 0b11, 3), t0, wall());
        assert_eq!(c.view().phase, MagPhase::Running);
        assert!(!c.view().reports.contains_key(&1));
    }

    /// Un rapporto conta solo dopo un avanzamento della stessa bussola in
    /// questa sessione (I2): prima può essere quello vecchio della scheda.
    #[test]
    fn report_counts_only_after_its_progress() {
        let t0 = Instant::now();
        let mut c = MagCal::new();
        c.start(TARGET, 1, t0, wall()).unwrap();
        c.on_report(report(0, MagCalStatus::MAG_CAL_SUCCESS));
        c.on_ack(&ack(START, ACCEPTED), TARGET, t0);
        c.on_report(report(0, MagCalStatus::MAG_CAL_SUCCESS));
        assert!(c.view().reports.is_empty());
        assert_eq!(c.view().phase, MagPhase::Running);
        c.on_progress(&progress(0, 1, 1), t0, wall());
        c.on_report(report(0, MagCalStatus::MAG_CAL_SUCCESS));
        assert_eq!(c.view().phase, MagPhase::Reported);
        // Neanche in Idle si tiene.
        let mut idle = MagCal::new();
        idle.on_report(report(0, MagCalStatus::MAG_CAL_SUCCESS));
        assert_eq!(idle.view(), MagView::default());
    }

    #[test]
    fn accept_only_in_reported_with_all_success() {
        let t0 = Instant::now();
        let mut c = running(t0);
        assert_eq!(c.accept(TARGET, BOARD, t0), Err(CalError::ReportNotGood));
        c.on_report(report(0, MagCalStatus::MAG_CAL_FAILED_OFFSETS));
        assert_eq!(c.accept(TARGET, BOARD, t0), Err(CalError::ReportNotGood));
        // Con due bussole, una sola riuscita non basta.
        let mut two = running_mask(0b11, t0);
        two.on_report(report(0, MagCalStatus::MAG_CAL_SUCCESS));
        two.on_report(report(1, MagCalStatus::MAG_CAL_FAILED));
        assert_eq!(two.view().phase, MagPhase::Reported);
        assert_eq!(two.accept(TARGET, BOARD, t0), Err(CalError::ReportNotGood));

        let mut c = reported(t0);
        let m = c.accept(TARGET, BOARD, t0).unwrap();
        assert_eq!(summary(&m), (ACCEPT, 1.0, 0.0));
        assert_eq!(c.view().phase, MagPhase::Accepting { since: t0 });
        assert_eq!(
            c.view().accept,
            Some(AcceptRecord {
                state: AcceptState::InFlight,
                maybe_saved: 1,
                sent_at: t0,
                board: BOARD,
                merged: false,
                earlier_saved: 0,
            })
        );
        assert_eq!(c.accept(TARGET, BOARD, t0), Err(CalError::Busy(Flow::Mag)));
        let out = c.on_ack(&ack(ACCEPT, ACCEPTED), TARGET, t0);
        assert_eq!(summaries(&out), RESTORE);
        assert_eq!(c.view().phase, MagPhase::Finished(MagOutcome::Accepted));
        assert!(rereads(&mut c).0);
        // Dopo la risposta, annullare non manda niente e accettare non vale.
        assert!(c.cancel(TARGET).is_empty());
        assert_eq!(c.accept(TARGET, BOARD, t0), Err(CalError::ReportNotGood));
    }

    /// FAILED dell'«Accetta»: fine, mai di nuovo `Reported` (C1).
    #[test]
    fn failed_accept_is_final_with_maybe_saved() {
        let t0 = Instant::now();
        let mut c = running_mask(0b11, t0);
        c.on_report(report(0, MagCalStatus::MAG_CAL_SUCCESS));
        c.on_report(report(1, MagCalStatus::MAG_CAL_SUCCESS));
        c.accept(TARGET, BOARD, t0).unwrap();
        let out = c.on_ack(&ack(ACCEPT, FAILED), TARGET, t0);
        assert_eq!(summaries(&out), RESTORE);
        let outcome = MagOutcome::AcceptFailed { maybe_saved: 0b11 };
        assert_eq!(c.view().phase, MagPhase::Finished(outcome));
        assert_eq!(c.view().accept.map(|r| r.state), Some(AcceptState::Failed));
        assert!(rereads(&mut c).0);
        assert!(c.take_reread().is_empty(), "una volta per richiesta");
        assert_eq!(c.accept(TARGET, BOARD, t0), Err(CalError::ReportNotGood));
        assert_eq!(
            outcome.text(),
            "La scheda ha risposto FAILED all'«Accetta» e ha fermato tutte le \
             bussole: le bussole 0 e 1 possono essere già state salvate, le altre no. Rileggi \
             i parametri della bussola prima di volare; per rifare la calibrazione, avviala di \
             nuovo"
        );
    }

    /// Nessuna risposta all'«Accetta»: `AcceptUnknown`, niente «Accetta», la
    /// rilettura; una risposta in ritardo chiude con il suo esito (C1).
    #[test]
    fn silent_accept_is_unknown_until_a_late_ack() {
        let t0 = Instant::now();
        let mut c = accepting(t0);
        c.tick(t0 + ms(4_999), true);
        assert_eq!(c.view().phase, MagPhase::Accepting { since: t0 });
        assert!(c.take_reread().is_empty());
        // Le frequenze tornano quelle della scheda, come nelle altre fini.
        assert_eq!(summaries(&c.tick(t0 + ms(5_000), true)), RESTORE);
        assert_eq!(
            c.view().phase,
            MagPhase::Finished(MagOutcome::AcceptUnknown { maybe_saved: 1 })
        );
        assert!(rereads(&mut c).0);
        assert_eq!(c.accept(TARGET, BOARD, t0), Err(CalError::ReportNotGood));
        assert!(MagOutcome::AcceptUnknown { maybe_saved: 1 }
            .text()
            .contains("non si sa se ha salvato le bussole 0"));
        // I valori riletti arrivano.
        c.on_param_value("COMPASS_OFS_X", -85.0);
        c.on_param_value("COMPASS_USE", 1.0);
        assert_eq!(
            c.view().params_after.into_iter().collect::<Vec<_>>(),
            [("COMPASS_OFS_X".to_string(), -85.0)]
        );
        let out = c.on_ack(&ack(ACCEPT, ACCEPTED), TARGET, t0 + ms(6_000));
        assert_eq!(summaries(&out), RESTORE);
        assert_eq!(c.view().phase, MagPhase::Finished(MagOutcome::Accepted));
        assert_eq!(
            rereads(&mut c),
            (true, false),
            "si rilegge dopo la risposta"
        );
        assert!(c.view().params_after.is_empty());
    }

    /// Le corse con un «Accetta» in volo (I1).
    #[test]
    fn accept_in_flight_keeps_the_truth_through_every_ending() {
        let t0 = Instant::now();
        // Annulla, poi FAILED: l'esito è il FAILED.
        let mut c = accepting(t0);
        let out = c.cancel(TARGET);
        assert_eq!(summary(&out[0]), (CANCEL, 1.0, 0.0));
        assert_eq!(
            c.view().phase,
            MagPhase::Finished(MagOutcome::Cancelled { accept_sent: true })
        );
        c.on_ack(&ack(ACCEPT, FAILED), TARGET, t0);
        assert_eq!(
            c.view().phase,
            MagPhase::Finished(MagOutcome::AcceptFailed { maybe_saved: 1 })
        );
        // Annulla, Pulisci, nuovo avvio, poi ACCEPTED: la sessione nuova resta
        // sua, l'«Accetta» di prima dice la verità nel suo segno.
        let mut c = accepting(t0);
        c.cancel(TARGET);
        c.clear().unwrap();
        assert_eq!(
            c.view().accept.map(|r| r.state),
            Some(AcceptState::InFlight)
        );
        c.start(TARGET, 1, t0, wall()).unwrap();
        c.on_ack(&ack(ACCEPT, ACCEPTED), TARGET, t0);
        assert_eq!(c.view().phase, MagPhase::Starting { since: t0 });
        assert_eq!(
            c.view().accept.map(|r| r.state),
            Some(AcceptState::Accepted)
        );
        assert!(rereads(&mut c).0);
        // Riavvio: interrotta con il segno, l'ACK dopo non vale.
        let mut c = accepting(t0);
        c.on_board_restart();
        assert_eq!(
            c.view().phase,
            MagPhase::Finished(MagOutcome::Interrupted { accept_sent: true })
        );
        assert_eq!(c.view().accept.map(|r| r.state), Some(AcceptState::Unknown));
        assert!(rereads(&mut c).0);
        assert!(c.on_ack(&ack(ACCEPT, ACCEPTED), TARGET, t0).is_empty());
        assert_eq!(
            c.view().phase,
            MagPhase::Finished(MagOutcome::Interrupted { accept_sent: true })
        );
        // Riavvio dopo l'attesa scaduta: lo stesso.
        let mut c = accepting(t0);
        c.tick(t0 + ACK_WAIT, true);
        c.on_board_restart();
        assert_eq!(
            c.view().phase,
            MagPhase::Finished(MagOutcome::Interrupted { accept_sent: true })
        );
    }

    #[test]
    fn board_change_forgets_everything_of_the_old_board() {
        let t0 = Instant::now();
        let mut c = accepting(t0);
        c.on_param_value("COMPASS_OFS_X", 1.0);
        c.on_board_changed();
        let v = c.view();
        assert_eq!(
            v.phase,
            MagPhase::Finished(MagOutcome::Interrupted { accept_sent: true })
        );
        assert_eq!((v.mask, v.accept), (0, None));
        assert!(v.reports.is_empty() && v.progress.is_empty() && v.params_after.is_empty());
        assert!(
            c.take_reread().is_empty(),
            "la scheda vecchia non si rilegge"
        );
        assert!(c.on_ack(&ack(ACCEPT, ACCEPTED), TARGET, t0).is_empty());
        c.on_param_value("COMPASS_OFS_X", 2.0);
        assert!(c.view().params_after.is_empty());
        // Senza niente in corso si torna a riposo.
        let mut c = reported(t0);
        c.cancel(TARGET);
        c.on_board_changed();
        assert_eq!(c.view(), MagView::default());
        // In corso, senza «Accetta».
        let mut c = running(t0);
        c.on_board_changed();
        assert_eq!(
            c.view().phase,
            MagPhase::Finished(MagOutcome::Interrupted { accept_sent: false })
        );
    }

    #[test]
    fn cancel_ends_the_session_and_restores_the_rates() {
        let t0 = Instant::now();
        let mut idle = MagCal::new();
        assert!(idle.cancel(TARGET).is_empty());
        let mut c = running(t0);
        assert_eq!(
            summaries(&c.cancel(TARGET)),
            [(CANCEL, 1.0, 0.0), RESTORE[0], RESTORE[1]]
        );
        assert_eq!(
            c.view().phase,
            MagPhase::Finished(MagOutcome::Cancelled { accept_sent: false })
        );
        // Dopo una fine senza risposta all'«Accetta» il comando parte di
        // nuovo, e la fine resta.
        assert_eq!(c.cancel(TARGET).len(), 3);
        assert_eq!(
            c.view().phase,
            MagPhase::Finished(MagOutcome::Cancelled { accept_sent: false })
        );
        assert_eq!(c.clear(), Ok(()));
        assert_eq!(c.view(), MagView::default());
    }

    /// Un avanzamento della bussola `id` con lo stato e il tentativo dati.
    fn progress_of(id: u8, status: MagCalStatus, attempt: u8, pct: u8) -> MAG_CAL_PROGRESS_DATA {
        MAG_CAL_PROGRESS_DATA {
            cal_status: status,
            attempt,
            ..progress(id, 1, pct)
        }
    }

    /// Dopo il nostro CANCEL e un `Clear`, un avanzamento ancora in viaggio
    /// della corsa annullata (la scheda ferma il calibratore al suo prossimo
    /// giro) non riaggancia niente. Vista fallire senza `stopping`: la
    /// pagina tornava "in corso" per una calibrazione che la scheda non fa.
    #[test]
    fn progress_of_the_cancelled_run_does_not_reattach() {
        let t0 = Instant::now();
        let mut c = running(t0);
        c.on_progress(&progress(0, 1, 30), t0, wall());
        c.cancel(TARGET);
        assert_eq!(c.clear(), Ok(()));
        for pct in [30, 31, 31] {
            c.on_progress(&progress(0, 1, pct), t0 + ms(50), wall());
            assert_eq!(c.view().phase, MagPhase::Idle, "{pct} %");
        }
        // Anche a sessione finita, prima del `Clear`.
        let mut ended = running(t0);
        ended.cancel(TARGET);
        ended.on_progress(&progress(0, 1, 2), t0, wall());
        assert!(matches!(ended.view().phase, MagPhase::Finished(_)));
        // La fine `NoAck` manda CANCEL anche lei.
        let mut silent = MagCal::new();
        silent.start(TARGET, 1, t0, wall()).unwrap();
        silent.tick(t0 + ACK_WAIT, true);
        assert_eq!(silent.clear(), Ok(()));
        silent.on_progress(&progress(0, 1, 0), t0 + ACK_WAIT, wall());
        assert_eq!(silent.view().phase, MagPhase::Idle);
    }

    /// Una corsa chiaramente nuova della bussola annullata (riparte da
    /// `WAITING_TO_START` dopo un `RUNNING_STEP_*`, o con il tentativo o la
    /// percentuale più bassi) si riaggancia.
    #[test]
    fn a_clearly_new_run_after_our_cancel_reattaches() {
        use MagCalStatus::*;
        let t0 = Instant::now();
        let cancelled = |status, attempt, pct| {
            let mut c = MagCal::new();
            c.start(TARGET, 1, t0, wall()).unwrap();
            c.on_ack(&ack(START, ACCEPTED), TARGET, t0);
            c.on_progress(&progress_of(0, status, attempt, pct), t0, wall());
            c.cancel(TARGET);
            assert_eq!(c.clear(), Ok(()));
            c
        };
        for (before, after) in [
            (
                (MAG_CAL_RUNNING_STEP_ONE, 1, 0),
                (MAG_CAL_WAITING_TO_START, 1, 0),
            ),
            (
                (MAG_CAL_RUNNING_STEP_TWO, 1, 60),
                (MAG_CAL_RUNNING_STEP_ONE, 1, 3),
            ),
            (
                (MAG_CAL_RUNNING_STEP_ONE, 3, 20),
                (MAG_CAL_RUNNING_STEP_ONE, 1, 20),
            ),
        ] {
            let mut c = cancelled(before.0, before.1, before.2);
            c.on_progress(&progress_of(0, after.0, after.1, after.2), t0, wall());
            let v = c.view();
            assert_eq!(
                (v.phase, v.reattached),
                (MagPhase::Running, true),
                "{before:?} → {after:?}"
            );
        }
        // Annullata a 0 % in attesa: una corsa d'altri non si distingue e
        // non si aggancia.
        let mut c = cancelled(MAG_CAL_WAITING_TO_START, 1, 0);
        c.on_progress(&progress_of(0, MAG_CAL_WAITING_TO_START, 1, 0), t0, wall());
        assert_eq!(c.view().phase, MagPhase::Idle);
        // Un'altra bussola, non annullata, si aggancia come sempre.
        let mut other = cancelled(MAG_CAL_RUNNING_STEP_ONE, 1, 40);
        other.on_progress(&progress(1, 2, 40), t0, wall());
        assert_eq!(other.view().phase, MagPhase::Running);
    }

    /// Il ricordo delle bussole annullate si svuota con il nostro avvio, con
    /// un collegamento nuovo, con il riavvio della scheda e con un'altra
    /// scheda: da lì un avanzamento riaggancia come prima.
    #[test]
    fn the_cancelled_set_empties_on_our_start_and_on_resets() {
        let t0 = Instant::now();
        let cancelled = || {
            let mut c = running(t0);
            c.on_progress(&progress(0, 1, 30), t0, wall());
            c.cancel(TARGET);
            assert_eq!(c.clear(), Ok(()));
            c
        };
        let mut ours = cancelled();
        ours.start(TARGET, 1, t0, wall()).unwrap();
        ours.cancel(TARGET);
        // Il nostro avvio ha svuotato il ricordo, e il suo CANCEL lo riempie
        // di nuovo per la sua corsa: senza avanzamenti, uno qualsiasi della
        // stessa bussola non si distingue.
        assert_eq!(ours.clear(), Ok(()));
        ours.on_progress(&progress(0, 1, 30), t0, wall());
        assert_eq!(ours.view().phase, MagPhase::Idle);
        let mut started = cancelled();
        started.start(TARGET, 1, t0, wall()).unwrap();
        started.on_progress(&progress(0, 1, 30), t0, wall());
        assert_eq!(started.view().phase, MagPhase::Running);
        for reset in [
            MagCal::on_link_reset as fn(&mut MagCal),
            MagCal::on_board_restart,
            MagCal::on_board_changed,
        ] {
            let mut c = cancelled();
            reset(&mut c);
            let _ = c.clear();
            c.on_progress(&progress(0, 1, 30), t0, wall());
            assert_eq!(c.view().phase, MagPhase::Running);
        }
    }

    #[test]
    fn clear_is_refused_while_running() {
        let mut c = running(Instant::now());
        assert_eq!(c.clear(), Err(CalError::Busy(Flow::Mag)));
    }

    #[test]
    fn board_restart_interrupts_a_session_without_accept() {
        let t0 = Instant::now();
        let mut c = running(t0);
        c.on_board_restart();
        assert_eq!(
            c.view().phase,
            MagPhase::Finished(MagOutcome::Interrupted { accept_sent: false })
        );
        assert_eq!(rereads(&mut c), (false, true), "solo COMPASS_LEARN");
        // A riposo il riavvio non cambia niente.
        let mut idle = MagCal::new();
        idle.on_board_restart();
        assert_eq!(idle.view().phase, MagPhase::Idle);
    }

    #[test]
    fn stale_counts_only_with_the_link_alive() {
        let t0 = Instant::now();
        let mut c = running(t0);
        c.tick(t0 + ms(3_000), true);
        assert!(!c.view().stale, "3 s esatti non sono più di 3 s");
        c.tick(t0 + ms(3_001), true);
        assert!(c.view().stale);
        c.on_progress(&progress(0, 1, 10), t0 + ms(3_100), wall());
        assert!(!c.view().stale);
        // Senza collegamento il silenzio non conta e riparte da 0.
        c.tick(t0 + ms(5_000), true);
        c.tick(t0 + ms(9_000), false);
        assert!(!c.view().stale);
        c.tick(t0 + ms(12_000), true);
        assert!(!c.view().stale);
        c.tick(t0 + ms(12_001), true);
        assert!(c.view().stale);
    }

    #[test]
    fn outcome_texts_read_in_italian() {
        assert_eq!(compass_list(0b101), "0 e 2");
        assert_eq!(compass_list(0b111), "0, 1 e 2");
        assert_eq!(compass_list(0), "nessuna");
        assert_eq!(
            MagOutcome::Interrupted { accept_sent: true }.text(),
            "Calibrazione interrotta (la scheda è ripartita o è un'altra), e un «Accetta» era \
             partito senza risposta: la scheda che lo ha ricevuto può aver salvato. Rileggi i \
             parametri della bussola prima di volare"
        );
        assert_eq!(
            MagOutcome::NoAck.text(),
            "Nessuna risposta della scheda all'avvio entro 5 s (scelta della procedura): \
             calibrazione annullata sulla scheda"
        );
        for o in [
            MagOutcome::Accepted,
            MagOutcome::Cancelled { accept_sent: false },
            MagOutcome::Cancelled { accept_sent: true },
            MagOutcome::Refused(FAILED),
            MagOutcome::Interrupted { accept_sent: false },
        ] {
            assert!(!o.text().is_empty());
        }
    }

    /// Una risposta diversa da ACCEPTED e FAILED all'«Accetta»: su master il
    /// gestore non è stato raggiunto, niente fermato né salvato. La sessione
    /// torna `Reported`, e si può accettare di nuovo (N6).
    #[test]
    fn accept_not_executed_goes_back_to_reported() {
        let t0 = Instant::now();
        let denied = MavResult::MAV_RESULT_DENIED;
        let mut c = accepting(t0);
        assert!(c.on_ack(&ack(ACCEPT, denied), TARGET, t0).is_empty());
        assert_eq!(c.view().phase, MagPhase::Reported);
        let record = c.view().accept.expect("segno");
        assert_eq!(record.state, AcceptState::NotExecuted(denied));
        assert_eq!(
            record.warning().as_deref(),
            Some(
                "La scheda ha risposto MAV_RESULT_DENIED all'«Accetta» senza eseguirlo: niente \
                 fermato né salvato, il rapporto resta e si può accettare di nuovo"
            )
        );
        assert!(c.take_reread().is_empty(), "niente da rileggere");
        assert_eq!(summary(&c.accept(TARGET, BOARD, t0).unwrap()).0, ACCEPT);
        // Dopo l'attesa scaduta: di nuovo `Reported`, con le frequenze della
        // procedura chieste di nuovo.
        let mut c = accepting(t0);
        c.tick(t0 + ACK_WAIT, true);
        let out = c.on_ack(&ack(ACCEPT, MavResult::MAV_RESULT_UNSUPPORTED), TARGET, t0);
        assert_eq!(
            summaries(&out),
            [(INTERVAL, 191.0, 200_000.0), (INTERVAL, 192.0, 1_000_000.0)]
        );
        assert_eq!(c.view().phase, MagPhase::Reported);
        // Dopo un annullamento: niente salvato, annullata e basta.
        let mut c = accepting(t0);
        c.cancel(TARGET);
        let rejected = MavResult::MAV_RESULT_TEMPORARILY_REJECTED;
        c.on_ack(&ack(ACCEPT, rejected), TARGET, t0);
        assert_eq!(
            c.view().phase,
            MagPhase::Finished(MagOutcome::Cancelled { accept_sent: false })
        );
    }

    /// FAILED in ritardo dopo l'attesa scaduta (N8).
    #[test]
    fn late_failed_after_unknown_is_accept_failed() {
        let t0 = Instant::now();
        let mut c = accepting(t0);
        c.tick(t0 + ACK_WAIT, true);
        assert_eq!(
            summaries(&c.on_ack(&ack(ACCEPT, FAILED), TARGET, t0)),
            RESTORE
        );
        assert_eq!(
            c.view().phase,
            MagPhase::Finished(MagOutcome::AcceptFailed { maybe_saved: 1 })
        );
    }

    /// Annulla dopo l'attesa scaduta: il comando parte, la fine resta (N8).
    #[test]
    fn cancel_in_accept_unknown_sends_and_keeps_the_ending() {
        let t0 = Instant::now();
        let mut c = accepting(t0);
        c.tick(t0 + ACK_WAIT, true);
        assert_eq!(
            summaries(&c.cancel(TARGET)),
            [(CANCEL, 1.0, 0.0), RESTORE[0], RESTORE[1]]
        );
        assert_eq!(
            c.view().phase,
            MagPhase::Finished(MagOutcome::AcceptUnknown { maybe_saved: 1 })
        );
    }

    /// Riavvio dopo un annullamento con un «Accetta» in volo (N8).
    #[test]
    fn reboot_after_cancel_with_accept_in_flight_is_interrupted() {
        let t0 = Instant::now();
        let mut c = accepting(t0);
        c.cancel(TARGET);
        c.on_board_restart();
        assert_eq!(
            c.view().phase,
            MagPhase::Finished(MagOutcome::Interrupted { accept_sent: true })
        );
        assert_eq!(c.view().accept.map(|r| r.state), Some(AcceptState::Unknown));
    }

    /// `IN_PROGRESS` all'«Accetta» non chiude niente (N8).
    #[test]
    fn in_progress_accept_ack_is_ignored() {
        let t0 = Instant::now();
        let mut c = accepting(t0);
        let out = c.on_ack(&ack(ACCEPT, MavResult::MAV_RESULT_IN_PROGRESS), TARGET, t0);
        assert!(out.is_empty());
        assert_eq!(c.view().phase, MagPhase::Accepting { since: t0 });
        assert_eq!(
            c.view().accept.map(|r| r.state),
            Some(AcceptState::InFlight)
        );
    }

    /// Un «Accetta» nuovo con uno di prima senza risposta: le bussole del
    /// vecchio restano in `maybe_saved` (N5).
    #[test]
    fn new_accept_keeps_the_compasses_of_an_unanswered_one() {
        let t0 = Instant::now();
        let mut c = accepting(t0);
        c.tick(t0 + ACK_WAIT, true);
        c.clear().unwrap();
        c.start(TARGET, 0b10, t0, wall()).unwrap();
        c.on_ack(&ack(START, ACCEPTED), TARGET, t0);
        c.on_progress(&progress(1, 0b10, 1), t0, wall());
        c.on_report(report(1, MagCalStatus::MAG_CAL_SUCCESS));
        c.accept(TARGET, BOARD, t0).unwrap();
        let record = c.view().accept.expect("segno");
        assert_eq!((record.maybe_saved, record.merged), (0b11, true));
        assert!(record
            .warning()
            .is_some_and(|w| w.contains("0 e 1 (comprese quelle di un «Accetta» di prima")));
    }

    /// Un «Accetta» di prima senza risposta non sparisce se il nuovo riceve
    /// DENIED, TEMPORARILY_REJECTED o UNSUPPORTED: «niente salvato» vale solo
    /// per il nuovo, le bussole del vecchio restano «non si sa» e i parametri
    /// si rileggono (N10).
    #[test]
    fn not_executed_accept_keeps_an_earlier_unanswered_one() {
        for result in [
            MavResult::MAV_RESULT_DENIED,
            MavResult::MAV_RESULT_TEMPORARILY_REJECTED,
            MavResult::MAV_RESULT_UNSUPPORTED,
        ] {
            let t0 = Instant::now();
            let mut c = accepting(t0);
            c.tick(t0 + ACK_WAIT, true);
            c.clear().unwrap();
            assert!(rereads(&mut c).0, "la rilettura del vecchio, già chiesta");
            c.start(TARGET, 0b10, t0, wall()).unwrap();
            c.on_ack(&ack(START, ACCEPTED), TARGET, t0);
            c.on_progress(&progress(1, 0b10, 1), t0, wall());
            c.on_report(report(1, MagCalStatus::MAG_CAL_SUCCESS));
            c.take_reread();
            c.accept(TARGET, BOARD, t0).unwrap();
            c.on_ack(&ack(ACCEPT, result), TARGET, t0);
            assert_eq!(c.view().phase, MagPhase::Reported);
            let record = c.view().accept.expect("segno");
            assert_eq!(record.state, AcceptState::Unknown, "{result:?}");
            assert_eq!((record.maybe_saved, record.merged), (0b01, true));
            assert!(record.unresolved());
            assert!(record
                .warning()
                .is_some_and(|w| w.contains("possono essere state salvate")));
            assert!(rereads(&mut c).0, "i parametri si rileggono");
            // Un «Accetta» ancora possibile, che porta con sé il vecchio.
            c.accept(TARGET, BOARD, t0).unwrap();
            assert_eq!(c.view().accept.map(|r| r.maybe_saved), Some(0b11));
        }
    }

    /// «Collega», «Scollega», UDP caduto: il segno di un «Accetta» senza
    /// risposta resta per la scheda a cui è partito (N1).
    #[test]
    fn link_reset_keeps_an_unanswered_accept_for_its_board() {
        let t0 = Instant::now();
        let other = BoardIdentity { system: 2, ..BOARD };
        for confirmed in [BOARD, other] {
            let mut c = accepting(t0);
            c.on_link_reset();
            let v = c.view();
            assert_eq!((v.phase, v.accept), (MagPhase::Idle, None));
            let earlier = v.earlier_accept.expect("segno tenuto");
            assert_eq!(
                (earlier.state, earlier.board),
                (AcceptState::Unknown, BOARD)
            );
            // Un altro «Scollega» prima della conferma non lo perde.
            c.on_link_reset();
            assert!(c.view().earlier_accept.is_some());
            c.take_reread();
            c.on_board_confirmed(confirmed);
            let v = c.view();
            assert_eq!(v.earlier_accept, None);
            if confirmed == BOARD {
                assert_eq!(v.accept.map(|r| r.state), Some(AcceptState::Unknown));
                assert_eq!(
                    v.phase,
                    MagPhase::Finished(MagOutcome::Interrupted { accept_sent: true })
                );
                assert!(rereads(&mut c).0);
            } else {
                assert_eq!((v.phase, v.accept), (MagPhase::Idle, None));
                assert!(c.take_reread().is_empty());
            }
        }
        // Senza «Accetta» in volo non resta niente.
        let mut c = reported(t0);
        c.on_link_reset();
        assert_eq!(c.view(), MagView::default());
    }

    /// `COMPASS_LEARN` si rilegge alla fine di una sessione che ha mandato
    /// START, non di una riagganciata (N4); `SAVED_PARAMS` ha i
    /// `COMPASS_DEV_ID*` (N2).
    #[test]
    fn learn_is_reread_after_a_session_that_sent_start() {
        let t0 = Instant::now();
        let mut c = running(t0);
        c.cancel(TARGET);
        assert_eq!(rereads(&mut c), (false, true));
        let mut reattached = MagCal::new();
        reattached.on_progress(&progress(0, 1, 1), t0, wall());
        reattached.cancel(TARGET);
        assert!(reattached.take_reread().is_empty());
        for name in ["COMPASS_DEV_ID", "COMPASS_DEV_ID2", "COMPASS_DEV_ID3"] {
            assert!(SAVED_PARAMS.contains(&name), "{name}");
        }
        assert!(!SAVED_PARAMS.iter().any(|p| p.starts_with("COMPASS_PRIO")));
    }

    /// L'elenco di una scheda con la bussola della priorità 0 nell'istanza 2
    /// (`COMPASS_PRIO1_ID` = `COMPASS_DEV_ID3`), e i valori riletti uguali al
    /// rapporto.
    fn listed_and_reread(r: &MagReport) -> (HashMap<String, f32>, BTreeMap<String, f32>) {
        let mut listed: HashMap<String, f32> =
            SAVED_PARAMS.iter().map(|p| (p.to_string(), 0.0)).collect();
        listed.insert("COMPASS_PRIO1_ID".into(), 97_539.0);
        let [ox, oy, oz] = r.ofs;
        let [dx, dy, dz] = r.diag;
        let [fx, fy, fz] = r.offdiag;
        let reread = [
            ("COMPASS_DEV_ID", 12_345.0),
            ("COMPASS_DEV_ID2", 0.0),
            ("COMPASS_DEV_ID3", 97_539.0),
            ("COMPASS_OFS3_X", ox),
            ("COMPASS_OFS3_Y", oy),
            ("COMPASS_OFS3_Z", oz),
            ("COMPASS_DIA3_X", dx),
            ("COMPASS_DIA3_Y", dy),
            ("COMPASS_DIA3_Z", dz),
            ("COMPASS_ODI3_X", fx),
            ("COMPASS_ODI3_Y", fy),
            ("COMPASS_ODI3_Z", fz),
            ("COMPASS_SCALE3", r.scale_factor),
        ]
        .into_iter()
        .map(|(n, v)| (n.to_string(), v))
        .collect();
        (listed, reread)
    }

    fn calibrated() -> MagReport {
        MagReport::from(&MAG_CAL_REPORT_DATA {
            compass_id: 0,
            cal_status: MagCalStatus::MAG_CAL_SUCCESS,
            ofs_x: 62.0,
            ofs_y: -48.0,
            ofs_z: 35.0,
            diag_x: 1.02,
            diag_y: 0.99,
            diag_z: 1.01,
            offdiag_x: 0.01,
            offdiag_y: -0.02,
            offdiag_z: 0.005,
            scale_factor: 1.03,
            ..MAG_CAL_REPORT_DATA::DEFAULT
        })
    }

    /// Il verdetto «salvati» del task 21 (N3): uguale, un valore diverso,
    /// l'istanza 2 dietro la priorità 0, la rilettura che manca.
    #[test]
    fn saved_only_when_reread_matches_report() {
        let r = calibrated();
        let (listed, reread) = listed_and_reread(&r);
        let check = save_check(&r, &listed, &reread);
        assert_eq!(
            check,
            SaveCheck {
                instance: Some(2),
                verdict: SaveVerdict::Saved,
                skipped: Vec::new()
            }
        );
        // Un valore diverso basta, anche con un altro che manca.
        let mut one_off = reread.clone();
        one_off.insert("COMPASS_OFS3_Y".into(), -47.0);
        one_off.remove("COMPASS_SCALE3");
        assert_eq!(
            save_check(&r, &listed, &one_off).verdict,
            SaveVerdict::Differs(vec!["COMPASS_OFS3_Y"])
        );
        // Un valore non ancora riletto: nessun verdetto.
        let mut missing = reread.clone();
        missing.remove("COMPASS_DIA3_Z");
        assert_eq!(
            save_check(&r, &listed, &missing).verdict,
            SaveVerdict::NotReread(vec!["COMPASS_DIA3_Z"])
        );
        // L'istanza si sa solo dai `DEV_ID*` riletti.
        assert_eq!(
            save_check(&r, &listed, &BTreeMap::new()),
            SaveCheck {
                instance: None,
                verdict: SaveVerdict::NotReread(vec![
                    "COMPASS_DEV_ID",
                    "COMPASS_DEV_ID2",
                    "COMPASS_DEV_ID3"
                ]),
                skipped: Vec::new()
            }
        );
        // Nessun `DEV_ID*` uguale al `PRIO1_ID`: l'istanza non si sa.
        let mut moved = reread.clone();
        moved.insert("COMPASS_DEV_ID3".into(), 1.0);
        assert_eq!(
            save_check(&r, &listed, &moved).verdict,
            SaveVerdict::NoInstance
        );
        // Una priorità senza `PRIOn_ID`.
        let second = MagReport {
            compass_id: 1,
            ..r.clone()
        };
        assert_eq!(
            save_check(&second, &listed, &reread).verdict,
            SaveVerdict::NoInstance
        );
    }

    /// Diagonali non compilate: assenti dall'elenco completo, saltate e dette.
    #[test]
    fn diagonals_absent_from_the_firmware_are_skipped() {
        let r = calibrated();
        let (mut listed, mut reread) = listed_and_reread(&r);
        let diagonals = [
            "COMPASS_DIA3_X",
            "COMPASS_DIA3_Y",
            "COMPASS_DIA3_Z",
            "COMPASS_ODI3_X",
            "COMPASS_ODI3_Y",
            "COMPASS_ODI3_Z",
        ];
        for name in diagonals {
            listed.remove(name);
            reread.remove(name);
        }
        let check = save_check(&r, &listed, &reread);
        assert_eq!(check.verdict, SaveVerdict::Saved);
        assert_eq!(check.skipped, diagonals);
    }

    /// Il payload di un MAG_CAL_REPORT come lo scrive il crate, con le
    /// rotazioni che conosce.
    fn typed_payload(r: &MAG_CAL_REPORT_DATA) -> Vec<u8> {
        let mut buf = [0u8; 255];
        let n = r.ser(mavlink::MavlinkVersion::V2, &mut buf);
        buf[..n].to_vec()
    }

    #[test]
    fn raw_report_reads_like_the_typed_one() {
        let data = MAG_CAL_REPORT_DATA {
            fitness: 12.5,
            ofs_x: -80.0,
            ofs_y: 20.0,
            ofs_z: 5.5,
            diag_x: 1.01,
            diag_y: 0.99,
            diag_z: 1.02,
            offdiag_x: 0.01,
            offdiag_y: -0.02,
            offdiag_z: 0.03,
            compass_id: 2,
            cal_mask: 4,
            cal_status: MagCalStatus::MAG_CAL_FAILED_DIAG_SCALING,
            autosaved: 1,
            orientation_confidence: 3.25,
            old_orientation: MavSensorOrientation::MAV_SENSOR_ROTATION_NONE,
            new_orientation: MavSensorOrientation::MAV_SENSOR_ROTATION_YAW_180,
            scale_factor: 1.1,
        };
        let payload = typed_payload(&data);
        assert_eq!(
            decode_mag_cal_report(&payload),
            Some(MagReport::from(&data))
        );
        assert_eq!(MAG_CAL_REPORT_DATA::ENCODED_LEN, REPORT_LEN);
        assert_eq!(<MavMessage as Message>::extra_crc(192), 36);
    }

    #[test]
    fn longer_payload_is_read_by_its_prefix() {
        let mut payload: Vec<u8> = (1..=54).collect();
        payload[42] = 4;
        let short = decode_mag_cal_report(&payload).expect("rapporto");
        payload.extend([0xAA; 6]);
        assert_eq!(payload.len(), 60);
        assert_eq!(decode_mag_cal_report(&payload), Some(short.clone()));
        assert_eq!(short.compass_id, 41);
        assert_eq!((short.old_orientation, short.new_orientation), (49, 50));
    }

    #[test]
    fn truncated_payload_is_padded_and_unknown_status_is_dropped() {
        let mut payload = vec![0u8; 54];
        payload[42] = 4;
        payload[49] = 42;
        let full = decode_mag_cal_report(&payload).expect("rapporto");
        assert_eq!(full.new_orientation, 42);
        assert_eq!(decode_mag_cal_report(&payload[..50]), Some(full));
        payload[42] = 11;
        assert_eq!(decode_mag_cal_report(&payload), None);
    }

    /// I valori del rapporto accanto ai nomi che `save_check` confronta, per
    /// istanza, e la rotazione dell'istanza: la pagina li mostra con quelli
    /// riletti.
    #[test]
    fn compared_values_follow_the_instance() {
        let r = calibrated();
        let second = compared_values(&r, 1);
        assert_eq!(second.len(), 10);
        assert_eq!(second[0], ("COMPASS_OFS2_X", 62.0));
        assert_eq!(second[5], ("COMPASS_DIA2_Z", 1.01));
        assert_eq!(second[9], ("COMPASS_SCALE2", 1.03));
        assert_eq!(compared_values(&r, 0)[1], ("COMPASS_OFS_Y", -48.0));
        assert!(compared_values(&r, 3).is_empty());
        assert_eq!(orient_param(2), Some("COMPASS_ORIENT3"));
        assert_eq!(orient_param(3), None);
    }

    /// La scheda si arma con un rapporto che aspetta: CANCEL di tutti i
    /// calibratori (maschera 0) e le frequenze della scheda, e la fine dice
    /// perché. In ogni altra fase niente parte e niente cambia.
    #[test]
    fn arming_discards_a_waiting_report() {
        let t0 = Instant::now();
        let mut c = reported(t0);
        let out = c.on_armed(TARGET);
        assert_eq!(
            summaries(&out),
            [(CANCEL, 0.0, 0.0), RESTORE[0], RESTORE[1]]
        );
        assert_eq!(c.view().phase, MagPhase::Finished(MagOutcome::Armed));
        assert_eq!(c.busy(), None);
        assert!(
            MagOutcome::Armed.text().starts_with(REPORT_DISCARDED_ARMED),
            "{}",
            MagOutcome::Armed.text()
        );
        assert!(c.on_armed(TARGET).is_empty());
        for mut other in [MagCal::new(), running(t0), accepting(t0)] {
            let before = other.view().phase;
            assert!(other.on_armed(TARGET).is_empty());
            assert_eq!(other.view().phase, before);
        }
    }
}
