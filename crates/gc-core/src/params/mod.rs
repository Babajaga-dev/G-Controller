//! Parametri della scheda: scaricamento completo, recupero dei mancanti e stato
//! coerente quando il collegamento si perde. `ParamStore` è una macchina a stati
//! pura: restituisce i messaggi da mandare, non fa I/O. Anche la scrittura di un
//! parametro passa da qui: invio, rilettura e ritentativi.

pub mod file;
pub mod meta;

use std::collections::{BTreeMap, VecDeque};
use std::fmt;
use std::time::{Duration, Instant};

use mavlink::dialects::ardupilotmega::{
    MavMessage, MavParamError, MavParamType, PARAM_ERROR_DATA, PARAM_REQUEST_LIST_DATA,
    PARAM_REQUEST_READ_DATA, PARAM_SET_DATA, PARAM_VALUE_DATA,
};
use mavlink::types::CharArray;

use crate::calib::MAG_REPORT_WAITS;
use crate::text::it_num;

/// Silenzio (nessun valore arrivato e nessuna richiesta partita) oltre il quale
/// si chiedono gli indici mancanti.
const SILENCE: Duration = Duration::from_millis(1500);
/// Giri di richiesta dei mancanti prima di arrendersi.
const MAX_ROUNDS: u8 = 3;
/// Richieste per indice al massimo in un `poll`, cioè in un giro del worker
/// (50 ms).
const READS_PER_POLL: usize = 20;
/// Il primo indice che PARAM_REQUEST_READ non può portare (il suo `param_index`
/// è un i16).
const FIRST_UNREQUESTABLE: usize = 32_768;
/// `param_index` di un valore fuori elenco (dopo una scrittura).
const OUT_OF_LIST: u16 = u16::MAX;
/// Attesa della rilettura prima di rimandare `PARAM_SET`.
pub(crate) const WRITE_WAIT: Duration = Duration::from_secs(1);
/// Invii totali di una scrittura: il primo e 3 ritentativi.
pub(crate) const MAX_SENDS: u8 = 4;
/// Oltre questa età l'ultimo heartbeat non basta per scrivere: lo stato di armato è vecchio.
const HEARTBEAT_FRESH: Duration = Duration::from_millis(1500);

/// Perché una scrittura non parte.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WriteError {
    Armed,
    UnknownParam,
    AlreadyPending,
    /// Il valore non è finito (NaN, ±inf), o non è intero per un parametro
    /// intero.
    InvalidValue,
    /// Nessuna scheda collegata da cui scrivere.
    NotConnected,
    /// L'ultimo heartbeat della scheda è troppo vecchio per sapere se è armata.
    NoFreshHeartbeat,
    /// Lo scaricamento dei parametri è in corso: un valore dell'elenco ancora in
    /// arrivo può essere di prima della scrittura e coprirne l'esito.
    Busy,
    /// AUTOPILOT_VERSION non ha ancora detto chi è la scheda: al primo
    /// collegamento, prima della prima risposta, e ogni volta che la scheda
    /// torna (dopo una perdita, un riavvio, una riapertura o un buco di
    /// heartbeat), finché la risposta nuova non dice se è la stessa. Le
    /// modifiche fatte per una scheda non si scrivono su un'altra. Lo decide
    /// il collegamento (`link`), che sa chi è la scheda.
    BoardUnconfirmed,
    /// È in corso una calibrazione degli accelerometri, del livello, dei
    /// giroscopi o della bussola: niente può cambiare `INS_*`, `AHRS_*` o
    /// `COMPASS_*` sotto di lei.
    CalibrationRunning,
    /// Un rapporto della bussola aspetta «Accetta» o «Scarta»: l'«Accetta»
    /// scrive `COMPASS_*`, e nessuna calibrazione è in corso che finisca da
    /// sola (`Flow::MagReport`).
    CompassReportWaiting,
}

impl fmt::Display for WriteError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            WriteError::Armed => "Il drone è armato: disarma prima di scrivere",
            WriteError::UnknownParam => "Parametro sconosciuto: non è nell'elenco della scheda",
            WriteError::AlreadyPending => "Una scrittura di questo parametro è già in corso",
            WriteError::InvalidValue => {
                "Valore non valido: deve essere un numero, intero per un parametro intero"
            }
            WriteError::NotConnected => "Scheda non collegata: impossibile scrivere",
            WriteError::NoFreshHeartbeat => "Nessun heartbeat recente dalla scheda: non scrivo",
            WriteError::Busy => "Lettura dei parametri in corso: riprova tra poco",
            WriteError::BoardUnconfirmed => "Identità della scheda non ancora confermata",
            WriteError::CalibrationRunning => {
                "Calibrazione in corso: i parametri si scrivono quando è finita"
            }
            WriteError::CompassReportWaiting => {
                return write!(f, "{MAG_REPORT_WAITS}, poi scrivi");
            }
        })
    }
}

impl std::error::Error for WriteError {}

/// Come finisce una scrittura che è partita.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum WriteOutcome {
    /// La scheda ha riletto il valore voluto.
    Confirmed(f32),
    /// La scheda ha tenuto un valore diverso (per esempio l'ha limitato).
    Mismatch { wanted: f32, got: f32 },
    /// Nessuna risposta dopo l'ultimo invio.
    Timeout,
    /// Il drone si è armato con la scrittura in volo: già inviata, non più
    /// ripetuta, e la rilettura non è arrivata. Può essere stato applicato.
    Interrupted,
    /// È partita una calibrazione con la scrittura in volo: già inviata, non
    /// più ripetuta, e la rilettura non è arrivata. Può essere stato
    /// applicato.
    CalibrationInterrupted,
    /// La prima rilettura arrivata dopo `Timeout`, `Interrupted` o
    /// `CalibrationInterrupted`, qualunque sia il valore (uguale al vecchio
    /// vuol dire "non applicato"); le copie dopo no.
    /// Se intanto è partita un'altra scrittura dello stesso nome, la rilettura
    /// è di quella chiusa solo se ne ha il valore.
    LateReadback(f32),
    /// Un valore che può essere la copia in ritardo di una risposta di prima
    /// della scheda: la risposta a una scrittura superata da una più nuova, o
    /// un valore dell'elenco arrivato fuori da uno scaricamento e diverso da
    /// quello in elenco. Il valore della scheda non è noto finché uno
    /// scaricamento non rilegge il nome.
    Uncertain(f32),
    /// La scheda ha rifiutato la scrittura con PARAM_ERROR, e `error` dice
    /// perché. Su master (4.8.0-dev, `GCS_Param.cpp` `handle_param_set`) a un
    /// parametro di sola lettura seguono il PARAM_ERROR `PERMISSION_DENIED` e
    /// un PARAM_VALUE con il valore che resta; a un NaN o infinito il
    /// PARAM_ERROR `VALUE_OUT_OF_RANGE` e il valore che resta; a un nome
    /// ignoto il solo `DOES_NOT_EXIST`. `kept` è il valore che la scheda ha
    /// mandato dopo l'errore, `None` se non è arrivato.
    Refused {
        error: MavParamError,
        kept: Option<f32>,
    },
}

/// L'esito di una scrittura chiusa (`ParamStore::take_outcomes`).
#[derive(Debug, Clone, PartialEq)]
pub struct Closed {
    pub name: String,
    pub outcome: WriteOutcome,
    /// Il valore dell'esito (`Confirmed` o `LateReadback`) può essere la copia
    /// in ritardo di una risposta di prima superata: non dice che la scheda ha
    /// il valore nuovo. Vale anche quando il nome era già incerto e quindi
    /// nessun `Uncertain` nuovo lo segue.
    pub doubted: bool,
}

/// Il motivo di un PARAM_ERROR, per l'utente.
pub fn param_error_text(error: MavParamError) -> &'static str {
    match error {
        MavParamError::MAV_PARAM_ERROR_NO_ERROR => "errore non specificato",
        MavParamError::MAV_PARAM_ERROR_DOES_NOT_EXIST => "il parametro non esiste sulla scheda",
        MavParamError::MAV_PARAM_ERROR_VALUE_OUT_OF_RANGE => {
            "valore fuori dall'intervallo accettato"
        }
        MavParamError::MAV_PARAM_ERROR_PERMISSION_DENIED => "scrittura non permessa",
        MavParamError::MAV_PARAM_ERROR_COMPONENT_NOT_FOUND => "componente sconosciuto",
        MavParamError::MAV_PARAM_ERROR_READ_ONLY => "parametro di sola lettura",
        MavParamError::MAV_PARAM_ERROR_TYPE_UNSUPPORTED => "tipo del parametro non supportato",
        MavParamError::MAV_PARAM_ERROR_TYPE_MISMATCH => {
            "tipo del parametro diverso da quello atteso"
        }
        MavParamError::MAV_PARAM_ERROR_READ_FAIL => "lettura del parametro fallita",
    }
}

impl fmt::Display for WriteOutcome {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            WriteOutcome::Confirmed(v) => write!(f, "Confermato dalla scheda: {}", it_num(*v)),
            WriteOutcome::Mismatch { wanted, got } => write!(
                f,
                "La scheda ha tenuto {} invece di {}",
                it_num(*got),
                it_num(*wanted)
            ),
            WriteOutcome::Timeout => f.write_str("Nessuna risposta dalla scheda"),
            WriteOutcome::Interrupted => {
                f.write_str("Interrotta: il drone si è armato, esito non confermato")
            }
            WriteOutcome::CalibrationInterrupted => {
                f.write_str("Interrotta: è in corso una calibrazione, esito non confermato")
            }
            WriteOutcome::LateReadback(v) => {
                write!(f, "Valore riletto in ritardo: {}", it_num(*v))
            }
            WriteOutcome::Uncertain(v) => write!(
                f,
                "Valore incerto: {} può essere una copia in ritardo di una risposta precedente \
                 della scheda",
                it_num(*v)
            ),
            WriteOutcome::Refused { error, kept } => {
                write!(f, "Rifiutato dalla scheda: {}", param_error_text(*error))?;
                match kept {
                    Some(v) => write!(f, "; la scheda tiene {}", it_num(*v)),
                    None => f.write_str("; valore della scheda non riletto"),
                }
            }
        }
    }
}

/// Il tipo è a virgola mobile (REAL32 o REAL64); gli altri sono interi.
fn is_float(kind: MavParamType) -> bool {
    matches!(
        kind,
        MavParamType::MAV_PARAM_TYPE_REAL32 | MavParamType::MAV_PARAM_TYPE_REAL64
    )
}

/// Il valore riletto è quello voluto? Float: lo stesso f32, esatto, perché la
/// scheda (ArduPilot) rimanda il f32 che ha salvato. Un valore scritto come testo
/// si converte in f32 una volta sola e si confronta quel f32. L'uguaglianza è
/// quella dei numeri f32: stessi bit, salvo che +0 e −0 sono lo stesso numero, e
/// un NaN non è uguale a niente, nemmeno a un altro NaN. Tipi interi: il valore
/// riletto è `wanted` arrotondato.
pub fn same_value(wanted: f32, got: f32, kind: MavParamType) -> bool {
    if is_float(kind) {
        got == wanted
    } else {
        got == wanted.round()
    }
}

/// Un valore che la scheda può avere diverso da quello in elenco: una
/// scrittura chiusa senza rilettura (`Timeout`, `Interrupted` o
/// `CalibrationInterrupted`), o una copia in ritardo di una risposta di prima (`ParamStore::doubt`): la risposta a
/// una scrittura superata da una più nuova, o un valore dell'elenco diverso da
/// quello in elenco arrivato fuori da uno scaricamento.
#[derive(Debug, Clone, Copy)]
struct Late {
    /// Il valore voluto dalla scrittura. `None`: rimesso in dubbio da una
    /// copia in ritardo (`ParamStore::doubt`), e solo uno scaricamento
    /// cominciato dopo lo rende noto.
    wanted: Option<f32>,
    kind: MavParamType,
    /// Lo scaricamento in corso, o l'ultimo, quando è entrato (vedi
    /// `ParamStore::downloads`).
    download: u32,
}

/// Le risposte che possono ancora arrivare per un nome da scritture di prima
/// (vedi `ParamStore::earlier`).
#[derive(Debug, Clone)]
struct Earlier {
    kind: MavParamType,
    /// I valori, ognuno con `true` se dopo di lui G-Controller ha mandato o
    /// visto un valore diverso: da allora una sua copia non dice il valore di
    /// adesso.
    values: Vec<(f32, bool)>,
    /// Lo scaricamento in corso, o l'ultimo, quando è entrato l'ultimo valore.
    download: u32,
}

impl Earlier {
    /// `Some(superato)` se `got` è uno dei valori.
    fn matches(&self, got: f32) -> Option<bool> {
        self.values
            .iter()
            .find(|(v, _)| same_value(*v, got, self.kind))
            .map(|(_, superseded)| *superseded)
    }
}

#[derive(Debug, Clone)]
struct PendingWrite {
    wanted: f32,
    kind: MavParamType,
    sent_at: Instant,
    sends: u8,
    /// Il drone si è armato o è in corso una calibrazione: niente reinvii,
    /// si aspetta solo la rilettura; senza, la scrittura chiude con questo
    /// esito. Vale il primo motivo.
    frozen: Option<WriteOutcome>,
    /// La prima copia di una risposta di prima (vedi `ParamStore::earlier`)
    /// arrivata durante questa scrittura è già nel registro: le altre no.
    earlier_logged: bool,
    /// La scheda ha rifiutato la scrittura (PARAM_ERROR), a quest'ora: niente
    /// reinvii, si aspetta `WRITE_WAIT` il valore che resta e poi si chiude
    /// con `Refused`.
    refused: Option<(MavParamError, Instant)>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Param {
    pub name: String,
    pub value: f32,
    pub kind: MavParamType,
    pub index: u16,
}

/// Lo stato dello scaricamento. Uno scaricamento finito con indici mai arrivati è
/// `Incomplete`, una variante a sé e non `Complete` con un conteggio a parte: chi
/// controlla `== Download::Complete` (caricare o confrontare un file, i controlli
/// della Panoramica) lo tratta da non completo senza doverlo sapere, e ogni
/// `match` sullo stato non compila finché non lo considera.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub enum Download {
    /// Mai avviato.
    #[default]
    Idle,
    Running {
        received: usize,
        total: usize,
    },
    /// Arrivati tutti i `total` valori dell'elenco.
    Complete,
    /// Finito dopo 3 giri di recupero con indici mai arrivati: `received` di
    /// `total`; i mancanti sono in `ParamStore::missing`. `total` 0: la scheda
    /// non ha mandato nessun valore, e quanti siano non si sa.
    Incomplete {
        received: usize,
        total: usize,
    },
    /// I valori restano, ma la scheda può essere cambiata (collegamento perso).
    Stale,
}

#[derive(Debug, Clone, Default)]
pub struct ParamStore {
    target: Option<(u8, u8)>,
    state: Download,
    /// Ordinati per nome.
    params: BTreeMap<String, Param>,
    /// Quali indici sono arrivati in questo scaricamento.
    seen: Vec<bool>,
    received: usize,
    /// Il prossimo valore dell'elenco apre uno scaricamento nuovo: si butta il vecchio.
    fresh: bool,
    last_activity: Option<Instant>,
    rounds: u8,
    /// Gli indici mancanti del giro di recupero in corso ancora da chiedere,
    /// `READS_PER_POLL` per `poll`.
    to_request: VecDeque<i16>,
    /// Scritture inviate e non ancora riscontrate, per nome.
    writes: BTreeMap<String, PendingWrite>,
    /// Ultimo heartbeat del bersaglio.
    heartbeat: Option<Instant>,
    /// I nomi il cui valore della scheda non è noto (`unsettled`). Una
    /// scrittura chiusa senza rilettura: se la rilettura arriva dopo, si
    /// registra, e finché non arriva (una copia della risposta a una scrittura
    /// di prima non conta) o uno scaricamento cominciato dopo la chiusura non
    /// rilegge il nome, il valore non è noto. Un dubbio (`doubt`) per una copia
    /// in ritardo, di una risposta a una scrittura o di un valore dell'elenco
    /// fuori da uno scaricamento: lo toglie solo uno scaricamento cominciato
    /// dopo.
    late: BTreeMap<String, Late>,
    /// Per nome, le risposte che possono ancora arrivare da scritture di prima:
    /// il valore voluto da quelle chiuse senza rilettura, e il valore riletto
    /// di ogni risposta che ha chiuso una scrittura (anche con un solo invio:
    /// la scheda o la rete possono mandarne una copia). Restano finché uno
    /// scaricamento cominciato dopo l'ultima non rilegge il nome. Una rilettura
    /// uguale a uno di questi valori, diversa da quello voluto, non chiude la
    /// scrittura aperta; se il valore è stato superato, non conferma niente e
    /// rende il valore incerto (`Late` senza `wanted`). I costi noti, accettati
    /// come la scelta più sicura, si tolgono con uno scaricamento ("Rileggi i
    /// parametri"):
    /// - a ogni ritorno a un valore già scritto dall'ultimo scaricamento (A,
    ///   poi B, poi di nuovo A) la risposta ad A dà `Confirmed` e insieme
    ///   `Uncertain`: non si distingue da una copia della prima;
    /// - una scrittura che la scheda rifiuta **senza** PARAM_ERROR,
    ///   rispondendo con un valore già confermato prima, scade invece di dare
    ///   `Mismatch`: registra "Valore riletto in ritardo: X" e poi, dopo 4 s,
    ///   "Nessuna risposta dalla scheda". Con il PARAM_ERROR che master manda
    ///   prima del valore (sola lettura, NaN) l'esito è `Refused` con il
    ///   valore che resta (vedi `on_param_error`).
    earlier: BTreeMap<String, Earlier>,
    /// Quanti scaricamenti sono cominciati: il numero di quello in corso, o
    /// dell'ultimo.
    downloads: u32,
    outcomes: Vec<Closed>,
}

impl ParamStore {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn set_target(&mut self, t: (u8, u8)) {
        self.target = Some(t);
    }

    /// Ricomincia da capo: manda `PARAM_REQUEST_LIST`. Senza bersaglio non fa niente.
    pub fn start_download(&mut self, now: Instant) -> Vec<MavMessage> {
        let Some((target_system, target_component)) = self.target else {
            return Vec::new();
        };
        self.seen.clear();
        self.received = 0;
        self.rounds = 0;
        self.to_request.clear();
        self.fresh = true;
        self.downloads = self.downloads.wrapping_add(1);
        self.last_activity = Some(now);
        self.state = Download::Running {
            received: 0,
            total: 0,
        };
        vec![MavMessage::PARAM_REQUEST_LIST(PARAM_REQUEST_LIST_DATA {
            target_system,
            target_component,
        })]
    }

    /// Comincia a scrivere `name`: restituisce il `PARAM_SET` da mandare.
    /// Con il drone armato non scrive mai, e nemmeno durante lo scaricamento
    /// (`Busy`). Con lo scaricamento `Incomplete` si scrive un parametro letto in
    /// questo scaricamento (valore noto, la rilettura conferma); uno mai letto
    /// non è nell'elenco e dà `UnknownParam` (uno scaricamento che non ha
    /// ricevuto niente svuota l'elenco). L'esito arriva da `take_outcomes`.
    pub fn begin_write(
        &mut self,
        name: &str,
        value: f32,
        armed: bool,
        now: Instant,
    ) -> Result<MavMessage, WriteError> {
        if armed {
            return Err(WriteError::Armed);
        }
        if !value.is_finite() {
            return Err(WriteError::InvalidValue);
        }
        let Some((target_system, target_component)) = self.target else {
            return Err(WriteError::NotConnected);
        };
        if !self.heartbeat_fresh(now) {
            return Err(WriteError::NoFreshHeartbeat);
        }
        if matches!(self.state, Download::Running { .. }) {
            return Err(WriteError::Busy);
        }
        let Some(p) = self.params.get(name) else {
            return Err(WriteError::UnknownParam);
        };
        // ArduPilot tronca un valore non intero scritto in un parametro intero:
        // non si scrive invece di arrotondare in silenzio.
        if !is_float(p.kind) && value.fract() != 0.0 {
            return Err(WriteError::InvalidValue);
        }
        if self.writes.contains_key(name) {
            return Err(WriteError::AlreadyPending);
        }
        let msg = param_set(target_system, target_component, name, value, p.kind);
        let kind = p.kind;
        self.late.remove(name);
        self.supersede(name, value);
        self.writes.insert(
            name.to_string(),
            PendingWrite {
                wanted: value,
                kind,
                sent_at: now,
                sends: 1,
                frozen: None,
                earlier_logged: false,
                refused: None,
            },
        );
        Ok(msg)
    }

    /// Gli esiti delle scritture chiuse dall'ultima chiamata.
    pub fn take_outcomes(&mut self) -> Vec<Closed> {
        std::mem::take(&mut self.outcomes)
    }

    /// I nomi delle scritture in attesa di rilettura.
    pub fn pending(&self) -> impl Iterator<Item = &str> {
        self.writes.keys().map(String::as_str)
    }

    /// Da chiamare a ogni heartbeat del bersaglio, con lo stato di armato che
    /// porta. Registra la freschezza; se la scheda è armata, le scritture già
    /// inviate non si ripetono più ma aspettano ancora la rilettura (poi
    /// `Interrupted`).
    pub fn on_heartbeat(&mut self, now: Instant, armed: bool) {
        self.heartbeat = Some(now);
        if armed {
            self.freeze(WriteOutcome::Interrupted);
        }
    }

    /// È in corso una calibrazione: le scritture aperte non si ripetono più,
    /// aspettano ancora 1 s la rilettura e poi chiudono con
    /// `CalibrationInterrupted`.
    pub fn freeze_for_calibration(&mut self) {
        self.freeze(WriteOutcome::CalibrationInterrupted);
    }

    fn freeze(&mut self, outcome: WriteOutcome) {
        for w in self.writes.values_mut() {
            w.frozen.get_or_insert(outcome);
        }
    }

    fn heartbeat_fresh(&self, now: Instant) -> bool {
        self.heartbeat
            .is_some_and(|t| now.saturating_duration_since(t) <= HEARTBEAT_FRESH)
    }

    pub fn on_param_value(&mut self, v: &PARAM_VALUE_DATA, now: Instant) {
        // Nome non UTF-8: il messaggio è rovinato, si scarta.
        let Ok(name) = v.param_id.to_str() else {
            return;
        };
        if name.is_empty() {
            return;
        }
        if v.param_index == OUT_OF_LIST {
            // Dopo una scrittura la scheda (ArduPilot) manda il valore con
            // l'indice 65535: è la rilettura. Si aggiorna per nome, senza
            // toccare il conteggio.
            if self.on_readback(name, v.param_value) {
                if let Some(p) = self.params.get_mut(name) {
                    p.value = v.param_value;
                    p.kind = v.param_type;
                }
            }
            return;
        }
        let running = matches!(self.state, Download::Running { .. });
        let total = usize::from(v.param_count);
        let index = usize::from(v.param_index);
        let incomplete = matches!(self.state, Download::Incomplete { .. });
        if incomplete && self.seen.is_empty() && index < total {
            // Chiuso senza aver ricevuto niente (il negozio è già vuoto): il
            // primo valore dell'elenco porta il conteggio, e lo scaricamento
            // può ancora arrivare a `Complete`.
            self.seen = vec![false; total];
            self.received = 0;
        }
        // Un valore arrivato dopo la chiusura incompleta, dello stesso elenco
        // (stesso conteggio): è uno dei mancanti, e si conta.
        let late = incomplete && total == self.seen.len() && index < total;
        if running {
            if self.fresh {
                self.params.clear();
                self.fresh = false;
            }
            if self.seen.len() != total {
                self.seen = vec![false; total];
                self.received = 0;
            }
            if index >= total {
                // Il valore si scarta, ma lo stato segue il conteggio.
                self.state = Download::Running {
                    received: self.received,
                    total,
                };
                return;
            }
            self.last_activity = Some(now);
        } else if let Some(p) = self.params.get(name) {
            // Fuori da uno scaricamento la scheda non manda l'elenco: un valore
            // diverso da quello in elenco può essere la copia in ritardo di
            // uno scaricamento di prima, e non lo sostituisce.
            if !same_value(p.value, v.param_value, p.kind) {
                let kind = p.kind;
                self.doubt(name, v.param_value, kind);
            }
            return;
        }
        self.params.insert(
            name.to_string(),
            Param {
                name: name.to_string(),
                value: v.param_value,
                kind: v.param_type,
                index: v.param_index,
            },
        );
        if running {
            // Riletto da uno scaricamento cominciato dopo la chiusura della
            // scrittura: il valore della scheda è questo.
            if self
                .late
                .get(name)
                .is_some_and(|l| l.download != self.downloads)
            {
                self.late.remove(name);
            }
            if self
                .earlier
                .get(name)
                .is_some_and(|e| e.download != self.downloads)
            {
                self.earlier.remove(name);
            }
            // Uno scaricamento già in corso quando è entrata una risposta di
            // prima: un suo valore uguale a una risposta superata può essere
            // stato mandato prima del cambio.
            let superseded = self
                .earlier
                .get(name)
                .and_then(|e| e.matches(v.param_value));
            if let (Some(true), Some(e)) = (superseded, self.earlier.get(name)) {
                let kind = e.kind;
                self.doubt(name, v.param_value, kind);
            }
        }
        if running || late {
            if !self.seen[index] {
                self.seen[index] = true;
                self.received += 1;
            }
            self.state = if self.received >= total {
                self.to_request.clear();
                Download::Complete
            } else if running {
                Download::Running {
                    received: self.received,
                    total,
                }
            } else {
                Download::Incomplete {
                    received: self.received,
                    total,
                }
            };
        }
    }

    /// Un PARAM_ERROR della scheda, già controllato come diretto a
    /// G-Controller. Per nome (indice −1) e con una scrittura aperta di quel
    /// nome, la scrittura è rifiutata: non si rimanda più, e il PARAM_VALUE
    /// che segue (o, senza, `WRITE_WAIT` dopo) la chiude con `Refused`.
    /// `true` se ha segnato una scrittura; un errore per indice o per un nome
    /// senza scrittura aperta non tocca le scritture.
    pub fn on_param_error(&mut self, e: &PARAM_ERROR_DATA, now: Instant) -> bool {
        let Ok(name) = e.param_id.to_str() else {
            return false;
        };
        match self.writes.get_mut(name) {
            Some(w) if e.param_index < 0 => {
                w.refused.get_or_insert((e.error, now));
                true
            }
            _ => false,
        }
    }

    /// La rilettura di `name` (indice 65535): `true` se il suo valore va
    /// nell'elenco.
    /// - Con una scrittura aperta: il valore voluto la chiude (`Confirmed`),
    ///   ma se è anche una risposta di prima superata il valore resta incerto
    ///   e l'esito ha `Closed::doubted`;
    ///   una copia di una risposta di prima, diversa dal voluto, la lascia
    ///   aperta (si registra la prima); un altro valore la chiude
    ///   (`Mismatch`: la scheda tiene quello).
    /// - Con una scrittura chiusa senza rilettura: la sua risposta, o un valore
    ///   che non è una copia di prima, la rende nota (`LateReadback`; con
    ///   `Closed::doubted` se è il valore voluto ma anche una risposta di prima
    ///   superata). Un valore incerto per una copia in ritardo (di una
    ///   risposta o di un valore dell'elenco, vedi `doubt`) lo rende noto solo
    ///   uno scaricamento.
    /// - Altrimenti: una copia di una risposta superata, diversa dal valore in
    ///   elenco, rende il valore incerto (`Uncertain`); il resto è un cambio
    ///   della scheda e vale.
    fn on_readback(&mut self, name: &str, got: f32) -> bool {
        let copy = self.earlier.get(name).and_then(|e| e.matches(got));
        if let Some((error, _)) = self.writes.get(name).and_then(|w| w.refused) {
            // Il valore che la scheda manda dopo il rifiuto: è il suo, anche
            // se uguale a una risposta di prima.
            self.writes.remove(name);
            self.close(
                name.to_string(),
                WriteOutcome::Refused {
                    error,
                    kept: Some(got),
                },
            );
            self.supersede(name, got);
            return true;
        }
        if let Some(w) = self.writes.get_mut(name) {
            let confirmed = same_value(w.wanted, got, w.kind);
            if !confirmed && copy.is_some() {
                if !std::mem::replace(&mut w.earlier_logged, true) {
                    self.close(name.to_string(), WriteOutcome::LateReadback(got));
                }
                return false;
            }
            let (wanted, kind) = (w.wanted, w.kind);
            self.writes.remove(name);
            let outcome = if confirmed {
                WriteOutcome::Confirmed(got)
            } else {
                WriteOutcome::Mismatch { wanted, got }
            };
            let doubted = confirmed && copy == Some(true);
            self.close_doubted(name.to_string(), outcome, doubted);
            if doubted {
                self.doubt(name, got, kind);
            } else {
                self.supersede(name, got);
            }
            // Una copia di questa risposta, o le risposte agli altri invii,
            // possono ancora arrivare.
            self.remember(name, got, kind);
            return true;
        }
        if let Some(l) = self.late.get(name).copied() {
            match l.wanted {
                None => return false,
                // Uguale anche a una risposta di prima superata: può essere
                // una sua copia, e non dice che questa è arrivata.
                Some(v) if same_value(v, got, l.kind) && copy == Some(true) => {
                    self.close_doubted(name.to_string(), WriteOutcome::LateReadback(got), true);
                    self.doubt(name, got, l.kind);
                    return false;
                }
                Some(v) if same_value(v, got, l.kind) => {}
                Some(_) if copy.is_some() => return false,
                Some(_) => {}
            }
            self.late.remove(name);
            self.close(name.to_string(), WriteOutcome::LateReadback(got));
            self.supersede(name, got);
            self.remember(name, got, l.kind);
            return true;
        }
        let believed = self
            .params
            .get(name)
            .is_some_and(|p| same_value(p.value, got, p.kind));
        if copy == Some(true) && !believed {
            if let Some(kind) = self.earlier.get(name).map(|e| e.kind) {
                self.doubt(name, got, kind);
            }
            return false;
        }
        self.supersede(name, got);
        true
    }

    /// Il valore di `name` è incerto per la risposta `got`, che può essere una
    /// copia in ritardo di una risposta di prima: lo rende noto solo uno
    /// scaricamento cominciato dopo. Un valore già incerto non si registra di
    /// nuovo (le copie uguali di uno scaricamento).
    fn doubt(&mut self, name: &str, got: f32, kind: MavParamType) {
        let late = Late {
            wanted: None,
            kind,
            download: self.downloads,
        };
        let already = self
            .late
            .insert(name.to_string(), late)
            .is_some_and(|l| l.wanted.is_none());
        if !already {
            self.close(name.to_string(), WriteOutcome::Uncertain(got));
        }
    }

    /// Registra un esito senza dubbio.
    fn close(&mut self, name: String, outcome: WriteOutcome) {
        self.close_doubted(name, outcome, false);
    }

    /// Registra l'esito di una scrittura chiusa, con il segno del dubbio (vedi
    /// `Closed::doubted`).
    fn close_doubted(&mut self, name: String, outcome: WriteOutcome, doubted: bool) {
        self.outcomes.push(Closed {
            name,
            outcome,
            doubted,
        });
    }

    /// Una risposta con `v` può ancora arrivare per `name` (vedi `earlier`).
    fn remember(&mut self, name: &str, v: f32, kind: MavParamType) {
        let download = self.downloads;
        let e = self.earlier.entry(name.to_string()).or_insert(Earlier {
            kind,
            values: Vec::new(),
            download,
        });
        e.download = download;
        if e.matches(v).is_none() {
            e.values.push((v, false));
        }
    }

    /// G-Controller ha mandato o visto `v` per `name`: le risposte di prima con
    /// un altro valore sono superate.
    fn supersede(&mut self, name: &str, v: f32) {
        if let Some(e) = self.earlier.get_mut(name) {
            let kind = e.kind;
            for (value, superseded) in &mut e.values {
                if !same_value(*value, v, kind) {
                    *superseded = true;
                }
            }
        }
    }

    /// Da chiamare a ogni giro del worker (50 ms). Le scritture senza rilettura
    /// si rimandano o si chiudono (vedi `poll_writes`). Lo scaricamento: dopo
    /// 1,5 s di silenzio si chiedono gli indici mancanti, al più 20 per giro;
    /// dopo 3 giri si chiude con quello che c'è: `Complete` se c'è tutto,
    /// altrimenti `Incomplete`.
    pub fn poll(&mut self, now: Instant) -> Vec<MavMessage> {
        let mut out = self.poll_writes(now);
        out.extend(self.poll_download(now));
        out
    }

    /// Quanti indici dell'ultimo scaricamento non sono mai arrivati, richiedibili
    /// o no (`unrequestable` ne è una parte). `Some(0)` quando è `Complete`;
    /// `None` quando non si sa: nessuno scaricamento, o la scheda non ha ancora
    /// mandato quanti sono. Durante lo scaricamento conta quelli ancora attesi;
    /// con `Stale` resta quello dell'ultimo scaricamento.
    pub fn missing(&self) -> Option<usize> {
        (!self.seen.is_empty()).then(|| self.seen.len() - self.received)
    }

    /// Quanti dei mancanti (`missing`) non si possono chiedere alla scheda: il
    /// loro indice supera 32767, e PARAM_REQUEST_READ lo porta in un i16. Di un
    /// parametro mai arrivato si sa solo l'indice, non il nome: per questo è un
    /// numero. Si conta ogni volta da quello che è arrivato: scende quando la
    /// scheda li manda da sé, è 0 con `Complete` e a ogni nuovo scaricamento; la
    /// pagina Parametri lo mostra quando è sopra 0.
    pub fn unrequestable(&self) -> usize {
        self.seen
            .iter()
            .skip(FIRST_UNREQUESTABLE)
            .filter(|seen| !**seen)
            .count()
    }

    /// Dopo 1 s senza rilettura rimanda `PARAM_SET`, fino a 4 invii in tutto;
    /// poi `Timeout`. Una scrittura congelata (drone armato o calibrazione in
    /// corso) non si rimanda: dopo 1 s chiude con `Interrupted` o
    /// `CalibrationInterrupted`. Con l'ultimo heartbeat più vecchio di
    /// 1,5 s i reinvii sono sospesi: non si inviano, non si contano e l'attesa
    /// non scade.
    fn poll_writes(&mut self, now: Instant) -> Vec<MavMessage> {
        let Some((target_system, target_component)) = self.target else {
            return Vec::new();
        };
        // Senza heartbeat recente lo stato di armato non è noto: niente invii e
        // l'attesa non scade; i ritentativi riprendono con il prossimo heartbeat.
        let fresh = self.heartbeat_fresh(now);
        let mut out = Vec::new();
        let mut closed = Vec::new();
        let mut refused = Vec::new();
        for (name, w) in &mut self.writes {
            if let Some((error, at)) = w.refused {
                // Rifiutata: niente reinvii; senza il valore che resta si
                // chiude dopo `WRITE_WAIT`. La scheda non ha cambiato niente:
                // il valore in elenco resta noto.
                if now.saturating_duration_since(at) >= WRITE_WAIT {
                    refused.push((name.clone(), error));
                }
                continue;
            }
            if now.duration_since(w.sent_at) < WRITE_WAIT {
                continue;
            }
            if let Some(outcome) = w.frozen {
                closed.push((name.clone(), outcome));
                continue;
            }
            if !fresh {
                continue;
            }
            if w.sends >= MAX_SENDS {
                closed.push((name.clone(), WriteOutcome::Timeout));
                continue;
            }
            w.sends += 1;
            w.sent_at = now;
            out.push(param_set(
                target_system,
                target_component,
                name,
                w.wanted,
                w.kind,
            ));
        }
        for (name, outcome) in closed {
            if let Some(w) = self.writes.remove(&name) {
                let late = Late {
                    wanted: Some(w.wanted),
                    kind: w.kind,
                    download: self.downloads,
                };
                self.late.insert(name.clone(), late);
                self.remember(&name, w.wanted, w.kind);
            }
            self.close(name, outcome);
        }
        for (name, error) in refused {
            self.writes.remove(&name);
            self.close(name, WriteOutcome::Refused { error, kept: None });
        }
        out
    }

    /// Dopo 1,5 s di silenzio apre un giro di recupero: mette in coda gli
    /// indici mancanti e li chiede 20 per `poll`, saltando quelli arrivati nel
    /// frattempo. Il silenzio dopo conta dall'ultima richiesta.
    fn poll_download(&mut self, now: Instant) -> Vec<MavMessage> {
        let Download::Running { total, .. } = self.state else {
            return Vec::new();
        };
        let Some((target_system, target_component)) = self.target else {
            return Vec::new();
        };
        if self.to_request.is_empty() {
            let silent = self
                .last_activity
                .is_none_or(|t| now.duration_since(t) >= SILENCE);
            if !silent {
                return Vec::new();
            }
            if self.rounds >= MAX_ROUNDS {
                // Qui manca sempre qualcosa: con tutto arrivato lo stato sarebbe
                // già `Complete`.
                if self.fresh {
                    // Non è arrivato nessun valore: quelli dello scaricamento
                    // di prima (forse di prima di un riavvio, o di un'altra
                    // scheda) non restano come se fossero letti adesso.
                    self.params.clear();
                    self.fresh = false;
                }
                self.state = Download::Incomplete {
                    received: self.received,
                    total,
                };
                return Vec::new();
            }
            self.rounds += 1;
            self.last_activity = Some(now);
            if total == 0 {
                // Non è arrivato niente: si rifà la richiesta dell'elenco.
                return vec![MavMessage::PARAM_REQUEST_LIST(PARAM_REQUEST_LIST_DATA {
                    target_system,
                    target_component,
                })];
            }
            // PARAM_REQUEST_READ porta l'indice in un i16: oltre 32767 un
            // indice non si può chiedere. Si salta (lo conta `unrequestable`).
            self.to_request = (0..self.seen.len().min(FIRST_UNREQUESTABLE))
                .filter(|&i| !self.seen[i])
                .filter_map(|i| i16::try_from(i).ok())
                .collect();
        }
        let mut out = Vec::new();
        while out.len() < READS_PER_POLL {
            let Some(index) = self.to_request.pop_front() else {
                break;
            };
            let arrived = usize::try_from(index)
                .ok()
                .and_then(|i| self.seen.get(i))
                .is_none_or(|seen| *seen);
            if arrived {
                continue;
            }
            out.push(MavMessage::PARAM_REQUEST_READ(PARAM_REQUEST_READ_DATA {
                param_index: index,
                target_system,
                target_component,
                ..PARAM_REQUEST_READ_DATA::DEFAULT
            }));
        }
        if !out.is_empty() {
            self.last_activity = Some(now);
        }
        out
    }

    /// Il collegamento si è perso: i valori restano ma non sono più garantiti.
    /// Le scritture in attesa non avranno più risposta: chiudono con `Timeout`,
    /// o con l'esito del congelamento (`Interrupted` per l'armato,
    /// `CalibrationInterrupted` per una calibrazione).
    pub fn mark_stale(&mut self) {
        if self.state != Download::Idle {
            self.state = Download::Stale;
        }
        self.to_request.clear();
        self.close_pending(false);
    }

    /// Chiude le scritture in attesa senza toccare l'elenco: `Timeout`
    /// (`Interrupted` se erano congelate dall'armato), e da lì non si
    /// rimandano più. Per quando la scheda può essere un'altra ma i valori
    /// restano (una ripresa dopo un buco di heartbeat, o un riavvio tenuto
    /// finché la versione non dice chi è): un `PARAM_SET` ripetuto potrebbe
    /// finire su un'altra scheda. Restano tardive, come
    /// quelle chiuse da `poll`: la loro prima rilettura si registra
    /// (`LateReadback`), che arrivi fuori elenco o, in risposta a una
    /// richiesta per nome, con il suo indice. Restituisce i loro nomi: chi
    /// chiama li rilegge quando la stessa scheda è confermata
    /// (`read_requests`), finché un valore non arriva; l'elenco, che non si
    /// riscarica, fino ad allora può mostrare il valore di prima della
    /// scrittura.
    pub fn close_writes(&mut self) -> Vec<String> {
        self.close_pending(true)
    }

    /// La risposta con l'indice dell'elenco a una rilettura per nome chiesta
    /// per `name` (vedi `close_writes`): se la sua scrittura era tardiva, non
    /// lo è più, e la risposta va registrata come `LateReadback` da chi l'ha
    /// chiesta. Una voce dell'elenco qualunque non è una rilettura: per questo
    /// lo decide chi ha mandato la richiesta. `true` se era tardiva.
    pub fn take_late(&mut self, name: &str) -> bool {
        // Un valore solo incerto (`doubt`, senza scrittura) non è una
        // scrittura tardiva: lo rende noto solo uno scaricamento.
        let pending = self.late.get(name).is_some_and(|l| l.wanted.is_some());
        if pending {
            self.late.remove(name);
        }
        pending
    }

    /// Chiude le scritture in attesa; con `late` le tiene tardive.
    fn close_pending(&mut self, late: bool) -> Vec<String> {
        let mut names = Vec::new();
        for (name, w) in std::mem::take(&mut self.writes) {
            if let Some((error, _)) = w.refused {
                // Rifiutata dalla scheda: il valore non è cambiato, e non c'è
                // niente da rileggere.
                self.close(name, WriteOutcome::Refused { error, kept: None });
                continue;
            }
            // La risposta può ancora arrivare dopo la ripresa.
            self.remember(&name, w.wanted, w.kind);
            let outcome = w.frozen.unwrap_or(WriteOutcome::Timeout);
            if late {
                let pending = Late {
                    wanted: Some(w.wanted),
                    kind: w.kind,
                    download: self.downloads,
                };
                self.late.insert(name.clone(), pending);
            }
            names.push(name.clone());
            self.close(name, outcome);
        }
        names
    }

    /// Un PARAM_REQUEST_READ per nome per ognuno di `names`: la scheda
    /// risponde con il valore, con il suo indice nell'elenco o con 65535 come
    /// una rilettura (quale dei due manda ArduPilot è da confermare al
    /// banco): le due strade si trattano tutte e due. Senza bersaglio, niente.
    pub fn read_requests(&self, names: &[String]) -> Vec<MavMessage> {
        let Some((target_system, target_component)) = self.target else {
            return Vec::new();
        };
        names
            .iter()
            .map(|name| {
                MavMessage::PARAM_REQUEST_READ(PARAM_REQUEST_READ_DATA {
                    // -1: per nome.
                    param_index: -1,
                    target_system,
                    target_component,
                    param_id: CharArray::from(name.as_str()),
                })
            })
            .collect()
    }

    pub fn state(&self) -> &Download {
        &self.state
    }

    pub fn get(&self, name: &str) -> Option<&Param> {
        self.params.get(name)
    }

    /// Il valore di `name` che G-Controller crede della scheda, quando nulla di
    /// quello che ha visto lo mette in dubbio. È una stima, non una garanzia:
    /// il protocollo dei parametri non dà un identificativo alle risposte, e
    /// una copia in ritardo o doppia può sempre imitare un cambio vero. Nessun
    /// controllo di sicurezza dipende da questo valore: il riavvio chiede
    /// sempre le eliche tolte (`calib::start_gate`).
    ///
    /// `Some` solo se l'ultimo scaricamento è `Complete` e ha ricevuto almeno
    /// un valore, `name` è nell'elenco, nessuna sua scrittura è in volo e il
    /// nome non è incerto (`unsettled`). Incerto vuol dire:
    /// - una sua scrittura è chiusa senza rilettura, finché non arriva la sua
    ///   rilettura (non una copia di una risposta di prima) o uno scaricamento
    ///   cominciato dopo non rilegge il nome;
    /// - è arrivata una copia possibile di una risposta di prima: la risposta
    ///   a una scrittura superata da una più nuova (`earlier`), o un valore
    ///   dell'elenco diverso da quello in elenco fuori da uno scaricamento;
    ///   solo uno scaricamento cominciato dopo lo rende noto.
    ///
    /// Cosa resta scoperto, per scelta:
    /// - una copia che sopravvive a uno scaricamento: arrivata dopo che uno
    ///   scaricamento cominciato dopo ha riletto il nome, vale come cambio;
    /// - più guasti insieme (risposte perse, doppie e in ritardo nella stessa
    ///   finestra) che si compongono in un valore plausibile;
    /// - un cambio di un altro client la cui rilettura (indice 65535) si
    ///   perde: `settled` tiene il valore vecchio fino al prossimo
    ///   scaricamento. Se la rilettura arriva vale subito, salvo che sia
    ///   uguale a una risposta di prima superata: allora è incerto.
    pub fn settled(&self, name: &str) -> Option<f32> {
        if self.state != Download::Complete
            || self.fresh
            || self.writes.contains_key(name)
            || self.late.contains_key(name)
        {
            return None;
        }
        self.params.get(name).map(|p| p.value)
    }

    /// La scheda può avere per `name` un valore diverso da quello in elenco:
    /// una scrittura chiusa senza risposta, o una copia in ritardo di una
    /// risposta precedente (vedi `settled`). Lo rende noto la rilettura giusta
    /// o uno scaricamento.
    pub fn unsettled(&self, name: &str) -> bool {
        self.late.contains_key(name)
    }

    /// Almeno un valore è incerto (`unsettled`).
    pub fn any_unsettled(&self) -> bool {
        !self.late.is_empty()
    }

    /// In ordine alfabetico di nome.
    pub fn iter(&self) -> impl Iterator<Item = &Param> {
        self.params.values()
    }
}

fn param_set(
    target_system: u8,
    target_component: u8,
    name: &str,
    value: f32,
    kind: MavParamType,
) -> MavMessage {
    MavMessage::PARAM_SET(PARAM_SET_DATA {
        param_value: value,
        target_system,
        target_component,
        param_id: CharArray::from(name),
        param_type: kind,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    impl ParamStore {
        /// `take_outcomes` senza il segno del dubbio.
        fn take_plain(&mut self) -> Vec<(String, WriteOutcome)> {
            self.take_outcomes()
                .into_iter()
                .map(|c| (c.name, c.outcome))
                .collect()
        }
    }
    use mavlink::types::CharArray;

    fn value(name: &str, v: f32, index: u16, count: u16) -> PARAM_VALUE_DATA {
        PARAM_VALUE_DATA {
            param_value: v,
            param_count: count,
            param_index: index,
            param_id: CharArray::from(name),
            param_type: MavParamType::MAV_PARAM_TYPE_REAL32,
        }
    }

    fn store() -> (ParamStore, Instant) {
        let mut s = ParamStore::new();
        s.set_target((1, 1));
        (s, Instant::now())
    }

    #[test]
    fn start_sends_request_list() {
        let (mut s, t0) = store();
        let out = s.start_download(t0);
        assert!(matches!(
            out.as_slice(),
            [MavMessage::PARAM_REQUEST_LIST(r)] if r.target_system == 1 && r.target_component == 1
        ));
        assert_eq!(
            s.state(),
            &Download::Running {
                received: 0,
                total: 0
            }
        );
    }

    #[test]
    fn collects_all_values() {
        let (mut s, t0) = store();
        s.start_download(t0);
        s.on_param_value(&value("BATT_LOW_VOLT", 10.5, 0, 3), t0);
        s.on_param_value(&value("FRAME_CLASS", 1.0, 1, 3), t0);
        assert_eq!(
            s.state(),
            &Download::Running {
                received: 2,
                total: 3
            }
        );
        s.on_param_value(&value("ACRO_BAL_ROLL", 1.0, 2, 3), t0);
        assert_eq!(s.state(), &Download::Complete);
        assert_eq!(s.get("BATT_LOW_VOLT").unwrap().value, 10.5);
        let names: Vec<_> = s.iter().map(|p| p.name.as_str()).collect();
        assert_eq!(names, ["ACRO_BAL_ROLL", "BATT_LOW_VOLT", "FRAME_CLASS"]);
    }

    #[test]
    fn duplicates_are_not_counted_twice() {
        let (mut s, t0) = store();
        s.start_download(t0);
        s.on_param_value(&value("A", 1.0, 0, 2), t0);
        s.on_param_value(&value("A", 2.0, 0, 2), t0);
        assert_eq!(
            s.state(),
            &Download::Running {
                received: 1,
                total: 2
            }
        );
        assert_eq!(s.get("A").unwrap().value, 2.0);
    }

    #[test]
    fn rerequests_missing_after_silence() {
        let (mut s, t0) = store();
        s.start_download(t0);
        s.on_param_value(&value("A", 1.0, 0, 3), t0);
        s.on_param_value(&value("C", 3.0, 2, 3), t0);
        assert!(s.poll(t0 + Duration::from_millis(1400)).is_empty());
        let out = s.poll(t0 + Duration::from_millis(1600));
        assert!(
            matches!(out.as_slice(), [MavMessage::PARAM_REQUEST_READ(r)]
                if r.param_index == 1 && r.param_id.to_str() == Ok("") && r.target_system == 1),
            "{out:?}"
        );
        // Subito dopo non si richiede di nuovo.
        assert!(s.poll(t0 + Duration::from_millis(1700)).is_empty());
        s.on_param_value(&value("B", 2.0, 1, 3), t0 + Duration::from_millis(1800));
        assert_eq!(s.state(), &Download::Complete);
    }

    #[test]
    fn gives_up_after_three_rounds() {
        let (mut s, t0) = store();
        s.start_download(t0);
        s.on_param_value(&value("A", 1.0, 0, 2), t0);
        let mut t = t0;
        for _ in 0..3 {
            t += Duration::from_millis(1600);
            assert_eq!(s.poll(t).len(), 1);
        }
        // Un giro prima della resa lo scaricamento è ancora in corso.
        assert_eq!(
            s.state(),
            &Download::Running {
                received: 1,
                total: 2
            }
        );
        t += Duration::from_millis(1600);
        assert!(s.poll(t).is_empty());
        // Finito con un indice mai arrivato: non è `Complete`.
        assert_eq!(
            s.state(),
            &Download::Incomplete {
                received: 1,
                total: 2
            }
        );
        assert_eq!(s.missing(), Some(1));
        assert_eq!(s.iter().count(), 1);
        // Dopo la resa non si chiede più niente.
        assert!(s.poll(t + Duration::from_secs(10)).is_empty());
    }

    /// Lo scaricamento di `count` valori con solo l'indice 0 arrivato, chiuso
    /// dopo i tre giri di recupero.
    fn given_up(count: u16) -> (ParamStore, Instant) {
        let (mut s, t0) = store();
        s.start_download(t0);
        s.on_param_value(&value("A", 1.0, 0, count), t0);
        let mut t = t0;
        while matches!(s.state(), Download::Running { .. }) {
            t += Duration::from_millis(1600);
            s.poll(t);
        }
        (s, t)
    }

    #[test]
    fn missing_counts_the_indices_never_received() {
        // Nessuno scaricamento: quanti mancano non si sa.
        let (mut s, t0) = store();
        assert_eq!(s.missing(), None);
        s.start_download(t0);
        // La scheda non ha ancora detto quanti sono.
        assert_eq!(s.missing(), None);
        s.on_param_value(&value("A", 1.0, 0, 3), t0);
        assert_eq!(s.missing(), Some(2));
        s.on_param_value(&value("B", 1.0, 1, 3), t0);
        assert_eq!(s.missing(), Some(1));
        s.on_param_value(&value("C", 1.0, 2, 3), t0);
        assert_eq!(s.state(), &Download::Complete);
        assert_eq!(s.missing(), Some(0));
    }

    #[test]
    fn no_answer_at_all_ends_incomplete_with_an_unknown_count() {
        let (mut s, t0) = store();
        s.start_download(t0);
        let mut t = t0;
        for _ in 0..3 {
            t += Duration::from_millis(1600);
            assert!(matches!(
                s.poll(t).as_slice(),
                [MavMessage::PARAM_REQUEST_LIST(_)]
            ));
        }
        t += Duration::from_millis(1600);
        assert!(s.poll(t).is_empty());
        assert_eq!(
            s.state(),
            &Download::Incomplete {
                received: 0,
                total: 0
            }
        );
        // Il totale non è mai arrivato: i mancanti non sono 0, non si sanno.
        assert_eq!(s.missing(), None);
    }

    #[test]
    fn a_late_value_of_the_same_list_completes_an_incomplete_download() {
        let (mut s, t) = given_up(2);
        // Un valore di un elenco diverso (altro conteggio) si tiene ma non si conta.
        s.on_param_value(&value("X", 1.0, 1, 5), t);
        assert_eq!(
            s.state(),
            &Download::Incomplete {
                received: 1,
                total: 2
            }
        );
        assert_eq!(s.missing(), Some(1));
        s.on_param_value(&value("B", 2.0, 1, 2), t);
        assert_eq!(s.state(), &Download::Complete);
        assert_eq!(s.missing(), Some(0));
    }

    #[test]
    fn stale_keeps_the_missing_count_of_the_last_download() {
        let (mut s, _) = given_up(4);
        assert_eq!(s.missing(), Some(3));
        s.mark_stale();
        assert_eq!(s.state(), &Download::Stale);
        assert_eq!(s.missing(), Some(3));
        // Un nuovo scaricamento riparte da "non si sa".
        s.start_download(Instant::now());
        assert_eq!(s.missing(), None);
    }

    #[test]
    fn unrequestable_is_a_part_of_missing() {
        // 32770 parametri: 32768 e 32769 non si possono chiedere; degli altri
        // arrivano tutti tranne il 7.
        let (mut s, t0) = store();
        s.start_download(t0);
        let mut t = t0;
        s.on_param_value(&value("A", 1.0, 0, 32_770), t);
        while matches!(s.state(), Download::Running { .. }) {
            t += Duration::from_millis(1600);
            for m in s.poll(t) {
                let MavMessage::PARAM_REQUEST_READ(r) = m else {
                    continue;
                };
                if r.param_index != 7 {
                    let i = u16::try_from(r.param_index).unwrap();
                    s.on_param_value(&value(&format!("P{i}"), 1.0, i, 32_770), t);
                }
            }
        }
        assert_eq!(
            s.state(),
            &Download::Incomplete {
                received: 32_767,
                total: 32_770
            }
        );
        assert_eq!(s.missing(), Some(3));
        assert_eq!(s.unrequestable(), 2);
    }

    #[test]
    fn index_65535_updates_by_name() {
        let (mut s, t0) = store();
        s.start_download(t0);
        s.on_param_value(&value("A", 1.0, 0, 1), t0);
        s.on_param_value(&value("A", 7.0, 65535, 1), t0);
        assert_eq!(s.get("A").unwrap().value, 7.0);
        assert_eq!(s.get("A").unwrap().index, 0);
        assert_eq!(s.state(), &Download::Complete);
        // Un nome sconosciuto non entra nell'elenco.
        s.on_param_value(&value("ZZZ", 1.0, 65535, 1), t0);
        assert!(s.get("ZZZ").is_none());
    }

    #[test]
    fn stale_keeps_values_and_restart_replaces_them() {
        let (mut s, t0) = store();
        s.start_download(t0);
        s.on_param_value(&value("OLD", 1.0, 0, 1), t0);
        s.mark_stale();
        assert_eq!(s.state(), &Download::Stale);
        assert!(s.get("OLD").is_some());
        s.start_download(t0);
        s.on_param_value(&value("NEW", 2.0, 0, 1), t0);
        assert!(s.get("OLD").is_none());
        assert_eq!(s.state(), &Download::Complete);
    }

    #[test]
    fn idle_store_stays_idle_when_stale() {
        let mut s = ParamStore::new();
        s.mark_stale();
        assert_eq!(s.state(), &Download::Idle);
    }

    fn loaded() -> (ParamStore, Instant) {
        let (mut s, t0) = store();
        s.start_download(t0);
        s.on_param_value(&value("BATT_CAPACITY", 3000.0, 0, 1), t0);
        s.on_heartbeat(t0, false);
        (s, t0)
    }

    #[test]
    fn same_value_rules() {
        use MavParamType::*;
        for kind in [MAV_PARAM_TYPE_REAL32, MAV_PARAM_TYPE_REAL64] {
            assert!(same_value(1.0, 1.0, kind));
            assert!(same_value(10.5, 10.5, kind));
            // Il float dopo, a un'unità nell'ultima cifra, è un altro valore.
            assert!(!same_value(
                10.5,
                f32::from_bits(10.5f32.to_bits() + 1),
                kind
            ));
            assert!(!same_value(
                10.5,
                f32::from_bits(10.5f32.to_bits() - 1),
                kind
            ));
            // Coefficienti piccoli: prima erano uguali (entro 1e-6).
            assert!(!same_value(3e-7, 4e-7, kind));
            assert!(!same_value(0.0, 5e-7, kind));
            assert!(same_value(3e-7, 3e-7, kind));
            // +0 e −0 sono lo stesso numero.
            assert!(same_value(0.0, -0.0, kind));
            // NaN non è uguale a niente, nemmeno a sé stesso.
            assert!(!same_value(f32::NAN, f32::NAN, kind));
            assert!(!same_value(1.0, f32::NAN, kind));
            assert!(!same_value(f32::NAN, 1.0, kind));
        }
        assert!(same_value(2.4, 2.0, MAV_PARAM_TYPE_INT8));
        assert!(same_value(2.6, 3.0, MAV_PARAM_TYPE_UINT16));
        assert!(!same_value(2.6, 2.0, MAV_PARAM_TYPE_INT32));
        assert!(!same_value(3.0, 4.0, MAV_PARAM_TYPE_INT32));
    }

    #[test]
    fn a_tiny_coefficient_that_the_board_did_not_take_is_a_mismatch() {
        let (mut s, t0) = loaded();
        s.begin_write("BATT_CAPACITY", 3e-7, false, t0).unwrap();
        s.on_param_value(&value("BATT_CAPACITY", 4e-7, 65535, 1), t0);
        assert_eq!(
            s.take_plain(),
            [(
                "BATT_CAPACITY".to_string(),
                WriteOutcome::Mismatch {
                    wanted: 3e-7,
                    got: 4e-7
                }
            )]
        );
    }

    fn param_error(name: &str, index: i16, error: MavParamError) -> PARAM_ERROR_DATA {
        PARAM_ERROR_DATA {
            param_index: index,
            target_system: 255,
            target_component: 190,
            param_id: CharArray::from(name),
            error,
        }
    }

    /// Master (4.8.0-dev, `handle_param_set`): sola lettura → PARAM_ERROR
    /// `PERMISSION_DENIED` e poi il valore che resta. L'esito è il rifiuto con
    /// il motivo e il valore della scheda, non un valore diverso né la scadenza.
    #[test]
    fn a_refusal_with_param_error_ends_refused_with_the_kept_value() {
        let (mut s, t0) = loaded();
        s.begin_write("BATT_CAPACITY", 5000.0, false, t0).unwrap();
        let denied = MavParamError::MAV_PARAM_ERROR_PERMISSION_DENIED;
        assert!(s.on_param_error(&param_error("BATT_CAPACITY", -1, denied), t0));
        s.on_param_value(&value("BATT_CAPACITY", 3000.0, 65535, 1), t0);
        let outcome = WriteOutcome::Refused {
            error: denied,
            kept: Some(3000.0),
        };
        assert_eq!(s.take_plain(), [("BATT_CAPACITY".to_string(), outcome)]);
        assert_eq!(
            outcome.to_string(),
            "Rifiutato dalla scheda: scrittura non permessa; la scheda tiene 3000"
        );
        assert_eq!(s.pending().count(), 0);
        assert!(!s.unsettled("BATT_CAPACITY"));
    }

    /// Dopo il rifiuto niente reinvii: senza il valore che resta, la
    /// scrittura chiude `WRITE_WAIT` dopo l'errore, e il valore in elenco
    /// resta noto (la scheda non ha cambiato niente).
    #[test]
    fn a_refused_write_is_not_resent_and_closes_without_the_value() {
        let (mut s, t0) = loaded();
        s.begin_write("BATT_CAPACITY", 5000.0, false, t0).unwrap();
        let t = t0 + Duration::from_millis(900);
        let range = MavParamError::MAV_PARAM_ERROR_VALUE_OUT_OF_RANGE;
        s.on_param_error(&param_error("BATT_CAPACITY", -1, range), t);
        s.on_heartbeat(t + Duration::from_millis(500), false);
        assert!(s.poll(t + Duration::from_millis(999)).is_empty());
        assert!(s.take_plain().is_empty());
        assert!(s.poll(t + WRITE_WAIT).is_empty());
        assert_eq!(
            s.take_plain(),
            [(
                "BATT_CAPACITY".to_string(),
                WriteOutcome::Refused {
                    error: range,
                    kept: None
                }
            )]
        );
        assert!(!s.unsettled("BATT_CAPACITY"));
    }

    /// Un errore per indice (la risposta a una richiesta dei mancanti) o di
    /// un nome senza scrittura aperta non tocca le scritture.
    #[test]
    fn a_param_error_without_an_open_write_of_that_name_changes_nothing() {
        let (mut s, t0) = loaded();
        s.begin_write("BATT_CAPACITY", 5000.0, false, t0).unwrap();
        let gone = MavParamError::MAV_PARAM_ERROR_DOES_NOT_EXIST;
        assert!(!s.on_param_error(&param_error("BATT_CAPACITY", 7, gone), t0));
        assert!(!s.on_param_error(&param_error("ALTRO", -1, gone), t0));
        s.on_param_value(&value("BATT_CAPACITY", 5000.0, 65535, 1), t0);
        assert_eq!(
            s.take_plain(),
            [("BATT_CAPACITY".to_string(), WriteOutcome::Confirmed(5000.0))]
        );
    }

    #[test]
    fn a_typed_decimal_is_compared_as_the_f32_it_was_read_into() {
        // "0.1" non ha un f32 esatto: il testo diventa un f32 una volta sola, e
        // la rilettura si confronta con quello. Il f32 accanto con sei decimali si
        // scrive anch'esso "0.100000", ma è un altro valore.
        let wanted: f32 = "0.1".parse().unwrap();
        assert_ne!(f64::from(wanted), 0.1);
        let neighbour = f32::from_bits(wanted.to_bits() + 1);
        assert_eq!(format!("{neighbour:.6}"), format!("{wanted:.6}"));
        let (mut s, t0) = loaded();
        s.begin_write("BATT_CAPACITY", wanted, false, t0).unwrap();
        s.on_param_value(&value("BATT_CAPACITY", neighbour, 65535, 1), t0);
        assert_eq!(
            s.take_plain(),
            [(
                "BATT_CAPACITY".to_string(),
                WriteOutcome::Mismatch {
                    wanted,
                    got: neighbour
                }
            )]
        );
        s.begin_write("BATT_CAPACITY", wanted, false, t0).unwrap();
        s.on_param_value(&value("BATT_CAPACITY", 0.1, 65535, 1), t0);
        assert_eq!(
            s.take_plain(),
            [("BATT_CAPACITY".to_string(), WriteOutcome::Confirmed(wanted))]
        );
    }

    #[test]
    fn a_late_readback_is_told_apart_from_a_newer_write_by_the_exact_value() {
        let (mut s, t0) = loaded();
        s.begin_write("BATT_CAPACITY", 3e-7, false, t0).unwrap();
        let mut t = t0;
        for _ in 0..4 {
            t += Duration::from_millis(1000);
            s.on_heartbeat(t, false);
            s.poll(t);
        }
        assert_eq!(
            s.take_plain(),
            [("BATT_CAPACITY".to_string(), WriteOutcome::Timeout)]
        );
        s.begin_write("BATT_CAPACITY", 4e-7, false, t).unwrap();
        // La risposta tardiva alla prima (3e-7) non conferma la seconda (4e-7).
        s.on_param_value(&value("BATT_CAPACITY", 3e-7, 65535, 1), t);
        assert_eq!(
            s.take_plain(),
            [(
                "BATT_CAPACITY".to_string(),
                WriteOutcome::LateReadback(3e-7)
            )]
        );
        assert_eq!(s.pending().collect::<Vec<_>>(), ["BATT_CAPACITY"]);
        s.on_param_value(&value("BATT_CAPACITY", 4e-7, 65535, 1), t);
        assert_eq!(
            s.take_plain(),
            [("BATT_CAPACITY".to_string(), WriteOutcome::Confirmed(4e-7))]
        );
    }

    #[test]
    fn begin_write_checks() {
        let (mut s, t0) = loaded();
        assert_eq!(
            s.begin_write("BATT_CAPACITY", 5000.0, true, t0)
                .unwrap_err(),
            WriteError::Armed
        );
        assert_eq!(
            s.begin_write("NOPE", 1.0, false, t0).unwrap_err(),
            WriteError::UnknownParam
        );
        let m = s.begin_write("BATT_CAPACITY", 5000.0, false, t0).unwrap();
        assert!(matches!(&m, MavMessage::PARAM_SET(p)
            if p.param_value == 5000.0 && p.target_system == 1
                && p.param_type == MavParamType::MAV_PARAM_TYPE_REAL32
                && p.param_id.to_str() == Ok("BATT_CAPACITY")));
        assert_eq!(
            s.begin_write("BATT_CAPACITY", 1.0, false, t0).unwrap_err(),
            WriteError::AlreadyPending
        );
        assert_eq!(s.pending().collect::<Vec<_>>(), ["BATT_CAPACITY"]);
        assert_eq!(
            WriteError::Armed.to_string(),
            "Il drone è armato: disarma prima di scrivere"
        );
    }

    #[test]
    fn nan_value_rejected_nothing_sent() {
        let (mut s, t0) = loaded();
        assert_eq!(
            s.begin_write("BATT_CAPACITY", f32::NAN, false, t0)
                .unwrap_err(),
            WriteError::InvalidValue
        );
        assert_eq!(s.pending().count(), 0);
    }

    #[test]
    fn infinite_value_rejected() {
        let (mut s, t0) = loaded();
        for v in [f32::INFINITY, f32::NEG_INFINITY] {
            assert_eq!(
                s.begin_write("BATT_CAPACITY", v, false, t0).unwrap_err(),
                WriteError::InvalidValue
            );
        }
    }

    #[test]
    fn no_target_means_not_connected() {
        let mut s = ParamStore::new();
        assert_eq!(
            s.begin_write("A", 1.0, false, Instant::now()).unwrap_err(),
            WriteError::NotConnected
        );
    }

    #[test]
    fn old_heartbeat_refuses_the_write() {
        let (mut s, t0) = loaded();
        let late = t0 + Duration::from_millis(1600);
        assert_eq!(
            s.begin_write("BATT_CAPACITY", 5000.0, false, late)
                .unwrap_err(),
            WriteError::NoFreshHeartbeat
        );
        assert_eq!(s.pending().count(), 0);
    }

    #[test]
    fn fresh_heartbeat_boundary_is_one_and_a_half_seconds() {
        // Fino a 1,5 s dall'ultimo heartbeat la scrittura parte; appena oltre
        // no. I test d'integrazione rimandano una scrittura rifiutata per
        // l'heartbeat vecchio (il carico): il confine lo tiene questo test.
        let (mut s, t0) = loaded();
        let edge = t0 + Duration::from_millis(1500);
        assert!(s.begin_write("BATT_CAPACITY", 5000.0, false, edge).is_ok());
        let (mut s, t0) = loaded();
        let past = t0 + Duration::from_millis(1500) + Duration::from_micros(1);
        assert_eq!(
            s.begin_write("BATT_CAPACITY", 5000.0, false, past)
                .unwrap_err(),
            WriteError::NoFreshHeartbeat
        );
        // Lo stesso confine sospende i reinvii.
        let (mut s, t0) = loaded();
        s.begin_write("BATT_CAPACITY", 5000.0, false, t0).unwrap();
        let resend = t0 + Duration::from_millis(1500);
        assert!(matches!(
            s.poll(resend).as_slice(),
            [MavMessage::PARAM_SET(_)]
        ));
        let (mut s, t0) = loaded();
        s.begin_write("BATT_CAPACITY", 5000.0, false, t0).unwrap();
        let past = t0 + Duration::from_millis(1500) + Duration::from_micros(1);
        assert!(s.poll(past).is_empty());
    }

    #[test]
    fn retries_are_held_while_heartbeat_is_old() {
        let (mut s, t0) = loaded();
        s.begin_write("BATT_CAPACITY", 5000.0, false, t0).unwrap();
        // Heartbeat di 2 s fa: niente reinvio, e l'attesa non scade.
        let t = t0 + Duration::from_millis(2000);
        assert!(s.poll(t).is_empty());
        assert!(s.take_plain().is_empty());
        assert_eq!(s.pending().count(), 1);
        // Arriva un heartbeat: il reinvio riprende.
        s.on_heartbeat(t, false);
        assert!(matches!(s.poll(t).as_slice(), [MavMessage::PARAM_SET(_)]));
    }

    #[test]
    fn held_retries_are_not_counted() {
        let (mut s, t0) = loaded();
        s.begin_write("BATT_CAPACITY", 5000.0, false, t0).unwrap();
        // Due secondi senza heartbeat: sospesa, poi tre reinvii e solo dopo Timeout.
        let mut t = t0 + Duration::from_millis(2000);
        assert!(s.poll(t).is_empty());
        for _ in 0..3 {
            s.on_heartbeat(t, false);
            assert!(matches!(s.poll(t).as_slice(), [MavMessage::PARAM_SET(_)]));
            assert!(s.take_plain().is_empty());
            t += Duration::from_millis(1000);
        }
        s.on_heartbeat(t, false);
        assert!(s.poll(t).is_empty());
        assert_eq!(
            s.take_plain(),
            [("BATT_CAPACITY".to_string(), WriteOutcome::Timeout)]
        );
    }

    #[test]
    fn arming_freezes_the_write_and_it_ends_interrupted() {
        let (mut s, t0) = loaded();
        s.begin_write("BATT_CAPACITY", 5000.0, false, t0).unwrap();
        let t = t0 + Duration::from_millis(500);
        s.on_heartbeat(t, true);
        // Prima dell'attesa la scrittura è ancora aperta e non si rimanda.
        assert!(s.poll(t + Duration::from_millis(400)).is_empty());
        assert_eq!(s.pending().count(), 1);
        assert!(s.take_plain().is_empty());
        let t = t0 + Duration::from_millis(1000);
        s.on_heartbeat(t, true);
        assert!(s.poll(t).is_empty());
        assert_eq!(
            s.take_plain(),
            [("BATT_CAPACITY".to_string(), WriteOutcome::Interrupted)]
        );
        assert_eq!(s.pending().count(), 0);
    }

    #[test]
    fn a_calibration_freezes_open_writes() {
        let (mut s, t0) = loaded();
        s.begin_write("BATT_CAPACITY", 5000.0, false, t0).unwrap();
        s.on_heartbeat(t0, false);
        s.freeze_for_calibration();
        // Niente reinvii: dopo 1 s la scrittura chiude, con la calibrazione
        // come motivo.
        let t = t0 + Duration::from_millis(999);
        assert!(s.poll(t).is_empty());
        assert!(s.take_plain().is_empty());
        let t = t0 + Duration::from_millis(1000);
        s.on_heartbeat(t, false);
        assert!(s.poll(t).is_empty());
        assert_eq!(
            s.take_plain(),
            [(
                "BATT_CAPACITY".to_string(),
                WriteOutcome::CalibrationInterrupted
            )]
        );
        // Il primo motivo resta: l'armato dopo non lo cambia.
        let (mut s, t0) = loaded();
        s.begin_write("BATT_CAPACITY", 5000.0, false, t0).unwrap();
        s.freeze_for_calibration();
        s.on_heartbeat(t0, true);
        s.mark_stale();
        assert_eq!(
            s.take_plain(),
            [(
                "BATT_CAPACITY".to_string(),
                WriteOutcome::CalibrationInterrupted
            )]
        );
        assert_eq!(
            WriteOutcome::CalibrationInterrupted.to_string(),
            "Interrotta: è in corso una calibrazione, esito non confermato"
        );
    }

    #[test]
    fn stale_closes_a_frozen_write_as_interrupted() {
        let (mut s, t0) = loaded();
        s.begin_write("BATT_CAPACITY", 5000.0, false, t0).unwrap();
        s.on_heartbeat(t0, true);
        s.mark_stale();
        assert_eq!(
            s.take_plain(),
            [("BATT_CAPACITY".to_string(), WriteOutcome::Interrupted)]
        );
    }

    #[test]
    fn settled_value_needs_a_complete_download_and_no_open_write() {
        let (mut s, t0) = store();
        assert_eq!(s.settled("BATT_CAPACITY"), None);
        s.start_download(t0);
        s.on_param_value(&value("BATT_CAPACITY", 3000.0, 0, 2), t0);
        // A scaricamento in corso un valore può essere ancora di prima.
        assert_eq!(s.settled("BATT_CAPACITY"), None);
        s.on_param_value(&value("FRAME_CLASS", 1.0, 1, 2), t0);
        assert_eq!(s.settled("BATT_CAPACITY"), Some(3000.0));
        assert_eq!(s.settled("NO_SUCH_PARAM"), None);
        // Una scrittura in volo: la scheda può avere già il valore nuovo.
        s.on_heartbeat(t0, false);
        s.begin_write("BATT_CAPACITY", 5000.0, false, t0).unwrap();
        assert_eq!(s.settled("BATT_CAPACITY"), None);
        assert_eq!(s.settled("FRAME_CLASS"), Some(1.0));
        // Chiusa senza rilettura: ancora non si sa.
        let mut t = t0;
        for _ in 0..4 {
            t += Duration::from_millis(1000);
            s.on_heartbeat(t, false);
            s.poll(t);
        }
        assert_eq!(
            s.take_plain(),
            [("BATT_CAPACITY".to_string(), WriteOutcome::Timeout)]
        );
        assert_eq!(s.settled("BATT_CAPACITY"), None);
        // La rilettura tardiva dice il valore della scheda.
        s.on_param_value(&value("BATT_CAPACITY", 5000.0, 65535, 2), t);
        assert_eq!(s.settled("BATT_CAPACITY"), Some(5000.0));
        // Collegamento perso: i valori restano, ma non sono più garantiti.
        s.mark_stale();
        assert_eq!(s.settled("BATT_CAPACITY"), None);
    }

    /// Quattro giri da 1 s con l'heartbeat: una scrittura senza risposta
    /// chiude con `Timeout`. Restituisce l'ultimo istante.
    fn time_out_the_write(s: &mut ParamStore, from: Instant) -> Instant {
        let mut t = from;
        for _ in 0..4 {
            t += Duration::from_millis(1000);
            s.on_heartbeat(t, false);
            s.poll(t);
        }
        t
    }

    /// Quattro silenzi da 1,6 s: i tre giri di recupero e la resa.
    /// Restituisce l'ultimo istante.
    fn run_out_the_rounds(s: &mut ParamStore, from: Instant) -> Instant {
        let mut t = from;
        for _ in 0..4 {
            t += Duration::from_millis(1600);
            s.on_heartbeat(t, false);
            s.poll(t);
        }
        t
    }

    #[test]
    fn a_download_with_nothing_received_does_not_end_complete() {
        let (mut s, t0) = loaded();
        s.start_download(t0);
        let t = run_out_the_rounds(&mut s, t0);
        assert_eq!(
            s.state(),
            &Download::Incomplete {
                received: 0,
                total: 0
            }
        );
        // I valori di prima non restano come se fossero letti adesso: non si
        // mostrano, non valgono e non si scrivono.
        assert_eq!(s.get("BATT_CAPACITY"), None);
        assert_eq!(s.settled("BATT_CAPACITY"), None);
        assert_eq!(
            s.begin_write("BATT_CAPACITY", 5000.0, false, t)
                .unwrap_err(),
            WriteError::UnknownParam
        );
        // Collegamento perso: come gli altri stati.
        s.mark_stale();
        assert_eq!(s.state(), &Download::Stale);
    }

    #[test]
    fn settled_waits_for_a_value_of_the_current_download() {
        let (mut s, t0) = loaded();
        assert_eq!(s.settled("BATT_CAPACITY"), Some(3000.0));
        s.start_download(t0);
        // Anche se lo scaricamento risultasse completo, nessun valore è
        // ancora suo: quelli che restano sono di prima.
        s.state = Download::Complete;
        assert_eq!(s.settled("BATT_CAPACITY"), None);
    }

    #[test]
    fn a_late_write_stays_unsettled_until_a_later_download_reads_it() {
        let (mut s, t0) = loaded();
        s.begin_write("BATT_CAPACITY", 5000.0, false, t0).unwrap();
        let t = time_out_the_write(&mut s, t0);
        assert_eq!(
            s.take_plain(),
            [("BATT_CAPACITY".to_string(), WriteOutcome::Timeout)]
        );
        s.start_download(t);
        // Uno scaricamento che si chiudesse senza rileggere il nome lascia il
        // valore incerto.
        s.state = Download::Complete;
        s.fresh = false;
        assert_eq!(s.settled("BATT_CAPACITY"), None);
        // Riletto nello scaricamento cominciato dopo la scrittura: è noto.
        s.state = Download::Running {
            received: 0,
            total: 0,
        };
        s.on_param_value(&value("BATT_CAPACITY", 5000.0, 0, 1), t);
        assert_eq!(s.state(), &Download::Complete);
        assert_eq!(s.settled("BATT_CAPACITY"), Some(5000.0));
    }

    #[test]
    fn a_list_value_of_the_download_open_during_the_write_does_not_settle_it() {
        let (mut s, t0) = loaded();
        s.begin_write("BATT_CAPACITY", 5000.0, false, t0).unwrap();
        // Lo scaricamento riparte con la scrittura in volo, che chiude senza
        // risposta prima che arrivi il valore dell'elenco: la scheda può averlo
        // mandato prima di applicarla.
        s.start_download(t0);
        let t = time_out_the_write(&mut s, t0);
        assert_eq!(
            s.take_plain(),
            [("BATT_CAPACITY".to_string(), WriteOutcome::Timeout)]
        );
        s.on_param_value(&value("BATT_CAPACITY", 3000.0, 0, 1), t);
        assert_eq!(s.state(), &Download::Complete);
        assert_eq!(s.settled("BATT_CAPACITY"), None);
        // Lo scaricamento dopo lo rilegge.
        s.start_download(t);
        s.on_param_value(&value("BATT_CAPACITY", 5000.0, 0, 1), t);
        assert_eq!(s.settled("BATT_CAPACITY"), Some(5000.0));
    }

    #[test]
    fn late_readback_is_recorded_after_timeout_and_interrupted() {
        for armed in [false, true] {
            let (mut s, t0) = loaded();
            s.begin_write("BATT_CAPACITY", 5000.0, false, t0).unwrap();
            s.on_heartbeat(t0, armed);
            let t = t0 + Duration::from_millis(if armed { 1000 } else { 4000 });
            let mut tt = t0;
            while tt < t {
                tt += Duration::from_millis(1000);
                s.on_heartbeat(tt, armed);
                s.poll(tt);
            }
            assert_eq!(s.take_plain().len(), 1);
            // Una voce dell'elenco con lo stesso nome non è una rilettura.
            s.on_param_value(&value("BATT_CAPACITY", 3000.0, 0, 1), tt);
            assert!(s.take_plain().is_empty());
            s.on_param_value(&value("BATT_CAPACITY", 5000.0, 65535, 1), tt);
            assert_eq!(
                s.take_plain(),
                [(
                    "BATT_CAPACITY".to_string(),
                    WriteOutcome::LateReadback(5000.0)
                )]
            );
            // Una seconda rilettura tardiva, anche con un valore diverso, non si registra.
            s.on_param_value(&value("BATT_CAPACITY", 4000.0, 65535, 1), tt);
            assert!(s.take_plain().is_empty());
        }
    }

    /// Il caso della base con 1.0, che l'unione con la regola dei piani ha
    /// cambiato: dopo una scrittura chiusa senza risposta, una voce dell'elenco
    /// arrivata fuori da uno scaricamento con un valore diverso da quello in
    /// elenco è una copia in ritardo di cui non si sa l'ordine. Il valore
    /// diventa incerto (`Uncertain`), la scrittura tardiva diventa un dubbio, e
    /// una rilettura dopo non la chiude più come `LateReadback`: il valore
    /// torna noto solo con uno scaricamento cominciato dopo.
    #[test]
    fn a_different_list_value_after_a_timeout_turns_the_late_write_into_a_doubt() {
        for armed in [false, true] {
            let (mut s, t0) = loaded();
            s.begin_write("BATT_CAPACITY", 5000.0, false, t0).unwrap();
            s.on_heartbeat(t0, armed);
            let t = t0 + Duration::from_millis(if armed { 1000 } else { 4000 });
            let mut tt = t0;
            while tt < t {
                tt += Duration::from_millis(1000);
                s.on_heartbeat(tt, armed);
                s.poll(tt);
            }
            assert_eq!(s.take_plain().len(), 1);
            s.on_param_value(&value("BATT_CAPACITY", 1.0, 0, 1), tt);
            assert_eq!(
                s.take_plain(),
                [("BATT_CAPACITY".to_string(), WriteOutcome::Uncertain(1.0))],
                "armata: {armed}"
            );
            s.on_param_value(&value("BATT_CAPACITY", 5000.0, 65535, 1), tt);
            assert!(s.take_plain().is_empty(), "armata: {armed}");
            assert!(s.unsettled("BATT_CAPACITY"));
            assert_eq!(s.settled("BATT_CAPACITY"), None);
            s.start_download(tt);
            s.on_param_value(&value("BATT_CAPACITY", 5000.0, 0, 1), tt);
            assert_eq!(s.settled("BATT_CAPACITY"), Some(5000.0));
        }
    }

    #[test]
    fn late_readback_equal_to_the_old_value_is_logged() {
        let (mut s, t0) = loaded();
        s.begin_write("BATT_CAPACITY", 5000.0, false, t0).unwrap();
        let mut t = t0;
        for _ in 0..4 {
            t += Duration::from_millis(1000);
            s.on_heartbeat(t, false);
            s.poll(t);
        }
        assert_eq!(
            s.take_plain(),
            [("BATT_CAPACITY".to_string(), WriteOutcome::Timeout)]
        );
        // La scheda risponde con il valore di prima: la scrittura non è stata applicata.
        s.on_param_value(&value("BATT_CAPACITY", 3000.0, 65535, 1), t);
        assert_eq!(
            s.take_plain(),
            [(
                "BATT_CAPACITY".to_string(),
                WriteOutcome::LateReadback(3000.0)
            )]
        );
        s.on_param_value(&value("BATT_CAPACITY", 3000.0, 65535, 1), t);
        assert!(s.take_plain().is_empty());
    }

    #[test]
    fn outcome_display_uses_italian_numbers() {
        assert_eq!(
            WriteOutcome::Mismatch {
                wanted: 5000.0,
                got: -4.5
            }
            .to_string(),
            "La scheda ha tenuto −4,5 invece di 5000"
        );
        assert_eq!(
            WriteOutcome::Confirmed(10.5).to_string(),
            "Confermato dalla scheda: 10,5"
        );
        assert_eq!(
            WriteOutcome::LateReadback(0.25).to_string(),
            "Valore riletto in ritardo: 0,25"
        );
        assert_eq!(
            WriteOutcome::Interrupted.to_string(),
            "Interrotta: il drone si è armato, esito non confermato"
        );
        assert_eq!(
            WriteOutcome::Uncertain(0.0).to_string(),
            "Valore incerto: 0 può essere una copia in ritardo di una risposta precedente della scheda"
        );
        // Gli stessi numeri dei controlli (`text::it_num`).
        assert_eq!(
            WriteOutcome::LateReadback(f32::NAN).to_string(),
            "Valore riletto in ritardo: —"
        );
        assert_eq!(
            WriteOutcome::Confirmed(-0.0).to_string(),
            "Confermato dalla scheda: 0"
        );
    }

    #[test]
    fn frozen_write_still_accepts_the_readback() {
        let (mut s, t0) = loaded();
        s.begin_write("BATT_CAPACITY", 5000.0, false, t0).unwrap();
        s.on_heartbeat(t0, true);
        s.on_param_value(&value("BATT_CAPACITY", 5000.0, 65535, 1), t0);
        assert_eq!(
            s.take_plain(),
            [("BATT_CAPACITY".to_string(), WriteOutcome::Confirmed(5000.0))]
        );
    }

    #[test]
    fn readback_closes_the_write() {
        let (mut s, t0) = loaded();
        s.begin_write("BATT_CAPACITY", 5000.0, false, t0).unwrap();
        s.on_param_value(&value("BATT_CAPACITY", 4000.0, 65535, 1), t0);
        assert_eq!(
            s.take_plain(),
            [(
                "BATT_CAPACITY".to_string(),
                WriteOutcome::Mismatch {
                    wanted: 5000.0,
                    got: 4000.0
                }
            )]
        );
        assert_eq!(s.pending().count(), 0);
        assert_eq!(s.get("BATT_CAPACITY").unwrap().value, 4000.0);
        assert!(s.take_plain().is_empty());
    }

    #[test]
    fn retries_then_times_out() {
        let (mut s, t0) = loaded();
        s.begin_write("BATT_CAPACITY", 5000.0, false, t0).unwrap();
        assert!(s.poll(t0 + Duration::from_millis(900)).is_empty());
        let mut t = t0;
        for _ in 0..3 {
            t += Duration::from_millis(1000);
            s.on_heartbeat(t, false);
            assert!(matches!(s.poll(t).as_slice(), [MavMessage::PARAM_SET(_)]));
        }
        assert!(s.take_plain().is_empty());
        t += Duration::from_millis(1000);
        s.on_heartbeat(t, false);
        assert!(s.poll(t).is_empty());
        assert_eq!(
            s.take_plain(),
            [("BATT_CAPACITY".to_string(), WriteOutcome::Timeout)]
        );
        assert_eq!(s.pending().count(), 0);
    }

    #[test]
    fn stale_times_out_pending_writes() {
        let (mut s, t0) = loaded();
        s.begin_write("BATT_CAPACITY", 5000.0, false, t0).unwrap();
        s.mark_stale();
        assert_eq!(s.pending().count(), 0);
        assert_eq!(s.take_plain().len(), 1);
    }

    fn requested_index(m: &MavMessage) -> i16 {
        match m {
            MavMessage::PARAM_REQUEST_READ(r) => r.param_index,
            other => panic!("non è una richiesta per indice: {other:?}"),
        }
    }

    /// Le richieste di ogni `poll`, un giro del worker ogni 50 ms da `from`,
    /// fino al primo `poll` che non chiede niente.
    fn polls_until_quiet(s: &mut ParamStore, from: Instant) -> Vec<Vec<i16>> {
        let mut batches = Vec::new();
        let mut t = from;
        loop {
            let out = s.poll(t);
            if out.is_empty() {
                return batches;
            }
            batches.push(out.iter().map(requested_index).collect());
            t += Duration::from_millis(50);
        }
    }

    #[test]
    fn missing_indices_are_requested_20_per_poll() {
        let (mut s, t0) = store();
        s.start_download(t0);
        s.on_param_value(&value("A", 1.0, 0, 100), t0);
        let t = t0 + Duration::from_millis(1600);
        let first = s.poll(t);
        assert_eq!(
            first.iter().map(requested_index).collect::<Vec<_>>(),
            (1..=20).collect::<Vec<i16>>()
        );
        // Un indice arrivato nel frattempo non si chiede più.
        s.on_param_value(&value("Y", 1.0, 25, 100), t);
        let rest = polls_until_quiet(&mut s, t + Duration::from_millis(50));
        let sizes: Vec<usize> = rest.iter().map(Vec::len).collect();
        assert_eq!(sizes, [20, 20, 20, 18]);
        let expected: Vec<i16> = (21..100).filter(|i| *i != 25).collect();
        assert_eq!(rest.concat(), expected);
    }

    #[test]
    fn count_change_with_an_index_out_of_range_updates_the_total() {
        let (mut s, t0) = store();
        s.start_download(t0);
        s.on_param_value(&value("A", 1.0, 0, 3), t0);
        // Il conteggio cambia, e l'indice è fuori dal nuovo elenco: il valore si
        // scarta, ma lo stato segue il conteggio nuovo.
        s.on_param_value(&value("B", 2.0, 5, 4), t0);
        assert_eq!(
            s.state(),
            &Download::Running {
                received: 0,
                total: 4
            }
        );
    }

    #[test]
    fn indices_above_32767_are_not_requested() {
        let (mut s, t0) = store();
        s.start_download(t0);
        s.on_param_value(&value("A", 1.0, 0, 32_770), t0);
        let requested = polls_until_quiet(&mut s, t0 + Duration::from_millis(1600)).concat();
        // PARAM_REQUEST_READ porta l'indice in un i16: 32768 e 32769 non si
        // possono chiedere, e nessuno li chiede al posto di altri. Restano
        // contati.
        assert_eq!(requested, (1..=i16::MAX).collect::<Vec<i16>>());
        assert_eq!(s.unrequestable(), 2);
        // Un nuovo scaricamento riparte da zero.
        s.start_download(t0);
        assert_eq!(s.unrequestable(), 0);
    }

    #[test]
    fn unrequestable_drops_when_those_indices_arrive() {
        let (mut s, t0) = store();
        s.start_download(t0);
        for i in 0..32_768u16 {
            s.on_param_value(&value(&format!("P{i}"), 1.0, i, 32_770), t0);
        }
        assert_eq!(s.unrequestable(), 2);
        // La scheda li manda da sé (per esempio ripetendo l'elenco).
        s.on_param_value(&value("HI1", 1.0, 32_768, 32_770), t0);
        assert_eq!(s.unrequestable(), 1);
        s.on_param_value(&value("HI2", 1.0, 32_769, 32_770), t0);
        assert_eq!(s.state(), &Download::Complete);
        assert_eq!(s.unrequestable(), 0);
        assert_eq!(s.missing(), Some(0));
    }

    /// Uno scaricamento completo di `names`, poi uno nuovo a cui la scheda non
    /// risponde mai: tre giri della richiesta dell'elenco e la resa.
    fn reloaded_without_answer(names: &[&str]) -> (ParamStore, Instant) {
        let (mut s, t0) = store();
        s.on_heartbeat(t0, false);
        s.start_download(t0);
        let count = u16::try_from(names.len()).unwrap();
        for (i, name) in names.iter().enumerate() {
            s.on_param_value(&value(name, 1.0, u16::try_from(i).unwrap(), count), t0);
        }
        assert_eq!(s.state(), &Download::Complete);
        s.start_download(t0);
        let mut t = t0;
        while matches!(s.state(), Download::Running { .. }) {
            t += Duration::from_millis(1600);
            s.poll(t);
        }
        (s, t)
    }

    #[test]
    fn giving_up_with_nothing_received_empties_the_store() {
        let (s, _) = reloaded_without_answer(&["OLD_A", "OLD_B"]);
        assert_eq!(
            s.state(),
            &Download::Incomplete {
                received: 0,
                total: 0
            }
        );
        // I valori di prima (forse di un'altra scheda, o di prima del riavvio)
        // non restano sotto "nessun parametro ricevuto".
        assert_eq!(s.iter().count(), 0);
        assert!(s.get("OLD_A").is_none());
    }

    #[test]
    fn a_late_full_list_after_no_answer_completes_the_download() {
        let (mut s, t) = reloaded_without_answer(&["OLD_A", "OLD_B"]);
        s.on_param_value(&value("NEW_A", 1.0, 0, 3), t);
        assert_eq!(
            s.state(),
            &Download::Incomplete {
                received: 1,
                total: 3
            }
        );
        assert_eq!(s.missing(), Some(2));
        s.on_param_value(&value("NEW_B", 1.0, 1, 3), t);
        s.on_param_value(&value("NEW_C", 1.0, 2, 3), t);
        assert_eq!(s.state(), &Download::Complete);
        let names: Vec<&str> = s.iter().map(|p| p.name.as_str()).collect();
        assert_eq!(names, ["NEW_A", "NEW_B", "NEW_C"]);
    }

    #[test]
    fn on_incomplete_only_a_parameter_read_in_this_download_can_be_written() {
        // Due scaricamenti: nel secondo arriva A, e B (letto nel primo) no.
        let (mut s, t0) = store();
        s.on_heartbeat(t0, false);
        s.start_download(t0);
        s.on_param_value(&value("A", 1.0, 0, 2), t0);
        s.on_param_value(&value("B", 1.0, 1, 2), t0);
        s.start_download(t0);
        s.on_param_value(&value("A", 1.0, 0, 2), t0);
        let mut t = t0;
        while matches!(s.state(), Download::Running { .. }) {
            t += Duration::from_millis(1600);
            s.poll(t);
        }
        assert!(matches!(s.state(), Download::Incomplete { .. }));
        s.on_heartbeat(t, false);
        // Letto in questo scaricamento: il valore è noto e la rilettura conferma.
        assert!(s.begin_write("A", 2.0, false, t).is_ok());
        // Mai letto in questo scaricamento: non si scrive.
        assert_eq!(
            s.begin_write("B", 2.0, false, t).unwrap_err(),
            WriteError::UnknownParam
        );
    }

    #[test]
    fn integer_param_takes_only_integer_values() {
        let (mut s, t0) = store();
        s.on_heartbeat(t0, false);
        s.start_download(t0);
        s.on_param_value(
            &PARAM_VALUE_DATA {
                param_type: MavParamType::MAV_PARAM_TYPE_INT8,
                ..value("FRAME_CLASS", 1.0, 0, 1)
            },
            t0,
        );
        // ArduPilot tronca: 2,6 diventerebbe 2. Non si arrotonda in silenzio.
        assert_eq!(
            s.begin_write("FRAME_CLASS", 2.6, false, t0).unwrap_err(),
            WriteError::InvalidValue
        );
        assert_eq!(s.pending().count(), 0);
        assert!(s.begin_write("FRAME_CLASS", 2.0, false, t0).is_ok());
    }

    #[test]
    fn writes_are_refused_while_downloading() {
        let (mut s, t0) = store();
        s.on_heartbeat(t0, false);
        s.start_download(t0);
        s.on_param_value(&value("BATT_CAPACITY", 3000.0, 0, 2), t0);
        assert_eq!(
            s.begin_write("BATT_CAPACITY", 5000.0, false, t0)
                .unwrap_err(),
            WriteError::Busy
        );
        assert_eq!(s.pending().count(), 0);
        assert_eq!(
            WriteError::Busy.to_string(),
            "Lettura dei parametri in corso: riprova tra poco"
        );
        // A scaricamento finito si scrive.
        s.on_param_value(&value("FRAME_CLASS", 1.0, 1, 2), t0);
        assert!(s.begin_write("BATT_CAPACITY", 5000.0, false, t0).is_ok());
    }

    #[test]
    fn late_readback_of_an_old_write_does_not_close_a_newer_one() {
        let (mut s, t0) = loaded();
        s.begin_write("BATT_CAPACITY", 5000.0, false, t0).unwrap();
        let mut t = t0;
        for _ in 0..4 {
            t += Duration::from_millis(1000);
            s.on_heartbeat(t, false);
            s.poll(t);
        }
        assert_eq!(
            s.take_plain(),
            [("BATT_CAPACITY".to_string(), WriteOutcome::Timeout)]
        );
        s.begin_write("BATT_CAPACITY", 6000.0, false, t).unwrap();
        // Arriva la risposta alla prima scrittura: è sua, la seconda resta aperta.
        s.on_param_value(&value("BATT_CAPACITY", 5000.0, 65535, 1), t);
        assert_eq!(
            s.take_plain(),
            [(
                "BATT_CAPACITY".to_string(),
                WriteOutcome::LateReadback(5000.0)
            )]
        );
        assert_eq!(s.pending().collect::<Vec<_>>(), ["BATT_CAPACITY"]);
        s.on_param_value(&value("BATT_CAPACITY", 6000.0, 65535, 1), t);
        assert_eq!(
            s.take_plain(),
            [("BATT_CAPACITY".to_string(), WriteOutcome::Confirmed(6000.0))]
        );
    }

    #[test]
    fn duplicate_late_replies_of_an_earlier_write_never_close_the_newer_one() {
        let (mut s, t0) = loaded();
        let readback = |v: f32| value("BATT_CAPACITY", v, 65535, 1);
        // A (4000) senza risposta.
        s.begin_write("BATT_CAPACITY", 4000.0, false, t0).unwrap();
        let t = time_out_the_write(&mut s, t0);
        assert_eq!(
            s.take_plain(),
            [("BATT_CAPACITY".to_string(), WriteOutcome::Timeout)]
        );
        // B (5000) parte; arrivano due copie della risposta ad A.
        s.begin_write("BATT_CAPACITY", 5000.0, false, t).unwrap();
        s.on_param_value(&readback(4000.0), t);
        s.on_param_value(&readback(4000.0), t);
        // La prima si registra; nessuna chiude B.
        assert_eq!(
            s.take_plain(),
            [(
                "BATT_CAPACITY".to_string(),
                WriteOutcome::LateReadback(4000.0)
            )]
        );
        assert_eq!(s.pending().collect::<Vec<_>>(), ["BATT_CAPACITY"]);
        assert_eq!(s.settled("BATT_CAPACITY"), None);
        // B chiude senza risposta: resta incerta, anche con un'altra copia
        // di A.
        let t = time_out_the_write(&mut s, t);
        assert_eq!(
            s.take_plain(),
            [("BATT_CAPACITY".to_string(), WriteOutcome::Timeout)]
        );
        s.on_param_value(&readback(4000.0), t);
        assert!(s.take_plain().is_empty());
        assert_eq!(s.settled("BATT_CAPACITY"), None);
        // C (6000) ignora le copie di A e di B; la sua risposta la chiude.
        s.begin_write("BATT_CAPACITY", 6000.0, false, t).unwrap();
        s.on_param_value(&readback(4000.0), t);
        s.on_param_value(&readback(5000.0), t);
        s.on_param_value(&readback(5000.0), t);
        assert_eq!(s.pending().collect::<Vec<_>>(), ["BATT_CAPACITY"]);
        s.on_param_value(&readback(6000.0), t);
        assert_eq!(s.pending().count(), 0);
        assert_eq!(s.settled("BATT_CAPACITY"), Some(6000.0));
        // Un valore diverso da tutti è quello che la scheda tiene.
        s.begin_write("BATT_CAPACITY", 7000.0, false, t).unwrap();
        s.on_param_value(&readback(6500.0), t);
        assert_eq!(s.pending().count(), 0);
        assert_eq!(s.settled("BATT_CAPACITY"), Some(6500.0));
    }

    #[test]
    fn a_late_copy_after_a_newer_write_is_uncertain_until_a_later_download() {
        let (mut s, t0) = loaded();
        let readback = |v: f32| value("BATT_CAPACITY", v, 65535, 1);
        s.begin_write("BATT_CAPACITY", 4000.0, false, t0).unwrap();
        let t = time_out_the_write(&mut s, t0);
        s.begin_write("BATT_CAPACITY", 5000.0, false, t).unwrap();
        s.on_param_value(&readback(5000.0), t);
        s.take_plain();
        assert_eq!(s.settled("BATT_CAPACITY"), Some(5000.0));
        // La copia di A dopo B: incerto, e il valore in elenco non cambia.
        s.on_param_value(&readback(4000.0), t);
        assert_eq!(
            s.take_plain(),
            [("BATT_CAPACITY".to_string(), WriteOutcome::Uncertain(4000.0))]
        );
        assert!(s.unsettled("BATT_CAPACITY"));
        assert!(s.any_unsettled());
        assert_eq!(s.get("BATT_CAPACITY").unwrap().value, 5000.0);
        assert_eq!(s.settled("BATT_CAPACITY"), None);
        // Nessuna rilettura lo rende noto: nemmeno un altro valore.
        s.on_param_value(&readback(5000.0), t);
        s.on_param_value(&readback(6000.0), t);
        assert!(s.take_plain().is_empty());
        assert_eq!(s.settled("BATT_CAPACITY"), None);
        // Uno scaricamento cominciato dopo sì.
        s.start_download(t);
        s.on_param_value(&value("BATT_CAPACITY", 5000.0, 0, 1), t);
        assert_eq!(s.settled("BATT_CAPACITY"), Some(5000.0));
        assert!(!s.any_unsettled());
        // E le copie di prima non contano più.
        s.on_param_value(&readback(4000.0), t);
        assert!(s.take_plain().is_empty());
        assert_eq!(s.settled("BATT_CAPACITY"), Some(4000.0));
    }

    #[test]
    fn retrying_the_same_value_after_a_timeout_is_confirmed() {
        let (mut s, t0) = loaded();
        let readback = |v: f32| value("BATT_CAPACITY", v, 65535, 1);
        s.begin_write("BATT_CAPACITY", 4000.0, false, t0).unwrap();
        let t = time_out_the_write(&mut s, t0);
        s.take_plain();
        // Nessun valore diverso nel mezzo: la risposta, anche se fosse una
        // copia di A, dice il valore di adesso.
        s.begin_write("BATT_CAPACITY", 4000.0, false, t).unwrap();
        s.on_param_value(&readback(4000.0), t);
        s.on_param_value(&readback(4000.0), t);
        assert_eq!(
            s.take_plain(),
            [("BATT_CAPACITY".to_string(), WriteOutcome::Confirmed(4000.0))]
        );
        assert_eq!(s.settled("BATT_CAPACITY"), Some(4000.0));
    }

    #[test]
    fn a_superseded_value_cannot_confirm_a_write() {
        let (mut s, t0) = loaded();
        let readback = |v: f32| value("BATT_CAPACITY", v, 65535, 1);
        s.begin_write("BATT_CAPACITY", 4000.0, false, t0).unwrap();
        let t = time_out_the_write(&mut s, t0);
        s.begin_write("BATT_CAPACITY", 5000.0, false, t).unwrap();
        s.on_param_value(&readback(5000.0), t);
        s.take_plain();
        // C riscrive 4000: una copia di A non si distingue dalla sua risposta.
        s.begin_write("BATT_CAPACITY", 4000.0, false, t).unwrap();
        s.on_param_value(&readback(4000.0), t);
        assert_eq!(
            s.take_plain(),
            [
                ("BATT_CAPACITY".to_string(), WriteOutcome::Confirmed(4000.0)),
                ("BATT_CAPACITY".to_string(), WriteOutcome::Uncertain(4000.0))
            ]
        );
        assert_eq!(s.settled("BATT_CAPACITY"), None);
    }

    /// A, B, poi di nuovo A, con un valore dell'elenco fuori da uno
    /// scaricamento arrivato mentre la terza scrittura è aperta: il nome è già
    /// incerto e la conferma non è seguita da un `Uncertain` nuovo, ma è
    /// sempre una possibile copia della risposta ad A di prima.
    #[test]
    fn a_confirmation_of_an_already_uncertain_name_is_doubted() {
        let (mut s, t0) = loaded();
        let readback = |v: f32| value("BATT_CAPACITY", v, 65535, 1);
        s.begin_write("BATT_CAPACITY", 4000.0, false, t0).unwrap();
        s.on_param_value(&readback(4000.0), t0);
        s.begin_write("BATT_CAPACITY", 5000.0, false, t0).unwrap();
        s.on_param_value(&readback(5000.0), t0);
        assert!(s.take_outcomes().iter().all(|c| !c.doubted));
        s.begin_write("BATT_CAPACITY", 4000.0, false, t0).unwrap();
        s.on_param_value(&value("BATT_CAPACITY", 1000.0, 0, 1), t0);
        assert_eq!(
            s.take_plain(),
            [("BATT_CAPACITY".to_string(), WriteOutcome::Uncertain(1000.0))]
        );
        s.on_param_value(&readback(4000.0), t0);
        assert_eq!(
            s.take_outcomes(),
            [Closed {
                name: "BATT_CAPACITY".to_string(),
                outcome: WriteOutcome::Confirmed(4000.0),
                doubted: true,
            }]
        );
    }

    /// Una conferma che non è una copia di prima non ha il segno, anche con
    /// il nome incerto per un valore dell'elenco arrivato durante la scrittura.
    #[test]
    fn a_fresh_confirmation_of_an_uncertain_name_is_not_doubted() {
        let (mut s, t0) = loaded();
        s.begin_write("BATT_CAPACITY", 5000.0, false, t0).unwrap();
        s.on_param_value(&value("BATT_CAPACITY", 1000.0, 0, 1), t0);
        s.on_param_value(&value("BATT_CAPACITY", 5000.0, 65535, 1), t0);
        let closed = s.take_outcomes();
        assert_eq!(
            closed.last(),
            Some(&Closed {
                name: "BATT_CAPACITY".to_string(),
                outcome: WriteOutcome::Confirmed(5000.0),
                doubted: false,
            })
        );
    }

    #[test]
    fn a_resent_write_leaves_its_other_replies_suspect() {
        let (mut s, t0) = loaded();
        let readback = |v: f32| value("BATT_CAPACITY", v, 65535, 1);
        s.begin_write("BATT_CAPACITY", 4000.0, false, t0).unwrap();
        // Un reinvio dopo 1 s, poi la risposta: l'altra può arrivare dopo.
        let t = t0 + Duration::from_millis(1000);
        s.on_heartbeat(t, false);
        assert_eq!(s.poll(t).len(), 1);
        s.on_param_value(&readback(4000.0), t);
        s.begin_write("BATT_CAPACITY", 5000.0, false, t).unwrap();
        s.on_param_value(&readback(5000.0), t);
        s.take_plain();
        assert_eq!(s.settled("BATT_CAPACITY"), Some(5000.0));
        s.on_param_value(&readback(4000.0), t);
        assert_eq!(s.settled("BATT_CAPACITY"), None);
    }

    #[test]
    fn a_late_reply_equal_to_the_wanted_value_settles_a_timed_out_write() {
        let (mut s, t0) = loaded();
        let readback = |v: f32| value("BATT_CAPACITY", v, 65535, 1);
        s.begin_write("BATT_CAPACITY", 4000.0, false, t0).unwrap();
        let t = time_out_the_write(&mut s, t0);
        s.begin_write("BATT_CAPACITY", 5000.0, false, t).unwrap();
        let t = time_out_the_write(&mut s, t);
        s.take_plain();
        // La risposta tardiva a B, dopo le copie di A: B è applicata.
        s.on_param_value(&readback(4000.0), t);
        s.on_param_value(&readback(5000.0), t);
        assert_eq!(
            s.take_plain(),
            [(
                "BATT_CAPACITY".to_string(),
                WriteOutcome::LateReadback(5000.0)
            )]
        );
        assert_eq!(s.settled("BATT_CAPACITY"), Some(5000.0));
    }

    #[test]
    fn a_late_list_copy_outside_a_download_makes_the_value_uncertain() {
        let (mut s, t0) = store();
        s.on_heartbeat(t0, false);
        let list = |v: f32| value("ESC_CALIBRATION", v, 0, 1);
        // Lo scaricamento legge 0; una copia doppia di quel valore è ancora in
        // viaggio.
        s.start_download(t0);
        s.on_param_value(&list(0.0), t0);
        assert_eq!(s.state(), &Download::Complete);
        s.begin_write("ESC_CALIBRATION", 3.0, false, t0).unwrap();
        s.on_param_value(&value("ESC_CALIBRATION", 3.0, 65535, 1), t0);
        s.take_plain();
        assert_eq!(s.settled("ESC_CALIBRATION"), Some(3.0));
        // La copia arriva fuori dallo scaricamento: non sovrascrive.
        s.on_param_value(&list(0.0), t0);
        assert_eq!(
            s.take_plain(),
            [("ESC_CALIBRATION".to_string(), WriteOutcome::Uncertain(0.0))]
        );
        assert_eq!(s.get("ESC_CALIBRATION").unwrap().value, 3.0);
        assert_eq!(s.state(), &Download::Complete);
        assert!(s.unsettled("ESC_CALIBRATION"));
        assert_eq!(s.settled("ESC_CALIBRATION"), None);
        // Altre copie uguali non si registrano di nuovo.
        s.on_param_value(&list(0.0), t0);
        assert!(s.take_plain().is_empty());
        // Un valore uguale a quello in elenco non cambia niente; un nome nuovo
        // entra come prima.
        s.on_param_value(&value("FRAME_CLASS", 1.0, 1, 2), t0);
        assert_eq!(s.get("FRAME_CLASS").unwrap().value, 1.0);
        assert!(!s.unsettled("FRAME_CLASS"));
        s.on_param_value(&value("FRAME_CLASS", 1.0, 1, 2), t0);
        assert!(s.take_plain().is_empty());
        // Lo scaricamento dopo lo rilegge.
        s.start_download(t0);
        s.on_param_value(&list(3.0), t0);
        assert_eq!(s.settled("ESC_CALIBRATION"), Some(3.0));
    }

    #[test]
    fn a_late_copy_of_a_confirmed_reply_after_a_newer_write_is_uncertain() {
        let (mut s, t0) = store();
        s.on_heartbeat(t0, false);
        let readback = |v: f32| value("ESC_CALIBRATION", v, 65535, 1);
        s.start_download(t0);
        s.on_param_value(&value("ESC_CALIBRATION", 1.0, 0, 1), t0);
        // 0 con un solo invio, confermato; poi 3, confermato.
        s.begin_write("ESC_CALIBRATION", 0.0, false, t0).unwrap();
        s.on_param_value(&readback(0.0), t0);
        s.begin_write("ESC_CALIBRATION", 3.0, false, t0).unwrap();
        s.on_param_value(&readback(3.0), t0);
        assert_eq!(
            s.take_plain(),
            [
                ("ESC_CALIBRATION".to_string(), WriteOutcome::Confirmed(0.0)),
                ("ESC_CALIBRATION".to_string(), WriteOutcome::Confirmed(3.0))
            ]
        );
        assert_eq!(s.settled("ESC_CALIBRATION"), Some(3.0));
        // Una copia della risposta a 0 arriva dopo.
        s.on_param_value(&readback(0.0), t0);
        assert_eq!(
            s.take_plain(),
            [("ESC_CALIBRATION".to_string(), WriteOutcome::Uncertain(0.0))]
        );
        assert_eq!(s.get("ESC_CALIBRATION").unwrap().value, 3.0);
        assert_eq!(s.settled("ESC_CALIBRATION"), None);
    }

    #[test]
    fn a_refusal_with_an_earlier_confirmed_value_times_out() {
        let (mut s, t0) = loaded();
        let readback = |v: f32| value("BATT_CAPACITY", v, 65535, 1);
        s.begin_write("BATT_CAPACITY", 4000.0, false, t0).unwrap();
        s.on_param_value(&readback(4000.0), t0);
        s.take_plain();
        // La scheda rifiuta 5000 e risponde con 4000: non si distingue da una
        // copia della risposta di prima, e la scrittura scade invece di dare
        // Diverso (il costo noto).
        s.begin_write("BATT_CAPACITY", 5000.0, false, t0).unwrap();
        s.on_param_value(&readback(4000.0), t0);
        assert_eq!(s.pending().count(), 1);
        let t = time_out_the_write(&mut s, t0);
        assert_eq!(
            s.take_plain(),
            [
                (
                    "BATT_CAPACITY".to_string(),
                    WriteOutcome::LateReadback(4000.0)
                ),
                ("BATT_CAPACITY".to_string(), WriteOutcome::Timeout)
            ]
        );
        s.on_param_value(&readback(4000.0), t);
        assert_eq!(s.settled("BATT_CAPACITY"), None);
    }

    #[test]
    fn a_nan_list_copy_outside_a_download_is_uncertain_and_not_applied() {
        let (mut s, t0) = loaded();
        s.on_param_value(&value("BATT_CAPACITY", f32::NAN, 0, 1), t0);
        assert!(matches!(
            s.take_plain().as_slice(),
            [(name, WriteOutcome::Uncertain(v))] if name == "BATT_CAPACITY" && v.is_nan()
        ));
        assert_eq!(s.get("BATT_CAPACITY").unwrap().value, 3000.0);
        assert_eq!(s.settled("BATT_CAPACITY"), None);
    }

    #[test]
    fn a_list_copy_during_an_open_write_leaves_the_value_uncertain_after_it() {
        let (mut s, t0) = loaded();
        s.begin_write("BATT_CAPACITY", 5000.0, false, t0).unwrap();
        // Una copia di un elenco di prima, diversa da quello in elenco, mentre
        // la scrittura aspetta la risposta.
        s.on_param_value(&value("BATT_CAPACITY", 1000.0, 0, 1), t0);
        assert_eq!(s.pending().count(), 1);
        s.on_param_value(&value("BATT_CAPACITY", 5000.0, 65535, 1), t0);
        assert_eq!(
            s.take_plain(),
            [
                ("BATT_CAPACITY".to_string(), WriteOutcome::Uncertain(1000.0)),
                ("BATT_CAPACITY".to_string(), WriteOutcome::Confirmed(5000.0))
            ]
        );
        // La conferma non toglie il dubbio: solo uno scaricamento.
        assert!(s.unsettled("BATT_CAPACITY"));
        assert_eq!(s.settled("BATT_CAPACITY"), None);
        s.start_download(t0);
        s.on_param_value(&value("BATT_CAPACITY", 5000.0, 0, 1), t0);
        assert_eq!(s.settled("BATT_CAPACITY"), Some(5000.0));
    }

    #[test]
    fn equal_copies_during_a_download_are_logged_as_uncertain_once() {
        let (mut s, t0) = loaded();
        s.begin_write("BATT_CAPACITY", 4000.0, false, t0).unwrap();
        s.start_download(t0);
        let t = time_out_the_write(&mut s, t0);
        // Un altro client porta 5000: il 4000 è superato.
        s.on_param_value(&value("BATT_CAPACITY", 5000.0, 65535, 2), t);
        s.take_plain();
        // Lo scaricamento manda due volte 4000, che può essere di prima.
        s.on_param_value(&value("BATT_CAPACITY", 4000.0, 0, 2), t);
        s.on_param_value(&value("BATT_CAPACITY", 4000.0, 0, 2), t);
        assert_eq!(
            s.take_plain(),
            [("BATT_CAPACITY".to_string(), WriteOutcome::Uncertain(4000.0))]
        );
        assert!(s.unsettled("BATT_CAPACITY"));
    }

    #[test]
    fn list_value_does_not_close_a_pending_write() {
        let (mut s, t0) = loaded();
        s.begin_write("BATT_CAPACITY", 5000.0, false, t0).unwrap();
        // Lo scaricamento ripartito manda il valore dell'elenco, quello di prima
        // della scrittura: non è la rilettura.
        s.start_download(t0);
        s.on_param_value(&value("BATT_CAPACITY", 3000.0, 0, 1), t0);
        assert!(s.take_plain().is_empty());
        assert_eq!(s.pending().count(), 1);
        s.on_param_value(&value("BATT_CAPACITY", 5000.0, 65535, 1), t0);
        assert_eq!(
            s.take_plain(),
            [("BATT_CAPACITY".to_string(), WriteOutcome::Confirmed(5000.0))]
        );
    }

    #[test]
    fn no_answer_repeats_the_list_request() {
        let (mut s, t0) = store();
        s.start_download(t0);
        let out = s.poll(t0 + Duration::from_millis(1600));
        assert!(matches!(
            out.as_slice(),
            [MavMessage::PARAM_REQUEST_LIST(_)]
        ));
    }
}
