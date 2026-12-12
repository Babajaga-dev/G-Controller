//! La memoria della scheda finta: i suoi parametri in un file `.parm`, come la
//! EEPROM di una scheda vera. Il simulatore dell'app li ritrova all'avvio dopo;
//! il formato e il lettore sono quelli della pagina Parametri (`params::file`),
//! la scrittura è atomica (`fsutil::write_atomic`) e accorpata: al più una ogni
//! `WRITE_EVERY`, così una raffica di scritture non ferma il ciclo che serve
//! heartbeat e telemetria, e l'ultimo valore arriva sul file (`next_due`) e alla
//! chiusura o al cambio di scheda (`sync_now`). I valori del file si prendono
//! come sono: è il file che la scheda finta ha scritto da sé.
//!
//! - File assente: la scheda parte com'è data (configurata), e il file non si
//!   crea finché un parametro non cambia.
//! - File che non si legge, o con una riga che non è `NOME VALORE`: la scheda
//!   parte come data, il file è messo da parte con il suffisso `.rovinato` (mai
//!   sovrascritto in silenzio) e il motivo si dice a parole. Se non si riesce a
//!   metterlo da parte, o non si riesce a leggerlo, la scheda non salva più.
//! - Righe con un valore non finito, righe ripetute e nomi che la scheda non ha:
//!   scartati e detti (con l'avviso che al prossimo salvataggio non ci saranno più
//!   nel file); il resto del file vale.
//!
//! - Etichetta: la prima riga del file è il commento `# scheda: nuova` o
//!   `# scheda: configurata`, la scheda che il file ricorda (`SimBoard`); i
//!   lettori del formato saltano i commenti. Un file senza etichetta è quello della
//!   0.2.10, dove il simulatore nasceva configurato: vale `Configured`. Con
//!   `Configured` (scritta o presunta) la radio di fabbrica si calibra
//!   (`migrate_radio`); con `New` mai. Un'etichetta che non si riconosce si dice e
//!   vale `New`, il lato che non tocca niente; al primo salvataggio il file la
//!   riscrive giusta.
//!
//! Si salva tutto quello che la scheda tiene, anche i parametri del notch che
//! lo spegnimento nasconde (`notch::at_boot`).

use std::fs;
use std::io;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex, PoisonError};
use std::time::{Duration, Instant};

use super::{migrate_radio, notch, SimBoard};
use crate::fsutil;
use crate::params::file::{parse_param_file_lossy, write_param_file, ParseErrorKind};

/// Quanti nomi si elencano in una frase, poi «e altri N».
const LISTED: usize = 3;
/// Quanti file messi da parte si provano a numerare.
const ASIDE_TRIES: u32 = 99;

/// Ogni quanto al più si scrive il file: una raffica di cambiamenti dà una scrittura
/// subito e una, con l'ultimo valore, dopo questo tempo.
const WRITE_EVERY: Duration = Duration::from_millis(300);

static TMP_COUNTER: AtomicU64 = AtomicU64::new(0);

/// Dove il simulatore tiene la memoria della sua scheda (`FakeVehicle::try_simulator`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SimMemory {
    /// Da nessuna parte: la scheda parte configurata e non salva (le prove).
    Off,
    /// Nel file `.parm` di questo percorso.
    File(PathBuf),
    /// Non si può: la frase che dice perché. La scheda parte configurata e non salva.
    Unavailable(String),
}

/// L'inizio dell'etichetta nel file, e i due nomi delle schede.
const LABEL_PREFIX: &str = "# scheda:";
const LABEL_NEW: &str = "nuova";
const LABEL_CONFIGURED: &str = "configurata";

pub(super) fn label_word(board: SimBoard) -> &'static str {
    match board {
        SimBoard::New => LABEL_NEW,
        SimBoard::Configured => LABEL_CONFIGURED,
    }
}

/// La scheda che l'etichetta del file dice: `Ok(None)` se non c'è (la 0.2.10),
/// `Err` con la parola se non si riconosce.
fn read_label(text: &str) -> Result<Option<SimBoard>, String> {
    let text = text.strip_prefix('\u{feff}').unwrap_or(text);
    let Some(line) = text
        .lines()
        .map(str::trim)
        .find(|l| l.starts_with(LABEL_PREFIX))
    else {
        return Ok(None);
    };
    match line[LABEL_PREFIX.len()..].trim() {
        LABEL_NEW => Ok(Some(SimBoard::New)),
        LABEL_CONFIGURED => Ok(Some(SimBoard::Configured)),
        other => Err(other.to_string()),
    }
}

/// I parametri con cui parte la scheda e quello che si è detto leggendo il file.
pub(super) struct Restored {
    /// La scheda che il file ricorda (o `Configured` se non dice niente).
    pub board: SimBoard,
    pub params: Vec<(String, f32)>,
    pub notes: Vec<String>,
    /// Si può salvare: il file non è in uno stato da non toccare.
    pub keep: bool,
    /// Come è andata l'apertura, per il registro di debug (una frase per riga).
    pub report: Vec<String>,
}

/// Il file della scheda finta e quello che si sa di lui.
pub(super) struct BoardMemory {
    path: Option<PathBuf>,
    /// Quello che il file ha (o avrebbe) adesso: parametri e nascosti. `None`
    /// finché il primo `sync` non dice da dove si parte.
    saved: Option<Vec<(String, f32)>>,
    /// Quello che si è detto leggendo il file.
    notes: Vec<String>,
    /// Come è andata l'apertura (`Restored::report`), per il registro di debug.
    report: Vec<String>,
    /// La scheda che il file dice (`set_board` la cambia) e quella che dice adesso
    /// sul disco: se differiscono, si scrive.
    board: SimBoard,
    saved_board: SimBoard,
    /// L'ultima scrittura non riuscita, finché una nuova non riesce.
    failure: Option<String>,
    /// Quando si è scritto l'ultima volta.
    last_write: Option<Instant>,
    /// Ci sono cambiamenti non ancora scritti, rimandati per `WRITE_EVERY`.
    pending: bool,
    /// Le frasi da mostrare (`notes`), in una copia a parte: chi le legge (l'interfaccia,
    /// a ogni giro) non aspetta mai la scrittura del file.
    shown: Arc<Mutex<Vec<String>>>,
    /// Un ritardo prima di ogni scrittura, in ms: il gancio delle prove che fa lenta
    /// la cartella (`FakeVehicle::slow_board_writes`).
    delay_ms: Arc<AtomicU64>,
    /// Quante scritture sono state fatte, per le prove.
    #[cfg(test)]
    writes: u32,
}

/// I parametri con cui parte la scheda: quelli della scheda che il file ricorda
/// (`bases`) con sopra quelli del file `path`, e le frasi su quello che nel file
/// non andava. Con un file che manca o non si legge, la scheda configurata.
pub(super) fn restore(path: &Path, bases: impl Fn(SimBoard) -> Vec<(String, f32)>) -> Restored {
    let base = bases(SimBoard::Configured);
    let stop = |base, why: String| Restored {
        board: SimBoard::Configured,
        params: base,
        notes: vec![format!(
            "Il file della scheda finta non si apre ({why}): \
             la scheda parte configurata e non salva."
        )],
        keep: false,
        report: vec!["file della scheda: non si apre, la scheda parte configurata".into()],
    };
    let bytes = match fs::read(path) {
        Ok(bytes) => bytes,
        Err(e) if e.kind() == io::ErrorKind::NotFound => {
            return Restored {
                board: SimBoard::Configured,
                params: base,
                notes: Vec::new(),
                keep: true,
                report: vec!["file della scheda: assente, la scheda parte configurata".into()],
            }
        }
        Err(e) => return stop(base, e.to_string()),
    };
    let Ok(text) = String::from_utf8(bytes) else {
        return damaged(path, base, "non è un testo".to_string());
    };
    let (good, bad) = parse_param_file_lossy(&text);
    if let Some(line) = bad.iter().find(|e| e.kind == ParseErrorKind::Malformed) {
        return damaged(path, base, lower_first(&line.to_string()));
    }
    let label_read = read_label(&text);
    let (board, label_note) = match &label_read {
        Ok(label) => ((*label).unwrap_or(SimBoard::Configured), None),
        Err(word) => (
            SimBoard::New,
            Some(format!(
                "L'etichetta della scheda nel file della scheda finta non si riconosce \
                 ({word}): la scheda parte come nuova."
            )),
        ),
    };
    let mut params = if board == SimBoard::Configured {
        base
    } else {
        bases(board)
    };
    let (mut unknown, mut not_finite, mut repeated) = (Vec::new(), Vec::new(), Vec::new());
    for (name, value) in good {
        if params.iter().any(|(n, _)| *n == name) || notch::is_group_name(&name) {
            super::put_param(&mut params, &name, value);
        } else {
            unknown.push(name);
        }
    }
    for e in &bad {
        let name = e
            .content
            .split(|c: char| c == ',' || c.is_whitespace())
            .next();
        let name = name.unwrap_or_default().to_string();
        match e.kind {
            ParseErrorKind::NotFinite => not_finite.push(name),
            _ => repeated.push(name),
        }
    }
    // La radio di fabbrica di una scheda configurata (anche presunta) si calibra.
    let migrated = board == SimBoard::Configured && migrate_radio(&mut params);
    let mut notes = dropped_note(&[
        (unknown, Kind::Unknown),
        (not_finite, Kind::NotFinite),
        (repeated, Kind::Repeated),
    ]);
    notes.extend(label_note);
    let label = match (&label_read, board) {
        (Ok(Some(_)), _) => format!("etichetta {}", label_word(board)),
        (Ok(None), _) => "senza etichetta (vale configurata)".to_string(),
        (Err(word), _) => format!("etichetta non riconosciuta ({word}), vale nuova"),
    };
    let report = vec![
        format!("file della scheda: trovato, {label}"),
        format!(
            "radio di fabbrica sui canali di volo: {}",
            if migrated {
                "calibrata (migrate_radio)"
            } else {
                "nessuna migrazione"
            }
        ),
    ];
    Restored {
        report,
        board,
        params,
        notes,
        keep: true,
    }
}

/// `text` con la prima lettera minuscola: la frase del difetto dentro un'altra.
fn lower_first(text: &str) -> String {
    let mut chars = text.chars();
    match chars.next() {
        Some(first) => first.to_lowercase().chain(chars).collect(),
        None => String::new(),
    }
}

/// Perché righe del file si scartano.
#[derive(Clone, Copy)]
enum Kind {
    Unknown,
    NotFinite,
    Repeated,
}

/// La frase delle righe scartate, una sola per tutte (il riquadro è stretto): quante, perché
/// e quali, e che al prossimo salvataggio non ci saranno più nel file. Nessuna frase se
/// non ce n'è.
fn dropped_note(dropped: &[(Vec<String>, Kind)]) -> Vec<String> {
    let total: usize = dropped.iter().map(|(names, _)| names.len()).sum();
    let parts: Vec<String> = dropped
        .iter()
        .filter(|(names, _)| !names.is_empty())
        .map(|(names, kind)| {
            let n = names.len();
            let why = match (kind, n == 1) {
                (Kind::Unknown, true) => "non è un parametro della scheda",
                (Kind::Unknown, false) => "non sono parametri della scheda",
                (Kind::NotFinite, true) => "ha un valore che non è un numero finito",
                (Kind::NotFinite, false) => "hanno un valore che non è un numero finito",
                (Kind::Repeated, true) => "è ripetuta",
                (Kind::Repeated, false) => "sono ripetute",
            };
            format!("{n} {why} ({})", name_list(names))
        })
        .collect();
    let (head, gone) = match total {
        0 => return Vec::new(),
        1 => (
            "Scartata 1 riga del file della scheda finta".to_string(),
            "sparisce",
        ),
        n => (
            format!("Scartate {n} righe del file della scheda finta"),
            "spariscono",
        ),
    };
    vec![format!(
        "{head}: {}. Al prossimo salvataggio {gone} dal file.",
        parts.join("; ")
    )]
}

/// La frase del sistema per `e`, senza il suffisso «(os error N)» che Rust ci aggiunge.
fn system_reason(e: &io::Error) -> String {
    let text = e.to_string();
    match text.find(" (os error ") {
        Some(at) => text[..at].trim_end_matches('.').to_string(),
        None => text,
    }
}

/// I primi nomi, poi «e altri N».
fn name_list(names: &[String]) -> String {
    let shown = names
        .iter()
        .take(LISTED)
        .cloned()
        .collect::<Vec<_>>()
        .join(", ");
    match names.len().checked_sub(LISTED) {
        Some(more) if more > 0 => format!("{shown} e altri {more}"),
        _ => shown,
    }
}

/// Il file `path` è rovinato (`why`): si mette da parte e la scheda parte come `base`.
fn damaged(path: &Path, base: Vec<(String, f32)>, why: String) -> Restored {
    let name = path.file_name().map_or_else(
        || "scheda.parm".to_string(),
        |n| n.to_string_lossy().into_owned(),
    );
    let aside = (1..=ASIDE_TRIES).find_map(|n| {
        let suffix = if n == 1 { String::new() } else { n.to_string() };
        let target = path.with_file_name(format!("{name}.rovinato{suffix}"));
        (!target.exists()).then_some(target)
    });
    let moved = aside.as_deref().map(|to| fs::rename(path, to));
    match (aside, moved) {
        (Some(to), Some(Ok(()))) => Restored {
            board: SimBoard::Configured,
            params: base,
            notes: vec![format!(
                "Il file della scheda finta non si legge ({why}): la scheda parte \
                 configurata. Il file è stato messo da parte come {}.",
                to.file_name()
                    .map_or_else(String::new, |n| n.to_string_lossy().into_owned())
            )],
            keep: true,
            report: vec![
                "file della scheda: non si legge, messo da parte, la scheda parte configurata"
                    .into(),
            ],
        },
        (_, moved) => {
            let reason = match moved {
                Some(Err(e)) => e.to_string(),
                _ => "troppi file già messi da parte".to_string(),
            };
            Restored {
                board: SimBoard::Configured,
                params: base,
                notes: vec![format!(
                    "Il file della scheda finta non si legge ({why}) e non si riesce a \
                     metterlo da parte ({reason}): la scheda parte configurata e non \
                     salva, per non perdere il file."
                )],
                keep: false,
                report: vec![
                    "file della scheda: non si legge e non si mette da parte, non salvo".into(),
                ],
            }
        }
    }
}

impl BoardMemory {
    fn with(path: Option<PathBuf>, notes: Vec<String>, board: SimBoard) -> BoardMemory {
        BoardMemory {
            path,
            saved: None,
            report: Vec::new(),
            board,
            saved_board: board,
            shown: Arc::new(Mutex::new(notes.clone())),
            notes,
            failure: None,
            last_write: None,
            pending: false,
            delay_ms: Arc::new(AtomicU64::new(0)),
            #[cfg(test)]
            writes: 0,
        }
    }

    /// Le frasi da mostrare, lette senza aspettare il ciclo del finto (`FakeVehicle::board_notes`).
    pub(super) fn shown(&self) -> Arc<Mutex<Vec<String>>> {
        self.shown.clone()
    }

    /// Il ritardo delle scritture (`FakeVehicle::slow_board_writes`).
    pub(super) fn delay(&self) -> Arc<AtomicU64> {
        self.delay_ms.clone()
    }

    /// La memoria di `path`: i parametri con cui partire e la memoria. Gli avanzi
    /// di una scrittura interrotta (i `.tmp`) si tolgono, come negli altri archivi.
    pub(super) fn open(
        path: PathBuf,
        bases: impl Fn(SimBoard) -> Vec<(String, f32)>,
    ) -> (BoardMemory, Vec<(String, f32)>) {
        if let (Some(dir), Some(name)) = (path.parent(), path.file_name()) {
            let name = name.to_string_lossy();
            fsutil::remove_orphan_tmps(dir, |target| target == name);
        }
        let restored = restore(&path, bases);
        let mut memory = BoardMemory::with(
            restored.keep.then_some(path),
            restored.notes,
            restored.board,
        );
        memory.report = restored.report;
        (memory, restored.params)
    }

    /// Una memoria che non salva e non dice niente: il finto delle prove.
    pub(super) fn none() -> BoardMemory {
        BoardMemory::with(None, Vec::new(), SimBoard::Configured)
    }

    /// Una memoria che non può esserci, e la frase che lo dice.
    pub(super) fn unavailable(why: &str) -> BoardMemory {
        BoardMemory::with(None, vec![why.to_string()], SimBoard::Configured)
    }

    /// Scrive il file se i parametri (con i nascosti) sono cambiati da quando li
    /// ha visti l'ultima volta, ma non prima di `WRITE_EVERY` dall'ultima
    /// scrittura: i cambiamenti di una raffica restano in attesa (`next_due`). La
    /// prima chiamata dice da dove si parte e non scrive. Un errore di scrittura
    /// si ricorda e si dice (`notes`); la scrittura si ritenta al cambiamento dopo.
    pub(super) fn sync(
        &mut self,
        params: &[(String, f32)],
        hidden: &[(String, f32)],
        now: Instant,
    ) {
        if self.path.is_none() {
            return;
        }
        let Some(saved) = &self.saved else {
            self.saved = Some(params.iter().chain(hidden).cloned().collect());
            return;
        };
        let current = params.iter().chain(hidden);
        let same = self.board == self.saved_board
            && saved.len() == params.len() + hidden.len()
            && saved
                .iter()
                .zip(current)
                .all(|(a, b)| a.0 == b.0 && a.1.to_bits() == b.1.to_bits());
        if same {
            self.pending = false;
            return;
        }
        if self.last_write.is_some_and(|last| now < last + WRITE_EVERY) {
            self.pending = true;
            return;
        }
        self.write(params, hidden, now);
    }

    /// Come è andata l'apertura del file, una frase per riga (`Restored::report`).
    pub(super) fn report(&self) -> &[String] {
        &self.report
    }

    /// La scheda che il file ricorda da adesso (`FakeVehicle::reset_board`): il
    /// file la riscrive al prossimo `sync`.
    pub(super) fn set_board(&mut self, board: SimBoard) {
        self.board = board;
    }

    /// Come `sync`, senza aspettare: alla chiusura del finto e al cambio di scheda.
    pub(super) fn sync_now(&mut self, params: &[(String, f32)], hidden: &[(String, f32)]) {
        self.last_write = None;
        self.sync(params, hidden, Instant::now());
    }

    /// Quando il ciclo deve passare di nuovo da `sync` per scrivere i cambiamenti
    /// rimandati.
    pub(super) fn next_due(&self) -> Option<Instant> {
        self.last_write
            .filter(|_| self.pending)
            .map(|last| last + WRITE_EVERY)
    }

    fn write(&mut self, params: &[(String, f32)], hidden: &[(String, f32)], now: Instant) {
        let Some(path) = &self.path else {
            return;
        };
        let text = format!(
            "{LABEL_PREFIX} {}\n{}",
            label_word(self.board),
            write_param_file(params.iter().chain(hidden).map(|(n, v)| (n.as_str(), *v)))
        );
        let dir = path.parent().unwrap_or_else(|| Path::new("."));
        let name = path.file_name().map_or_else(
            || "scheda.parm".into(),
            |n| n.to_string_lossy().into_owned(),
        );
        let delay = self.delay_ms.load(Ordering::Relaxed);
        if delay > 0 {
            std::thread::sleep(Duration::from_millis(delay));
        }
        // Il motivo è quello del sistema, senza il percorso (nel riquadro una parola
        // lunga senza spazi non andrebbe a capo) e senza «(os error N)»; il posto lo
        // dice il nome del file.
        self.failure = fsutil::write_atomic(dir, &name, text.as_bytes(), &TMP_COUNTER)
            .err()
            .map(|e| {
                let why = match e {
                    fsutil::AtomicWriteError::Io { source, .. } => system_reason(&source),
                    fsutil::AtomicWriteError::NoFreeName { .. } => {
                        "nessun nome libero per il file temporaneo".to_string()
                    }
                };
                format!(
                    "Salvataggio della scheda finta non riuscito in {name} ({why}): \
                     al prossimo avvio i parametri non ci saranno."
                )
            });
        self.saved = Some(params.iter().chain(hidden).cloned().collect());
        self.saved_board = self.board;
        self.last_write = Some(now);
        self.pending = false;
        self.refresh_shown();
        #[cfg(test)]
        {
            self.writes += 1;
        }
    }

    /// Mette le frasi di adesso nella copia che legge l'interfaccia.
    fn refresh_shown(&self) {
        *self.shown.lock().unwrap_or_else(PoisonError::into_inner) = self.notes();
    }

    /// Le frasi da mostrare: quello che si è detto leggendo e l'ultimo errore di scrittura.
    pub(super) fn notes(&self) -> Vec<String> {
        self.notes
            .iter()
            .cloned()
            .chain(self.failure.clone())
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicUsize, Ordering};

    /// Una cartella di prova sotto `temp_dir` (mai la cartella dell'utente), tolta alla fine.
    struct Scratch(PathBuf);

    impl Scratch {
        fn new() -> Scratch {
            static N: AtomicUsize = AtomicUsize::new(0);
            let n = N.fetch_add(1, Ordering::Relaxed);
            let dir = std::env::temp_dir()
                .join(format!("gc-core-sim-memoria-{}-{n}", std::process::id()));
            let _ = fs::remove_dir_all(&dir);
            fs::create_dir_all(&dir).unwrap();
            Scratch(dir)
        }

        fn file(&self) -> PathBuf {
            self.0.join("scheda.parm")
        }
    }

    impl Drop for Scratch {
        fn drop(&mut self) {
            let _ = fs::remove_dir_all(&self.0);
        }
    }

    fn base() -> Vec<(String, f32)> {
        vec![
            ("BATT_CAPACITY".into(), 3300.0),
            ("BATT_MONITOR".into(), 0.0),
            ("INS_HNTCH_ENABLE".into(), 0.0),
        ]
    }

    fn value(params: &[(String, f32)], name: &str) -> Option<f32> {
        params.iter().find(|(n, _)| n == name).map(|(_, v)| *v)
    }

    #[test]
    fn without_a_file_the_board_starts_as_given_and_nothing_is_written() {
        let dir = Scratch::new();
        let (mut memory, params) = BoardMemory::open(dir.file(), |_| base());
        assert_eq!(params, base());
        assert!(memory.notes().is_empty());
        memory.sync_now(&params, &[]);
        memory.sync_now(&params, &[]);
        assert!(
            !dir.file().exists(),
            "il file non si crea senza cambiamenti"
        );
    }

    #[test]
    fn a_changed_parameter_is_written_and_found_at_the_next_start() {
        let dir = Scratch::new();
        let (mut memory, mut params) = BoardMemory::open(dir.file(), |_| base());
        memory.sync_now(&params, &[]);
        params[1].1 = 4.0;
        memory.sync_now(&params, &[]);
        assert!(dir.file().exists());
        let (again, restored) = BoardMemory::open(dir.file(), |_| base());
        assert_eq!(value(&restored, "BATT_MONITOR"), Some(4.0));
        assert_eq!(value(&restored, "BATT_CAPACITY"), Some(3300.0));
        assert!(again.notes().is_empty());
        // Lo stesso file, una seconda volta: niente da dire e niente da riscrivere.
        let before = fs::read(dir.file()).unwrap();
        let (mut again, restored) = BoardMemory::open(dir.file(), |_| base());
        again.sync_now(&restored, &[]);
        assert_eq!(fs::read(dir.file()).unwrap(), before);
    }

    #[test]
    fn the_hidden_notch_group_is_kept_with_the_rest() {
        let dir = Scratch::new();
        let (mut memory, params) = BoardMemory::open(dir.file(), |_| base());
        memory.sync_now(&params, &[]);
        let hidden = vec![("INS_HNTCH_FREQ".to_string(), 123.0)];
        memory.sync_now(&params, &hidden);
        let (_, restored) = BoardMemory::open(dir.file(), |_| base());
        assert_eq!(value(&restored, "INS_HNTCH_FREQ"), Some(123.0));
    }

    #[test]
    fn unknown_names_and_non_finite_values_are_dropped_and_said() {
        let dir = Scratch::new();
        let text = "FOO,1\nBATT_CAPACITY,nan\nBATT_MONITOR,4\nBATT_MONITOR,5\n";
        fs::write(dir.file(), text).unwrap();
        let (memory, params) = BoardMemory::open(dir.file(), |_| base());
        assert_eq!(value(&params, "BATT_MONITOR"), Some(4.0));
        assert_eq!(value(&params, "BATT_CAPACITY"), Some(3300.0));
        assert_eq!(value(&params, "FOO"), None);
        assert_eq!(
            memory.notes(),
            ["Scartate 3 righe del file della scheda finta: 1 non è un parametro della scheda (FOO); 1 ha un valore che non è un numero finito (BATT_CAPACITY); 1 è ripetuta (BATT_MONITOR). Al prossimo salvataggio spariscono dal file."]
        );
        // Il file non si tocca finché non c'è un cambiamento.
        assert_eq!(fs::read_to_string(dir.file()).unwrap(), text);
    }

    #[test]
    fn several_dropped_rows_are_said_in_the_plural_with_the_names_listed() {
        let dir = Scratch::new();
        let names = ["A1", "A2", "A3", "A4", "A5", "A6", "A7"];
        let text: String = names.iter().map(|n| format!("{n},1\n")).collect();
        fs::write(dir.file(), text).unwrap();
        let (memory, _) = BoardMemory::open(dir.file(), |_| base());
        assert_eq!(
            memory.notes(),
            ["Scartate 7 righe del file della scheda finta: 7 non sono parametri della scheda (A1, A2, A3 e altri 4). Al prossimo salvataggio spariscono dal file."]
        );
    }

    #[test]
    fn a_burst_of_changes_is_written_at_most_every_write_period_and_the_last_value_lands() {
        let dir = Scratch::new();
        let (mut memory, mut params) = BoardMemory::open(dir.file(), |_| base());
        let t0 = Instant::now();
        memory.sync(&params, &[], t0);
        assert_eq!(memory.writes, 0, "la prima chiamata non scrive");
        assert_eq!(memory.next_due(), None);
        // Cinquanta cambiamenti in 50 ms: la prima scrittura subito, il resto aspetta.
        for i in 0..50u32 {
            params[1].1 = 100.0 + i as f32;
            memory.sync(&params, &[], t0 + Duration::from_millis(u64::from(i)));
        }
        assert_eq!(memory.writes, 1);
        let due = memory.next_due().expect("cambiamenti rimandati");
        assert_eq!(due, t0 + WRITE_EVERY);
        assert_eq!(
            fs::read_to_string(dir.file())
                .unwrap()
                .lines()
                .find(|l| l.starts_with("BATT_MONITOR")),
            Some("BATT_MONITOR,100")
        );
        // Prima della scadenza niente; alla scadenza l'ultimo valore.
        memory.sync(&params, &[], due - Duration::from_millis(1));
        assert_eq!(memory.writes, 1);
        memory.sync(&params, &[], due);
        assert_eq!(memory.writes, 2);
        assert_eq!(memory.next_due(), None);
        assert!(fs::read_to_string(dir.file())
            .unwrap()
            .contains("BATT_MONITOR,149\n"));
    }

    #[test]
    fn sync_now_writes_the_waiting_changes_at_once() {
        let dir = Scratch::new();
        let (mut memory, mut params) = BoardMemory::open(dir.file(), |_| base());
        let t0 = Instant::now();
        memory.sync(&params, &[], t0);
        params[1].1 = 1.0;
        memory.sync(&params, &[], t0);
        params[1].1 = 2.0;
        memory.sync(&params, &[], t0 + Duration::from_millis(1));
        assert!(memory.next_due().is_some());
        memory.sync_now(&params, &[]);
        assert_eq!(memory.next_due(), None);
        assert!(fs::read_to_string(dir.file())
            .unwrap()
            .contains("BATT_MONITOR,2\n"));
    }

    #[test]
    fn a_change_that_comes_back_before_the_write_is_not_written() {
        let dir = Scratch::new();
        let (mut memory, mut params) = BoardMemory::open(dir.file(), |_| base());
        let t0 = Instant::now();
        memory.sync(&params, &[], t0);
        params[1].1 = 1.0;
        memory.sync(&params, &[], t0);
        params[1].1 = 2.0;
        memory.sync(&params, &[], t0 + Duration::from_millis(1));
        params[1].1 = 1.0;
        memory.sync(&params, &[], t0 + Duration::from_millis(2));
        assert_eq!((memory.writes, memory.next_due()), (1, None));
    }

    #[test]
    fn leftover_temporary_files_of_an_interrupted_write_are_removed() {
        let dir = Scratch::new();
        let orphan = dir.0.join("scheda.parm.99-0.tmp");
        let other = dir.0.join("altro.parm.99-0.tmp");
        fs::write(&orphan, b"x").unwrap();
        fs::write(&other, b"x").unwrap();
        let _ = BoardMemory::open(dir.file(), |_| base());
        assert!(!orphan.exists());
        assert!(other.exists(), "i file degli altri non si toccano");
    }

    #[test]
    fn a_damaged_file_is_put_aside_and_the_board_starts_as_given() {
        for bytes in [
            &b"BATT_MONITOR,4\nquesta riga no\n"[..],
            &[0xff, 0xfe, 0x00, 0x9c][..],
        ] {
            let dir = Scratch::new();
            fs::write(dir.file(), bytes).unwrap();
            let (mut memory, params) = BoardMemory::open(dir.file(), |_| base());
            assert_eq!(params, base());
            let said = memory.notes().join(" | ");
            assert!(said.contains("scheda.parm.rovinato"), "{said}");
            assert!(said.contains("configurata"), "{said}");
            assert!(!dir.file().exists());
            assert_eq!(fs::read(dir.0.join("scheda.parm.rovinato")).unwrap(), bytes);
            // Si salva sul file nuovo; quello messo da parte non si tocca.
            let mut changed = params.clone();
            changed[0].1 = 5000.0;
            memory.sync_now(&params, &[]);
            memory.sync_now(&changed, &[]);
            assert!(dir.file().exists());
            assert_eq!(fs::read(dir.0.join("scheda.parm.rovinato")).unwrap(), bytes);
        }
    }

    #[test]
    fn a_second_damaged_file_does_not_replace_the_first_aside() {
        let dir = Scratch::new();
        fs::write(dir.0.join("scheda.parm.rovinato"), b"primo").unwrap();
        fs::write(dir.file(), b"secondo\n").unwrap();
        let (memory, _) = BoardMemory::open(dir.file(), |_| base());
        assert_eq!(
            fs::read(dir.0.join("scheda.parm.rovinato")).unwrap(),
            b"primo"
        );
        assert_eq!(
            fs::read(dir.0.join("scheda.parm.rovinato2")).unwrap(),
            b"secondo\n"
        );
        assert!(memory.notes().join(" ").contains("scheda.parm.rovinato2"));
    }

    #[test]
    fn a_file_that_cannot_be_opened_stops_the_saving() {
        let dir = Scratch::new();
        // Una cartella al posto del file: non si apre come file.
        fs::create_dir_all(dir.file()).unwrap();
        let (mut memory, params) = BoardMemory::open(dir.file(), |_| base());
        assert_eq!(params, base());
        assert!(memory.notes().join(" ").contains("non salva"));
        let mut changed = params.clone();
        changed[0].1 = 1.0;
        memory.sync_now(&params, &[]);
        memory.sync_now(&changed, &[]);
        assert!(dir.file().is_dir(), "niente scritto sopra");
    }

    #[test]
    fn a_failed_write_is_said_without_the_path_and_retried_at_the_next_change() {
        let dir = Scratch::new();
        // La cartella del file è un file: la scrittura non può riuscire.
        let blocker = dir.0.join("blocco");
        fs::write(&blocker, b"x").unwrap();
        let path = blocker.join("scheda.parm");
        let (mut memory, params) = BoardMemory::open(path.clone(), |_| base());
        let mut changed = params.clone();
        changed[0].1 = 1.0;
        memory.sync_now(&params, &[]);
        memory.sync_now(&changed, &[]);
        let said = memory.notes().join(" | ");
        assert!(
            said.contains("Salvataggio della scheda finta non riuscito"),
            "{said}"
        );
        assert!(!said.contains("blocco"), "il percorso non c'è: {said}");
        // Il posto torna scrivibile: al cambiamento dopo la frase sparisce e il file nasce.
        fs::remove_file(&blocker).unwrap();
        fs::create_dir_all(&blocker).unwrap();
        changed[0].1 = 2.0;
        memory.sync_now(&changed, &[]);
        assert!(memory.notes().is_empty(), "{:?}", memory.notes());
        assert!(path.exists());
    }

    #[test]
    fn the_failed_write_names_the_file_and_has_no_os_error_suffix() {
        let dir = Scratch::new();
        let blocker = dir.0.join("blocco");
        fs::write(&blocker, b"x").unwrap();
        let (mut memory, params) = BoardMemory::open(blocker.join("scheda.parm"), |_| base());
        let mut changed = params.clone();
        changed[0].1 = 1.0;
        memory.sync_now(&params, &[]);
        memory.sync_now(&changed, &[]);
        let said = memory.notes();
        assert_eq!(said.len(), 1, "{said:?}");
        assert!(
            said[0].contains("non riuscito in scheda.parm ("),
            "{said:?}"
        );
        assert!(!said[0].contains("os error"), "{said:?}");
        assert!(said[0].ends_with("i parametri non ci saranno."), "{said:?}");
        let reason = io::Error::from_raw_os_error(5);
        assert!(!system_reason(&reason).contains("os error"));
        assert!(!system_reason(&reason).ends_with('.'));
        let plain = io::Error::other("rifiutata");
        assert_eq!(system_reason(&plain), "rifiutata");
    }

    #[test]
    fn the_shown_phrases_follow_the_writes_without_the_memory_lock() {
        let dir = Scratch::new();
        let blocker = dir.0.join("blocco");
        fs::write(&blocker, b"x").unwrap();
        let (mut memory, params) = BoardMemory::open(blocker.join("scheda.parm"), |_| base());
        let shown = memory.shown();
        assert!(shown.lock().unwrap().is_empty());
        let mut changed = params.clone();
        changed[0].1 = 1.0;
        memory.sync_now(&params, &[]);
        memory.sync_now(&changed, &[]);
        assert_eq!(*shown.lock().unwrap(), memory.notes());
        assert_eq!(shown.lock().unwrap().len(), 1);
    }

    #[test]
    fn one_dropped_row_is_said_in_the_singular_and_two_kinds_in_one_sentence() {
        let dir = Scratch::new();
        fs::write(dir.file(), "FOO,1\n").unwrap();
        let (memory, _) = BoardMemory::open(dir.file(), |_| base());
        assert_eq!(
            memory.notes(),
            ["Scartata 1 riga del file della scheda finta: 1 non è un parametro della scheda (FOO). Al prossimo salvataggio sparisce dal file."]
        );
        fs::write(dir.file(), "FOO,1\nBAR,2\nBATT_CAPACITY,inf\n").unwrap();
        let (memory, _) = BoardMemory::open(dir.file(), |_| base());
        assert_eq!(
            memory.notes(),
            ["Scartate 3 righe del file della scheda finta: 2 non sono parametri della scheda (FOO, BAR); 1 ha un valore che non è un numero finito (BATT_CAPACITY). Al prossimo salvataggio spariscono dal file."]
        );
    }
}
