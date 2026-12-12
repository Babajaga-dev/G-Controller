//! I file dei parametri: salvare i valori della scheda, caricare un file nelle
//! modifiche e confrontarlo con la scheda; gli avvisi che ne seguono. Le finestre di
//! sistema per scegliere il file girano su un thread loro, che legge o scrive anche
//! il file: l'interfaccia continua a disegnarsi e il collegamento, che ha i suoi
//! thread, non si ferma. La finestra ha come genitrice quella di G-Controller, così
//! si apre davanti.

use std::io;
use std::path::Path;
use std::sync::mpsc::{self, Receiver, TryRecvError};
use std::thread;
use std::time::SystemTime;

use chrono::{DateTime, Local};
use eframe::egui::{self, vec2, Align2, Button, Context, Grid, Label, RichText, ScrollArea, Ui};
use gc_core::params::file::{compare, write_param_file, ParseError};
use gc_core::params::meta::MetaDb;
use gc_core::params::{Download, ParamStore};
use gc_core::text::it_num;
use rfd::FileDialog;

use super::edits::{check_value, locked, protected, range_warning, FORMAT_LOCK};
use crate::fmt::MISSING;
use crate::theme::{Face, Tokens};
use crate::widgets::ShowSettled;
use crate::widgets::{self, Icon};

/// I nomi elencati per intero in un avviso; gli altri si contano e l'elenco intero
/// sta nel suggerimento.
const LIST_MAX: usize = 8;

/// Il tono di un avviso: colore e icona della legenda.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Tone {
    Ok,
    Warn,
    Bad,
}

/// Un elenco di nomi che l'utente apre sotto l'avviso.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct NameList {
    /// Il titolo dell'elenco chiuso, con il numero.
    pub title: String,
    pub names: Vec<String>,
}

/// L'esito di un'operazione su un file, a schermo sotto la barra degli strumenti.
#[derive(Debug, Clone, PartialEq)]
pub struct Notice {
    pub tone: Tone,
    pub text: String,
    /// Tutti i nomi, quando `text` elenca solo i primi.
    pub more: Option<String>,
    /// Un elenco da aprire sotto l'avviso.
    pub list: Option<NameList>,
}

impl Notice {
    pub fn new(tone: Tone, text: String) -> Notice {
        Notice {
            tone,
            text,
            more: None,
            list: None,
        }
    }
}

/// Quando sono stati letti i valori della scheda: data e ora locali.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ReadAt {
    /// GG/MM/AAAA.
    pub date: String,
    /// HH:MM:SS.
    pub clock: String,
}

impl ReadAt {
    pub fn of(at: SystemTime) -> ReadAt {
        let local = DateTime::<Local>::from(at);
        ReadAt {
            date: local.format("%d/%m/%Y").to_string(),
            clock: local.format("%H:%M:%S").to_string(),
        }
    }
}

/// Il tempo dei valori della scheda, detto come lo dicono tutti i testi della pagina:
/// l'ora in cui è finito lo scaricamento (`when`: "alle T" o "il D alle T"), e che i
/// valori confermati da una scrittura dopo sono più nuovi. La pagina tiene i valori
/// dello scaricamento aggiornati dalle riletture: "letti alle T" sarebbe falso dopo
/// una scrittura confermata.
pub fn downloaded(when: &str) -> String {
    format!("scaricamento finito {when}, con le scritture confermate dopo")
}

/// "alle T", per `downloaded`.
pub fn at_clock(clock: &str) -> String {
    format!("alle {clock}")
}

/// Che cosa si può fare con i file, secondo lo scaricamento dei parametri.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FileTools {
    /// Perché Carica e Confronta sono spenti; `None` se si possono usare.
    pub read: Option<String>,
    /// Salva: il motivo se è spento; acceso, `None` con i valori aggiornati o l'ora
    /// in cui sono stati letti i valori, non più aggiornati, che salva.
    pub save: Result<Option<ReadAt>, String>,
}

/// Carica e Confronta chiedono la lettura completa, con zero parametri mancanti: con
/// una parte dei parametri un file direbbe "non sulla scheda" per quelli non ancora
/// arrivati. Salva chiede lo stesso, oppure, a collegamento perso (`Stale`), che
/// l'ultima lettura fosse completa e che la sua ora si sappia, per scriverla.
pub fn file_tools(state: &Download, missing: Option<usize>, read_at: Option<&ReadAt>) -> FileTools {
    let read = match state {
        Download::Complete if missing == Some(0) => None,
        Download::Idle => Some("nessun parametro letto dalla scheda".to_string()),
        Download::Running { received, total } if *total > 0 => {
            Some(format!("lettura in corso ({received} di {total})"))
        }
        Download::Running { .. } => Some("lettura in corso".to_string()),
        Download::Incomplete { total: 0, .. } => {
            Some("nessun parametro ricevuto dalla scheda".to_string())
        }
        Download::Complete | Download::Incomplete { .. } => Some(match missing {
            Some(1) => "lettura incompleta, 1 parametro non ricevuto".to_string(),
            Some(n) => format!("lettura incompleta, {n} parametri non ricevuti"),
            None => "lettura incompleta".to_string(),
        }),
        Download::Stale => Some("parametri non aggiornati, collegamento perso".to_string()),
    };
    let save = match (state, &read) {
        (_, None) => Ok(None),
        (Download::Stale, Some(_)) if missing == Some(0) => match read_at {
            Some(at) => Ok(Some(at.clone())),
            None => Err("parametri non aggiornati e ora della lettura non nota".to_string()),
        },
        (Download::Stale, Some(_)) => {
            Err("parametri non aggiornati e ultima lettura incompleta".to_string())
        }
        (_, Some(why)) => Err(why.clone()),
    };
    FileTools { read, save }
}

/// La riga accanto ai pulsanti dei file quando qualcuno è spento, con il motivo;
/// `None` quando si usano tutti.
pub fn tools_note(tools: &FileTools) -> Option<String> {
    let read = tools.read.as_ref()?;
    Some(match &tools.save {
        Err(why) if why == read => format!("Carica, Confronta e Salva sono spenti: {read}."),
        Err(why) => format!("Carica e Confronta sono spenti: {read}. Salva è spento: {why}."),
        Ok(Some(at)) => format!(
            "Carica e Confronta sono spenti: {read}. Salva scrive i valori della scheda ({}).",
            downloaded(&at_clock(&at.clock))
        ),
        Ok(None) => format!("Carica e Confronta sono spenti: {read}."),
    })
}

/// I primi `LIST_MAX` nomi e quanti ne restano; con l'elenco intero se è accorciato.
fn name_list(names: &[String]) -> (String, Option<String>) {
    if names.len() <= LIST_MAX {
        return (names.join(", "), None);
    }
    let shown = names[..LIST_MAX].join(", ");
    let rest = names.len() - LIST_MAX;
    (format!("{shown} e altri {rest}"), Some(names.join(", ")))
}

/// Gli elenchi interi accorciati nel testo di un avviso, uno per riga con il suo titolo.
fn more_lines(lists: &[(&str, Option<String>)]) -> Option<String> {
    let lines: Vec<String> = lists
        .iter()
        .filter_map(|(title, full)| full.as_ref().map(|f| format!("{title}: {f}")))
        .collect();
    (!lines.is_empty()).then(|| lines.join("\n"))
}

/// Il testo del file con i valori della scheda e, in ordine alfabetico, i nomi dei
/// valori non finiti, che `write_param_file` lascia fuori. Con `stale` (valori letti
/// prima che il collegamento si perdesse) la prima riga è un commento con la data e
/// l'ora della lettura.
pub fn save_text(store: &ParamStore, stale: Option<&ReadAt>) -> (String, Vec<String>) {
    let skipped = store
        .iter()
        .filter(|p| !p.value.is_finite())
        .map(|p| p.name.clone())
        .collect();
    let mut text = String::new();
    if let Some(at) = stale {
        let when = format!("il {} alle {}", at.date, at.clock);
        text += &format!(
            "# Valori della scheda ({}), poi il collegamento si è perso: possono non \
             essere quelli attuali della scheda\n",
            downloaded(&when)
        );
    }
    text += &write_param_file(store.iter().map(|p| (p.name.as_str(), p.value)));
    (text, skipped)
}

/// L'avviso dopo il salvataggio di `saved` parametri in `file`, con i valori non
/// finiti rimasti fuori e, per valori non aggiornati, l'ora in cui sono stati letti.
pub fn saved_notice(file: &str, saved: usize, skipped: &[String], stale: Option<&str>) -> Notice {
    let mut text = match saved {
        1 => format!("Salvato 1 parametro in {file}."),
        n => format!("Salvati {n} parametri in {file}."),
    };
    if let Some(clock) = stale {
        text += &format!(
            " Sono i valori della scheda ({}), prima che il collegamento si perdesse: la \
             scheda può averne di diversi.",
            downloaded(&at_clock(clock))
        );
    }
    if skipped.is_empty() {
        let tone = if stale.is_some() {
            Tone::Warn
        } else {
            Tone::Ok
        };
        return Notice::new(tone, text);
    }
    let (names, more) = name_list(skipped);
    text += &match skipped.len() {
        1 => format!(" 1 valore non finito non è stato salvato: {names}."),
        n => format!(" {n} valori non finiti non sono stati salvati: {names}."),
    };
    Notice {
        more,
        ..Notice::new(Tone::Warn, text)
    }
}

/// Un file letto, confrontato con la scheda: niente di questo si scrive.
#[derive(Debug, Default, PartialEq)]
pub struct Loaded {
    /// Le modifiche: i valori del file diversi da quelli della scheda.
    pub edits: Vec<(String, f32)>,
    /// I valori diversi che non si possono mandare, con il motivo di `check_value`.
    pub invalid: Vec<(String, f32, String)>,
    /// I nomi del file che la scheda non ha.
    pub unknown: Vec<String>,
    /// I parametri diversi di sola lettura o volatili: non si propongono mai.
    pub excluded: Vec<String>,
    /// Il file ha `FORMAT_VERSION` diverso da quello della scheda: escluso con la sua
    /// frase (`edits::FORMAT_LOCK`).
    pub format: bool,
    /// Le modifiche fuori dall'intervallo dei metadati, che hanno il loro avviso.
    pub warned: Vec<String>,
}

/// Confronta il file con la scheda: ogni valore diverso diventa una modifica, o un
/// valore non valido se non si può mandare; `FORMAT_VERSION` e i parametri di sola
/// lettura o volatili restano fuori.
pub fn load(store: &ParamStore, meta: &MetaDb, file: &[(String, f32)]) -> Loaded {
    let diff = compare(store, file);
    let mut loaded = Loaded {
        unknown: diff.only_file,
        ..Loaded::default()
    };
    for (name, _, wanted) in diff.changed {
        // `compare` mette tra i diversi solo nomi che la scheda ha.
        let Some(p) = store.get(&name) else {
            continue;
        };
        if protected(&name) {
            loaded.format = true;
            continue;
        }
        if locked(&name, meta.get(&name)) {
            loaded.excluded.push(name);
            continue;
        }
        match check_value(wanted, p.kind) {
            Ok(v) => {
                if range_warning(v, meta.get(&name)).is_some() {
                    loaded.warned.push(name.clone());
                }
                loaded.edits.push((name, v));
            }
            Err(why) => loaded.invalid.push((name, wanted, why)),
        }
    }
    loaded
}

/// L'avviso dopo il caricamento di `file`. `replaced` dice se c'erano modifiche non
/// scritte, che il file ha sostituito.
pub fn loaded_notice(file: &str, loaded: &Loaded, replaced: bool) -> Notice {
    let mut text = match loaded.edits.len() {
        0 if loaded.invalid.is_empty() && loaded.excluded.is_empty() && !loaded.format => {
            format!("{file} ha gli stessi valori della scheda: nessuna modifica.")
        }
        0 => format!("{file}: nessuna modifica da scrivere."),
        1 => format!("{file}: 1 modifica da scrivere; sulla scheda non è stato scritto niente."),
        n => format!("{file}: {n} modifiche da scrivere; sulla scheda non è stato scritto niente."),
    };
    if replaced {
        text += " Le modifiche non scritte di prima sono state sostituite.";
    }
    let invalid: Vec<String> = loaded.invalid.iter().map(|(n, _, _)| n.clone()).collect();
    let (invalid_names, invalid_more) = name_list(&invalid);
    text += &match invalid.len() {
        0 => String::new(),
        1 => format!(" 1 valore del file non si può usare, è in rosso nella tabella: {invalid_names}."),
        n => format!(
            " {n} valori del file non si possono usare, sono in rosso nella tabella: {invalid_names}."
        ),
    };
    let (unknown_names, unknown_more) = name_list(&loaded.unknown);
    text += &match loaded.unknown.len() {
        0 => String::new(),
        1 => format!(" 1 parametro del file non è sulla scheda: {unknown_names}."),
        n => format!(" {n} parametri del file non sono sulla scheda: {unknown_names}."),
    };
    text += &match loaded.warned.len() {
        0 => String::new(),
        1 => " 1 modifica è fuori dall'intervallo dei metadati: l'avviso è nella riga.".to_string(),
        n => format!(
            " {n} modifiche sono fuori dall'intervallo dei metadati: l'avviso è nella riga."
        ),
    };
    text += &match loaded.excluded.len() {
        0 => String::new(),
        1 => " 1 parametro diverso è di sola lettura o volatile ed è stato escluso: la \
               scheda lo imposta da sé."
            .to_string(),
        n => format!(
            " {n} parametri diversi sono di sola lettura o volatili e sono stati esclusi: \
             la scheda li imposta da sé."
        ),
    };
    if loaded.format {
        text += &format!(" 1 parametro protetto diverso è stato escluso. {FORMAT_LOCK}.");
    }
    let tone = if loaded.invalid.is_empty() && loaded.unknown.is_empty() && !loaded.format {
        Tone::Ok
    } else {
        Tone::Warn
    };
    let more = more_lines(&[
        ("Valori non validi", invalid_more),
        ("Non sulla scheda", unknown_more),
    ]);
    let list = (!loaded.excluded.is_empty()).then(|| NameList {
        title: format!(
            "Esclusi, di sola lettura o volatili ({})",
            loaded.excluded.len()
        ),
        names: loaded.excluded.clone(),
    });
    Notice {
        tone,
        text,
        more,
        list,
    }
}

/// L'avviso delle modifiche proposte da un'altra pagina (`from`, il suo titolo),
/// prese come un file caricato: quante sono e che cosa fare; i valori che non si
/// possono usare e i nomi che la scheda non ha, contati.
pub fn handoff_notice(loaded: &Loaded, from: &str) -> Notice {
    let mut text = match loaded.edits.len() {
        0 => format!("Le proposte di «{from}» non cambiano niente sulla scheda"),
        1 => format!("1 modifica proposta da «{from}»: controllala e scrivi sulla scheda"),
        n => format!("{n} modifiche proposte da «{from}»: controllale e scrivi sulla scheda"),
    };
    let invalid: Vec<String> = loaded.invalid.iter().map(|(n, _, _)| n.clone()).collect();
    let (invalid_names, invalid_more) = name_list(&invalid);
    text += &match invalid.len() {
        0 => String::new(),
        1 => format!(". 1 valore non si può usare, è in rosso nella tabella: {invalid_names}"),
        n => format!(
            ". {n} valori non si possono usare, sono in rosso nella tabella: {invalid_names}"
        ),
    };
    let (unknown_names, unknown_more) = name_list(&loaded.unknown);
    text += &match loaded.unknown.len() {
        0 => String::new(),
        1 => format!(". 1 parametro non è sulla scheda: {unknown_names}"),
        n => format!(". {n} parametri non sono sulla scheda: {unknown_names}"),
    };
    let tone = if invalid.is_empty() && loaded.unknown.is_empty() {
        Tone::Ok
    } else {
        Tone::Warn
    };
    Notice {
        tone,
        text,
        more: more_lines(&[
            ("Valori non validi", invalid_more),
            ("Non sulla scheda", unknown_more),
        ]),
        list: None,
    }
}

/// L'avviso delle proposte di `from` arrivate mentre una scrittura è in corso: non
/// entrano, perché sostituirebbero le modifiche che si stanno scrivendo.
pub fn handoff_busy_notice(from: &str) -> Notice {
    Notice::new(
        Tone::Bad,
        format!(
            "Le modifiche proposte da «{from}» non sono entrate: una scrittura è in corso. \
             Riproponile quando è finita."
        ),
    )
}

/// L'avviso di un file arrivato mentre una scrittura è in corso: non si carica,
/// perché sostituirebbe le modifiche che si stanno scrivendo.
pub fn busy_notice(file: &str) -> Notice {
    Notice::new(
        Tone::Bad,
        format!("{file} non è stato caricato: una scrittura è in corso. Riprova quando è finita."),
    )
}

/// L'avviso delle modifiche di parametri che la scheda, letta di nuovo, non ha più:
/// restano fuori dalla tabella e dalla scrittura finché l'utente non le toglie.
pub fn orphans_notice(names: &[String]) -> Notice {
    let (list, more) = name_list(names);
    let text = match names.len() {
        1 => format!("1 modifica per un parametro che la scheda non ha più: {list}."),
        n => format!("{n} modifiche per parametri che la scheda non ha più: {list}."),
    };
    Notice {
        more,
        ..Notice::new(Tone::Warn, text)
    }
}

/// L'avviso di un file scelto quando la lettura dei parametri non lo permette più
/// (cambiata mentre la finestra era aperta): non si carica e non si confronta.
pub fn late_notice(file: &str, reading: Reading, why: &str) -> Notice {
    let what = match reading {
        Reading::Load => "non è stato caricato",
        Reading::Compare => "non è stato confrontato",
    };
    Notice::new(Tone::Bad, format!("{file} {what}: {why}."))
}

/// L'avviso di una finestra dei file che non si è potuta aprire: il thread non è
/// partito.
pub fn spawn_failed_notice(e: &io::Error) -> Notice {
    Notice::new(
        Tone::Bad,
        format!("Impossibile aprire la finestra dei file: {e}. Riprova."),
    )
}

/// L'avviso delle modifiche tolte perché la scheda collegata non è più quella a cui
/// erano destinate; `cause` dice perché, con la maiuscola. `None` se non c'era niente
/// da togliere.
pub fn dropped_notice(cause: &str, dropped: usize, compared: bool) -> Option<Notice> {
    let mut text = match dropped {
        0 if !compared => return None,
        0 => format!("{cause}."),
        1 => format!("{cause}: 1 modifica non scritta è stata tolta."),
        n => format!("{cause}: {n} modifiche non scritte sono state tolte."),
    };
    if compared {
        text += " Il confronto con il file è stato chiuso.";
    }
    Some(Notice::new(Tone::Warn, text))
}

/// Che cosa si fa con il file aperto.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Reading {
    /// I suoi valori diventano modifiche.
    Load,
    /// Si confronta con la scheda.
    Compare,
}

/// L'avviso di un file che non si legge: la riga sbagliata, o le due righe dello
/// stesso parametro, dal testo di `ParseError`.
pub fn unreadable_notice(file: &str, e: &ParseError, reading: Reading) -> Notice {
    let after = match reading {
        Reading::Load => "Nessuna modifica caricata.",
        Reading::Compare => "Nessun confronto.",
    };
    Notice::new(Tone::Bad, format!("{file}: {e}. {after}"))
}

/// Il lavoro della finestra di sistema.
pub enum Job {
    Open(Reading),
    /// Salvare `text`, con `saved` parametri e i nomi dei valori non finiti lasciati
    /// fuori; `stale` è l'ora della lettura di valori non più aggiornati.
    Save {
        text: String,
        saved: usize,
        skipped: Vec<String>,
        stale: Option<String>,
    },
}

/// Come è finita la finestra di sistema.
pub enum Done {
    Opened {
        reading: Reading,
        file: String,
        text: String,
    },
    /// Salvato, o un errore di lettura o di scrittura: l'avviso da mostrare.
    Notice(Notice),
    /// L'utente ha chiuso la finestra senza scegliere.
    Cancelled,
}

/// Una finestra di sistema aperta, con il suo thread.
pub struct Dialog {
    done: Receiver<Done>,
    /// È la finestra per caricare un file nelle modifiche.
    pub loading: bool,
}

impl Dialog {
    /// Apre la finestra su un thread suo, davanti a `parent`; alla fine ridisegna
    /// l'interfaccia. Se il thread non parte, l'avviso da mostrare.
    pub fn open(ctx: &Context, parent: &eframe::Frame, job: Job) -> Result<Dialog, Notice> {
        let loading = matches!(job, Job::Open(Reading::Load));
        let window = match &job {
            Job::Open(Reading::Load) => dialog("Carica i parametri da un file"),
            Job::Open(Reading::Compare) => dialog("Confronta la scheda con un file"),
            Job::Save { .. } => dialog("Salva i parametri della scheda").set_file_name(format!(
                "parametri_{}.parm",
                Local::now().format("%Y-%m-%d")
            )),
        }
        .set_parent(parent);
        let (tx, done) = mpsc::channel();
        let ctx = ctx.clone();
        thread::Builder::new()
            .name("gc-file-dialog".into())
            .spawn(move || {
                // Se la pagina non aspetta più l'esito non resta niente da dire.
                let _ = tx.send(run(job, window));
                ctx.request_repaint();
            })
            .map_err(|e| spawn_failed_notice(&e))?;
        Ok(Dialog { done, loading })
    }

    /// L'esito, quando la finestra è chiusa.
    pub fn poll(&self) -> Option<Done> {
        match self.done.try_recv() {
            Ok(done) => Some(done),
            Err(TryRecvError::Empty) => None,
            Err(TryRecvError::Disconnected) => Some(Done::Notice(Notice::new(
                Tone::Bad,
                "La finestra dei file si è chiusa senza un esito.".to_string(),
            ))),
        }
    }
}

fn dialog(title: &str) -> FileDialog {
    FileDialog::new()
        .set_title(title)
        .add_filter("File dei parametri", &["parm", "param", "txt"])
        .add_filter("Tutti i file", &["*"])
}

fn file_name(path: &Path) -> String {
    path.file_name().map_or_else(
        || path.display().to_string(),
        |n| n.to_string_lossy().into_owned(),
    )
}

/// Il lavoro del thread: la finestra `window` e la lettura o la scrittura del file.
fn run(job: Job, window: FileDialog) -> Done {
    match job {
        Job::Open(reading) => {
            let Some(path) = window.pick_file() else {
                return Done::Cancelled;
            };
            let file = file_name(&path);
            match std::fs::read(&path).map(String::from_utf8) {
                Ok(Ok(text)) => Done::Opened {
                    reading,
                    file,
                    text,
                },
                Ok(Err(_)) => Done::Notice(Notice::new(
                    Tone::Bad,
                    format!("{file} non è un file di testo UTF-8."),
                )),
                Err(e) => Done::Notice(Notice::new(
                    Tone::Bad,
                    format!("Impossibile leggere {file}: {e}"),
                )),
            }
        }
        Job::Save {
            text,
            saved,
            skipped,
            stale,
        } => {
            let Some(path) = window.save_file() else {
                return Done::Cancelled;
            };
            let file = file_name(&path);
            match std::fs::write(&path, text) {
                Ok(()) => Done::Notice(saved_notice(&file, saved, &skipped, stale.as_deref())),
                Err(e) => Done::Notice(Notice::new(
                    Tone::Bad,
                    format!("Impossibile salvare {file}: {e}"),
                )),
            }
        }
    }
}

/// Un confronto da mostrare: il file, le differenze con la scheda in quel momento e
/// l'ora in cui la scheda ha dato i suoi valori.
#[derive(Debug, PartialEq)]
pub struct Comparison {
    pub file: String,
    /// I valori diversi che un caricamento proporrebbe: nome, scheda, file.
    pub changed: Vec<(String, f32, f32)>,
    /// I valori diversi che non si modificano da qui (`edits::locked`: protetti, di
    /// sola lettura o volatili), che non si propongono mai.
    pub locked: Vec<(String, f32, f32)>,
    pub only_board: Vec<String>,
    pub only_file: Vec<String>,
    /// L'ora in cui è finito lo scaricamento dei valori "Sulla scheda", HH:MM:SS o
    /// "—". Dopo, le scritture confermate li hanno aggiornati uno per uno.
    pub read_at: String,
}

impl Comparison {
    pub fn new(
        store: &ParamStore,
        meta: &MetaDb,
        file: String,
        params: &[(String, f32)],
        read_at: Option<String>,
    ) -> Comparison {
        let diff = compare(store, params);
        let (fixed, changed) = diff
            .changed
            .into_iter()
            .partition(|(name, _, _)| locked(name, meta.get(name)));
        Comparison {
            file,
            changed,
            locked: fixed,
            only_board: diff.only_board,
            only_file: diff.only_file,
            read_at: read_at.unwrap_or_else(|| MISSING.to_string()),
        }
    }

    /// La frase in cima alla finestra. I valori della scheda sono quelli dello
    /// scaricamento con le scritture confermate dopo: l'ora è detta come quella dello
    /// scaricamento, così la frase resta vera anche dopo una scrittura.
    pub fn summary(&self) -> String {
        format!(
            "{} confrontato con i valori della scheda ({}): {} diversi, {} che non si \
             modificano da qui, {} solo sulla scheda, {} solo nel file.",
            self.file,
            downloaded(&at_clock(&self.read_at)),
            self.changed.len(),
            self.locked.len(),
            self.only_board.len(),
            self.only_file.len()
        )
    }
}

/// Quanto la finestra del confronto aggiunge in altezza al suo contenuto: la barra del
/// titolo, i margini, e lo spazio libero sopra e sotto.
const WINDOW_CHROME: f32 = 96.0;

/// La finestra del confronto con le liste; `false` quando l'utente la chiude.
pub fn comparison_window(ctx: &Context, t: &Tokens, c: &Comparison) -> bool {
    let mut open = true;
    let mut close = false;
    // Sotto il posto della fascia d'allarme (`dialog_room`): la finestra ci sta intera, e
    // le liste scorrono dentro.
    let screen = crate::app::dialog_room(ctx);
    let id = egui::Id::NULL.with("param-compare");
    // «Chiudi» spostato con la finestra sotto il puntatore ha la guardia della fascia.
    let guard = crate::app::window_guard(ctx, t, id);
    let title = RichText::new("Confronto con un file")
        .font(Face::Semibold.font(15.5))
        .color(t.tx);
    egui::Window::new(title)
        .id(id)
        .open(&mut open)
        .collapsible(false)
        // Misura fissa, senza bordi trascinabili: DESIGN.md non chiede di
        // ridimensionarla, e un bordo con la freccia che non sposta niente inganna.
        .resizable(false)
        .pivot(Align2::CENTER_CENTER)
        .default_pos(screen.center())
        .constrain_to(screen)
        .fixed_size(vec2(
            560.0f32.min((screen.width() - 80.0).max(320.0)),
            460.0f32.min((screen.height() - WINDOW_CHROME).max(0.0)),
        ))
        .show(ctx, |ui| {
            ui.add(
                Label::new(
                    RichText::new(c.summary())
                        .font(Face::Body.font(13.0))
                        .color(t.tx2),
                )
                .wrap(),
            );
            ui.add_space(6.0);
            ScrollArea::vertical()
                .id_salt("param-compare-lists")
                .auto_shrink([false, true])
                .min_scrolled_height(0.0)
                .max_height((ui.available_height() - 44.0).max(0.0))
                .show_settled(ui, |ui| {
                    section(ui, t, "Diversi", c.changed.len());
                    if c.changed.is_empty() {
                        none(ui, t);
                    } else {
                        changed(ui, t, "param-compare-changed", &c.changed);
                    }
                    section(
                        ui,
                        t,
                        "Diversi, che non si modificano da qui",
                        c.locked.len(),
                    );
                    if c.locked.is_empty() {
                        none(ui, t);
                    } else {
                        ui.horizontal_top(|ui| {
                            ui.spacing_mut().item_spacing.x = 6.0;
                            widgets::icon(ui, Icon::Lock, 14.0, t.tx2);
                            ui.add(
                                Label::new(
                                    RichText::new(
                                        "Protetti (FORMAT_VERSION), di sola lettura o \
                                         volatili: un caricamento non li propone.",
                                    )
                                    .font(Face::Body.font(13.0))
                                    .color(t.tx2),
                                )
                                .wrap(),
                            );
                        });
                        ui.add_space(4.0);
                        changed(ui, t, "param-compare-locked", &c.locked);
                    }
                    names(ui, t, "Solo sulla scheda", &c.only_board);
                    names(ui, t, "Solo nel file", &c.only_file);
                });
            ui.add_space(8.0);
            let clicked = ui
                .add(Button::new("Chiudi").min_size(vec2(0.0, 32.0)))
                .clicked();
            if guard.take(ui.ctx(), clicked) {
                close = true;
            }
        });
    open && !close
}

/// I parametri diversi: nome, valore sulla scheda, valore nel file.
fn changed(ui: &mut Ui, t: &Tokens, id: &str, list: &[(String, f32, f32)]) {
    Grid::new(id)
        .num_columns(3)
        .spacing(vec2(18.0, 6.0))
        .show(ui, |ui| {
            for head in ["Nome", "Sulla scheda", "Nel file"] {
                ui.label(widgets::caps_label(t, head));
            }
            ui.end_row();
            for (name, board, file) in list {
                let cell = |text: String, face: Face, color| {
                    RichText::new(text).font(face.font(12.5)).color(color)
                };
                ui.label(cell(name.clone(), Face::NumStrong, t.tx));
                ui.label(cell(it_num(*board), Face::Num, t.tx));
                ui.label(cell(it_num(*file), Face::Num, t.tx));
                ui.end_row();
            }
        });
}

fn section(ui: &mut Ui, t: &Tokens, title: &str, count: usize) {
    ui.add_space(10.0);
    ui.horizontal(|ui| {
        ui.label(widgets::caps_label(t, title));
        ui.label(
            RichText::new(count.to_string())
                .font(Face::Num.font(11.5))
                .color(t.tx3),
        );
    });
    ui.add_space(4.0);
}

fn none(ui: &mut Ui, t: &Tokens) {
    ui.label(
        RichText::new("Nessuno")
            .font(Face::Body.font(13.0))
            .color(t.tx3),
    );
}

fn names(ui: &mut Ui, t: &Tokens, title: &str, list: &[String]) {
    section(ui, t, title, list.len());
    if list.is_empty() {
        none(ui, t);
        return;
    }
    ui.horizontal_wrapped(|ui| {
        ui.spacing_mut().item_spacing = vec2(14.0, 6.0);
        for name in list {
            ui.label(RichText::new(name).font(Face::Num.font(12.0)).color(t.tx));
        }
    });
}

#[cfg(test)]
mod tests {
    use gc_core::params::file::parse_param_file;
    use mavlink::dialects::ardupilotmega::MavParamType;

    use super::*;
    use crate::pages::parametri::{store_from, store_with};

    #[test]
    fn saving_leaves_out_non_finite_values_and_says_which() {
        let store = store_from(&[
            ("A".to_string(), 1.0),
            ("B".to_string(), f32::NAN),
            ("C".to_string(), f32::INFINITY),
            ("D".to_string(), 2.5),
        ]);
        let (text, skipped) = save_text(&store, None);
        assert_eq!(text, "A,1\nD,2.5\n");
        assert_eq!(skipped, ["B", "C"]);
        let notice = saved_notice("scheda.parm", 2, &skipped, None);
        assert_eq!(notice.tone, Tone::Warn);
        assert_eq!(
            notice.text,
            "Salvati 2 parametri in scheda.parm. 2 valori non finiti non sono stati salvati: B, C."
        );
        let one = saved_notice("scheda.parm", 3, &skipped[..1], None);
        assert_eq!(
            one.text,
            "Salvati 3 parametri in scheda.parm. 1 valore non finito non è stato salvato: B."
        );
    }

    #[test]
    fn saving_finite_values_is_a_plain_confirmation() {
        let store = store_from(&[("A".to_string(), 1.0), ("B".to_string(), -0.5)]);
        let (text, skipped) = save_text(&store, None);
        assert_eq!(text, "A,1\nB,-0.5\n");
        assert!(skipped.is_empty());
        let notice = saved_notice("scheda.parm", 2, &skipped, None);
        assert_eq!(notice.tone, Tone::Ok);
        assert_eq!(notice.text, "Salvati 2 parametri in scheda.parm.");
    }

    fn at() -> ReadAt {
        ReadAt {
            date: "01/12/2026".to_string(),
            clock: "14:58:03".to_string(),
        }
    }

    #[test]
    fn stale_values_are_saved_with_the_read_time_in_the_file_and_the_notice() {
        let store = store_from(&[("A".to_string(), 1.0)]);
        let (text, _) = save_text(&store, Some(&at()));
        assert_eq!(
            text,
            "# Valori della scheda (scaricamento finito il 01/12/2026 alle 14:58:03, con le \
             scritture confermate dopo), poi il collegamento si è perso: possono non essere \
             quelli attuali della scheda\nA,1\n"
        );
        // Il commento non cambia quello che il file dice.
        assert_eq!(parse_param_file(&text).unwrap(), [("A".to_string(), 1.0)]);
        let notice = saved_notice("vecchi.parm", 1, &[], Some("14:58:03"));
        assert_eq!(notice.tone, Tone::Warn);
        assert_eq!(
            notice.text,
            "Salvato 1 parametro in vecchi.parm. Sono i valori della scheda (scaricamento \
             finito alle 14:58:03, con le scritture confermate dopo), prima che il \
             collegamento si perdesse: la scheda può averne di diversi."
        );
    }

    #[test]
    fn the_file_tools_follow_the_download() {
        let complete = file_tools(&Download::Complete, Some(0), Some(&at()));
        assert_eq!(
            complete,
            FileTools {
                read: None,
                save: Ok(None)
            }
        );
        assert_eq!(tools_note(&complete), None);

        let running = Download::Running {
            received: 300,
            total: 1000,
        };
        let tools = file_tools(&running, Some(700), Some(&at()));
        assert_eq!(
            tools.read.as_deref(),
            Some("lettura in corso (300 di 1000)")
        );
        assert_eq!(
            tools.save,
            Err("lettura in corso (300 di 1000)".to_string())
        );
        assert_eq!(
            tools_note(&tools).as_deref(),
            Some("Carica, Confronta e Salva sono spenti: lettura in corso (300 di 1000).")
        );

        let incomplete = Download::Incomplete {
            received: 980,
            total: 1000,
        };
        let tools = file_tools(&incomplete, Some(20), Some(&at()));
        assert_eq!(
            tools.read.as_deref(),
            Some("lettura incompleta, 20 parametri non ricevuti")
        );
        assert!(tools.save.is_err());
        let one = file_tools(&incomplete, Some(1), None);
        assert_eq!(
            one.read.as_deref(),
            Some("lettura incompleta, 1 parametro non ricevuto")
        );

        // Collegamento perso dopo una lettura completa: Salva sì, con l'ora.
        let tools = file_tools(&Download::Stale, Some(0), Some(&at()));
        assert_eq!(
            tools.read.as_deref(),
            Some("parametri non aggiornati, collegamento perso")
        );
        assert_eq!(tools.save, Ok(Some(at())));
        assert_eq!(
            tools_note(&tools).as_deref(),
            Some(
                "Carica e Confronta sono spenti: parametri non aggiornati, collegamento \
                 perso. Salva scrive i valori della scheda (scaricamento finito alle \
                 14:58:03, con le scritture confermate dopo)."
            )
        );
        // Senza l'ora della lettura non si salva: il file non direbbe quando.
        let tools = file_tools(&Download::Stale, Some(0), None);
        assert_eq!(
            tools.save,
            Err("parametri non aggiornati e ora della lettura non nota".to_string())
        );
        // Collegamento perso dopo una lettura incompleta, o mai finita: Salva no.
        for missing in [Some(20), Some(1), None] {
            let tools = file_tools(&Download::Stale, missing, Some(&at()));
            assert_eq!(
                tools.save,
                Err("parametri non aggiornati e ultima lettura incompleta".to_string()),
                "{missing:?}"
            );
            assert_eq!(
                tools_note(&tools).as_deref(),
                Some(
                    "Carica e Confronta sono spenti: parametri non aggiornati, collegamento \
                     perso. Salva è spento: parametri non aggiornati e ultima lettura \
                     incompleta."
                )
            );
        }

        let idle = file_tools(&Download::Idle, None, None);
        assert_eq!(
            idle.read.as_deref(),
            Some("nessun parametro letto dalla scheda")
        );
        let nothing = Download::Incomplete {
            received: 0,
            total: 0,
        };
        assert_eq!(
            file_tools(&nothing, None, None).read.as_deref(),
            Some("nessun parametro ricevuto dalla scheda")
        );
        // Completo solo se mancano zero parametri.
        assert!(file_tools(&Download::Complete, Some(3), None)
            .read
            .is_some());
    }

    #[test]
    fn read_only_and_volatile_values_are_never_loaded_and_are_counted() {
        let store = store_with(&[
            ("STAT_BOOTCNT", 15.0, MavParamType::MAV_PARAM_TYPE_INT16),
            ("BARO1_DEVID", 721_154.0, MavParamType::MAV_PARAM_TYPE_INT32),
            (
                "BARO1_GND_PRESS",
                98_607.4,
                MavParamType::MAV_PARAM_TYPE_REAL32,
            ),
            ("BATT_CAPACITY", 3300.0, MavParamType::MAV_PARAM_TYPE_INT32),
        ]);
        // Il file di ieri: ogni valore è diverso.
        let file = vec![
            ("BARO1_DEVID".to_string(), 721_155.0),
            ("BARO1_GND_PRESS".to_string(), 99_000.0),
            ("BATT_CAPACITY".to_string(), 5000.0),
            ("STAT_BOOTCNT".to_string(), 14.0),
        ];
        let loaded = load(&store, MetaDb::embedded(), &file);
        assert_eq!(loaded.edits, [("BATT_CAPACITY".to_string(), 5000.0)]);
        assert_eq!(
            loaded.excluded,
            ["BARO1_DEVID", "BARO1_GND_PRESS", "STAT_BOOTCNT"]
        );
        let notice = loaded_notice("ieri.parm", &loaded, false);
        assert_eq!(notice.tone, Tone::Ok);
        assert_eq!(
            notice.text,
            "ieri.parm: 1 modifica da scrivere; sulla scheda non è stato scritto niente. 3 \
             parametri diversi sono di sola lettura o volatili e sono stati esclusi: la \
             scheda li imposta da sé."
        );
        assert_eq!(
            notice.list,
            Some(NameList {
                title: "Esclusi, di sola lettura o volatili (3)".to_string(),
                names: loaded.excluded.clone(),
            })
        );
        // Solo parametri esclusi: nessuna modifica, ma non "gli stessi valori".
        let only = load(&store, MetaDb::embedded(), &file[..2]);
        assert!(only.edits.is_empty());
        let notice = loaded_notice("ieri.parm", &only, false);
        assert!(
            notice
                .text
                .starts_with("ieri.parm: nessuna modifica da scrivere. 2 parametri"),
            "{}",
            notice.text
        );
        // Il confronto li mette nella loro parte.
        let c = Comparison::new(
            &store,
            MetaDb::embedded(),
            "ieri.parm".to_string(),
            &file,
            Some("14:58:03".to_string()),
        );
        assert_eq!(c.changed, [("BATT_CAPACITY".to_string(), 3300.0, 5000.0)]);
        let names: Vec<&str> = c.locked.iter().map(|(n, _, _)| n.as_str()).collect();
        assert_eq!(names, ["BARO1_DEVID", "BARO1_GND_PRESS", "STAT_BOOTCNT"]);
        assert_eq!(
            c.summary(),
            "ieri.parm confrontato con i valori della scheda (scaricamento finito alle \
             14:58:03, con le scritture confermate dopo): 1 diversi, 3 che non si modificano \
             da qui, 0 solo sulla scheda, 0 solo nel file."
        );
        let unknown_time = Comparison::new(&store, MetaDb::embedded(), "x".into(), &file, None);
        assert_eq!(unknown_time.read_at, "—");
    }

    #[test]
    fn format_version_is_never_loaded_and_is_named_with_its_reason() {
        let store = store_with(&[
            ("BATT_CAPACITY", 3300.0, MavParamType::MAV_PARAM_TYPE_INT32),
            ("FORMAT_VERSION", 120.0, MavParamType::MAV_PARAM_TYPE_INT16),
        ]);
        let file = vec![
            ("BATT_CAPACITY".to_string(), 5000.0),
            ("FORMAT_VERSION".to_string(), 119.0),
        ];
        let loaded = load(&store, MetaDb::embedded(), &file);
        assert_eq!(loaded.edits, [("BATT_CAPACITY".to_string(), 5000.0)]);
        assert!(loaded.format);
        assert!(loaded.excluded.is_empty());
        let notice = loaded_notice("vecchio.parm", &loaded, false);
        assert_eq!(notice.tone, Tone::Warn);
        assert_eq!(
            notice.text,
            "vecchio.parm: 1 modifica da scrivere; sulla scheda non è stato scritto niente. \
             1 parametro protetto diverso è stato escluso. FORMAT_VERSION non si scrive da \
             qui: un valore diverso da quello del firmware fa cancellare tutti i parametri \
             al riavvio."
        );
        // Solo FORMAT_VERSION diverso: nessuna modifica, ma non "gli stessi valori".
        let only = load(&store, MetaDb::embedded(), &file[1..]);
        let notice = loaded_notice("vecchio.parm", &only, false);
        assert!(notice
            .text
            .starts_with("vecchio.parm: nessuna modifica da scrivere. 1 parametro protetto"));
        // Uguale alla scheda: niente da dire.
        let same = load(
            &store,
            MetaDb::embedded(),
            &[("FORMAT_VERSION".to_string(), 120.0)],
        );
        assert!(!same.format);
        // Il confronto lo mette tra quelli che non si modificano da qui.
        let c = Comparison::new(&store, MetaDb::embedded(), "v".into(), &file, None);
        let names: Vec<&str> = c.locked.iter().map(|(n, _, _)| n.as_str()).collect();
        assert_eq!(names, ["FORMAT_VERSION"]);
    }

    #[test]
    fn a_value_outside_the_metadata_range_is_loaded_with_a_counted_warning() {
        let store = store_with(&[("RC_SPEED", 490.0, MavParamType::MAV_PARAM_TYPE_INT16)]);
        let file = vec![("RC_SPEED".to_string(), 1600.0)];
        let loaded = load(&store, MetaDb::embedded(), &file);
        assert_eq!(loaded.edits, [("RC_SPEED".to_string(), 1600.0)]);
        assert!(loaded.invalid.is_empty());
        assert_eq!(loaded.warned, ["RC_SPEED"]);
        assert!(loaded_notice("rc.parm", &loaded, false)
            .text
            .ends_with("1 modifica è fuori dall'intervallo dei metadati: l'avviso è nella riga."));
    }

    #[test]
    fn dropped_edits_and_a_failed_dialog_have_their_notice() {
        assert_eq!(dropped_notice("Collegamento chiuso", 0, false), None);
        assert_eq!(
            dropped_notice("Collegamento chiuso", 3, false)
                .unwrap()
                .text,
            "Collegamento chiuso: 3 modifiche non scritte sono state tolte."
        );
        assert_eq!(
            dropped_notice("Collegamento chiuso", 1, true).unwrap().text,
            "Collegamento chiuso: 1 modifica non scritta è stata tolta. Il confronto con il \
             file è stato chiuso."
        );
        assert_eq!(
            dropped_notice("Collegamento chiuso", 0, true).unwrap().text,
            "Collegamento chiuso. Il confronto con il file è stato chiuso."
        );
        assert_eq!(
            late_notice("a.parm", Reading::Load, "lettura in corso").text,
            "a.parm non è stato caricato: lettura in corso."
        );
        assert_eq!(
            late_notice("a.parm", Reading::Compare, "lettura in corso").text,
            "a.parm non è stato confrontato: lettura in corso."
        );
        let e = io::Error::other("risorse finite");
        let notice = spawn_failed_notice(&e);
        assert_eq!(notice.tone, Tone::Bad);
        assert_eq!(
            notice.text,
            "Impossibile aprire la finestra dei file: risorse finite. Riprova."
        );
    }

    fn mixed_store() -> ParamStore {
        store_with(&[
            ("BATT_CAPACITY", 3300.0, MavParamType::MAV_PARAM_TYPE_INT32),
            ("BATT_CRT_VOLT", 0.0, MavParamType::MAV_PARAM_TYPE_REAL32),
            ("BATT_LOW_VOLT", 10.5, MavParamType::MAV_PARAM_TYPE_REAL32),
        ])
    }

    #[test]
    fn loading_keeps_values_that_cannot_be_sent_out_of_the_edits() {
        let file = vec![
            ("BATT_CAPACITY".to_string(), 5000.5),
            ("BATT_CRT_VOLT".to_string(), 10.2),
            ("BATT_LOW_VOLT".to_string(), 10.5),
            ("NOT_ON_BOARD".to_string(), 1.0),
        ];
        let loaded = load(&mixed_store(), MetaDb::embedded(), &file);
        assert_eq!(loaded.edits, [("BATT_CRT_VOLT".to_string(), 10.2)]);
        assert_eq!(
            loaded.invalid,
            [(
                "BATT_CAPACITY".to_string(),
                5000.5,
                "Solo numeri interi: la scheda taglierebbe i decimali".to_string()
            )]
        );
        assert_eq!(loaded.unknown, ["NOT_ON_BOARD"]);
        let notice = loaded_notice("prova.parm", &loaded, true);
        assert_eq!(notice.tone, Tone::Warn);
        assert_eq!(
            notice.text,
            "prova.parm: 1 modifica da scrivere; sulla scheda non è stato scritto niente. \
             Le modifiche non scritte di prima sono state sostituite. \
             1 valore del file non si può usare, è in rosso nella tabella: BATT_CAPACITY. \
             1 parametro del file non è sulla scheda: NOT_ON_BOARD."
        );
        assert_eq!(notice.more, None);
    }

    #[test]
    fn a_long_list_of_names_is_shortened_with_the_full_list_aside() {
        let unknown: Vec<String> = (0..10).map(|i| format!("X{i}")).collect();
        let loaded = Loaded {
            unknown: unknown.clone(),
            ..Loaded::default()
        };
        let notice = loaded_notice("a.parm", &loaded, false);
        assert!(
            notice.text.ends_with(
                "10 parametri del file non sono sulla scheda: \
                 X0, X1, X2, X3, X4, X5, X6, X7 e altri 2."
            ),
            "{}",
            notice.text
        );
        assert_eq!(
            notice.more,
            Some(format!("Non sulla scheda: {}", unknown.join(", ")))
        );
    }

    #[test]
    fn long_lists_of_skipped_and_invalid_names_are_shortened() {
        let names: Vec<String> = (0..10).map(|i| format!("N{i}")).collect();
        let saved = saved_notice("a.parm", 5, &names, None);
        assert!(
            saved
                .text
                .ends_with("N0, N1, N2, N3, N4, N5, N6, N7 e altri 2."),
            "{}",
            saved.text
        );
        assert_eq!(saved.more, Some(names.join(", ")));
        let loaded = Loaded {
            invalid: names
                .iter()
                .map(|n| (n.clone(), 1.5, "Solo numeri interi".to_string()))
                .collect(),
            ..Loaded::default()
        };
        let notice = loaded_notice("b.parm", &loaded, false);
        assert!(
            notice.text.contains(
                "10 valori del file non si possono usare, sono in rosso nella tabella: \
                 N0, N1, N2, N3, N4, N5, N6, N7 e altri 2."
            ),
            "{}",
            notice.text
        );
        assert_eq!(
            notice.more,
            Some(format!("Valori non validi: {}", names.join(", ")))
        );
    }

    #[test]
    fn orphan_edits_and_busy_loads_have_their_notice() {
        let one = orphans_notice(&["BATT2_CAPACITY".to_string()]);
        assert_eq!(one.tone, Tone::Warn);
        assert_eq!(
            one.text,
            "1 modifica per un parametro che la scheda non ha più: BATT2_CAPACITY."
        );
        let two = orphans_notice(&["A".to_string(), "B".to_string()]);
        assert_eq!(
            two.text,
            "2 modifiche per parametri che la scheda non ha più: A, B."
        );
        let busy = busy_notice("c.parm");
        assert_eq!(busy.tone, Tone::Bad);
        assert_eq!(
            busy.text,
            "c.parm non è stato caricato: una scrittura è in corso. Riprova quando è finita."
        );
    }

    #[test]
    fn a_file_with_the_board_values_changes_nothing() {
        let file = vec![("BATT_LOW_VOLT".to_string(), 10.5)];
        let loaded = load(&mixed_store(), MetaDb::embedded(), &file);
        assert_eq!(loaded, Loaded::default());
        let notice = loaded_notice("uguale.parm", &loaded, false);
        assert_eq!(notice.tone, Tone::Ok);
        assert_eq!(
            notice.text,
            "uguale.parm ha gli stessi valori della scheda: nessuna modifica."
        );
    }

    #[test]
    fn an_unreadable_file_says_which_line_and_why() {
        let bad = parse_param_file("A,1\nB,x\n").unwrap_err();
        let notice = unreadable_notice("rotto.parm", &bad, Reading::Load);
        assert_eq!(notice.tone, Tone::Bad);
        assert_eq!(
            notice.text,
            "rotto.parm: Riga 2 non valida: B,x. Nessuna modifica caricata."
        );
        let twice = parse_param_file("A,1\nB,2\nA,3\n").unwrap_err();
        assert_eq!(
            unreadable_notice("doppio.parm", &twice, Reading::Compare).text,
            "doppio.parm: Riga 3: A ripetuto (c'è già alla riga 1). Nessun confronto."
        );
    }
}
