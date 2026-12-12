//! Impostazioni del programma. Per ora un solo pannello, «Mappe»: la mappa predefinita
//! della schermata di volo (Satellite di Esri o Strade di OpenStreetMap, task 33), la
//! chiave ArcGIS Location Platform che la schermata di volo usa per le immagini di Esri
//! World Imagery, con il collegamento per registrarsi accanto al campo, e la cache delle
//! mappe (piano del volo, task 17). La chiave è dell'applicazione (`MapKey`, in
//! `PageCx::map_key`, dove ogni pagina la legge con `arcgis_key`) e questa pagina la
//! salva e la toglie da lì. La mappa predefinita sta nel posto delle mappe
//! (`volo::TileSlot`), che la scrive subito nel suo file.
//!
//! La pagina non disegna mappe e non va in rete da sola: usa il motore delle tessere
//! della schermata di volo (`volo::TileSlot`, lo stesso), che misura la cache nel suo
//! thread, dice la validità dichiarata dai servizi e l'esito della chiave con Esri
//! (accettata, rifiutata, non verificabile) e svuota la cache. Quello che il motore
//! non ha ancora misurato o saputo è «—».

use eframe::egui::{
    self, text_edit::TextEditState, vec2, Button, Color32, CornerRadius, Frame, Id, Margin,
    OpenUrl, Pos2, Rect, Response, RichText, ScrollArea, Sense, Stroke, StrokeKind, TextEdit, Ui,
    Vec2,
};

use gc_core::flight::prefs::DefaultMap;
use gc_core::flight::tiles::{HostState, Layer, DISK_KEEP, DISK_MAX};

use super::volo::TileSlot;
use super::{Page, PageCx, PollCx};
use crate::banner::{self, ClickGuard};
use crate::fmt::{num, MISSING};
use crate::keystore::{ApiKey, FormatError, MapKey, Stored, UNREADABLE};
use crate::theme::{Face, Tokens};
use crate::tiles::{Declared, TileEngine};
use crate::widgets::ShowSettled;
use crate::widgets::{self, Icon, PANEL_GAP};

/// La pagina di registrazione ad ArcGIS Location Platform (account gratuito; la
/// chiave si crea poi nel portale). Verificato il 01/12/2026 su
/// https://location.arcgis.com/ (pulsante «Create a free account», che porta qui;
/// il titolo della pagina è «Sign up | ArcGIS Location Platform»).
pub const SIGNUP_URL: &str = "https://location.arcgis.com/sign-up/";
/// Il testo del collegamento.
const SIGNUP_TEXT: &str = "Crea un account gratuito e una chiave su ArcGIS Location Platform";
/// Il privilegio da dare alla chiave, da «Tutorial: Create an API key» (ArcGIS
/// Location Platform) su developers.arcgis.com, letto il 01/12/2026: per le mappe di
/// base «at a minimum, select Basemaps».
const PRIVILEGE: &str = "Quando crei la chiave, tra i privilegi dei servizi di \
                         localizzazione scegli «Basemaps» (premium:user:basemaps).";
/// La durata, dallo stesso tutorial: «API keys are valid for up to one year, and
/// their expiration date is set when they are generated». Una frase fissa: il
/// programma non sa la data di scadenza, quindi non la mostra né la conta.
const EXPIRY: &str = "Le chiavi di Esri valgono al massimo un anno dalla creazione: se le \
                      mappe smettono di caricarsi, creane una nuova.";
const NOTE_USE: &str = "La chiave serve solo per le immagini delle mappe. Resta su questo PC, \
                        cifrata da Windows per questo utente; non va nei log né nei file dei \
                        parametri e si manda solo al servizio delle mappe di Esri.";
const CONFIRM: &str = "Togliere la chiave da questo PC? Si cancellano anche le immagini \
                       satellitari in cache; per avere Satellite andrà inserita di nuovo.";
/// Sotto una chiave salvata, prima di ogni clic: cambiarla o toglierla svuota la
/// cartella `esri` (lo fa il motore, `TileEngine::set_key`).
const CHANGE_CLEARS: &str = "Salvarne un'altra o toglierla cancella le immagini satellitari in \
                             cache.";
/// La frase della spec §8.3: le richieste dicono ai servizi la zona guardata.
const PRIVACY: &str =
    "Le richieste delle tessere dicono a OpenStreetMap e a Esri quale zona stai guardando.";
/// La mappa predefinita (task 33): il titolo, le due scelte e che cosa succede.
const DEFAULT_TITLE: &str = "Mappa predefinita";
const DEFAULT_SATELLITE: &str = "Satellite (Esri)";
const DEFAULT_STREETS: &str = "Strade (OpenStreetMap)";
const DEFAULT_NOTE: &str = "È la mappa con cui si apre la schermata di volo. Con Satellite, se manca la chiave, \
                            la chiave è rifiutata o Esri non risponde, la mappa passa da sola a Strade e dice perché; \
                            quando Esri torna a funzionare riprende Satellite. Senza rete resta su Satellite con le \
                            tessere salvate. Con Strade Esri non viene mai chiesto da solo. Sulla mappa il selettore \
                            vale per la sessione e in una mappa molto bassa non c'è: la predefinita si cambia qui.";
const CACHE_TITLE: &str = "Cache delle mappe";
/// Il motore lavora solo in memoria: la cartella dei dati dell'utente non c'è.
const NO_DISK: &str = "nessuna cache su disco";
const CLEAR: &str = "Svuota la cache delle mappe";
const CLEAR_YES: &str = "Svuota";
/// La domanda prima di svuotare la cache, con la misura di adesso. Le tessere già
/// sulla mappa restano (il motore tiene la memoria, `TileEngine::clear_disk`).
fn clear_confirm(size: &str) -> String {
    format!(
        "Svuotare la cache delle mappe? Si cancellano da questo PC le tessere salvate \
         ({size}). Quelle già sulla mappa restano fino alla chiusura; le altre si \
         scaricano di nuovo, e senza rete restano quadrati vuoti."
    )
}

/// Il limite della cache, dalle regole del core (`DISK_MAX`, `DISK_KEEP`).
fn limit_note() -> String {
    format!(
        "Al massimo {} MB: oltre, si tolgono le tessere più vecchie fino a {} MB. Ogni \
         tessera resta solo per il tempo che il suo servizio permette.",
        DISK_MAX / MIB,
        DISK_KEEP / MIB
    )
}

/// Un mebibyte: i «MB» della pagina sono quelli dei limiti della cache (spec §9.7).
const MIB: u64 = 1024 * 1024;

/// L'esito della chiave salvata con Esri, dal motore delle tessere: mai un'ipotesi.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum KeyCheck {
    /// Nessuna risposta di Esri con questa chiave (Satellite non ancora guardato).
    Untried,
    /// Esri ha mandato immagini con questa chiave.
    Accepted,
    /// Esri ha rifiutato la chiave (`HostState::KeyRejected`), con lo stato HTTP.
    Rejected(u16),
    /// Esri non risponde: mappa non in linea.
    Offline,
    /// Esri ha chiesto di rallentare o non risponde bene, con lo stato HTTP.
    Paused(u16),
    /// Esri manda tessere non valide.
    Invalid,
}

impl KeyCheck {
    /// L'esito dal motore (`None`: il motore non c'è) per la chiave di versione
    /// `version`: finché il motore non ha risposto per quel numero (`key_seq`), lo
    /// stato che ha è di una chiave di prima e non si mostra.
    fn of(engine: Option<&TileEngine>, version: u64) -> KeyCheck {
        let Some(e) = engine else {
            return KeyCheck::Untried;
        };
        if e.key_seq() != Some(version) || e.key_missing() {
            // Il motore non ha ancora ricevuto questa chiave.
            return KeyCheck::Untried;
        }
        match e.state(Layer::Satellite) {
            HostState::KeyRejected { status } => KeyCheck::Rejected(status),
            HostState::Offline => KeyCheck::Offline,
            HostState::Paused { status, .. } => KeyCheck::Paused(status),
            HostState::Invalid => KeyCheck::Invalid,
            HostState::Ok if e.satellite_ok() => KeyCheck::Accepted,
            HostState::Ok => KeyCheck::Untried,
        }
    }

    /// Icona, colore e frase: lo stato si legge anche senza il colore.
    fn look(self, t: &Tokens) -> (Color32, Icon, String) {
        match self {
            KeyCheck::Untried => (
                t.off,
                Icon::Dash,
                "Non ancora provata con Esri in questa sessione: si prova alla prima immagine satellitare scaricata."
                    .to_string(),
            ),
            KeyCheck::Accepted => (
                t.ok,
                Icon::Check,
                "Accettata da Esri: le immagini satellitari arrivano.".to_string(),
            ),
            KeyCheck::Rejected(status) => (
                t.bad,
                Icon::Cross,
                format!("Rifiutata da Esri (HTTP {status}): controllala o creane una nuova."),
            ),
            KeyCheck::Offline => (
                t.warn,
                Icon::Alert,
                "Non verificata: mappa non in linea.".to_string(),
            ),
            KeyCheck::Paused(status) => (
                t.warn,
                Icon::Alert,
                format!("Non verificata: Esri non risponde (HTTP {status})."),
            ),
            KeyCheck::Invalid => (
                t.warn,
                Icon::Alert,
                "Non verificata: tessere non valide da Esri.".to_string(),
            ),
        }
    }
}

/// Quello che il motore delle tessere dice della cache, letto a ogni disegno.
#[derive(Debug, Clone, PartialEq)]
struct CacheView {
    /// Il motore c'è: senza, niente da misurare né da svuotare.
    running: bool,
    /// L'ultima misura del thread del motore; `None` prima della prima.
    bytes: Option<u64>,
    streets: Option<Declared>,
    satellite: Option<Declared>,
    check: KeyCheck,
    /// La versione della chiave per cui `check` è stato letto: se la chiave cambia
    /// dopo (un salvataggio nello stesso quadro), `check` non è più suo.
    key_version: u64,
    /// La cartella della cache, come testo.
    folder: Option<String>,
}

impl CacheView {
    /// Senza motore: tutto non noto.
    const NONE: CacheView = CacheView {
        running: false,
        bytes: None,
        streets: None,
        satellite: None,
        check: KeyCheck::Untried,
        key_version: 0,
        folder: None,
    };

    fn of(engine: Option<&TileEngine>, folder: Option<String>, key_version: u64) -> CacheView {
        let Some(e) = engine else {
            return CacheView::NONE;
        };
        CacheView {
            running: true,
            bytes: e.disk_bytes(),
            streets: e.declared_fresh(Layer::Streets),
            satellite: e.declared_fresh(Layer::Satellite),
            check: KeyCheck::of(Some(e), key_version),
            key_version,
            folder,
        }
    }

    /// La riga della misura: «nessuna cache su disco» se il motore non ha una
    /// cartella, altrimenti `size`.
    fn measure(&self) -> String {
        if self.running && self.folder.is_none() {
            NO_DISK.to_string()
        } else {
            self.size()
        }
    }

    /// Si può svuotare: il motore c'è e ha una cartella da svuotare.
    fn clearable(&self) -> bool {
        self.running && self.folder.is_some()
    }

    /// L'esito della chiave salvata, o `Untried` se `map_key` è cambiata dopo la
    /// lettura (un salvataggio nello stesso quadro): l'esito letto è della chiave di
    /// prima.
    fn check_for(&self, map_key: &MapKey) -> KeyCheck {
        if self.key_version == map_key.version() {
            self.check
        } else {
            KeyCheck::Untried
        }
    }

    /// «12,3 MB», «—» prima della misura.
    fn size(&self) -> String {
        self.bytes.map_or_else(
            || MISSING.to_string(),
            |b| format!("{} MB", num(Some(b as f64 / MIB as f64), 1)),
        )
    }

    /// «Strade 25,8 h · Satellite non conservabile».
    fn validity(&self) -> String {
        format!(
            "Strade {} · Satellite {}",
            declared_text(self.streets),
            declared_text(self.satellite)
        )
    }
}

/// Una validità dichiarata: secondi sotto il minuto, minuti sotto l'ora, poi ore con
/// una cifra decimale; «non conservabile» senza intestazioni di cache; «—» prima della
/// prima tessera.
fn declared_text(d: Option<Declared>) -> String {
    match d {
        None => MISSING.to_string(),
        Some(Declared::NotStorable) => "non conservabile".to_string(),
        Some(Declared::Seconds(s)) if s < 60 => format!("{s} s"),
        Some(Declared::Seconds(s)) if s < 3600 => format!("{} min", s / 60),
        Some(Declared::Seconds(s)) => format!("{} h", num(Some(s as f64 / 3600.0), 1)),
    }
}

pub struct Impostazioni {
    /// Quello che si scrive o si incolla nel campo.
    draft: String,
    /// Il campo mostra il testo invece dei pallini.
    shown: bool,
    /// La domanda «togliere la chiave?» è aperta.
    confirm: bool,
    /// L'esito dell'ultimo salvataggio o dell'ultima rimozione non riusciti.
    error: Option<String>,
    /// La pagina è stata disegnata dopo l'ultimo `poll`.
    drawn: bool,
    /// Il motore delle tessere, lo stesso della schermata di volo.
    tiles: TileSlot,
    /// La domanda «svuotare la cache?» è aperta.
    clearing: bool,
    /// La guardia dei pulsanti che confermano una domanda (`banner::ClickGuard`): la
    /// domanda compare, o una fascia d'allarme sposta la pagina, con il pulsante sotto
    /// il puntatore, e un clic di quel momento non toglie la chiave né svuota la cache.
    guard: ClickGuard,
}

impl Impostazioni {
    pub(crate) fn new(tiles: TileSlot) -> Impostazioni {
        Impostazioni {
            draft: String::new(),
            shown: false,
            confirm: false,
            error: None,
            drawn: false,
            tiles,
            clearing: false,
            guard: ClickGuard::default(),
        }
    }

    /// A ogni disegno: il motore parte se non c'era e riceve la chiave se è cambiata
    /// (`TileSlot::sync_key`); poi si raccoglie quello che il suo thread ha mandato e
    /// si legge la cache. Il thread dell'interfaccia non tocca mai il disco.
    fn follow(&self, ctx: &egui::Context, map_key: &MapKey) -> CacheView {
        self.tiles.sync_key(ctx, map_key);
        let folder = self.tiles.folder().map(|f| f.display().to_string());
        let mut engine = self.tiles.running();
        if let Some(e) = engine.as_deref_mut() {
            e.collect_without_frame();
        }
        CacheView::of(engine.as_deref(), folder, map_key.version())
    }

    /// Svuota la cache delle mappe (dopo la conferma): lo fa il thread del motore.
    fn clear_cache(&mut self) {
        self.clearing = false;
        if let Some(engine) = self.tiles.running() {
            engine.clear_disk();
        }
    }

    /// Un giro: se la pagina non è stata disegnata dall'ultimo giro (si è passati a
    /// un'altra), il campo torna a pallini; un testo mostrato non resta in chiaro
    /// finché si torna.
    fn round(&mut self) {
        if !self.drawn {
            self.shown = false;
        }
        self.drawn = false;
    }

    /// Che cosa non va nel testo del campo; niente per un campo vuoto.
    fn draft_error(&self) -> Option<FormatError> {
        match ApiKey::parse(&self.draft) {
            Err(FormatError::Empty) | Ok(_) => None,
            Err(e) => Some(e),
        }
    }

    /// Salva il testo del campo; riuscito, il campo si svuota e torna nascosto.
    fn save_draft(&mut self, map_key: &mut MapKey) {
        let Ok(key) = ApiKey::parse(&self.draft) else {
            return;
        };
        match map_key.save(key) {
            Ok(()) => {
                self.draft.clear();
                self.shown = false;
                self.confirm = false;
                self.error = None;
            }
            Err(e) => self.error = Some(e.message()),
        }
    }

    /// Toglie la chiave salvata (dopo la conferma).
    fn remove_saved(&mut self, map_key: &mut MapKey) {
        self.confirm = false;
        match map_key.remove() {
            Ok(()) => self.error = None,
            Err(e) => self.error = Some(e.message()),
        }
    }
}

impl Page for Impostazioni {
    fn id(&self) -> &'static str {
        "impostazioni"
    }

    fn title(&self) -> &'static str {
        "Impostazioni"
    }

    fn poll(&mut self, _cx: &PollCx) {
        self.round();
    }

    fn ui(&mut self, ui: &mut Ui, cx: &mut PageCx) {
        self.drawn = true;
        self.guard.begin(ui);
        let t = cx.tokens;
        let view = self.follow(ui.ctx(), cx.map_key);
        ScrollArea::vertical()
            .auto_shrink([false, false])
            .show_settled(ui, |ui| body(ui, t, self, cx.map_key, &view));
    }
}

/// Come si presenta quello che c'è salvato: icona, colore e parola.
fn stored_look(t: &Tokens, stored: &Stored) -> (Color32, Icon, &'static str) {
    match stored {
        Stored::Key(_) => (t.ok, Icon::Check, "Chiave salvata"),
        Stored::Unreadable => (t.bad, Icon::Cross, "Non leggibile"),
        Stored::Nothing => (t.off, Icon::Dash, "Nessuna chiave"),
    }
}

/// La pagina, senza la parte che scorre.
fn body(ui: &mut Ui, t: &Tokens, page: &mut Impostazioni, map_key: &mut MapKey, view: &CacheView) {
    ui.spacing_mut().item_spacing = vec2(PANEL_GAP, PANEL_GAP);
    let (color, icon, word) = stored_look(t, map_key.stored());
    widgets::titled_panel(
        ui,
        t,
        "Mappe",
        "mappa predefinita e chiave per le immagini satellitari di Esri",
        |ui| {
            widgets::chip(ui, color, icon, word);
        },
        |ui| {
            widgets::panel_body(ui, 14, |ui| {
                ui.spacing_mut().item_spacing = vec2(10.0, 8.0);
                default_map_section(ui, t, page);
                ui.add_space(6.0);
                ui.columns(2, |cols| {
                    key_column(&mut cols[0], t, page, map_key, view);
                    signup_column(&mut cols[1], t);
                });
                ui.add_space(4.0);
                line(ui, t.tx2, NOTE_USE);
                ui.add_space(6.0);
                cache_section(ui, t, page, view);
            });
        },
    );
}

/// Le due scelte della mappa predefinita, nell'ordine del selettore.
const DEFAULT_CHOICES: [(DefaultMap, &str); 2] = [
    (DefaultMap::Satellite, DEFAULT_SATELLITE),
    (DefaultMap::Streets, DEFAULT_STREETS),
];

/// La mappa predefinita: il selettore, che cosa fa, e il motivo di un file che non si
/// legge o non si scrive (icona e parole).
fn default_map_section(ui: &mut Ui, t: &Tokens, page: &mut Impostazioni) {
    ui.label(widgets::caps_label(t, DEFAULT_TITLE));
    let options: Vec<(Option<Icon>, &str)> = DEFAULT_CHOICES
        .iter()
        .map(|(_, name)| (None, *name))
        .collect();
    let current = page.tiles.default_map();
    let selected = DEFAULT_CHOICES
        .iter()
        .position(|(map, _)| *map == current)
        .unwrap_or(0);
    if let Some((map, _)) =
        widgets::segmented(ui, t, &options, selected, true).and_then(|i| DEFAULT_CHOICES.get(i))
    {
        page.tiles.set_default_map(*map);
    }
    line(ui, t.tx2, DEFAULT_NOTE);
    if let Some(note) = page.tiles.default_note() {
        marked_line(ui, t, t.warn, Icon::Alert, &note);
    }
}

/// L'identificatore del campo della chiave.
const FIELD: &str = "impostazioni-chiave-arcgis";

/// Toglie la storia delle modifiche del campo (il "torna indietro" di egui tiene i
/// testi scritti): dopo il salvataggio la chiave non resta lì, e Ctrl+Z non la
/// rimette nel campo. egui non salva quella storia su disco.
fn forget_edits(ctx: &egui::Context, field: Id) {
    if let Some(mut state) = TextEditState::load(ctx, field) {
        state.clear_undoer();
        state.store(ctx, field);
    }
}

/// La cache delle mappe: la misura, la validità dichiarata dai servizi, il limite,
/// la cartella, «Svuota la cache delle mappe» con la sua domanda e la frase sulle
/// richieste. I valori sono nel carattere delle cifre, larghe tutte uguali.
fn cache_section(ui: &mut Ui, t: &Tokens, page: &mut Impostazioni, view: &CacheView) {
    ui.label(widgets::caps_label(t, CACHE_TITLE));
    let size = view.size();
    value_line(ui, t, "Cache delle mappe:", &view.measure());
    value_line(ui, t, "Validità dichiarata dai servizi:", &view.validity());
    line(ui, t.tx2, &limit_note());
    if let Some(folder) = &view.folder {
        value_line(ui, t, "Cartella:", folder);
    }
    let clear =
        Button::new(RichText::new(CLEAR).font(Face::Semibold.font(13.0))).min_size(vec2(0.0, 28.0));
    if ui
        .add_enabled(view.clearable() && !page.clearing, clear)
        .clicked()
    {
        page.clearing = true;
    }
    if page.clearing {
        let text = clear_confirm(&size);
        if let Some(yes) = ask_box(ui, t, &mut page.guard, &text, CLEAR_YES) {
            if yes {
                page.clear_cache();
            } else {
                page.clearing = false;
            }
        }
    }
    line(ui, t.tx2, PRIVACY);
}

/// Una riga «nome: valore», il valore nel carattere delle cifre; va a capo.
fn value_line(ui: &mut Ui, t: &Tokens, name: &str, value: &str) {
    ui.horizontal_wrapped(|ui| {
        ui.spacing_mut().item_spacing.x = 6.0;
        ui.add(
            egui::Label::new(RichText::new(name).font(Face::Body.font(12.5)).color(t.tx2)).wrap(),
        );
        ui.add(
            egui::Label::new(RichText::new(value).font(Face::Num.font(12.5)).color(t.tx)).wrap(),
        );
    });
}

/// Il campo della chiave, i pulsanti e gli esiti.
fn key_column(
    ui: &mut Ui,
    t: &Tokens,
    page: &mut Impostazioni,
    map_key: &mut MapKey,
    view: &CacheView,
) {
    ui.label(widgets::caps_label(t, "Chiave ArcGIS Location Platform"));
    let field = Id::NULL.with(FIELD);
    let edit = TextEdit::multiline(&mut page.draft)
        .id(field)
        .password(!page.shown)
        .font(Face::Num.font(12.5))
        .hint_text("Incolla qui la chiave (Ctrl+V)")
        .desired_rows(2)
        .return_key(None)
        .desired_width(f32::INFINITY)
        .margin(Margin::symmetric(8, 6));
    if ui.add(edit).changed() {
        page.error = None;
    }
    if let Some(e) = page.draft_error() {
        widgets::chip(ui, t.bad, Icon::Cross, "Chiave non valida nel formato");
        line(ui, t.tx2, e.reason());
    }
    let valid = ApiKey::parse(&page.draft).is_ok();
    let removable = matches!(map_key.stored(), Stored::Key(_) | Stored::Unreadable);
    ui.horizontal_wrapped(|ui| {
        ui.spacing_mut().item_spacing = vec2(8.0, 8.0);
        let (glyph, word) = if page.shown {
            (Icon::EyeOff, "Nascondi")
        } else {
            (Icon::Eye, "Mostra")
        };
        if icon_button(ui, t, glyph, word, t.tx).clicked() {
            page.shown = !page.shown;
        }
        let save = RichText::new("Salva")
            .font(Face::Semibold.font(13.0))
            .color(t.acc_ink);
        let save = Button::new(save)
            .fill(t.acc)
            .stroke(Stroke::NONE)
            .min_size(vec2(0.0, 28.0));
        if ui.add_enabled(valid, save).clicked() {
            page.save_draft(map_key);
            forget_edits(ui.ctx(), field);
        }
        let remove =
            Button::new(RichText::new("Rimuovi la chiave").font(Face::Semibold.font(13.0)))
                .min_size(vec2(0.0, 28.0));
        if ui.add_enabled(removable && !page.confirm, remove).clicked() {
            page.confirm = true;
        }
    });
    // La chiave salvata si riconosce dalle ultime cifre, mai mostrata intera: è la
    // stessa che le altre pagine leggono da `MapKey::arcgis_key`.
    if let Some(key) = map_key.arcgis_key() {
        let text = match key.tail() {
            Some(tail) => format!("Salvata su questo PC · termina con …{tail}"),
            None => "Salvata su questo PC".to_string(),
        };
        line(ui, t.tx2, &text);
        let (tone, glyph, said) = view.check_for(map_key).look(t);
        marked_line(ui, t, tone, glyph, &said);
        line(ui, t.tx2, CHANGE_CLEARS);
    } else if map_key.stored() == &Stored::Unreadable {
        marked_line(ui, t, t.bad, Icon::Cross, UNREADABLE);
    }
    if let Some(error) = page.error.clone() {
        marked_line(ui, t, t.bad, Icon::Cross, &error);
    }
    if page.confirm {
        confirm_box(ui, t, page, map_key);
    }
}

/// La domanda prima di togliere la chiave, con «Rimuovi» e «Annulla».
fn confirm_box(ui: &mut Ui, t: &Tokens, page: &mut Impostazioni, map_key: &mut MapKey) {
    if let Some(yes) = ask_box(ui, t, &mut page.guard, CONFIRM, "Rimuovi") {
        if yes {
            page.remove_saved(map_key);
        } else {
            page.confirm = false;
        }
    }
}

/// Una domanda sotto il suo pulsante (mai al suo posto: un doppio clic non la
/// conferma), con `yes` e «Annulla»: `Some(true)` per `yes`, `Some(false)` per
/// «Annulla», `None` senza clic. Il clic su `yes` vale solo se la guardia `guard` lo
/// prende (`banner::ClickGuard`): comparso o spostato sotto il puntatore, conta solo
/// una pressione cominciata almeno `banner::CLICK_GUARD` dopo; uno scartato lo dicono
/// le parole di `banner::REFUSED` sotto i pulsanti.
fn ask_box(
    ui: &mut Ui,
    t: &Tokens,
    guard: &mut ClickGuard,
    question: &str,
    yes: &str,
) -> Option<bool> {
    let mut answer = None;
    Frame::new()
        .fill(t.warn.gamma_multiply(0.10))
        .stroke(Stroke::new(1.0, t.warn.gamma_multiply(0.5)))
        .corner_radius(CornerRadius::same(6))
        .inner_margin(Margin::symmetric(12, 8))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.spacing_mut().item_spacing = vec2(8.0, 8.0);
            ui.horizontal_top(|ui| {
                widgets::icon(ui, Icon::Alert, 14.0, t.warn);
                ui.add(
                    egui::Label::new(
                        RichText::new(question)
                            .font(Face::Body.font(13.0))
                            .color(t.tx),
                    )
                    .wrap(),
                );
            });
            ui.horizontal_wrapped(|ui| {
                let confirm = icon_button(ui, t, Icon::Cross, yes, t.bad);
                if guard.take(ui, yes, confirm.rect, true, confirm.clicked()) {
                    answer = Some(true);
                }
                let cancel = Button::new(RichText::new("Annulla").font(Face::Semibold.font(13.0)))
                    .min_size(vec2(0.0, 28.0));
                if ui.add(cancel).clicked() {
                    answer = Some(false);
                }
            });
            if guard.says_refused(ui, yes) {
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 4.0;
                    banner::refused_words(ui, t);
                });
            }
        });
    answer
}

/// Il collegamento per registrarsi, l'indirizzo per intero, il privilegio da dare e
/// la durata delle chiavi.
fn signup_column(ui: &mut Ui, t: &Tokens) {
    ui.label(widgets::caps_label(t, "Non hai una chiave?"));
    let link = egui::Link::new(
        RichText::new(SIGNUP_TEXT)
            .font(Face::Semibold.font(13.5))
            .color(t.acc),
    );
    if widgets::tip(ui.add(link), "Si apre nel browser").clicked() {
        ui.ctx().open_url(OpenUrl::new_tab(SIGNUP_URL));
    }
    ui.add(
        egui::Label::new(
            RichText::new(SIGNUP_URL)
                .font(Face::Num.font(12.0))
                .color(t.tx2),
        )
        .wrap(),
    );
    line(ui, t.tx2, PRIVILEGE);
    line(ui, t.tx2, EXPIRY);
}

/// Una riga di testo che va a capo.
fn line(ui: &mut Ui, color: Color32, text: &str) {
    ui.add(egui::Label::new(RichText::new(text).font(Face::Body.font(12.5)).color(color)).wrap());
}

/// Una riga con il segno dello stato (icona e testo, mai il solo colore).
fn marked_line(ui: &mut Ui, t: &Tokens, tone: Color32, glyph: Icon, text: &str) {
    ui.horizontal_top(|ui| {
        ui.spacing_mut().item_spacing.x = 8.0;
        widgets::icon(ui, glyph, 14.0, tone);
        ui.add(
            egui::Label::new(RichText::new(text).font(Face::Body.font(12.5)).color(t.tx)).wrap(),
        );
    });
}

/// Margine ai lati di un pulsante con icona e distanza tra icona e parola.
const BUTTON_PAD: f32 = 11.0;
const BUTTON_GAP: f32 = 6.0;
const BUTTON_ICON: f32 = 14.0;

/// Pulsante piccolo da 28 px con icona e parola nel colore `color` (secondario:
/// fondo pannello, bordo filetto forte, bordo `*-set` al passaggio del mouse).
fn icon_button(ui: &mut Ui, t: &Tokens, glyph: Icon, word: &str, color: Color32) -> Response {
    let text = ui
        .painter()
        .layout_no_wrap(word.to_string(), Face::Semibold.font(13.0), color);
    let size = Vec2::new(
        BUTTON_PAD + BUTTON_ICON + BUTTON_GAP + text.size().x + BUTTON_PAD,
        28.0,
    );
    let (rect, response) = ui.allocate_exact_size(size, Sense::click());
    let stroke = if response.hovered() { t.acc } else { t.line2 };
    let painter = ui.painter();
    painter.rect(
        rect,
        CornerRadius::same(6),
        t.panel,
        Stroke::new(1.0, stroke),
        StrokeKind::Inside,
    );
    let icon_rect = Rect::from_min_size(
        Pos2::new(
            rect.left() + BUTTON_PAD,
            rect.center().y - BUTTON_ICON / 2.0,
        ),
        Vec2::splat(BUTTON_ICON),
    );
    widgets::paint_icon(painter, icon_rect, glyph, color);
    painter.galley(
        Pos2::new(
            icon_rect.right() + BUTTON_GAP,
            rect.center().y - text.size().y / 2.0,
        ),
        text,
        color,
    );
    response
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::{Duration, Instant};

    use gc_core::flight::geo::TileId;

    use crate::keystore::{MemoryStore, StoreError};
    use crate::theme::{tokens, ThemeKind};
    use crate::tiles::fake::{FakeServer, TempDir};

    /// Il valore finto delle prove: chiaramente non una chiave vera.
    const FAKE: &str = "chiave-di-prova-lunga";

    fn fake() -> ApiKey {
        ApiKey::parse(FAKE).expect("formato")
    }

    fn key_in(store: MemoryStore) -> MapKey {
        MapKey::open(Box::new(store))
    }

    /// La pagina con un motore delle tessere che nelle prove non parte.
    fn new_page() -> Impostazioni {
        Impostazioni::new(TileSlot::program())
    }

    fn saved() -> MemoryStore {
        MemoryStore {
            key: Some(fake()),
            ..MemoryStore::default()
        }
    }

    fn unreadable() -> MemoryStore {
        MemoryStore {
            unreadable: true,
            ..MemoryStore::default()
        }
    }

    #[test]
    fn the_state_word_follows_what_is_saved() {
        let t = tokens(ThemeKind::Dark);
        let word = |store| stored_look(&t, key_in(store).stored()).2;
        assert_eq!(word(MemoryStore::default()), "Nessuna chiave");
        assert_eq!(word(saved()), "Chiave salvata");
        assert_eq!(word(unreadable()), "Non leggibile");
    }

    #[test]
    fn saving_goes_to_the_app_key_and_empties_and_hides_the_field() {
        let mut map_key = key_in(MemoryStore::default());
        let mut page = new_page();
        page.draft = format!("  {FAKE}\n");
        page.shown = true;
        page.save_draft(&mut map_key);
        assert!(map_key.arcgis_key() == Some(&fake()));
        assert!(page.draft.is_empty());
        assert!(!page.shown);
        assert_eq!(page.error, None);
    }

    #[test]
    fn a_badly_formed_key_is_never_saved() {
        let mut map_key = key_in(MemoryStore::default());
        let mut page = new_page();
        page.draft = "chiave di prova".to_string();
        assert_eq!(page.draft_error(), Some(FormatError::BadChar));
        page.save_draft(&mut map_key);
        assert!(map_key.arcgis_key().is_none());
        // Un campo vuoto non è un errore da mostrare.
        page.draft.clear();
        assert_eq!(page.draft_error(), None);
    }

    #[test]
    fn a_failed_save_says_why_and_keeps_the_field() {
        let mut map_key = key_in(MemoryStore {
            fail: Some(StoreError::Io("disco pieno".into())),
            ..MemoryStore::default()
        });
        let mut page = new_page();
        page.draft = FAKE.to_string();
        page.save_draft(&mut map_key);
        assert!(map_key.arcgis_key().is_none());
        assert_eq!(page.draft, FAKE);
        let error = page.error.clone().expect("errore");
        assert!(error.contains("disco pieno"), "{error}");
        assert!(!error.contains("chiave-di-prova"));
    }

    #[test]
    fn an_unreadable_file_can_be_replaced() {
        let mut map_key = key_in(unreadable());
        let mut page = new_page();
        page.draft = FAKE.to_string();
        page.save_draft(&mut map_key);
        assert!(map_key.arcgis_key() == Some(&fake()));
    }

    #[test]
    fn removing_takes_the_key_away() {
        let mut map_key = key_in(saved());
        let mut page = new_page();
        page.confirm = true;
        page.remove_saved(&mut map_key);
        assert!(!page.confirm);
        assert_eq!(map_key.stored(), &Stored::Nothing);
        assert!(map_key.arcgis_key().is_none());
    }

    /// I giri del guscio: `poll` di tutte le pagine, poi `ui` di quella a schermo.
    #[test]
    fn leaving_the_page_hides_the_field_again() {
        let mut page = new_page();
        page.draft = FAKE.to_string();
        // A schermo: «Mostra» resta acceso un giro dopo l'altro.
        page.round();
        page.drawn = true;
        page.shown = true;
        for _ in 0..3 {
            page.round();
            page.drawn = true;
            assert!(page.shown);
        }
        // Si passa a un'altra pagina: un giro senza disegno e il campo torna a pallini.
        page.round();
        page.round();
        assert!(!page.shown);
        // Il testo scritto resta, nascosto.
        assert_eq!(page.draft, FAKE);
    }

    #[test]
    fn after_saving_the_field_forgets_what_was_typed() {
        use egui::text::{CCursor, CCursorRange};
        let ctx = egui::Context::default();
        let field = Id::NULL.with(FIELD);
        let typed = (CCursorRange::one(CCursor::new(0)), FAKE.to_string());
        let mut state = TextEditState::default();
        let mut undoer = state.undoer();
        undoer.add_undo(&typed);
        state.set_undoer(undoer);
        state.store(&ctx, field);
        let now = (CCursorRange::one(CCursor::new(0)), String::new());
        let before = TextEditState::load(&ctx, field).expect("stato");
        assert!(before.undoer().has_undo(&now));
        forget_edits(&ctx, field);
        let after = TextEditState::load(&ctx, field).expect("stato");
        assert!(!after.undoer().has_undo(&now));
    }

    /// Il valore finto delle prove con il motore: non una chiave.
    const FINTA: &str = "nonunachiave";

    fn finta() -> ApiKey {
        ApiKey::parse(FINTA).expect("formato")
    }

    fn saved_finta() -> MapKey {
        key_in(MemoryStore {
            key: Some(finta()),
            ..MemoryStore::default()
        })
    }

    /// La pagina con il motore che parte come nel programma, con `server` e la
    /// cartella `dir`.
    fn with_engine(server: &FakeServer, dir: &TempDir) -> Impostazioni {
        Impostazioni::new(TileSlot::fake(server.fetchers(), dir.path().to_path_buf()))
    }

    /// Quattro tessere in fila, a zoom 17.
    fn row() -> Vec<TileId> {
        (0..4)
            .map(|i| TileId {
                z: 17,
                x: 69_000 + i,
                y: 47_000,
            })
            .collect()
    }

    /// I giri della pagina finché `done` vale per la cache che legge: a ogni giro la
    /// mappa (qui la prova) dà al motore la vista `layer` di `row()` se `look`. Al
    /// più `WAIT_LIMIT`.
    fn turns(
        page: &Impostazioni,
        ctx: &egui::Context,
        map_key: &MapKey,
        look: Option<Layer>,
        done: impl Fn(&CacheView, &TileEngine) -> bool,
    ) -> CacheView {
        let end = Instant::now() + crate::testkit::WAIT_LIMIT;
        loop {
            let view = page.follow(ctx, map_key);
            let mut engine = page.tiles.running().expect("motore");
            if done(&view, &engine) {
                return view;
            }
            assert!(Instant::now() < end, "scaduto: {view:?}");
            if let Some(layer) = look {
                engine.frame(ctx, layer, &row());
            }
            drop(engine);
            std::thread::sleep(Duration::from_millis(5));
        }
    }

    /// I file sotto `dir`, a ogni profondità.
    fn files_under(dir: &std::path::Path) -> Vec<std::path::PathBuf> {
        let mut out = Vec::new();
        let mut todo = vec![dir.to_path_buf()];
        while let Some(d) = todo.pop() {
            for e in std::fs::read_dir(&d).into_iter().flatten().flatten() {
                let p = e.path();
                if p.is_dir() {
                    todo.push(p);
                } else {
                    out.push(p);
                }
            }
        }
        out
    }

    fn esri_files(dir: &TempDir) -> usize {
        let esri = gc_core::flight::tiles::provider(Layer::Satellite).folder;
        files_under(&dir.path().join(esri)).len()
    }

    #[test]
    fn the_validity_reads_in_seconds_minutes_or_hours() {
        assert_eq!(declared_text(None), "—");
        assert_eq!(
            declared_text(Some(Declared::NotStorable)),
            "non conservabile"
        );
        assert_eq!(declared_text(Some(Declared::Seconds(30))), "30 s");
        assert_eq!(declared_text(Some(Declared::Seconds(600))), "10 min");
        assert_eq!(declared_text(Some(Declared::Seconds(92_720))), "25,8 h");
    }

    /// Prima che il thread del motore abbia misurato: «—»; poi la misura vera.
    #[test]
    fn the_cache_lines_show_dashes_before_the_first_measure() {
        assert_eq!(CacheView::of(None, None, 0), CacheView::NONE);
        assert_eq!(CacheView::NONE.size(), "—");
        assert_eq!(CacheView::NONE.validity(), "Strade — · Satellite —");
        let server = FakeServer::cacheable();
        let dir = TempDir::new("impostazioni-misura");
        let engine = TileEngine::start(
            Some(dir.path().to_path_buf()),
            server.fetchers(),
            Box::new(|| {}),
        );
        // Prima di raccogliere quello che il suo thread manda, non c'è misura.
        let first = CacheView::of(Some(&engine), None, 0);
        assert!(first.running);
        assert_eq!(first.size(), "—");
        assert_eq!(first.validity(), "Strade — · Satellite —");
        assert_eq!(first.check, KeyCheck::Untried);
        let page = Impostazioni::new(TileSlot::with_engine(engine));
        let ctx = egui::Context::default();
        let view = turns(&page, &ctx, &MapKey::user(), None, |v, _| v.bytes.is_some());
        // La cartella della prova è vuota.
        assert_eq!(view.size(), "0,0 MB");
    }

    /// L'esito della chiave è quello del motore con il servizio finto: accettata
    /// quando il finto, che fa come Esri, riceve proprio la chiave salvata; rifiutata
    /// con un'altra; non verificata senza rete. Il finto riceve la chiave solo come
    /// `Secret`, e ogni richiesta a Esri la porta.
    #[test]
    fn the_key_check_comes_from_the_engine() {
        let ctx = egui::Context::default();
        let esri = gc_core::flight::tiles::provider(Layer::Satellite).host;
        for (server, want) in [
            (FakeServer::accepting(FINTA), KeyCheck::Accepted),
            (FakeServer::accepting("unaltra"), KeyCheck::Rejected(498)),
            (FakeServer::silent(), KeyCheck::Offline),
        ] {
            let dir = TempDir::new("impostazioni-esito");
            let page = with_engine(&server, &dir);
            let map_key = saved_finta();
            let before = page.follow(&ctx, &map_key);
            assert_eq!(before.check, KeyCheck::Untried, "{want:?}: prima di Esri");
            let view = turns(&page, &ctx, &map_key, Some(Layer::Satellite), |v, _| {
                v.check == want
            });
            assert_eq!(view.check, want);
            let asked: Vec<_> = server
                .asked()
                .into_iter()
                .filter(|a| a.host == esri)
                .collect();
            assert!(!asked.is_empty(), "{want:?}: nessuna richiesta a Esri");
            assert!(asked.iter().all(|a| a.keyed), "{want:?}: senza chiave");
            if want == KeyCheck::Accepted {
                assert!(view.satellite.is_some(), "validità di Satellite");
            }
        }
    }

    /// Una chiave nuova salvata dalla pagina arriva al motore senza riavvio: da
    /// rifiutata ad accettata.
    #[test]
    fn a_new_key_reaches_the_engine_without_a_restart() {
        let ctx = egui::Context::default();
        let server = FakeServer::accepting(FINTA);
        let dir = TempDir::new("impostazioni-cambio");
        let mut page = with_engine(&server, &dir);
        let mut map_key = key_in(MemoryStore {
            key: Some(ApiKey::parse("unaltra").expect("formato")),
            ..MemoryStore::default()
        });
        turns(&page, &ctx, &map_key, Some(Layer::Satellite), |v, _| {
            v.check == KeyCheck::Rejected(498)
        });
        page.draft = FINTA.to_string();
        page.save_draft(&mut map_key);
        let view = turns(&page, &ctx, &map_key, Some(Layer::Satellite), |v, _| {
            v.check == KeyCheck::Accepted
        });
        assert_eq!(view.check, KeyCheck::Accepted);
    }

    /// Subito dopo il salvataggio di una chiave nuova l'esito della vecchia non si
    /// vede: finché il motore non ha risposto per la chiave nuova, «Non ancora
    /// provata», mai «Accettata» né «Rifiutata».
    #[test]
    fn a_new_key_never_shows_the_old_outcome() {
        let ctx = egui::Context::default();
        let server = FakeServer::accepting(FINTA);
        let dir = TempDir::new("impostazioni-esito-vecchio");
        let mut page = with_engine(&server, &dir);
        let mut map_key = saved_finta();
        turns(&page, &ctx, &map_key, Some(Layer::Satellite), |v, _| {
            v.check == KeyCheck::Accepted
        });
        page.draft = "unaltra".to_string();
        page.save_draft(&mut map_key);
        // Nello stesso quadro, prima del giro successivo, l'esito letto è della chiave
        // di prima e non si mostra.
        let stale = CacheView {
            check: KeyCheck::Accepted,
            key_version: map_key.version() - 1,
            ..CacheView::NONE
        };
        assert_eq!(stale.check_for(&map_key), KeyCheck::Untried);
        // Poi, finché il motore non ha risposto per questa chiave, mai l'esito vecchio.
        let end = Instant::now() + crate::testkit::WAIT_LIMIT;
        loop {
            let view = page.follow(&ctx, &map_key);
            assert_ne!(
                view.check,
                KeyCheck::Accepted,
                "esito della chiave di prima"
            );
            if view.check == KeyCheck::Rejected(498) {
                break;
            }
            assert!(Instant::now() < end, "scaduto: {view:?}");
            if let Some(mut e) = page.tiles.running() {
                e.frame(&ctx, Layer::Satellite, &row());
            }
            std::thread::sleep(Duration::from_millis(5));
        }
    }

    /// Le Impostazioni non fanno mai chiedere tessere: con la cache piena, in ogni
    /// stato della chiave, e 50 giri senza vista, il servizio finto non riceve niente.
    #[test]
    fn the_settings_page_never_asks_for_tiles() {
        let ctx = egui::Context::default();
        let server = FakeServer::accepting(FINTA);
        let dir = TempDir::new("impostazioni-niente-richieste");
        {
            let page = with_engine(&server, &dir);
            turns(
                &page,
                &ctx,
                &saved_finta(),
                Some(Layer::Satellite),
                |v, _| v.check == KeyCheck::Accepted && esri_files(&dir) > 0,
            );
            turns(&page, &ctx, &saved_finta(), Some(Layer::Streets), |v, _| {
                v.streets.is_some()
            });
        }
        assert!(esri_files(&dir) > 0);
        let before = server.asked().len();
        let states = [
            ("chiave salvata", saved_finta()),
            (
                "un'altra chiave",
                key_in(MemoryStore {
                    key: Some(ApiKey::parse("unaltra").expect("formato")),
                    ..MemoryStore::default()
                }),
            ),
            ("nessuna chiave", key_in(MemoryStore::default())),
        ];
        for (name, map_key) in &states {
            let page = with_engine(&server, &dir);
            turns(&page, &ctx, map_key, None, |v, e| {
                e.key_seq() == Some(map_key.version()) && v.bytes.is_some()
            });
            for _ in 0..50 {
                page.follow(&ctx, map_key);
                std::thread::sleep(Duration::from_millis(1));
            }
            assert_eq!(server.asked().len(), before, "{name}: tessere chieste");
        }
    }

    /// Le due domande dicono quello che costa il clic: la chiave tolta cancella anche
    /// le immagini satellitari, «Svuota» lascia sulla mappa le tessere già lì.
    #[test]
    fn the_questions_say_what_they_cost() {
        assert!(CONFIRM.contains("satellitari"));
        let text = clear_confirm("12,3 MB");
        assert!(text.contains("12,3 MB"), "{text}");
        assert!(text.contains("già sulla mappa restano"), "{text}");
    }

    /// Senza cartella (il motore solo in memoria) la riga lo dice e «Svuota» è spento.
    #[test]
    fn without_a_folder_the_cache_says_so_and_cannot_be_cleared() {
        let memory_only = CacheView {
            running: true,
            ..CacheView::NONE
        };
        assert_eq!(memory_only.measure(), NO_DISK);
        assert!(!memory_only.clearable());
        let on_disk = CacheView {
            running: true,
            folder: Some("c".into()),
            ..CacheView::NONE
        };
        assert_eq!(on_disk.measure(), "—");
        assert!(on_disk.clearable());
        assert_eq!(CacheView::NONE.measure(), "—");
        assert!(!CacheView::NONE.clearable());
    }

    /// Togliere la chiave dalla pagina spegne Satellite nel motore e svuota la
    /// cartella `esri`; da lì nessuna richiesta a Esri.
    #[test]
    fn removing_the_key_turns_satellite_off_and_clears_esri() {
        let ctx = egui::Context::default();
        let server = FakeServer::accepting(FINTA);
        let dir = TempDir::new("impostazioni-togli");
        let mut page = with_engine(&server, &dir);
        let mut map_key = saved_finta();
        turns(&page, &ctx, &map_key, Some(Layer::Satellite), |v, _| {
            v.check == KeyCheck::Accepted && esri_files(&dir) > 0
        });
        page.confirm = true;
        page.remove_saved(&mut map_key);
        assert!(map_key.arcgis_key().is_none());
        turns(&page, &ctx, &map_key, None, |_, e| {
            e.key_missing() && esri_files(&dir) == 0
        });
        let esri = gc_core::flight::tiles::provider(Layer::Satellite).host;
        let asked = |s: &FakeServer| s.asked().iter().filter(|a| a.host == esri).count();
        let before = asked(&server);
        for _ in 0..20 {
            page.follow(&ctx, &map_key);
            if let Some(mut e) = page.tiles.running() {
                e.frame(&ctx, Layer::Satellite, &row());
            }
        }
        assert_eq!(asked(&server), before, "Esri chiesto senza chiave");
    }

    /// La chiave salvata è la prima che il motore riceve all'avvio: la cache Esri
    /// della sessione di prima resta (prima si svuotava a ogni avvio).
    #[test]
    fn a_saved_key_keeps_its_satellite_cache_across_a_restart() {
        let ctx = egui::Context::default();
        let server = FakeServer::accepting(FINTA);
        let dir = TempDir::new("impostazioni-riavvio");
        {
            let page = with_engine(&server, &dir);
            turns(
                &page,
                &ctx,
                &saved_finta(),
                Some(Layer::Satellite),
                |v, _| v.check == KeyCheck::Accepted && esri_files(&dir) > 0,
            );
        }
        let kept = esri_files(&dir);
        assert!(kept > 0);
        let page = with_engine(&server, &dir);
        turns(&page, &ctx, &saved_finta(), None, |v, e| {
            !e.key_missing() && v.bytes.is_some()
        });
        assert_eq!(esri_files(&dir), kept, "cache Esri svuotata all'avvio");
    }

    /// «Svuota» (dopo la domanda) svuota la cartella: misura a zero, nessun file di
    /// tessera; al riavvio le tessere si chiedono di nuovo al servizio.
    #[test]
    fn clearing_the_cache_empties_the_folder_and_tiles_are_asked_again() {
        let ctx = egui::Context::default();
        let server = FakeServer::accepting(FINTA);
        let dir = TempDir::new("impostazioni-svuota");
        let map_key = saved_finta();
        let mut page = with_engine(&server, &dir);
        turns(&page, &ctx, &map_key, Some(Layer::Streets), |v, _| {
            v.bytes.is_some_and(|b| b > 0)
        });
        page.clearing = true;
        page.clear_cache();
        assert!(!page.clearing);
        turns(&page, &ctx, &map_key, None, |v, _| v.bytes == Some(0));
        assert!(
            files_under(dir.path()).is_empty(),
            "{:?}",
            files_under(dir.path())
        );
        drop(page);
        let before = server.asked().len();
        let page = with_engine(&server, &dir);
        turns(&page, &ctx, &map_key, Some(Layer::Streets), |_, _| {
            server.asked().len() >= before + row().len()
        });
    }

    /// La chiave finta non esce mai dalla sua strada: non nei testi disegnati né in
    /// quelli di `Debug`, non negli indirizzi che il finto riceve, non nei nomi né nel
    /// contenuto dei file della cache.
    #[test]
    fn the_fake_key_never_reaches_texts_requests_or_files() {
        let ctx = egui::Context::default();
        let server = FakeServer::accepting(FINTA);
        let dir = TempDir::new("impostazioni-segreto");
        let mut page = with_engine(&server, &dir);
        let mut map_key = saved_finta();
        let view = turns(&page, &ctx, &map_key, Some(Layer::Satellite), |v, _| {
            v.check == KeyCheck::Accepted && esri_files(&dir) > 0
        });
        let t = tokens(ThemeKind::Dark);
        let shot = crate::testkit::draw(
            &crate::testkit::context(ThemeKind::Dark, 1.0),
            crate::testkit::SIZES[1],
            egui::style::ScrollStyle::solid(),
            |ui| body(ui, &t, &mut page, &mut map_key, &view),
        );
        let mut seen: Vec<String> = shot.texts.iter().map(|d| d.text.clone()).collect();
        seen.push(format!("{view:?} {:?}", page.tiles));
        // Le preferenze della schermata di volo (`volo.json`), in una cartella
        // temporanea.
        let prefs_dir = TempDir::new("impostazioni-preferenze");
        gc_core::flight::prefs::save(
            prefs_dir.path(),
            &gc_core::flight::prefs::FlightPrefs::default(),
        )
        .expect("scrittura");
        let prefs_file = prefs_dir.path().join(gc_core::flight::prefs::FILE);
        let prefs_text = std::fs::read_to_string(&prefs_file).expect("volo.json");
        assert!(!prefs_text.is_empty());
        seen.push(prefs_text);
        // Quello che l'applicazione e eframe salverebbero alla chiusura, dopo aver
        // scritto la chiave nel campo, premuto «Salva» e svuotato la storia del campo.
        let cx = crate::testkit::context(ThemeKind::Dark, 1.0);
        page.draft = FINTA.to_string();
        crate::testkit::draw(
            &cx,
            crate::testkit::SIZES[1],
            egui::style::ScrollStyle::solid(),
            |ui| {
                body(ui, &t, &mut page, &mut map_key, &view);
            },
        );
        page.save_draft(&mut map_key);
        forget_edits(&cx, Id::NULL.with(FIELD));
        let mut storage = MemoryStorage::default();
        cx.memory(|m| eframe::set_value(&mut storage, "egui", m));
        let app_cc = eframe::CreationContext::_new_kittest(cx.clone());
        let mut app = crate::app::GcApp::new(&app_cc, crate::Options::default());
        eframe::App::save(&mut app, &mut storage);
        assert!(!storage.0.is_empty());
        seen.extend(storage.0.iter().map(|(k, v)| format!("{k}={v}")));
        seen.extend(server.asked().iter().map(|a| format!("{a:?}")));
        for file in files_under(dir.path()) {
            seen.push(file.display().to_string());
            seen.push(
                String::from_utf8_lossy(&std::fs::read(&file).unwrap_or_default()).into_owned(),
            );
        }
        assert!(seen.len() > 3);
        for text in &seen {
            assert!(!text.contains(FINTA), "la chiave in «{text}»");
        }
    }

    /// La memoria di eframe delle prove: quello che si salverebbe alla chiusura.
    #[derive(Default)]
    struct MemoryStorage(std::collections::BTreeMap<String, String>);

    impl eframe::Storage for MemoryStorage {
        fn get_string(&self, key: &str) -> Option<String> {
            self.0.get(key).cloned()
        }
        fn set_string(&mut self, key: &str, value: String) {
            self.0.insert(key.to_string(), value);
        }
        fn remove_string(&mut self, key: &str) {
            self.0.remove(key);
        }
        fn flush(&mut self) {}
    }

    #[test]
    fn the_signup_address_is_esri_over_https() {
        assert!(SIGNUP_URL.starts_with("https://location.arcgis.com/"));
    }

    /// Una chiave lunga quanto quelle vere (centinaia di caratteri), finta.
    fn long_fake() -> String {
        "chiave-di-prova".repeat(20)
    }

    /// Le pagine provate: senza chiave; il campo nascosto e mostrato; una chiave
    /// lunga mostrata e nascosta; il formato sbagliato; la chiave salvata, da sola e
    /// con la domanda aperta; il file non leggibile con un errore e la domanda aperta;
    /// gli errori senza cartella e della cifratura.
    fn cases() -> Vec<(&'static str, Impostazioni, MapKey, CacheView)> {
        let with = |draft: &str, shown: bool| {
            let mut p = new_page();
            p.draft = draft.to_string();
            p.shown = shown;
            p
        };
        let failed = |e: StoreError, confirm: bool| {
            let mut p = with("", false);
            p.error = Some(e.message());
            p.confirm = confirm;
            p
        };
        let mut asking = with("", false);
        asking.confirm = true;
        let mut clearing = with("", false);
        clearing.clearing = true;
        // Il caso peggiore: tutte e due le domande aperte, i numeri e i testi più
        // lunghi, la cartella lunga.
        let mut worst = with(&long_fake(), true);
        worst.confirm = true;
        worst.clearing = true;
        worst.error = Some(StoreError::Seal("Accesso negato. (os error 5)".into()).message());
        let empty = || key_in(MemoryStore::default());
        let none = || CacheView::NONE;
        let measured = |check: KeyCheck, satellite: Option<Declared>| CacheView {
            running: true,
            bytes: Some(12_897_484),
            streets: Some(Declared::Seconds(92_720)),
            satellite,
            check,
            key_version: 0,
            folder: Some(r"C:\Users\pilota\AppData\Local\G-Controller\tiles".to_string()),
        };
        let accepted = || measured(KeyCheck::Accepted, Some(Declared::Seconds(86_400)));
        // Il motore solo in memoria: nessuna cartella, «Svuota» spento.
        let memory_only = || CacheView {
            folder: None,
            bytes: None,
            ..accepted()
        };
        // La mappa predefinita con il file illeggibile: la nota in più sotto il selettore.
        let mut noted = with("", false);
        noted.tiles = unreadable_default_slot();
        vec![
            ("vuota", with("", false), empty(), none()),
            ("mappa predefinita illeggibile", noted, empty(), none()),
            ("nascosta", with(FAKE, false), empty(), none()),
            ("mostrata", with(FAKE, true), empty(), none()),
            ("lunga mostrata", with(&long_fake(), true), empty(), none()),
            ("lunga nascosta", with(&long_fake(), false), empty(), none()),
            ("formato", with("chiave di prova", true), empty(), none()),
            ("salvata", with("", false), key_in(saved()), none()),
            ("salvata e domanda", asking, key_in(saved()), none()),
            (
                "non leggibile",
                failed(StoreError::Io("accesso negato (os error 5)".into()), true),
                key_in(unreadable()),
                none(),
            ),
            (
                "senza cartella",
                failed(StoreError::NoFolder, false),
                empty(),
                none(),
            ),
            (
                "cifratura",
                failed(
                    StoreError::Seal("Accesso negato. (os error 5)".into()),
                    false,
                ),
                empty(),
                none(),
            ),
            ("accettata", with("", false), key_in(saved()), accepted()),
            (
                "non conservabile",
                with("", false),
                key_in(saved()),
                measured(KeyCheck::Accepted, Some(Declared::NotStorable)),
            ),
            (
                "non provata",
                with("", false),
                key_in(saved()),
                measured(KeyCheck::Untried, None),
            ),
            (
                "rifiutata",
                with("", false),
                key_in(saved()),
                measured(KeyCheck::Rejected(498), None),
            ),
            (
                "non in linea",
                with("", false),
                key_in(saved()),
                measured(KeyCheck::Offline, None),
            ),
            (
                "esri fermo",
                with("", false),
                key_in(saved()),
                measured(KeyCheck::Paused(503), None),
            ),
            (
                "non valide",
                with("", false),
                key_in(saved()),
                measured(KeyCheck::Invalid, None),
            ),
            ("svuota", clearing, empty(), accepted()),
            ("senza cartella", with("", false), empty(), memory_only()),
            (
                "peggiore",
                worst,
                key_in(saved()),
                CacheView {
                    running: true,
                    bytes: Some(u64::MAX),
                    streets: Some(Declared::Seconds(u64::MAX)),
                    satellite: Some(Declared::NotStorable),
                    check: KeyCheck::Rejected(498),
                    key_version: 0,
                    folder: Some(format!(
                        r"C:\Users\{}\AppData\Local\G-Controller\tiles",
                        "nome-utente-molto-lungo".repeat(4)
                    )),
                },
            ),
        ]
    }

    fn squash(text: &str) -> String {
        text.chars().filter(|c| !c.is_whitespace()).collect()
    }

    /// Un posto delle mappe il cui file della mappa predefinita non si legge: ha la sua
    /// nota. La cartella è della prova e si toglie subito, e il posto non la tiene più:
    /// nessuna scrittura la ricrea.
    fn unreadable_default_slot() -> TileSlot {
        let dir = TempDir::new("mappa-illeggibile");
        std::fs::write(dir.path().join(gc_core::flight::prefs::MAP_FILE), "{guasto")
            .expect("file della prova");
        TileSlot::starting(None, Box::new(|_| None))
            .with_prefs_dir(Some(dir.path().to_path_buf()))
            .read_only()
    }

    fn sweep(kind: ThemeKind, scales: &[f32]) {
        use crate::testkit::{self, SIZES};
        let t = tokens(kind);
        for &ppp in scales {
            let ctx = testkit::context(kind, ppp);
            for size in SIZES {
                for (name, mut page, mut map_key, view) in cases() {
                    let case = testkit::case(size, kind, ppp, name);
                    let shot = testkit::draw(&ctx, size, egui::style::ScrollStyle::solid(), |ui| {
                        body(ui, &t, &mut page, &mut map_key, &view)
                    });
                    testkit::check(&shot, &case);
                    for d in &shot.texts {
                        assert!(
                            !d.text.contains("  "),
                            "{case}: due spazi di fila in «{}»",
                            d.text
                        );
                    }
                    let has = |text: &str| shot.texts.iter().any(|d| d.text == text);
                    // Tutti i testi, senza spazi: un testo a capo si ritrova intero.
                    let joined = squash(
                        &shot
                            .texts
                            .iter()
                            .map(|d| d.text.as_str())
                            .collect::<String>(),
                    );
                    let shows = |text: &str| joined.contains(&squash(text));
                    // Il collegamento, l'indirizzo per intero, il privilegio e la
                    // durata delle chiavi, sempre.
                    // La mappa predefinita, sempre: il titolo, le due scelte, che cosa fa.
                    assert!(
                        has(&DEFAULT_TITLE.to_uppercase()),
                        "{case}: manca il titolo"
                    );
                    for (_, name) in DEFAULT_CHOICES {
                        assert!(shows(name), "{case}: manca «{name}»");
                    }
                    assert!(shows(DEFAULT_NOTE), "{case}: manca la spiegazione");
                    assert!(
                        shows("in una mappa molto bassa non c'è: la predefinita si cambia qui."),
                        "{case}: manca il dove si cambia la predefinita"
                    );
                    if name == "mappa predefinita illeggibile" {
                        assert!(
                            shows(crate::pages::volo::UNREADABLE_DEFAULT),
                            "{case}: manca la nota del file"
                        );
                    }
                    assert!(shows(SIGNUP_TEXT), "{case}: manca il collegamento");
                    assert!(has(SIGNUP_URL), "{case}: manca l'indirizzo");
                    assert!(shows(PRIVILEGE), "{case}: manca il privilegio");
                    assert!(shows(EXPIRY), "{case}: manca la durata");
                    // Nascosta, la chiave non compare in nessun testo disegnato.
                    if !page.shown && !page.draft.is_empty() {
                        assert!(
                            !joined.contains("chiave-di-prova"),
                            "{case}: la chiave si vede"
                        );
                        assert!(joined.contains('•'), "{case}: mancano i pallini");
                    }
                    if page.shown && name.starts_with("lunga") {
                        assert!(joined.contains(&page.draft), "{case}: chiave non intera");
                    }
                    let word = stored_look(&t, map_key.stored()).2.to_uppercase();
                    assert!(has(&word), "{case}: manca lo stato {word}");
                    if let Some(error) = &page.error {
                        assert!(shows(error), "{case}: manca l'errore");
                    }
                    if page.confirm {
                        assert!(shows(CONFIRM), "{case}: manca la domanda");
                    }
                    if !view.clearable() && view.running {
                        assert!(shows(NO_DISK), "{case}: manca «{NO_DISK}»");
                    }
                    // La cache, sempre, con i valori del motore o «—».
                    assert!(has(&CACHE_TITLE.to_uppercase()), "{case}: manca la cache");
                    assert!(shows(&view.measure()), "{case}: manca la misura");
                    assert!(shows(&view.validity()), "{case}: manca la validità");
                    assert!(shows(&limit_note()), "{case}: manca il limite");
                    assert!(shows(PRIVACY), "{case}: manca la frase delle richieste");
                    assert!(has(CLEAR), "{case}: manca «{CLEAR}»");
                    assert!(!shows("Le mappe arriveranno"), "{case}: frase vecchia");
                    if let Some(folder) = &view.folder {
                        assert!(shows(folder), "{case}: manca la cartella");
                    }
                    if page.clearing {
                        assert!(shows(&clear_confirm(&view.size())), "{case}: domanda");
                    }
                    if map_key.arcgis_key().is_some() {
                        let said = view.check.look(&t).2;
                        assert!(shows(&said), "{case}: manca l'esito della chiave");
                        assert!(shows(CHANGE_CLEARS), "{case}: manca l'avviso del cambio");
                    }
                    match name {
                        "mostrata" => assert!(has(FAKE), "{case}: la chiave non si vede"),
                        "formato" => assert!(has("CHIAVE NON VALIDA NEL FORMATO"), "{case}"),
                        "salvata" | "salvata e domanda" => {
                            assert!(
                                !joined.contains("chiave-di-prova"),
                                "{case}: la chiave si vede"
                            );
                            assert!(joined.contains("…unga"), "{case}: mancano le ultime cifre");
                        }
                        "non leggibile" => assert!(shows(UNREADABLE), "{case}"),
                        _ => {}
                    }
                }
            }
        }
    }

    /// Il sottoinsieme che gira sempre: i due temi, scale 1 e 2, le due finestre.
    #[test]
    fn the_settings_page_never_cuts_or_overlaps_text() {
        sweep(ThemeKind::Dark, &[1.0, 2.0]);
        sweep(ThemeKind::Light, &[1.0, 2.0]);
    }

    // Le prove intere (due temi, quattro scale) sono lente: le fa girare il
    // coordinatore all'unione dei rami, con `cargo test -- --ignored`.
    #[test]
    #[ignore = "lenta: la fa girare il coordinatore all'unione"]
    fn the_settings_page_never_cuts_or_overlaps_text_dark_every_scale() {
        sweep(ThemeKind::Dark, &crate::testkit::SCALES);
    }

    #[test]
    #[ignore = "lenta: la fa girare il coordinatore all'unione"]
    fn the_settings_page_never_cuts_or_overlaps_text_light_every_scale() {
        sweep(ThemeKind::Light, &crate::testkit::SCALES);
    }
}
