//! Parametri: tutti i parametri della scheda, con ricerca, filtri e gruppi. Il valore
//! si cambia nella riga; il pannello a destra spiega il parametro scelto con il
//! valore consigliato dal profilo; la barra in fondo alla tabella scrive le
//! modifiche sulla scheda, che rilegge ogni valore. I file dei parametri si
//! salvano, si caricano nelle modifiche (senza scrivere niente) e si confrontano
//! con la scheda.

mod bars;
mod controls;
mod detail;
mod edits;
mod files;
mod fit;
mod groups;
mod model;
mod review;
#[cfg(test)]
mod shots;
mod table;
mod writes;

use std::collections::BTreeMap;
use std::time::SystemTime;

use eframe::egui::style::ScrollStyle;
use eframe::egui::{
    vec2, Align, CollapsingHeader, Color32, Label, Layout, Rect, RichText, ScrollArea, Sense, Ui,
    UiBuilder,
};
use gc_core::link::{Command, Gcs, LinkState, Shared};
use gc_core::params::file::parse_param_file;
use gc_core::params::meta::MetaDb;
use gc_core::params::{Download, Param, ParamStore};
use gc_core::sim::{CopterView, FakeVehicle};
use gc_core::text::it_num;

use super::{Handoff, Page, PageCx, PollCx};
use crate::fmt::clock;
use crate::theme::{Face, Tokens};
use crate::widgets::ShowSettled;
use crate::widgets::{self, Icon, PANEL_GAP};
use bars::{BarAction, BarState, SEARCH_MAX, TOOLS_HEIGHT};
use detail::DetailAction;
use edits::{filter_rows, locked, search_filter, Draft, Filter, Scope};
use files::{file_tools, Comparison, Dialog, Done, FileTools, Job, Notice, ReadAt, Reading, Tone};
use groups::{GroupRow, Tally};
pub(super) use model::Link;
use model::{write_block, Model, Pending};
use review::{review_window, Choice, Review};
/// Un valore come lo scrive la tabella, per le pagine della Configurazione.
pub(crate) use table::choice_text;
use table::{Action, Rows};
use writes::halt_text;

/// La colonna del dettaglio (DESIGN.md, Layout: colonna di supporto 380-500 px).
const DETAIL_WIDTH: f32 = 380.0;
/// Sotto questa larghezza i pulsanti dei file mostrano solo l'icona, con il nome nel
/// suggerimento, così la ricerca resta larga.
const COMPACT_TOOLS: f32 = 960.0;
/// La ricerca non si stringe sotto questa larghezza per fare posto allo stato.
const SEARCH_MIN: f32 = 240.0;
/// Lo stato accanto alla ricerca va a capo in al più due righe, dentro l'altezza
/// della barra; se non ci sta va sotto la barra, su una riga sua.
const STATUS_ROWS: usize = 2;
const STATUS_GAP: f32 = 12.0;
/// Le righe della tabella che restano sempre in vista, anche con il dettaglio sotto.
const FLOOR_ROWS: f32 = 3.0;
/// Lo stacco tra i filtri e "Cerca" con il suo selettore, sulla stessa riga.
const SCOPE_GAP: f32 = 12.0;

/// Come si dispone la pagina, secondo la larghezza (DESIGN.md, Tabella dei parametri).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Arrangement {
    /// Colonna dei gruppi, tabella e dettaglio affiancati.
    Wide,
    /// Colonna dei gruppi accanto alla tabella; il dettaglio sotto la tabella, in una
    /// parte che scorre.
    Column,
    /// Gruppi nel menu; il dettaglio sotto la tabella e la pagina scorre.
    Stacked,
}

/// La disposizione per un'area di lavoro larga `width`, con la tabella che non si
/// stringe sotto `table_min`. Con il dettaglio sotto, la parte che scorre ha anche la
/// sua barra di scorrimento accanto alla tabella.
fn arrangement(width: f32, table_min: f32) -> Arrangement {
    let column = groups::COLUMN_W + PANEL_GAP + table_min;
    if width >= column + PANEL_GAP + DETAIL_WIDTH {
        Arrangement::Wide
    } else if width >= column + ScrollStyle::solid().allocated_width() {
        Arrangement::Column
    } else {
        Arrangement::Stacked
    }
}

/// L'altezza della tabella con il dettaglio sotto, in una parte alta `height`: lascia
/// in vista l'inizio del dettaglio (`peek`: con una riga scelta nome, stato, valori e
/// avvisi; senza, il pannello vuoto). Il pannello della tabella non scende comunque
/// sotto `table_floor`.
fn table_height(height: f32, peek: f32) -> f32 {
    (height - peek).max(0.0)
}

/// L'altezza minima del pannello della tabella con una barra di scrittura alta
/// `bar`: l'intestazione, tre righe da 40 px, la barra e il filetto del pannello.
fn table_floor(bar: f32) -> f32 {
    crate::table::HEAD_HEIGHT + FLOOR_ROWS * table::ROW + bar + 2.0
}

/// La riga di stato dei parametri: lo scaricamento, quanti ne sono letti e quando.
fn status_text(state: &Download, count: usize, at: Option<String>) -> String {
    match (state, at) {
        (Download::Idle, _) => "Nessun parametro letto".to_string(),
        (Download::Running { received, total }, _) if *total > 0 => {
            format!("Lettura in corso: {received} di {total}")
        }
        (Download::Running { .. }, _) => "Lettura in corso".to_string(),
        (Download::Complete, Some(at)) => {
            format!(
                "{count} letti · {}",
                files::downloaded(&files::at_clock(&at))
            )
        }
        (Download::Complete, None) => format!("{count} letti"),
        (Download::Incomplete { total: 0, .. }, _) => {
            "Nessun parametro ricevuto dalla scheda".to_string()
        }
        (Download::Incomplete { received, total }, _) => format!(
            "{received} di {total}, {} non ricevuti",
            total.saturating_sub(*received)
        ),
        (Download::Stale, Some(at)) => {
            format!(
                "{count} letti ({}) · non aggiornati: collegamento perso",
                files::downloaded(&files::at_clock(&at))
            )
        }
        (Download::Stale, None) => format!("{count} letti · non aggiornati: collegamento perso"),
    }
}

/// L'avviso di una lettura incompleta, con quello che resta spento; `busy` dice che
/// una scrittura è in corso e la rilettura aspetta. `None` se la lettura non è
/// incompleta. Accanto, se si può, c'è «Rileggi i parametri».
fn incomplete_text(state: &Download, missing: Option<usize>, busy: bool) -> Option<String> {
    let Download::Incomplete { received, total } = state else {
        return None;
    };
    let mut text = if *total == 0 {
        "Lettura finita senza parametri: la scheda non ne ha mandato nessuno. Carica, \
         Confronta e Salva restano spenti finché non arrivano."
            .to_string()
    } else {
        let lost = missing.unwrap_or(total.saturating_sub(*received));
        format!(
            "Lettura incompleta: {received} di {total}, {lost} non ricevuti. Si possono \
             modificare e scrivere i parametri ricevuti; Carica, Confronta e Salva restano \
             spenti finché non arrivano tutti."
        )
    };
    if busy {
        text += " Rileggi i parametri quando la scrittura è finita.";
    }
    Some(text)
}

/// Lo stato della lettura accanto alla ricerca, in una barra larga `room`: la
/// ricerca lascia allo stato la sua larghezza finché resta larga almeno
/// `SEARCH_MIN`; lo stato sta su una riga o va a capo tra parole in al più due,
/// dentro l'altezza della barra. Restituisce la larghezza della ricerca e lo stato
/// composto; `None` se lo stato non ci sta e va sotto la barra (la ricerca allora
/// prende tutto lo spazio, fino a `SEARCH_MAX`).
fn status_beside(
    ui: &Ui,
    t: &Tokens,
    status: &str,
    room: f32,
) -> (f32, Option<std::sync::Arc<eframe::egui::Galley>>) {
    let painter = ui.painter();
    let font = Face::Body.font(12.5);
    let one = fit::whole(painter, status, font.clone(), t.tx2);
    let search = (room - STATUS_GAP - one.size().x).clamp(SEARCH_MIN.min(room), SEARCH_MAX);
    let beside = room - search - STATUS_GAP;
    let galley = if one.size().x <= beside {
        Some(one)
    } else {
        fit::wrapped(painter, status, font, t.tx2, beside, STATUS_ROWS)
            .filter(|g| g.size().y <= TOOLS_HEIGHT)
    };
    match galley {
        Some(galley) => (search, Some(galley)),
        None => (room.min(SEARCH_MAX), None),
    }
}

/// L'avviso di un cambio di scheda con quello che è stato tolto; `None` se non
/// c'era niente da togliere.
fn board_changed_notice(dropped: usize, compared: bool) -> Option<Notice> {
    let mut text = match dropped {
        0 if !compared => return None,
        0 => "La scheda collegata è cambiata.".to_string(),
        1 => "La scheda collegata è cambiata: 1 modifica scartata.".to_string(),
        n => format!("La scheda collegata è cambiata: {n} modifiche scartate."),
    };
    if compared {
        text += " Il confronto con il file è stato chiuso.";
    }
    Some(Notice::new(Tone::Warn, text))
}

/// La frase al posto delle righe quando la scheda non ha dato parametri.
fn empty_text(state: &Download) -> &'static str {
    match state {
        Download::Running { .. } => "Lettura dei parametri in corso…",
        Download::Incomplete { .. } => {
            "La scheda non ha mandato nessun parametro: rileggi i parametri."
        }
        Download::Idle | Download::Complete | Download::Stale => {
            "Nessun parametro: collega la scheda per leggerli."
        }
    }
}

/// Una riga con l'icona (e il suo colore) davanti al testo, che va a capo.
fn note_line(ui: &mut Ui, (icon, icon_color): (Icon, Color32), text: &str, color: Color32) {
    ui.horizontal_top(|ui| {
        ui.spacing_mut().item_spacing.x = 8.0;
        widgets::icon(ui, icon, 14.0, icon_color);
        ui.add(Label::new(RichText::new(text).font(Face::Body.font(13.0)).color(color)).wrap());
    });
}

/// L'elenco dei nomi di un avviso, chiuso finché l'utente non lo apre.
fn name_list(ui: &mut Ui, t: &Tokens, list: &files::NameList) {
    CollapsingHeader::new(
        RichText::new(&list.title)
            .font(Face::Body.font(13.0))
            .color(t.tx2),
    )
    .id_salt("param-notice-list")
    .show(ui, |ui| {
        ui.horizontal_wrapped(|ui| {
            ui.spacing_mut().item_spacing = vec2(14.0, 4.0);
            // Ogni nome è intero: se non ci sta sulla riga va a capo tutto.
            for name in &list.names {
                let text = RichText::new(name).font(Face::Num.font(12.0)).color(t.tx);
                ui.add(Label::new(text).extend());
            }
        });
    });
}

/// La nota neutra sotto gli strumenti quando la scheda ha parametri che non si
/// possono chiedere uno per uno (`ParamStore::unrequestable`: indice oltre 32767);
/// `None` quando non ce ne sono.
fn unrequestable_note(count: usize) -> Option<String> {
    match count {
        0 => None,
        1 => Some("1 parametro non richiedibile (indice oltre 32767)".to_string()),
        n => Some(format!(
            "{n} parametri non richiedibili (indice oltre 32767)"
        )),
    }
}

/// Le due copie hanno gli stessi parametri con gli stessi valori (confrontati bit per
/// bit, così anche un NaN è uguale a se stesso) e lo stesso stato dello scaricamento.
fn same_store(a: &ParamStore, b: &ParamStore) -> bool {
    let same = |x: &Param, y: &Param| {
        x.name == y.name
            && x.value.to_bits() == y.value.to_bits()
            && x.kind == y.kind
            && x.index == y.index
    };
    a.state() == b.state()
        && a.iter().count() == b.iter().count()
        && a.iter().zip(b.iter()).all(|(x, y)| same(x, y))
}

/// Quello che la pagina legge dal collegamento: i parametri (copiati solo quando
/// cambiano) e lo stato del collegamento.
struct View {
    store: ParamStore,
    link: Link,
}

/// Quello che serve per disegnare, calcolato una volta per disegno.
struct Frame<'m> {
    /// Le righe dei gruppi dei metadati e i conteggi dei gruppi del profilo.
    groups: Vec<GroupRow<'m>>,
    profile_groups: Vec<Tally>,
    /// Perché "Scrivi sulla scheda" è spento; `None` se si può scrivere.
    reason: Option<String>,
    /// Le modifiche da scrivere, senza quelle di parametri che la scheda non ha più.
    edits: usize,
    /// Le modifiche di parametri che la scheda, letta tutta, non ha più.
    orphans: Vec<String>,
    /// Le larghezze delle colonne fisse della tabella.
    widths: table::Widths,
    /// Il nome per esteso ("Cosa fa") di ogni parametro dei metadati, senza doppioni:
    /// la colonna compare o no secondo tutti, così non va e viene mentre arrivano i
    /// parametri della scheda.
    whats: &'m [String],
}

pub struct Parametri {
    model: Model,
    query: String,
    filter: Filter,
    /// Il primo filtro mostrato quando non ci stanno tutti su una riga (`chip_row`).
    chip_start: usize,
    scope: Scope,
    /// Il campo in cui l'utente sta scrivendo e il suo testo.
    editing: Option<(String, String)>,
    notice: Option<Notice>,
    comparison: Option<Comparison>,
    /// La finestra dei file aperta, se c'è.
    dialog: Option<Dialog>,
    /// La copia dei parametri della scheda, rinnovata quando cambiano.
    store: ParamStore,
    /// Quando questa pagina ha visto finire lo scaricamento dei parametri.
    read_at: Option<SystemTime>,
    /// Lo scaricamento era completo al giro precedente.
    complete: bool,
    /// La revisione aperta prima di una scrittura grande.
    review: Option<Review>,
    /// Lo stato del collegamento al giro precedente, per vedere la chiusura.
    link_was: LinkState,
    /// `LinkStats::board_changes` al giro precedente: quando cambia, la scheda
    /// collegata non è più quella delle modifiche.
    board_changes: u32,
    /// Le modifiche proposte da un'altra pagina, da prendere al prossimo `poll`: chi
    /// le propone e i valori.
    handoff: Option<(String, Vec<(String, f32)>)>,
}

impl Parametri {
    pub fn new() -> Parametri {
        Parametri {
            model: Model::default(),
            query: String::new(),
            filter: Filter::All,
            chip_start: 0,
            scope: Scope::Selection,
            editing: None,
            notice: None,
            comparison: None,
            dialog: None,
            store: ParamStore::new(),
            read_at: None,
            complete: false,
            review: None,
            link_was: LinkState::Disconnected,
            board_changes: 0,
            handoff: None,
        }
    }

    /// La scheda collegata non è più quella delle modifiche: si tolgono modifiche,
    /// esiti, scritture (anche la coda), revisione e confronto. Restituisce quante
    /// modifiche sono state tolte e se c'era un confronto aperto.
    fn forget_board(&mut self) -> (usize, bool) {
        let dropped = self.model.forget_board();
        let compared = self.comparison.take().is_some();
        self.review = None;
        self.editing = None;
        (dropped, compared)
    }

    /// Segue lo stato del collegamento: quando si chiude quello che era per la scheda
    /// di prima si toglie, con l'avviso che dice quante modifiche. Chiuso è ogni
    /// collegamento azzerato dal collegamento stesso: Disconnetti (`Disconnected`), un
    /// errore (`Failed`) e un nuovo Collega (`Connecting`), che non passa da
    /// `Disconnected` e azzera anche `board_changes`. Un collegamento perso che torna è
    /// la stessa scheda e non toglie niente (lo dice `follow_board`, se poi si rivela
    /// un'altra).
    fn follow_link(&mut self, state: &LinkState) {
        let reset = |s: &LinkState| {
            matches!(
                s,
                LinkState::Disconnected | LinkState::Connecting | LinkState::Failed(_)
            )
        };
        let closed = reset(state) && !reset(&self.link_was);
        self.link_was = state.clone();
        if closed {
            let (dropped, compared) = self.forget_board();
            if let Some(notice) = files::dropped_notice("Collegamento chiuso", dropped, compared) {
                self.notice = Some(notice);
            }
        }
    }

    /// Segue l'identità della scheda: quando `board_changes` cambia (cresce con
    /// un'altra scheda, torna a zero con Collega e Disconnetti) modifiche, esiti,
    /// scritture e confronto erano per un'altra scheda e si tolgono.
    fn follow_board(&mut self, changes: u32) {
        if changes == self.board_changes {
            return;
        }
        self.board_changes = changes;
        let (dropped, compared) = self.forget_board();
        if let Some(notice) = board_changed_notice(dropped, compared) {
            self.notice = Some(notice);
        }
    }

    /// Un giro su quello che il collegamento pubblica: chiusura e cambio di scheda,
    /// fine della lettura, esiti nuovi delle scritture e scritture da mandare. La
    /// coda si svuota (ogni riga con il motivo) appena non si può scrivere: il
    /// collegamento lascia `Connected`, il drone si arma, l'identità della scheda non
    /// è confermata. `wall` è l'ora di sistema del giro (quella della lettura finita).
    fn follow(&mut self, s: &Shared, wall: SystemTime) -> Vec<Command> {
        self.follow_link(&s.link.state);
        self.follow_board(s.link.board_changes);
        let complete = *s.params.state() == Download::Complete;
        if complete && !self.complete {
            self.read_at = Some(wall);
        }
        // Uno scaricamento nuovo: l'ora di quello di prima non vale più.
        if matches!(s.params.state(), Download::Running { .. }) {
            self.read_at = None;
        }
        self.complete = complete;
        let model = &mut self.model;
        model
            .writes
            .absorb(&s.write_log, s.write_count, &mut model.edits, |name| {
                s.params.get(name).map(|p| p.kind)
            });
        // Un valore incerto resta segnato finché il core lo dà per incerto: uno
        // scaricamento che lo rilegge toglie il segno.
        model.writes.drop_settled(|name| s.params.unsettled(name));
        // Collegamento chiuso e parametri azzerati: le scritture aperte non
        // avranno più un esito.
        if s.link.state != LinkState::Connected && *s.params.state() == Download::Idle {
            model.writes.forget_open();
        }
        let blocked = Link::read(s).block();
        model.writes.pump(&model.edits, blocked.as_deref(), |name| {
            s.params.get(name).is_some()
        })
    }

    /// Che cosa si può fare con i file adesso.
    fn tools(&self, store: &ParamStore) -> FileTools {
        let read_at = self.read_at.map(ReadAt::of);
        file_tools(store.state(), store.missing(), read_at.as_ref())
    }

    /// "Scrivi sulla scheda": una modifica sola, piccola e scritta a mano, parte
    /// subito; altrimenti si apre la revisione e non parte niente. Con `blocked` (il
    /// motivo per cui la scrittura è spenta, `write_block`) o una scrittura in corso
    /// non fa niente, qualunque cosa abbia mandato il clic.
    fn press_write(&mut self, store: &ParamStore, meta: &MetaDb, blocked: Option<&str>) {
        if blocked.is_some() || self.model.writes.busy() {
            return;
        }
        let sendable = |n: &str| store.get(n).is_some() && !locked(n, meta.get(n));
        let edits = &self.model.edits;
        match review::review(edits, store, meta, self.model.file.as_deref(), sendable) {
            Some(r) => self.review = Some(r),
            None => self.model.writes.start(edits, sendable),
        }
    }

    /// L'utente conferma la revisione: si scrivono le modifiche elencate, con il
    /// valore elencato. Con `blocked` o una scrittura in corso non parte niente e la
    /// revisione resta aperta.
    fn confirm_review(&mut self, store: &ParamStore, meta: &MetaDb, blocked: Option<&str>) {
        if blocked.is_some() || self.model.writes.busy() {
            return;
        }
        let Some(r) = self.review.take() else {
            return;
        };
        let listed: BTreeMap<&str, f32> =
            r.entries.iter().map(|e| (e.name.as_str(), e.new)).collect();
        let edits = &self.model.edits;
        self.model.writes.start(edits, |n| {
            listed.get(n).copied() == edits.get(n)
                && store.get(n).is_some()
                && !locked(n, meta.get(n))
        });
    }

    /// Legge il collegamento; i parametri si copiano solo se sono cambiati.
    fn read(&mut self, gcs: &Gcs) -> View {
        let link = gcs.read(|s| {
            if !same_store(&self.store, &s.params) {
                self.store = s.params.clone();
            }
            Link::read(s)
        });
        View {
            store: std::mem::take(&mut self.store),
            link,
        }
    }

    /// Mette nelle modifiche i valori del file diversi da quelli della scheda, al
    /// posto delle modifiche di prima. Non scrive niente; durante una scrittura non
    /// carica, perché sostituirebbe le modifiche che si stanno scrivendo.
    fn load_file(
        &mut self,
        store: &ParamStore,
        meta: &MetaDb,
        file: &str,
        params: &[(String, f32)],
    ) -> Notice {
        if self.model.writes.busy() {
            return files::busy_notice(file);
        }
        let loaded = files::load(store, meta, params);
        let replaced = self.fill(&loaded, file);
        files::loaded_notice(file, &loaded, replaced)
    }

    /// Le modifiche proposte da un'altra pagina (`Handoff::Edits`), prese come un file
    /// caricato da `from`: niente si scrive, e durante una scrittura non entrano.
    fn take_handoff(
        &mut self,
        store: &ParamStore,
        meta: &MetaDb,
        from: &str,
        values: &[(String, f32)],
    ) -> Notice {
        if self.model.writes.busy() {
            return files::handoff_busy_notice(from);
        }
        let loaded = files::load(store, meta, values);
        self.fill(&loaded, from);
        files::handoff_notice(&loaded, from)
    }

    /// Mette `loaded` al posto delle modifiche di prima, come venute da `file`.
    /// Restituisce se c'erano modifiche non scritte, che sono state sostituite.
    fn fill(&mut self, loaded: &files::Loaded, file: &str) -> bool {
        let replaced = !self.model.edits.is_clean();
        self.model.cancel();
        // L'avviso di una scrittura fermata parlava delle modifiche di prima.
        self.model.writes.dismiss_halt();
        self.editing = None;
        for (name, v) in &loaded.edits {
            self.model.edits.set(name, *v);
        }
        self.model.file = (!loaded.edits.is_empty()).then(|| file.to_string());
        for (name, v, error) in &loaded.invalid {
            let draft = Draft {
                text: it_num(*v),
                error: error.clone(),
            };
            self.model.edits.set_draft(name, draft);
        }
        replaced
    }

    /// L'esito della finestra dei file, quando è chiusa.
    fn finish_dialog(&mut self, store: &ParamStore, meta: &MetaDb) {
        let Some(done) = self.dialog.as_ref().and_then(Dialog::poll) else {
            return;
        };
        self.dialog = None;
        match done {
            Done::Cancelled => {}
            Done::Notice(notice) => self.notice = Some(notice),
            Done::Opened {
                reading,
                file,
                text,
            } => {
                // Mentre la finestra era aperta la lettura può essere cambiata.
                if let Some(why) = self.tools(store).read {
                    self.notice = Some(files::late_notice(&file, reading, &why));
                    return;
                }
                match (parse_param_file(&text), reading) {
                    (Err(e), _) => {
                        self.notice = Some(files::unreadable_notice(&file, &e, reading));
                    }
                    (Ok(params), Reading::Load) => {
                        self.notice = Some(self.load_file(store, meta, &file, &params));
                    }
                    (Ok(params), Reading::Compare) => {
                        let at = self.read_at.map(clock);
                        let c = Comparison::new(store, meta, file, &params, at);
                        self.comparison = Some(c);
                    }
                }
            }
        }
    }

    /// La riga di stato dei parametri accanto alla ricerca.
    fn status(&self, view: &View) -> String {
        status_text(
            view.store.state(),
            view.store.iter().count(),
            self.read_at.map(clock),
        )
    }

    /// Quello che il disegno usa più volte: gruppi, conteggi, scrittura possibile e
    /// modifiche rimaste senza parametro.
    fn frame<'m>(&self, ui: &Ui, cx: &PageCx<'m>, view: &View) -> Frame<'m> {
        let edits = &self.model.edits;
        let store = &view.store;
        // Le modifiche di parametri che la scheda non ha non contano e non si
        // scrivono: stanno nel loro avviso. Si sa solo a lettura completa.
        let orphans = if view.link.complete {
            edits.orphans(store)
        } else {
            Vec::new()
        };
        let orphan = |name: &&str| orphans.iter().any(|o| o == name);
        let pending = Pending {
            busy: self.model.writes.busy(),
            loading: self.dialog.as_ref().is_some_and(|d| d.loading),
            invalid: edits.draft_names().filter(|n| !orphan(n)).count(),
            edits: edits.len() - edits.names().filter(orphan).count(),
        };
        Frame {
            groups: groups::group_rows(store, cx.meta, cx.profile, edits),
            profile_groups: groups::profile_tallies(store, cx.profile, edits),
            reason: write_block(view.link, pending),
            edits: pending.edits,
            orphans,
            widths: table::Widths::measure(ui, cx.tokens, cx.profile),
            whats: cx.meta.display_names(),
        }
    }

    fn toolbar(&mut self, ui: &mut Ui, cx: &PageCx, view: &View) {
        let t = cx.tokens;
        let (rect, _) =
            ui.allocate_exact_size(vec2(ui.available_width(), TOOLS_HEIGHT), Sense::hover());
        let compact = rect.width() < COMPACT_TOOLS;
        let count = view.store.iter().count();
        let status = self.status(view);
        let mut strip = ui.new_child(
            UiBuilder::new()
                .max_rect(rect)
                .layout(Layout::left_to_right(Align::Center)),
        );
        let busy = self.model.writes.busy();
        let tools = self.tools(&view.store);
        let open = self
            .dialog
            .is_some()
            .then_some("Una finestra dei file è già aperta");
        // Il motivo con la maiuscola, per il suggerimento: la riga sotto lo dice già.
        let capital = |why: &str| {
            let mut c = why.chars();
            c.next()
                .map(|f| f.to_uppercase().chain(c).collect::<String>())
                .unwrap_or_default()
        };
        let read_why = tools.read.as_deref().map(capital);
        let save_why = tools.save.as_ref().err().map(|w| capital(w));
        let why = open.or(read_why.as_deref());
        let save_off = open.or(save_why.as_deref());
        let stale = tools.save.clone().ok().flatten();
        let mut job = None;
        let mut below = false;
        let query = &mut self.query;
        widgets::bar(
            &mut strip,
            "param-tools",
            10.0,
            |ui| {
                ui.spacing_mut().item_spacing.x = STATUS_GAP;
                let room = ui.available_width().max(0.0);
                let (width, galley) = status_beside(ui, t, &status, room);
                bars::search(ui, t, query, count, width);
                match galley {
                    Some(galley) => {
                        let (rect, _) = ui.allocate_exact_size(galley.size(), Sense::hover());
                        ui.painter().galley(rect.min, galley, t.tx2);
                    }
                    None => below = true,
                }
            },
            |ui| {
                ui.spacing_mut().item_spacing.x = 8.0;
                if let Some(sim) = cx.sim {
                    let label = if view.link.armed {
                        "Disarma il veicolo finto"
                    } else {
                        "Arma il veicolo finto"
                    };
                    let off = sim_arm_reason(sim, view);
                    let response = widgets::tip(
                        bars::tool_button(ui, Icon::Lock, label, compact, off),
                        "Solo con il simulatore: arma o disarma il veicolo finto, per \
                         provare il blocco della scrittura",
                    );
                    if response.clicked() {
                        sim.set_armed(!view.link.armed);
                    }
                }
                if bars::tool_button(ui, Icon::File, "Confronta con un file…", compact, why)
                    .clicked()
                {
                    job = Some(Job::Open(Reading::Compare));
                }
                let load_why = why.or(busy.then_some("Scrittura in corso"));
                if bars::tool_button(ui, Icon::Download, "Carica da file…", compact, load_why)
                    .clicked()
                {
                    job = Some(Job::Open(Reading::Load));
                }
                if bars::tool_button(ui, Icon::Upload, "Salva su file…", compact, save_off)
                    .clicked()
                {
                    let (text, skipped) = files::save_text(&view.store, stale.as_ref());
                    let saved = count - skipped.len();
                    job = Some(Job::Save {
                        text,
                        saved,
                        skipped,
                        stale: stale.map(|at| at.clock),
                    });
                }
            },
        );
        if below {
            let text = RichText::new(&status)
                .font(Face::Body.font(12.5))
                .color(t.tx2);
            ui.add(Label::new(text).wrap());
        }
        if let Some(job) = job {
            match Dialog::open(ui.ctx(), cx.window, job) {
                Ok(dialog) => self.dialog = Some(dialog),
                Err(notice) => self.notice = Some(notice),
            }
        }
    }

    /// Sotto gli strumenti: la lettura incompleta con la rilettura, o perché i
    /// pulsanti dei file sono spenti.
    fn tools_lines(&mut self, ui: &mut Ui, cx: &PageCx, view: &View) {
        let t = cx.tokens;
        let busy = self.model.writes.busy();
        let store = &view.store;
        if let Some(text) = incomplete_text(store.state(), store.missing(), busy) {
            if view.link.connected && !busy {
                let notice = Notice::new(Tone::Warn, text);
                if bars::notice_line(ui, t, &notice, Some("Rileggi i parametri")) {
                    cx.gcs.send(Command::RequestParams);
                }
            } else {
                note_line(ui, (Icon::Alert, t.warn), &text, t.tx);
            }
        } else if let Some(text) = files::tools_note(&self.tools(store)) {
            note_line(ui, (Icon::Dash, t.tx2), &text, t.tx2);
        }
    }

    /// I filtri: Tutti, Modificati, Diversi dal consigliato e, senza la colonna dei
    /// gruppi, i gruppi del profilo e il menu dei gruppi dei metadati; poi dove cerca
    /// la ricerca.
    fn filters(
        &mut self,
        ui: &mut Ui,
        cx: &PageCx,
        view: &View,
        frame: &Frame,
        arrangement: Arrangement,
    ) {
        let t = cx.tokens;
        let mut filters = vec![
            ("Tutti".to_string(), Filter::All),
            ("Modificati".to_string(), Filter::Modified),
            (
                "Diversi dal consigliato".to_string(),
                Filter::DiffersFromRecommended,
            ),
        ];
        if arrangement == Arrangement::Stacked {
            filters.extend(
                cx.profile
                    .groups
                    .iter()
                    .enumerate()
                    .map(|(i, g)| (g.name.clone(), Filter::Group(i))),
            );
        }
        let chips: Vec<(String, Filter, usize)> = filters
            .into_iter()
            .map(|(label, filter)| {
                let count = filter_rows(
                    &view.store,
                    cx.meta,
                    &self.query,
                    &filter,
                    cx.profile,
                    &self.model.edits,
                )
                .len();
                (label, filter, count)
            })
            .collect();
        ui.horizontal_wrapped(|ui| {
            ui.spacing_mut().item_spacing = vec2(6.0, 6.0);
            self.chip_row(ui, t, &chips);
            // Il menu e "Cerca" con il selettore non si spezzano: se non ci stanno
            // vanno a capo interi.
            if arrangement == Arrangement::Stacked {
                // La forma più lunga che ci sta in una riga intera; va a capo se non
                // ci sta dopo i filtri.
                let full = ui.max_rect().width();
                let lists = (cx.profile, frame.groups.as_slice());
                let text =
                    groups::closed_fitting(ui, cx.profile, &frame.groups, &self.filter, full);
                let width = groups::dropdown_width(ui, &text).min(full);
                if ui.available_size_before_wrap().x < width {
                    ui.end_row();
                }
                let chosen = groups::dropdown(ui, t, lists, &self.filter, &text, width);
                if let Some(f) = chosen {
                    self.filter = f;
                }
            }
            let label =
                ui.painter()
                    .layout_no_wrap("Cerca".to_string(), Face::Body.font(12.5), t.tx2);
            let options = [(None, "Nella selezione"), (None, "In tutti")];
            let at = usize::from(self.scope == Scope::All);
            let block = SCOPE_GAP
                + label.size().x
                + ui.spacing().item_spacing.x
                + widgets::segmented_width(ui, &options, at, true);
            if ui.available_size_before_wrap().x < block {
                ui.end_row();
            } else {
                ui.add_space(SCOPE_GAP);
            }
            // Alta quanto il selettore, così resta centrata anche in testa a una riga.
            let size = vec2(label.size().x, widgets::SEGMENTED_H);
            ui.add_sized(size, Label::new(label));
            if let Some(i) = widgets::segmented(ui, t, &options, at, true) {
                self.scope = if i == 1 { Scope::All } else { Scope::Selection };
            }
        });
    }

    /// I filtri `chips` (testo, filtro, conteggio) su una riga sola: se non ci stanno
    /// tutti, le due frecce fanno scorrere la riga di un filtro alla volta e si vedono
    /// solo i filtri che ci stanno interi (`chip_window`). Così i gruppi del profilo non
    /// aggiungono righe sopra la tabella, e nessun testo è tagliato.
    fn chip_row(&mut self, ui: &mut Ui, t: &Tokens, chips: &[(String, Filter, usize)]) {
        let gap = ui.spacing().item_spacing.x;
        let widths: Vec<f32> = chips
            .iter()
            .map(|(label, filter, count)| {
                widgets::filter_width(ui, label, *count, self.filter == *filter)
            })
            .collect();
        let room = ui.available_size_before_wrap().x;
        let shown = chip_window(&widths, gap, room, self.chip_start);
        self.chip_start = shown.start;
        let paged = shown.len() < chips.len();
        if paged && chip_arrow(ui, t, true, shown.start > 0).clicked() {
            self.chip_start = shown.start.saturating_sub(1);
        }
        for (label, filter, count) in chips.get(shown.clone()).unwrap_or_default() {
            if widgets::filter(ui, t, label, *count, self.filter == *filter).clicked() {
                self.filter = filter.clone();
            }
        }
        if paged && chip_arrow(ui, t, false, shown.end < chips.len()).clicked() {
            self.chip_start = shown.start + 1;
        }
    }

    /// Il pannello della tabella, alto `height`, con la barra di scrittura in fondo.
    /// Dentro una parte che scorre (`scrolls`) il pannello non scende sotto
    /// `table_floor`: la pagina scorre per mostrare il resto. Dove niente scorre
    /// (tutto affiancato) resta alto `height` e la barra di scrittura sta sempre dentro
    /// la finestra: si accorcia la tabella.
    fn table_panel(
        &mut self,
        ui: &mut Ui,
        cx: &PageCx,
        view: &View,
        frame: &Frame,
        (height, scrolls): (f32, bool),
    ) {
        let t = cx.tokens;
        let filter = search_filter(&self.filter, &self.query, self.scope);
        let rows = filter_rows(
            &view.store,
            cx.meta,
            &self.query,
            &filter,
            cx.profile,
            &self.model.edits,
        );
        let busy = self.model.writes.busy();
        let empty = if view.store.iter().next().is_none() {
            empty_text(view.store.state())
        } else if self.query.trim().is_empty() {
            "Nessun parametro con questo filtro."
        } else {
            "Nessun parametro trovato con questa ricerca."
        };
        let mut actions = Vec::new();
        let mut bar = None;
        widgets::panel(ui, t, |ui| {
            // Il filetto del pannello prende un punto sopra e uno sotto.
            let progress = busy.then(|| self.model.writes.progress());
            let state = BarState {
                edits: frame.edits,
                progress,
                reason: frame.reason.as_deref(),
                armed: view.link.armed,
                cancel: self.model.cancel_meaning(),
            };
            let plan = bars::bar_plan(ui, t, &state, ui.available_width());
            // Dove la pagina scorre: intestazione, tre righe e la barra intera, sempre.
            let floor = if scrolls {
                table_floor(plan.height)
            } else {
                0.0
            };
            let inner = height.max(floor) - 2.0;
            let model = &self.model;
            let make = |p| model.row(p, cx.meta, cx.profile);
            let list = Rows {
                list: &rows,
                make: &make,
                empty,
                widths: frame.widths,
                whats: frame.whats,
            };
            actions = table::table(ui, t, list, &mut self.editing, inner - plan.height);
            bar = bars::write_bar(ui, t, &state, &plan);
        });
        for action in actions {
            match action {
                Action::Select(name) => self.model.selected = Some(name),
                Action::Commit { name, text } => {
                    self.model.commit(&view.store, cx.meta, &name, &text);
                }
                Action::Choose { name, value } => {
                    self.model.choose(&view.store, cx.meta, &name, value);
                }
            }
        }
        match bar {
            Some(BarAction::Write) => {
                self.press_write(&view.store, cx.meta, frame.reason.as_deref());
                ui.ctx().request_repaint();
            }
            Some(BarAction::Cancel) => {
                self.model.cancel();
                self.editing = None;
            }
            None => {}
        }
    }

    /// Quanto dell'inizio del dettaglio deve restare in vista sotto la tabella, in
    /// una parte larga `width`: con una riga scelta l'essenziale (`detail::top`),
    /// senza il pannello vuoto; con lo spazio sopra.
    fn detail_peek(&self, ui: &mut Ui, cx: &PageCx, view: &View, width: f32) -> f32 {
        let t = cx.tokens;
        let selected = self.model.selected.as_deref();
        // In una parte invisibile, dall'alto in basso come il dettaglio vero.
        let at = ui.max_rect().min;
        let mut child = ui.new_child(
            UiBuilder::new()
                .id_salt("param-detail-top")
                .max_rect(Rect::from_min_size(at, vec2(width, f32::INFINITY)))
                .layout(Layout::top_down(Align::Min))
                .invisible(),
        );
        match selected.and_then(|n| view.store.get(n)) {
            Some(p) => detail::top(&mut child, t, &self.model.row(p, cx.meta, cx.profile)),
            None => detail::empty(&mut child, t, selected),
        }
        child.min_rect().height() + PANEL_GAP
    }

    fn detail_panel(&mut self, ui: &mut Ui, cx: &PageCx, view: &View) {
        let t = cx.tokens;
        let Some(name) = self.model.selected.clone() else {
            detail::empty(ui, t, None);
            return;
        };
        let Some(p) = view.store.get(&name) else {
            detail::empty(ui, t, Some(&name));
            return;
        };
        let row = self.model.row(p, cx.meta, cx.profile);
        match detail::detail(ui, t, &row) {
            Some(DetailAction::UseRecommended) => {
                if let Some(rec) = cx.profile.recommended_for(&name) {
                    self.model.choose(&view.store, cx.meta, &name, rec.value);
                }
            }
            Some(DetailAction::Keep) => self.model.keep(&name),
            None => {}
        }
    }

    /// Il corpo della pagina, disposto secondo `arrangement`.
    fn body(
        &mut self,
        ui: &mut Ui,
        cx: &PageCx,
        view: &View,
        frame: &Frame,
        arrangement: Arrangement,
    ) {
        let width = ui.available_width();
        let height = ui.available_height();
        let column = Layout::top_down(Align::Min);
        if arrangement == Arrangement::Stacked {
            // Finestra stretta: i gruppi sono nel menu, il dettaglio va sotto la
            // tabella e la pagina scorre.
            self.table_then_detail(ui, cx, view, frame, height);
            return;
        }
        ui.horizontal_top(|ui| {
            ui.spacing_mut().item_spacing.x = PANEL_GAP;
            ui.allocate_ui_with_layout(vec2(groups::COLUMN_W, height), column, |ui| {
                ui.set_width(groups::COLUMN_W);
                let lists = (frame.profile_groups.as_slice(), frame.groups.as_slice());
                let chosen = groups::column(ui, cx.tokens, cx.profile, lists, &self.filter, height);
                if let Some(f) = chosen {
                    self.filter = f;
                }
            });
            let rest = width - groups::COLUMN_W - PANEL_GAP;
            if arrangement == Arrangement::Column {
                ui.allocate_ui_with_layout(vec2(rest, height), column, |ui| {
                    ui.set_width(rest);
                    self.table_then_detail(ui, cx, view, frame, height);
                });
                return;
            }
            let table_width = rest - PANEL_GAP - DETAIL_WIDTH;
            ui.allocate_ui_with_layout(vec2(table_width, height), column, |ui| {
                ui.set_width(table_width);
                self.table_panel(ui, cx, view, frame, (height, false));
            });
            ui.allocate_ui_with_layout(vec2(DETAIL_WIDTH, height), column, |ui| {
                ui.set_width(DETAIL_WIDTH);
                ScrollArea::vertical()
                    .id_salt("param-detail")
                    .auto_shrink([false, true])
                    .max_height(height)
                    .show_settled(ui, |ui| self.detail_panel(ui, cx, view));
            });
        });
    }

    /// La tabella e, sotto, il dettaglio, in una parte alta `height` che scorre. La
    /// tabella lascia in vista l'inizio del dettaglio (`table_height`).
    fn table_then_detail(
        &mut self,
        ui: &mut Ui,
        cx: &PageCx,
        view: &View,
        frame: &Frame,
        height: f32,
    ) {
        ScrollArea::vertical()
            .id_salt("param-page")
            .auto_shrink([false, false])
            .max_height(height)
            .show_settled(ui, |ui| {
                ui.spacing_mut().item_spacing.y = PANEL_GAP;
                let peek = self.detail_peek(ui, cx, view, ui.available_width());
                self.table_panel(ui, cx, view, frame, (table_height(height, peek), true));
                self.detail_panel(ui, cx, view);
            });
    }
}

impl Page for Parametri {
    fn id(&self) -> &'static str {
        "parametri"
    }

    fn title(&self) -> &'static str {
        "Parametri"
    }

    /// A ogni giro, anche con un'altra pagina a schermo: gli esiti nuovi di
    /// `write_log` e le scritture in coda.
    fn poll(&mut self, cx: &PollCx) {
        let commands = cx.gcs.read(|s| self.follow(s, cx.wall));
        for command in commands {
            cx.gcs.send(command);
        }
        if let Some((from, values)) = self.handoff.take() {
            cx.gcs.read(|s| {
                if !same_store(&self.store, &s.params) {
                    self.store = s.params.clone();
                }
            });
            let store = std::mem::take(&mut self.store);
            self.notice = Some(self.take_handoff(&store, cx.meta, &from, &values));
            self.store = store;
        }
    }

    fn accept(&mut self, h: &Handoff) {
        match h {
            Handoff::Edits { from, values } => self.handoff = Some((from.clone(), values.clone())),
            Handoff::JoypadFlight | Handoff::PadChosen(_) | Handoff::PadNote(_) => {}
        }
    }

    fn ui(&mut self, ui: &mut Ui, cx: &mut PageCx) {
        let view = self.read(cx.gcs);
        self.finish_dialog(&view.store, cx.meta);
        self.draw(ui, cx, &view);
        self.store = view.store;
    }
}

impl Parametri {
    /// La pagina con i parametri e lo stato del collegamento di `view`.
    fn draw(&mut self, ui: &mut Ui, cx: &PageCx, view: &View) {
        let t = cx.tokens;
        self.model.settle();
        let frame = self.frame(ui, cx, view);
        ui.spacing_mut().item_spacing = vec2(PANEL_GAP, 14.0);
        self.toolbar(ui, cx, view);
        self.tools_lines(ui, cx, view);
        // Solo con --sim: il motivo per cui «Arma il veicolo finto» è spento non
        // sta altrove, e dice che cosa fare. Senza collegamento basta lo stato.
        if let Some(why) = cx
            .sim
            .filter(|_| view.link.connected)
            .and_then(|sim| sim_arm_reason(sim, view))
        {
            bars::reason_line(ui, t, Icon::Lock, why);
        }
        if let Some(notice) = self.notice.clone() {
            ui.scope(|ui| {
                ui.spacing_mut().item_spacing.y = 4.0;
                if bars::notice_line(ui, t, &notice, None) {
                    self.notice = None;
                }
                if let Some(list) = &notice.list {
                    name_list(ui, t, list);
                }
            });
        }
        if let Some(halt) = self.model.writes.halt() {
            let text = halt_text(halt, self.model.writes.written());
            if bars::notice_line(ui, t, &Notice::new(Tone::Warn, text), None) {
                self.model.writes.dismiss_halt();
            }
        }
        if !frame.orphans.is_empty() {
            let notice = files::orphans_notice(&frame.orphans);
            if bars::notice_line(ui, t, &notice, Some("Togli queste modifiche")) {
                self.model.drop_orphans(&frame.orphans);
            }
        }
        if let Some(note) = unrequestable_note(view.store.unrequestable()) {
            let text = RichText::new(note).font(Face::Body.font(12.5)).color(t.tx2);
            ui.add(Label::new(text).wrap());
        }
        let arrangement = arrangement(ui.available_width(), table::min_width(&frame.widths));
        self.filters(ui, cx, view, &frame, arrangement);
        self.body(ui, cx, view, &frame, arrangement);
        if let Some(comparison) = &self.comparison {
            if !files::comparison_window(ui.ctx(), t, comparison) {
                self.comparison = None;
            }
        }
        if let Some(r) = &self.review {
            let blocked = frame.reason.as_deref();
            match review_window(ui.ctx(), t, r, &view.store, blocked) {
                Some(Choice::Write) => {
                    self.confirm_review(&view.store, cx.meta, blocked);
                    ui.ctx().request_repaint();
                }
                Some(Choice::Cancel) => self.review = None,
                None => {}
            }
        }
    }
}

/// `sim_arm_block` con lo stato di adesso: `FS_THR_ENABLE` come la GCS l'ha letto
/// dal finto (MAVLink), i failsafe dal modello del finto.
fn sim_arm_reason(sim: &FakeVehicle, view: &View) -> Option<&'static str> {
    let fs_thr_enable = view.store.get("FS_THR_ENABLE").map(|p| p.value);
    sim_arm_block(
        view.link.connected,
        view.link.armed,
        fs_thr_enable,
        &sim.copter(),
    )
}

/// Perché il pulsante del veicolo finto che arma e disarma è spento; `None` se si
/// può premere. Disarmare si può sempre. Armare solo se il finto resta armato
/// senza i comandi del joypad, cioè con `FS_THR_ENABLE` letto e uguale a 0 e senza
/// un failsafe in corso: con il failsafe radio acceso il modello di ArduCopter,
/// come la scheda, senza MANUAL_CONTROL va in failsafe e disarma da solo.
fn sim_arm_block(
    connected: bool,
    armed: bool,
    fs_thr_enable: Option<f32>,
    copter: &CopterView,
) -> Option<&'static str> {
    if !connected {
        Some("Scheda non collegata")
    } else if armed {
        None
    } else if copter.radio_failsafe || copter.gcs_failsafe {
        Some(SIM_ARM_FAILSAFE)
    } else {
        match fs_thr_enable {
            None => Some(SIM_ARM_UNREAD),
            Some(v) if v != 0.0 => Some(SIM_ARM_RADIO_FAILSAFE),
            Some(_) => None,
        }
    }
}

const SIM_ARM_UNREAD: &str = "FS_THR_ENABLE non ancora letto dal veicolo finto";
const SIM_ARM_RADIO_FAILSAFE: &str = "Con FS_THR_ENABLE diverso da 0 il veicolo finto, senza i \
    comandi del joypad, va in failsafe radio e disarma da solo: per provare il blocco della \
    scrittura scrivi FS_THR_ENABLE 0";
const SIM_ARM_FAILSAFE: &str = "Il veicolo finto è in failsafe (radio o GCS) e non si arma \
    finché il failsafe non si chiude: un riavvio della scheda lo chiude";

/// I filtri larghi `widths` che stanno interi su una riga larga `room`, con `gap` fra
/// l'uno e l'altro, a partire dal filtro `start`. Se ci stanno tutti, tutti; se no la
/// riga lascia il posto alle due frecce (`chip_arrow`), comincia al più tardi da dove
/// i filtri fino all'ultimo la riempiono, e mostra sempre almeno un filtro.
fn chip_window(widths: &[f32], gap: f32, room: f32, start: usize) -> std::ops::Range<usize> {
    let span = |list: &[f32]| list.iter().sum::<f32>() + gap * list.len().saturating_sub(1) as f32;
    if span(widths) <= room {
        return 0..widths.len();
    }
    let room = room - 2.0 * (widgets::FILTER_H + gap);
    let mut start = start.min(widths.len().saturating_sub(1));
    // L'ultima pagina è piena: si torna indietro finché i filtri fino in fondo ci stanno.
    while start > 0
        && widths
            .get(start - 1..)
            .is_some_and(|tail| span(tail) <= room)
    {
        start -= 1;
    }
    let mut end = start;
    while end < widths.len() && (end == start || span(&widths[start..=end]) <= room) {
        end += 1;
    }
    start..end
}

/// Una freccia della riga dei filtri (`left`: verso i primi), quadrata e alta come
/// un filtro; spenta con `enabled` falso. Il perché sta nel testo al passaggio.
fn chip_arrow(ui: &mut Ui, t: &Tokens, left: bool, enabled: bool) -> eframe::egui::Response {
    let side = widgets::FILTER_H;
    let sense = if enabled {
        eframe::egui::Sense::click()
    } else {
        eframe::egui::Sense::hover()
    };
    let (rect, response) = ui.allocate_exact_size(vec2(side, side), sense);
    let stroke = if enabled && response.hovered() {
        t.acc
    } else {
        t.line
    };
    let painter = ui.painter();
    painter.rect(
        rect,
        eframe::egui::CornerRadius::same(14),
        t.panel,
        eframe::egui::Stroke::new(1.0, stroke),
        eframe::egui::StrokeKind::Inside,
    );
    let c = rect.center();
    let (dx, dy) = (3.5, 6.0);
    let tip = if left { -dx } else { dx };
    let color = if enabled { t.tx2 } else { t.tx3 };
    painter.add(eframe::egui::Shape::convex_polygon(
        vec![
            eframe::egui::pos2(c.x + tip, c.y),
            eframe::egui::pos2(c.x - tip, c.y - dy),
            eframe::egui::pos2(c.x - tip, c.y + dy),
        ],
        color,
        eframe::egui::Stroke::NONE,
    ));
    let words = if left { "Filtri prima" } else { "Altri filtri" };
    widgets::tip(response, words)
}

#[cfg(test)]
fn store_with(
    params: &[(&str, f32, mavlink::dialects::ardupilotmega::MavParamType)],
) -> ParamStore {
    use std::time::Instant;

    use mavlink::dialects::ardupilotmega::PARAM_VALUE_DATA;
    use mavlink::types::CharArray;

    let mut store = ParamStore::new();
    store.set_target((1, 1));
    let now = Instant::now();
    store.start_download(now);
    let count = u16::try_from(params.len()).expect("al massimo 65535 parametri");
    for (i, (name, value, kind)) in params.iter().enumerate() {
        store.on_param_value(
            &PARAM_VALUE_DATA {
                param_value: *value,
                param_count: count,
                param_index: u16::try_from(i).expect("indice in u16"),
                param_id: CharArray::from(*name),
                param_type: *kind,
            },
            now,
        );
    }
    store
}

/// Un elenco di parametri reali (REAL32), come li serve il veicolo finto.
#[cfg(test)]
fn store_from(params: &[(String, f32)]) -> ParamStore {
    use mavlink::dialects::ardupilotmega::MavParamType;

    let typed: Vec<(&str, f32, MavParamType)> = params
        .iter()
        .map(|(n, v)| (n.as_str(), *v, MavParamType::MAV_PARAM_TYPE_REAL32))
        .collect();
    store_with(&typed)
}

/// I 1000 parametri della scheda letti il 18/11/2026, come li scarica la GCS.
#[cfg(test)]
fn baseline_store() -> ParamStore {
    store_from(&gc_core::sim::baseline_params())
}

/// Nelle prove del guscio, la chiave del numero di clic presi da «Scrivi» della
/// revisione e da «Chiudi» del confronto (`test_dialog`).
#[cfg(test)]
pub(crate) const TEST_DIALOG_TAKEN: &str = "clic-presi-dalla-finestra-di-prova";

/// Nelle prove del guscio: le due finestre della pagina, aperte con dati di prova, come
/// la pagina le apre (la revisione delle modifiche, modale, e il confronto con un file).
/// I clic presi da «Scrivi» e da «Chiudi» si contano in `TEST_DIALOG_TAKEN`; la
/// finestra resta aperta.
#[cfg(test)]
pub(crate) fn test_dialog(ctx: &eframe::egui::Context, t: &Tokens, review: bool) {
    let taken = if review {
        let r = review::Review {
            entries: vec![review::Entry {
                name: "FS_GCS_ENABLE".into(),
                new: 1.0,
                warning: None,
                cuts_link: false,
            }],
            file: None,
        };
        review::review_window(ctx, t, &r, &ParamStore::default(), None)
            == Some(review::Choice::Write)
    } else {
        let c = Comparison {
            file: "prova.param".into(),
            changed: vec![("FS_GCS_ENABLE".into(), 0.0, 1.0)],
            locked: Vec::new(),
            only_board: Vec::new(),
            only_file: Vec::new(),
            read_at: "—".into(),
        };
        !files::comparison_window(ctx, t, &c)
    };
    if taken {
        ctx.data_mut(|d| {
            *d.get_temp_mut_or_default::<u32>(eframe::egui::Id::NULL.with(TEST_DIALOG_TAKEN)) += 1;
        });
    }
}

#[cfg(test)]
mod tests {
    use gc_core::params::file::{compare, write_param_file};

    use super::*;

    /// I filtri su una riga: tutti se ci stanno; se no solo quelli interi dopo le
    /// frecce, dal primo chiesto, con l'ultima pagina piena e almeno un filtro.
    #[test]
    fn the_filter_row_shows_only_whole_filters() {
        let w = [50.0, 60.0, 70.0, 80.0];
        // Tutti: 260 + 3 spazi da 6.
        assert_eq!(chip_window(&w, 6.0, 278.0, 2), 0..4);
        // 200 di posto meno le frecce (2 × 34): 132 per i filtri.
        assert_eq!(chip_window(&w, 6.0, 200.0, 0), 0..2);
        // 60 + 6 + 70 = 136: dal secondo ci sta solo il secondo.
        assert_eq!(chip_window(&w, 6.0, 200.0, 1), 1..2);
        // Dall'ultimo non si torna indietro: 70 + 6 + 80 = 156.
        assert_eq!(chip_window(&w, 6.0, 200.0, 3), 3..4);
        // Un inizio oltre la fine diventa l'ultimo.
        assert_eq!(chip_window(&w, 6.0, 200.0, 9), 3..4);
        // Più posto: dall'ultimo si torna indietro finché la coda ci sta.
        assert_eq!(chip_window(&w, 6.0, 230.0, 3), 2..4);
        // Senza posto almeno un filtro.
        assert_eq!(chip_window(&w, 6.0, 10.0, 1), 1..2);
    }
    use gc_core::sim::CopterModel;

    #[test]
    fn sim_arm_button_only_when_the_fake_can_hold_the_arming() {
        let idle = CopterModel::new().view();
        // Si arma solo con FS_THR_ENABLE 0 e senza failsafe.
        assert_eq!(sim_arm_block(true, false, Some(0.0), &idle), None);
        assert_eq!(
            sim_arm_block(true, false, Some(1.0), &idle),
            Some(SIM_ARM_RADIO_FAILSAFE)
        );
        assert_eq!(
            sim_arm_block(true, false, None, &idle),
            Some(SIM_ARM_UNREAD)
        );
        for failsafe in [
            CopterView {
                radio_failsafe: true,
                ..idle
            },
            CopterView {
                gcs_failsafe: true,
                ..idle
            },
        ] {
            assert_eq!(
                sim_arm_block(true, false, Some(0.0), &failsafe),
                Some(SIM_ARM_FAILSAFE)
            );
        }
        // Disarmare si può sempre, da collegati.
        let fs = CopterView {
            radio_failsafe: true,
            ..idle
        };
        assert_eq!(sim_arm_block(true, true, Some(1.0), &fs), None);
        assert_eq!(
            sim_arm_block(false, true, Some(0.0), &idle),
            Some("Scheda non collegata")
        );
    }

    /// La riga del motivo nell'area di lavoro vera (`testkit::draw`), alle due
    /// misure della finestra, nei due temi e alle scale dello schermo: intera, mai
    /// accorciata, dentro la pagina, con l'icona che non tocca il testo
    /// (`testkit::check`). Il motivo più lungo a 1000 px va a capo.
    #[test]
    fn sim_arm_reason_line_is_whole_at_the_window_sizes() {
        use crate::testkit;
        use crate::theme::ThemeKind;

        for size in testkit::SIZES {
            for kind in [ThemeKind::Dark, ThemeKind::Light] {
                for ppp in testkit::SCALES {
                    let ctx = testkit::context(kind, ppp);
                    let t = crate::theme::tokens(kind);
                    for why in [SIM_ARM_UNREAD, SIM_ARM_RADIO_FAILSAFE, SIM_ARM_FAILSAFE] {
                        let shot = testkit::draw(&ctx, size, ScrollStyle::solid(), |ui| {
                            bars::reason_line(ui, &t, Icon::Lock, why)
                        });
                        let case = testkit::case(size, kind, ppp, why);
                        testkit::check(&shot, &case);
                        let text: String = shot.texts.iter().map(|d| d.text.as_str()).collect();
                        let squash =
                            |s: &str| s.chars().filter(|c| !c.is_whitespace()).collect::<String>();
                        assert_eq!(squash(&text), squash(why), "{case}");
                        assert!(!shot.icons.is_empty(), "{case}: niente icona");
                        if size.x == 1000.0 && why == SIM_ARM_RADIO_FAILSAFE {
                            let line = shot.texts[0].rect.height();
                            assert!(line > 20.0, "{case}: «{why}» in una riga");
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn sim_arm_reasons_say_why_and_what_to_do() {
        assert!(SIM_ARM_RADIO_FAILSAFE.contains("FS_THR_ENABLE diverso da 0"));
        assert!(SIM_ARM_RADIO_FAILSAFE.contains("failsafe radio e disarma da solo"));
        assert!(SIM_ARM_RADIO_FAILSAFE.ends_with("scrivi FS_THR_ENABLE 0"));
        assert!(SIM_ARM_FAILSAFE.contains("un riavvio della scheda lo chiude"));
        // Testi interi, senza spazi doppi lasciati dalle righe spezzate.
        for text in [SIM_ARM_UNREAD, SIM_ARM_RADIO_FAILSAFE, SIM_ARM_FAILSAFE] {
            assert!(!text.contains("  "), "{text}");
            assert!(!text.contains('…'), "{text}");
        }
    }

    #[test]
    fn loading_file_fills_edits_only() {
        let store = baseline_store();
        let mut params = gc_core::sim::baseline_params();
        for (name, value) in &mut params {
            match name.as_str() {
                "BATT_CAPACITY" => *value = 5000.0,
                "BATT_CRT_VOLT" => *value = 10.2,
                "BATT_FS_LOW_ACT" => *value = 2.0,
                _ => {}
            }
        }
        let text = write_param_file(params.iter().map(|(n, v)| (n.as_str(), *v)));
        let file = parse_param_file(&text).unwrap();
        let differences = compare(&store, &file).changed.len();
        assert_eq!(differences, 3);
        let mut page = Parametri::new();
        page.load_file(&store, MetaDb::embedded(), "prova.parm", &file);
        assert_eq!(page.model.edits.len(), differences);
        // Niente in coda: anche con la scrittura permessa non parte nessun comando.
        let writes = &mut page.model.writes;
        assert!(writes.pump(&page.model.edits, None, |_| true).is_empty());
        assert!(!writes.busy());
    }

    #[test]
    fn handoff_fills_edits_only() {
        let store = baseline_store();
        let meta = MetaDb::embedded();
        let mut page = Parametri::new();
        let from = "Joypad e modi di volo";
        let values = vec![
            ("BATT_CAPACITY".to_string(), 5000.0),
            ("BATT_CRT_VOLT".to_string(), 10.2),
        ];
        let notice = page.take_handoff(&store, meta, from, &values);
        assert_eq!(page.model.edits.len(), 2);
        assert_eq!(page.model.file.as_deref(), Some(from));
        assert_eq!(
            notice.text,
            "2 modifiche proposte da «Joypad e modi di volo»: controllale e scrivi sulla scheda"
        );
        // Niente in coda: anche con la scrittura permessa non parte nessun comando.
        let writes = &mut page.model.writes;
        assert!(writes.pump(&page.model.edits, None, |_| true).is_empty());
        assert!(!writes.busy());
        // Durante una scrittura le proposte non entrano.
        page.model.writes.start(&page.model.edits, |_| true);
        assert!(!page
            .model
            .writes
            .pump(&page.model.edits, None, |_| true)
            .is_empty());
        let other = vec![("BATT_FS_LOW_ACT".to_string(), 2.0)];
        let notice = page.take_handoff(&store, meta, from, &other);
        assert_eq!(notice, files::handoff_busy_notice(from));
        assert_eq!(page.model.edits.get("BATT_FS_LOW_ACT"), None);
    }

    /// Dal guscio: `accept` tiene le proposte, il `poll` seguente le prende con i
    /// parametri del collegamento, e nessun comando parte.
    #[test]
    fn a_handoff_is_taken_at_the_next_poll() {
        let gcs = Gcs::start(Box::new(|| {}));
        let (pilot, _stepper) = crate::banner::tests::stepped_pilot();
        let status = pilot.status();
        let cx = PollCx {
            gcs: &gcs,
            meta: MetaDb::embedded(),
            sim: None,
            esc: &crate::pages::EscStore::load(None),
            window: &eframe::Frame::_new_kittest(),
            pilot: &pilot,
            pilot_status: &status,
            now: std::time::Instant::now(),
            wall: std::time::SystemTime::now(),
        };
        let mut page = Parametri::new();
        page.accept(&Handoff::Edits {
            from: "Joypad e modi di volo".into(),
            values: vec![("BATT_CAPACITY".into(), 5000.0)],
        });
        page.poll(&cx);
        // Senza parametri letti il nome non è sulla scheda: nessuna modifica, e
        // l'avviso lo dice.
        assert_eq!(page.model.edits.len(), 0);
        let notice = page.notice.clone().expect("avviso delle proposte");
        assert!(
            notice.text.contains("non è sulla scheda"),
            "{}",
            notice.text
        );
        assert!(page
            .model
            .writes
            .pump(&page.model.edits, None, |_| true)
            .is_empty());
    }

    #[test]
    fn a_file_is_not_loaded_while_a_write_is_running() {
        let store = baseline_store();
        let mut page = Parametri::new();
        page.model.edits.set("BATT_CAPACITY", 5000.0);
        page.model.writes.start(&page.model.edits, |_| true);
        let sent = page.model.writes.pump(&page.model.edits, None, |_| true);
        assert_eq!(sent.len(), 1);
        let file = vec![("BATT_CRT_VOLT".to_string(), 10.2)];
        let notice = page.load_file(&store, MetaDb::embedded(), "nuovo.parm", &file);
        assert_eq!(notice, files::busy_notice("nuovo.parm"));
        // Le modifiche e la scrittura in corso restano com'erano.
        assert_eq!(page.model.edits.get("BATT_CAPACITY"), Some(5000.0));
        assert_eq!(page.model.edits.get("BATT_CRT_VOLT"), None);
        assert!(page.model.writes.is_writing("BATT_CAPACITY"));
    }

    #[test]
    fn parameters_that_cannot_be_requested_are_a_note_only_when_there_are_some() {
        assert_eq!(unrequestable_note(0), None);
        assert_eq!(
            unrequestable_note(1).as_deref(),
            Some("1 parametro non richiedibile (indice oltre 32767)")
        );
        assert_eq!(
            unrequestable_note(3).as_deref(),
            Some("3 parametri non richiedibili (indice oltre 32767)")
        );
    }

    #[test]
    fn the_status_says_how_many_were_read_and_how_many_are_missing() {
        assert_eq!(
            status_text(&Download::Complete, 1000, Some("01:43:37".to_string())),
            "1000 letti · scaricamento finito alle 01:43:37, con le scritture confermate dopo"
        );
        assert_eq!(status_text(&Download::Complete, 1000, None), "1000 letti");
        let incomplete = Download::Incomplete {
            received: 980,
            total: 1000,
        };
        assert_eq!(
            status_text(&incomplete, 980, None),
            "980 di 1000, 20 non ricevuti"
        );
        let nothing = Download::Incomplete {
            received: 0,
            total: 0,
        };
        assert_eq!(
            status_text(&nothing, 0, None),
            "Nessun parametro ricevuto dalla scheda"
        );
    }

    #[test]
    fn an_incomplete_download_offers_the_reread_and_says_what_stays_off() {
        let incomplete = Download::Incomplete {
            received: 980,
            total: 1000,
        };
        assert_eq!(
            incomplete_text(&incomplete, Some(20), false).as_deref(),
            Some(
                "Lettura incompleta: 980 di 1000, 20 non ricevuti. Si possono modificare e \
                 scrivere i parametri ricevuti; Carica, Confronta e Salva restano spenti \
                 finché non arrivano tutti."
            )
        );
        assert!(incomplete_text(&incomplete, Some(20), true)
            .unwrap()
            .ends_with("Rileggi i parametri quando la scrittura è finita."));
        for state in [Download::Complete, Download::Idle, Download::Stale] {
            assert_eq!(incomplete_text(&state, Some(0), false), None, "{state:?}");
        }
        // Finita senza aver ricevuto niente: anche qui c'è l'avviso, e con lui la
        // rilettura.
        let nothing = Download::Incomplete {
            received: 0,
            total: 0,
        };
        assert_eq!(
            incomplete_text(&nothing, None, false).as_deref(),
            Some(
                "Lettura finita senza parametri: la scheda non ne ha mandato nessuno. \
                 Carica, Confronta e Salva restano spenti finché non arrivano."
            )
        );
        // La tabella vuota non dice di collegare una scheda che è collegata.
        assert_eq!(
            empty_text(&nothing),
            "La scheda non ha mandato nessun parametro: rileggi i parametri."
        );
        assert!(!empty_text(&nothing).contains("collega"));
        assert_eq!(
            empty_text(&Download::Idle),
            "Nessun parametro: collega la scheda per leggerli."
        );
    }

    #[test]
    fn disconnecting_drops_edits_results_and_the_comparison_with_a_notice() {
        let store = baseline_store();
        let meta = MetaDb::embedded();
        let mut page = Parametri::new();
        page.follow_link(&LinkState::Connected);
        page.model.choose(&store, meta, "BATT_CAPACITY", 5000.0);
        page.model.choose(&store, meta, "BATT_CRT_VOLT", 10.2);
        page.model.commit(&store, meta, "BATT_LOW_VOLT", "abc");
        page.comparison = Some(Comparison::new(&store, meta, "a.parm".into(), &[], None));
        // Collegamento perso e ritrovato: la stessa scheda, non si toglie niente.
        page.follow_link(&LinkState::Lost);
        page.follow_link(&LinkState::Connected);
        assert_eq!(page.model.edits.count_all(), 3);
        assert!(page.comparison.is_some());
        page.follow_link(&LinkState::Disconnected);
        assert!(page.model.edits.is_clean());
        assert!(page.comparison.is_none());
        assert_eq!(
            page.notice.as_ref().map(|n| n.text.as_str()),
            Some(
                "Collegamento chiuso: 3 modifiche non scritte sono state tolte. Il confronto \
                 con il file è stato chiuso."
            )
        );
        // Restare scollegati non ripete l'avviso.
        page.notice = None;
        page.follow_link(&LinkState::Disconnected);
        assert_eq!(page.notice, None);
    }

    #[test]
    fn a_failed_link_and_a_new_connect_drop_the_edits_like_a_disconnect() {
        let meta = MetaDb::embedded();
        let mut s = connected_shared();
        let mut page = Parametri::new();
        page.follow(&s, SystemTime::now());
        page.model.choose(&s.params, meta, "BATT_CAPACITY", 5000.0);
        page.model.choose(&s.params, meta, "BATT_CRT_VOLT", 10.2);
        // Il collegamento cade per un errore: chiuso, con l'avviso.
        s.link.state = LinkState::Failed(gc_core::transport::LinkError::Other("rete".into()));
        page.follow(&s, SystemTime::now());
        assert!(page.model.edits.is_clean());
        assert_eq!(
            page.notice.as_ref().map(|n| n.text.as_str()),
            Some("Collegamento chiuso: 2 modifiche non scritte sono state tolte.")
        );
        // «Collega» da Failed e un'altra scheda con il contatore a zero: niente da
        // togliere, nessun avviso nuovo.
        page.notice = None;
        for state in [LinkState::Connecting, LinkState::Connected] {
            s.link.state = state;
            page.follow(&s, SystemTime::now());
        }
        assert_eq!(page.notice, None);
        // Un Collega nuovo da un collegamento aperto chiude anche lui.
        page.model.choose(&s.params, meta, "BATT_CAPACITY", 5000.0);
        s.link.state = LinkState::Connecting;
        page.follow(&s, SystemTime::now());
        assert!(page.model.edits.is_clean());
        assert!(page.notice.is_some());
        // Anche da Lost.
        let mut page = Parametri::new();
        s.link.state = LinkState::Connected;
        page.follow(&s, SystemTime::now());
        page.model.choose(&s.params, meta, "BATT_CAPACITY", 5000.0);
        for state in [
            LinkState::Lost,
            LinkState::Failed(gc_core::transport::LinkError::Other("rete".into())),
        ] {
            s.link.state = state;
            page.follow(&s, SystemTime::now());
        }
        assert!(page.model.edits.is_clean());
    }

    /// Il collegamento a una scheda confermata, con i parametri letti tutti.
    fn connected_shared() -> Shared {
        use gc_core::link::{BoardIdentity, BoardUid};

        let mut s = Shared::default();
        s.link.state = LinkState::Connected;
        s.link.board = Some(BoardIdentity {
            system: 1,
            component: 1,
            uid: BoardUid::NotReported,
        });
        s.link.identity_confirmed = true;
        s.params = baseline_store();
        s
    }

    /// Una pagina con tre modifiche in coda (una sola aperta per giro non basta: si
    /// guarda la coda dopo il primo invio) e un confronto aperto.
    fn writing_page(s: &Shared) -> Parametri {
        let meta = MetaDb::embedded();
        let mut page = Parametri::new();
        page.follow(s, SystemTime::now());
        for (i, name) in gc_core::sim::baseline_params()
            .iter()
            .map(|(n, _)| n.clone())
            .filter(|n| !locked(n, meta.get(n)))
            .take(writes::MAX_OPEN + 3)
            .enumerate()
        {
            page.model.choose(&s.params, meta, &name, 1000.0 + i as f32);
        }
        page.comparison = Some(Comparison::new(&s.params, meta, "a.parm".into(), &[], None));
        page.model.writes.start(&page.model.edits, |_| true);
        let sent = page.follow(s, SystemTime::now());
        assert_eq!(sent.len(), writes::MAX_OPEN);
        assert!(page.model.writes.has_queue());
        page
    }

    #[test]
    fn another_board_drops_edits_writes_and_the_comparison() {
        let mut s = connected_shared();
        let mut page = writing_page(&s);
        let edits = page.model.edits.count_all();
        s.link.board_changes = 1;
        assert!(page.follow(&s, SystemTime::now()).is_empty());
        assert!(page.model.edits.is_clean());
        assert!(!page.model.writes.busy());
        assert!(page.comparison.is_none());
        assert_eq!(
            page.notice.as_ref().map(|n| n.text.clone()),
            Some(format!(
                "La scheda collegata è cambiata: {edits} modifiche scartate. Il confronto \
                 con il file è stato chiuso."
            ))
        );
        // Lo stesso numero al giro dopo non toglie altro; anche il ritorno a zero
        // (un nuovo Collega) conta come un cambio.
        page.notice = None;
        page.model
            .choose(&s.params, MetaDb::embedded(), "BATT_CAPACITY", 5000.0);
        page.follow(&s, SystemTime::now());
        assert_eq!(page.model.edits.count_all(), 1);
        s.link.board_changes = 0;
        page.follow(&s, SystemTime::now());
        assert!(page.model.edits.is_clean());
        assert_eq!(
            page.notice.as_ref().map(|n| n.text.as_str()),
            Some("La scheda collegata è cambiata: 1 modifica scartata.")
        );
        assert_eq!(board_changed_notice(0, false), None);
    }

    #[test]
    fn the_queue_stops_when_the_link_leaves_connected_or_the_board_is_unconfirmed() {
        for lose in [
            |s: &mut Shared| s.link.state = LinkState::Lost,
            |s: &mut Shared| {
                s.link.identity_confirmed = false;
            },
        ] {
            let mut s = connected_shared();
            let mut page = writing_page(&s);
            lose(&mut s);
            assert!(page.follow(&s, SystemTime::now()).is_empty());
            assert!(!page.model.writes.has_queue());
            // Le modifiche non mandate restano, con la riga rossa e il motivo.
            assert_eq!(page.model.edits.len(), writes::MAX_OPEN + 3);
            let reason = Link::read(&s).block().expect("non si scrive");
            let name = page
                .model
                .edits
                .names()
                .find(|n| !page.model.writes.is_writing(n))
                .expect("una modifica non mandata")
                .to_string();
            assert_eq!(
                page.model.writes.result(&name),
                Some(&writes::RowResult::Failed(format!("Non mandata. {reason}")))
            );
        }
    }

    fn loaded_page(changes: &[(&str, f32)]) -> (Parametri, ParamStore) {
        let store = baseline_store();
        let mut params = gc_core::sim::baseline_params();
        for (name, value) in &mut params {
            if let Some((_, v)) = changes.iter().find(|(n, _)| n == name) {
                *value = *v;
            }
        }
        let mut page = Parametri::new();
        page.load_file(&store, MetaDb::embedded(), "prova.parm", &params);
        (page, store)
    }

    #[test]
    fn a_loaded_file_is_reviewed_and_nothing_is_sent_until_confirmed() {
        let (mut page, store) = loaded_page(&[("BATT_CAPACITY", 5000.0)]);
        assert_eq!(page.model.file.as_deref(), Some("prova.parm"));
        page.press_write(&store, MetaDb::embedded(), None);
        let r = page.review.as_ref().expect("revisione aperta");
        assert_eq!(r.entries.len(), 1);
        assert!(!page.model.writes.busy());
        assert!(page
            .model
            .writes
            .pump(&page.model.edits, None, |_| true)
            .is_empty());
        // Annulla: niente parte.
        page.review = None;
        assert!(!page.model.writes.busy());
        // Conferma: parte l'elenco rivisto.
        page.press_write(&store, MetaDb::embedded(), None);
        page.confirm_review(&store, MetaDb::embedded(), None);
        assert!(page.review.is_none());
        let sent = page.model.writes.pump(&page.model.edits, None, |_| true);
        assert_eq!(
            sent,
            [Command::SetParam {
                name: "BATT_CAPACITY".to_string(),
                value: 5000.0
            }]
        );
    }

    #[test]
    fn a_value_changed_after_the_review_is_not_sent_with_it() {
        let (mut page, store) = loaded_page(&[("BATT_CAPACITY", 5000.0), ("BATT_CRT_VOLT", 10.2)]);
        page.press_write(&store, MetaDb::embedded(), None);
        assert!(page.review.is_some());
        page.model.edits.set("BATT_CAPACITY", 4000.0);
        page.confirm_review(&store, MetaDb::embedded(), None);
        let sent = page.model.writes.pump(&page.model.edits, None, |_| true);
        assert_eq!(
            sent,
            [Command::SetParam {
                name: "BATT_CRT_VOLT".to_string(),
                value: 10.2
            }]
        );
    }

    #[test]
    fn an_edit_added_while_the_review_is_open_is_not_sent_with_it() {
        let (mut page, store) = loaded_page(&[("BATT_CAPACITY", 5000.0)]);
        page.press_write(&store, MetaDb::embedded(), None);
        assert!(page.review.is_some());
        // Con la revisione aperta arriva una modifica che l'elenco non ha.
        page.model.edits.set("BATT_CRT_VOLT", 10.2);
        page.confirm_review(&store, MetaDb::embedded(), None);
        let sent = page.model.writes.pump(&page.model.edits, None, |_| true);
        assert_eq!(
            sent,
            [Command::SetParam {
                name: "BATT_CAPACITY".to_string(),
                value: 5000.0
            }]
        );
        // Resta da scrivere, fuori dalla scrittura.
        assert_eq!(page.model.edits.get("BATT_CRT_VOLT"), Some(10.2));
        assert!(!page.model.writes.is_writing("BATT_CRT_VOLT"));
    }

    #[test]
    fn write_and_confirm_do_nothing_while_writing_is_off_or_running() {
        let store = baseline_store();
        let meta = MetaDb::embedded();
        let armed = "Il drone è armato: disarma prima di scrivere";
        // Un clic che arriva con la scrittura spenta non scrive.
        let mut page = Parametri::new();
        page.model.choose(&store, meta, "BATT_CAPACITY", 5000.0);
        page.press_write(&store, meta, Some(armed));
        assert!(!page.model.writes.busy());
        assert!(page.review.is_none());
        // Né durante una scrittura: la coda resta quella di prima.
        page.model.choose(&store, meta, "BATT_CRT_VOLT", 10.2);
        page.model
            .writes
            .start(&page.model.edits, |n| n == "BATT_CAPACITY");
        page.press_write(&store, meta, None);
        assert!(!page.model.writes.is_writing("BATT_CRT_VOLT"));
        // La conferma della revisione con la scrittura spenta la lascia aperta e
        // non manda niente.
        let (mut page, store) = loaded_page(&[("BATT_CAPACITY", 5000.0)]);
        page.press_write(&store, meta, None);
        page.confirm_review(&store, meta, Some(armed));
        assert!(page.review.is_some());
        assert!(!page.model.writes.busy());
        page.model.writes.start(&page.model.edits, |_| true);
        page.confirm_review(&store, meta, None);
        assert!(page.review.is_some());
    }

    #[test]
    fn a_locked_edit_is_never_sent_even_if_it_got_into_the_edits() {
        let store = baseline_store();
        let meta = MetaDb::embedded();
        // Entrata nelle modifiche senza passare dal campo (che la rifiuta): né il
        // clic diretto né la revisione la mandano.
        for locked_name in ["FORMAT_VERSION", "STAT_BOOTCNT"] {
            let mut page = Parametri::new();
            page.model.edits.set(locked_name, 1.0);
            page.model.edits.set("BATT_CAPACITY", 5000.0);
            page.press_write(&store, meta, None);
            assert!(page.review.is_none());
            let sent = page.model.writes.pump(&page.model.edits, None, |_| true);
            assert_eq!(
                sent,
                [Command::SetParam {
                    name: "BATT_CAPACITY".to_string(),
                    value: 5000.0
                }],
                "{locked_name}"
            );
            let mut page = Parametri::new();
            page.model.edits.set(locked_name, 1.0);
            page.model.edits.set("MAV_SYSID", 2.0);
            page.press_write(&store, meta, None);
            let listed: Vec<String> = page
                .review
                .as_ref()
                .expect("revisione aperta")
                .entries
                .iter()
                .map(|e| e.name.clone())
                .collect();
            assert_eq!(listed, ["MAV_SYSID"], "{locked_name}");
            page.confirm_review(&store, meta, None);
            assert_eq!(
                page.model.writes.pump(&page.model.edits, None, |_| true),
                [Command::SetParam {
                    name: "MAV_SYSID".to_string(),
                    value: 2.0
                }],
                "{locked_name}"
            );
        }
    }

    #[test]
    fn format_version_takes_no_hand_edit_and_no_value_from_a_file() {
        let store = baseline_store();
        let meta = MetaDb::embedded();
        let mut page = Parametri::new();
        page.model.commit(&store, meta, "FORMAT_VERSION", "119");
        page.model.choose(&store, meta, "FORMAT_VERSION", 119.0);
        assert!(page.model.edits.is_clean());
        let mut params = gc_core::sim::baseline_params();
        for (name, value) in &mut params {
            match name.as_str() {
                "FORMAT_VERSION" => *value = 119.0,
                "BATT_CAPACITY" => *value = 5000.0,
                _ => {}
            }
        }
        let notice = page.load_file(&store, meta, "vecchio.parm", &params);
        let names: Vec<&str> = page.model.edits.names().collect();
        assert_eq!(names, ["BATT_CAPACITY"]);
        assert!(notice.text.contains(edits::FORMAT_LOCK), "{}", notice.text);
    }

    #[test]
    fn the_saved_file_dates_the_download_and_says_later_writes_are_newer() {
        use mavlink::dialects::ardupilotmega::{MavParamType, PARAM_VALUE_DATA};
        use mavlink::types::CharArray;

        let mut store = baseline_store();
        // Una scrittura confermata dopo lo scaricamento: la rilettura (indice 65535)
        // cambia il valore nel negozio.
        store.on_param_value(
            &PARAM_VALUE_DATA {
                param_value: 5000.0,
                param_count: 1000,
                param_index: u16::MAX,
                param_id: CharArray::from("BATT_CAPACITY"),
                param_type: MavParamType::MAV_PARAM_TYPE_REAL32,
            },
            std::time::Instant::now(),
        );
        store.mark_stale();
        let at = ReadAt {
            date: "01/12/2026".to_string(),
            clock: "14:58:03".to_string(),
        };
        let tools = file_tools(store.state(), store.missing(), Some(&at));
        let stale = tools.save.clone().ok().flatten();
        let (text, _) = files::save_text(&store, stale.as_ref());
        let header = text.lines().next().expect("intestazione");
        assert_eq!(
            header,
            "# Valori della scheda (scaricamento finito il 01/12/2026 alle 14:58:03, con le \
             scritture confermate dopo), poi il collegamento si è perso: possono non essere \
             quelli attuali della scheda"
        );
        // Il valore scritto dopo è quello salvato, sotto un'intestazione che lo dice.
        assert!(text.lines().any(|l| l == "BATT_CAPACITY,5000"), "{text}");
        assert!(files::tools_note(&tools)
            .is_some_and(|n| n.ends_with("con le scritture confermate dopo).")));
        assert!(status_text(store.state(), 1000, Some(at.clock.clone()))
            .contains("scaricamento finito alle 14:58:03, con le scritture confermate dopo"));
    }

    #[test]
    fn a_new_download_forgets_the_time_of_the_last_one() {
        let mut s = connected_shared();
        let mut page = Parametri::new();
        page.follow(&s, SystemTime::now());
        let first = page.read_at.expect("ora dello scaricamento");
        s.params.start_download(std::time::Instant::now());
        page.follow(&s, SystemTime::now());
        assert_eq!(page.read_at, None);
        s.params = baseline_store();
        page.follow(&s, SystemTime::now());
        assert!(page.read_at.is_some_and(|at| at >= first));
    }

    #[test]
    fn annulla_and_a_load_close_the_halt_notice() {
        let store = baseline_store();
        let meta = MetaDb::embedded();
        use gc_core::params::WriteOutcome;
        use mavlink::dialects::ardupilotmega::MavParamType;

        // Una scrittura fermata al primo Timeout; con `late` la scheda risponde dopo
        // con i valori voluti e non resta nessuna modifica (Annulla è spento).
        let halted = |late: bool| {
            let mut page = Parametri::new();
            page.model.choose(&store, meta, "BATT_CAPACITY", 5000.0);
            page.model.choose(&store, meta, "BATT_CRT_VOLT", 10.2);
            page.model.writes.start(&page.model.edits, |_| true);
            page.model.writes.pump(&page.model.edits, None, |_| true);
            let mut log = std::collections::VecDeque::from([
                ("BATT_CAPACITY".to_string(), Ok(WriteOutcome::Timeout)),
                ("BATT_CRT_VOLT".to_string(), Ok(WriteOutcome::Timeout)),
            ]);
            if late {
                log.push_back((
                    "BATT_CAPACITY".to_string(),
                    Ok(WriteOutcome::LateReadback(5000.0)),
                ));
                log.push_back((
                    "BATT_CRT_VOLT".to_string(),
                    Ok(WriteOutcome::LateReadback(10.2)),
                ));
            }
            let total = log.len() as u64;
            let model = &mut page.model;
            model.writes.absorb(&log, total, &mut model.edits, |_| {
                Some(MavParamType::MAV_PARAM_TYPE_REAL32)
            });
            assert!(page.model.writes.halt().is_some());
            assert_eq!(page.model.edits.is_clean(), late);
            page
        };
        let mut page = halted(false);
        page.model.cancel();
        assert!(page.model.edits.is_clean());
        assert_eq!(page.model.writes.halt(), None);
        let file = vec![("BATT_LOW_VOLT".to_string(), 10.8)];
        for late in [false, true] {
            let mut page = halted(late);
            page.load_file(&store, meta, "nuovo.parm", &file);
            assert_eq!(page.model.writes.halt(), None, "{late}");
        }
    }

    #[test]
    fn a_single_hand_edit_writes_with_one_click() {
        let store = baseline_store();
        let meta = MetaDb::embedded();
        let mut page = Parametri::new();
        page.model.choose(&store, meta, "BATT_CAPACITY", 5000.0);
        page.press_write(&store, meta, None);
        assert!(page.review.is_none());
        let sent = page.model.writes.pump(&page.model.edits, None, |_| true);
        assert_eq!(sent.len(), 1);
    }

    #[test]
    fn a_loaded_file_never_proposes_read_only_or_volatile_parameters() {
        let (page, _) = loaded_page(&[
            ("STAT_BOOTCNT", 3.0),
            ("BARO1_DEVID", 1.0),
            ("BARO1_GND_PRESS", 100_000.0),
            ("BATT_CAPACITY", 5000.0),
        ]);
        let names: Vec<&str> = page.model.edits.names().collect();
        assert_eq!(names, ["BATT_CAPACITY"]);
    }

    #[test]
    fn the_cached_store_is_compared_value_by_value() {
        let a = store_from(&[("A".to_string(), 1.0), ("B".to_string(), f32::NAN)]);
        let same = store_from(&[("A".to_string(), 1.0), ("B".to_string(), f32::NAN)]);
        let changed = store_from(&[("A".to_string(), 2.0), ("B".to_string(), f32::NAN)]);
        assert!(same_store(&a, &same));
        assert!(!same_store(&a, &changed));
        assert!(!same_store(&a, &ParamStore::new()));
    }

    #[test]
    fn the_group_column_needs_room_for_the_table_and_the_detail_goes_under_first() {
        let table = 680.0;
        let bar = ScrollStyle::solid().allocated_width();
        let column = groups::COLUMN_W + PANEL_GAP + table + bar;
        let wide = groups::COLUMN_W + PANEL_GAP + table + PANEL_GAP + DETAIL_WIDTH;
        assert_eq!(arrangement(wide, table), Arrangement::Wide);
        assert_eq!(arrangement(wide - 1.0, table), Arrangement::Column);
        assert_eq!(arrangement(column, table), Arrangement::Column);
        assert_eq!(arrangement(column - 1.0, table), Arrangement::Stacked);
        // La finestra di partenza (1360 px, area di lavoro di circa 1084 px) ha la
        // colonna, con il dettaglio sotto.
        assert_eq!(arrangement(1084.0, table), Arrangement::Column);
    }
}
