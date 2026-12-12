//! La revisione prima di una scrittura grande: l'elenco di quello che si sta per
//! mandare (nome, valore della scheda → valore nuovo, avviso dell'intervallo, segno
//! dei parametri che possono interrompere il collegamento), con il conteggio, e due
//! azioni, Scrivi e Annulla. Niente parte finché l'utente non conferma. Una modifica
//! sola, piccola e scritta a mano, si scrive con un clic.

use eframe::egui::{
    self, vec2, Align, Button, Context, Id, Key, Label, Layout, Modal, Modifiers, RichText,
    ScrollArea, Stroke, Ui,
};
use gc_core::params::meta::MetaDb;
use gc_core::params::ParamStore;
use gc_core::text::it_num;

use super::edits::{range_warning, Edits};
use super::fit;
use super::writes::{cuts_link, write_order};
use crate::fmt::MISSING;
use crate::theme::{Face, Tokens};
use crate::widgets::ShowSettled;
use crate::widgets::{self, Icon};

/// Oltre questo numero di modifiche si rivede prima di scrivere: scelta del
/// programma, non una regola di ArduPilot. Cinque modifiche si controllano a colpo
/// d'occhio nella tabella; di più no.
pub const REVIEW_OVER: usize = 5;
/// La larghezza della finestra, al massimo; si stringe con la finestra principale.
const WIDTH: f32 = 560.0;
const BUTTON_HEIGHT: f32 = 32.0;
/// Il margine interno della finestra e lo spazio che lascia libero sopra e sotto.
const MARGIN: f32 = 16.0;
const OUTSIDE: f32 = 16.0;
/// Lo spazio tra i pezzi della finestra.
const GAP: f32 = 8.0;
/// L'icona davanti a una riga e lo stacco dal testo.
const ICON: f32 = 14.0;
const ICON_GAP: f32 = 6.0;
/// L'elenco non scende sotto quest'altezza, circa tre modifiche; quando la finestra
/// così non ci sta sotto la fascia d'allarme, scorre tutta la finestra.
const LIST_MIN: f32 = 72.0;
const TEXT_SIZE: f32 = 13.0;

/// Una modifica da scrivere, come la mostra la revisione. Il valore della scheda non
/// è qui: la finestra lo legge dalla scheda a ogni disegno.
#[derive(Debug, Clone, PartialEq)]
pub struct Entry {
    pub name: String,
    /// Il valore che si scrive.
    pub new: f32,
    /// L'avviso dell'intervallo dei metadati, se il valore è fuori.
    pub warning: Option<String>,
    /// Cambiarlo può interrompere il collegamento (`writes::cuts_link`).
    pub cuts_link: bool,
}

/// Quello che la revisione mostra: le modifiche nell'ordine in cui si scrivono e il
/// file da cui vengono, se vengono da un file.
#[derive(Debug, Clone, PartialEq)]
pub struct Review {
    pub entries: Vec<Entry>,
    pub file: Option<String>,
}

/// La revisione delle modifiche che si scriverebbero (`sendable`: sulla scheda, non
/// protette, di sola lettura né volatili), nell'ordine di scrittura. `None` quando non
/// serve: non vengono da un file, sono al più `REVIEW_OVER` e nessuna può
/// interrompere il collegamento.
pub fn review(
    edits: &Edits,
    store: &ParamStore,
    meta: &MetaDb,
    file: Option<&str>,
    sendable: impl Fn(&str) -> bool,
) -> Option<Review> {
    let entries: Vec<Entry> = write_order(edits.names().filter(|n| sendable(n)))
        .into_iter()
        .filter(|name| store.get(name).is_some())
        .filter_map(|name| {
            let new = edits.get(name)?;
            Some(Entry {
                name: name.to_string(),
                new,
                warning: range_warning(new, meta.get(name)),
                cuts_link: cuts_link(name),
            })
        })
        .collect();
    let needed =
        file.is_some() || entries.len() > REVIEW_OVER || entries.iter().any(|e| e.cuts_link);
    (needed && !entries.is_empty()).then(|| Review {
        entries,
        file: file.map(str::to_string),
    })
}

impl Review {
    /// La frase in cima: quante, da dove, e che nulla è ancora partito.
    pub fn lead(&self) -> String {
        let count = match self.entries.len() {
            1 => "1 modifica da scrivere sulla scheda".to_string(),
            n => format!("{n} modifiche da scrivere sulla scheda"),
        };
        let from = match (&self.file, self.entries.len()) {
            (Some(file), 1) => format!(", caricata da {file}"),
            (Some(file), _) => format!(", caricate da {file}"),
            (None, _) => String::new(),
        };
        format!("{count}{from}. Non è stato mandato ancora niente.")
    }

    /// Perché si rivede, con la soglia detta come scelta del programma.
    pub fn why() -> String {
        format!(
            "Si rivede prima di scrivere quando le modifiche vengono da un file, sono più \
             di {REVIEW_OVER} (scelta del programma) o possono interrompere il collegamento."
        )
    }

    /// La riga di avviso dei parametri che possono interrompere il collegamento: quanti
    /// sono e come si scrivono. I nomi sono segnati nell'elenco.
    pub fn link_warning(&self) -> Option<String> {
        match self.entries.iter().filter(|e| e.cuts_link).count() {
            0 => None,
            1 => Some(
                "1 parametro può interrompere il collegamento con la scheda: si scrive per \
                 ultimo, quando le altre modifiche sono confermate. È segnato nell'elenco."
                    .to_string(),
            ),
            n => Some(format!(
                "{n} parametri possono interrompere il collegamento con la scheda: si \
                 scrivono per ultimi, uno alla volta, quando le altre modifiche sono \
                 confermate. Sono segnati nell'elenco."
            )),
        }
    }

    /// Il testo del pulsante che scrive.
    pub fn write_label(&self) -> String {
        match self.entries.len() {
            1 => "Scrivi 1 modifica".to_string(),
            n => format!("Scrivi {n} modifiche"),
        }
    }
}

/// Il segno di una modifica che può interrompere il collegamento, sotto il suo nome.
pub const LINK_MARK: &str = "Può interrompere il collegamento";

/// La riga sotto l'elenco quando delle modifiche non si vedono: quante, e che
/// l'elenco scorre.
pub fn more_below(n: usize) -> String {
    match n {
        1 => "Ancora 1 modifica sotto: scorri l'elenco.".to_string(),
        n => format!("Altre {n} modifiche sotto: scorri l'elenco."),
    }
}

/// Che cosa ha scelto l'utente nella revisione.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Choice {
    Write,
    Cancel,
}

/// La finestra della revisione, sopra la pagina; `blocked` dice perché adesso non si
/// può scrivere (il pulsante è spento e il motivo sta sotto). Il valore della scheda
/// di ogni modifica viene da `store`, a ogni disegno. Si chiude solo con «Annulla» o
/// con Esc; un clic fuori dalla finestra non fa niente (un doppio clic su «Scrivi
/// sulla scheda» non la apre e la chiude).
pub fn review_window(
    ctx: &Context,
    t: &Tokens,
    r: &Review,
    store: &ParamStore,
    blocked: Option<&str>,
) -> Option<Choice> {
    // Sotto il posto della fascia d'allarme (`dialog_room`): la finestra ci sta intera,
    // al suo centro, e quello che non ci sta scorre.
    let screen = crate::app::dialog_room(ctx);
    let width = WIDTH.min(screen.width() - 64.0).max(240.0);
    // L'altezza che il contenuto può prendere: la finestra resta dentro lo spazio.
    let room = (screen.height() - 2.0 * (OUTSIDE + MARGIN + 1.0)).max(0.0);
    let mut choice = None;
    let id = Id::NULL.with("param-review");
    // «Scrivi» spostato con la finestra sotto il puntatore ha la guardia della fascia.
    let guard = crate::app::window_guard(ctx, t, id);
    let center = screen.center() - ctx.content_rect().center();
    let modal = Modal::new(id)
        .area(
            Modal::default_area(id)
                .anchor(egui::Align2::CENTER_CENTER, center)
                .constrain_to(screen),
        )
        .frame(
            egui::Frame::new()
                .fill(t.panel)
                .stroke(Stroke::new(1.0, t.line))
                .corner_radius(8)
                .inner_margin(MARGIN),
        )
        .show(ctx, |ui| {
            ui.set_width(width);
            ScrollArea::vertical()
                .id_salt("param-review-window")
                .min_scrolled_height(room)
                .max_height(room)
                .show_settled(ui, |ui| {
                    ui.set_width(width);
                    ui.spacing_mut().item_spacing.y = GAP;
                    ui.add(
                        Label::new(
                            RichText::new("Rivedi prima di scrivere")
                                .font(Face::Semibold.font(15.5))
                                .color(t.tx),
                        )
                        .wrap(),
                    );
                    text(ui, &r.lead(), t.tx);
                    text(ui, &Review::why(), t.tx2);
                    if let Some(warning) = r.link_warning() {
                        icon_line(ui, (Icon::Alert, t.warn), &warning, (TEXT_SIZE, t.warn));
                    }
                    // L'elenco prende l'altezza che resta, misurata: sotto ci sono la riga
                    // "altre N sotto", il motivo e i pulsanti, sempre in vista.
                    let head = ui.min_rect().height();
                    let list_max = (room - head - GAP - tail(ui, r, blocked, width)).max(LIST_MIN);
                    let mut below = 0;
                    ScrollArea::vertical()
                        .id_salt("param-review-list")
                        .max_height(list_max)
                        .auto_shrink([false, true])
                        .show_settled(ui, |ui| {
                            ui.spacing_mut().item_spacing.y = 2.0;
                            let bottom = ui.clip_rect().bottom();
                            for e in &r.entries {
                                let rect = ui.scope(|ui| entry(ui, t, e, store)).response.rect;
                                if rect.bottom() > bottom + 0.5 {
                                    below += 1;
                                }
                            }
                        });
                    if below > 0 {
                        text(ui, &more_below(below), t.tx2);
                    }
                    if let Some(why) = blocked {
                        icon_line(ui, (Icon::Dash, t.tx2), why, (TEXT_SIZE, t.tx2));
                    }
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        ui.spacing_mut().item_spacing.x = 8.0;
                        let label = RichText::new(r.write_label())
                            .font(Face::Semibold.font(13.0))
                            .color(t.acc_ink);
                        let write = Button::new(label)
                            .fill(t.acc)
                            .stroke(Stroke::NONE)
                            .min_size(vec2(0.0, BUTTON_HEIGHT));
                        let clicked = ui.add_enabled(blocked.is_none(), write).clicked();
                        if guard.take(ui.ctx(), clicked) {
                            choice = Some(Choice::Write);
                        }
                        if ui
                            .add(Button::new("Annulla").min_size(vec2(0.0, BUTTON_HEIGHT)))
                            .clicked()
                        {
                            choice = Some(Choice::Cancel);
                        }
                    });
                });
        });
    // Esc vale Annulla, se la revisione è la finestra in cima e nessun menu è aperto;
    // il clic sul fondo no (`ModalResponse::should_close` chiuderebbe anche con quello).
    let escape = modal.is_top_modal
        && !modal.any_popup_open
        && ctx.input_mut(|i| i.consume_key(Modifiers::NONE, Key::Escape));
    if choice.is_none() && escape {
        choice = Some(Choice::Cancel);
    }
    choice
}

/// L'altezza di quello che sta sotto l'elenco, in una finestra larga `width`: la riga
/// "altre N sotto" (con il numero più largo possibile), il motivo se la scrittura è
/// spenta, i pulsanti, con gli spazi tra loro.
fn tail(ui: &Ui, r: &Review, blocked: Option<&str>, width: f32) -> f32 {
    let painter = ui.painter();
    let font = Face::Body.font(TEXT_SIZE);
    let color = egui::Color32::PLACEHOLDER;
    let more = fit::paragraph(
        painter,
        &more_below(r.entries.len()),
        font.clone(),
        color,
        width,
    );
    let mut height = GAP + more.size().y + GAP + BUTTON_HEIGHT;
    if let Some(why) = blocked {
        let line = fit::paragraph(painter, why, font, color, width - ICON - ICON_GAP);
        height += GAP + line.size().y.max(ICON);
    }
    height
}

fn text(ui: &mut Ui, text: &str, color: egui::Color32) {
    ui.add(
        Label::new(
            RichText::new(text)
                .font(Face::Body.font(TEXT_SIZE))
                .color(color),
        )
        .wrap(),
    );
}

/// Una riga con l'icona davanti, che va a capo.
fn icon_line(
    ui: &mut Ui,
    (icon, icon_color): (Icon, egui::Color32),
    text: &str,
    (size, color): (f32, egui::Color32),
) {
    ui.horizontal_top(|ui| {
        ui.spacing_mut().item_spacing.x = ICON_GAP;
        widgets::icon(ui, icon, ICON, icon_color);
        ui.add(Label::new(RichText::new(text).font(Face::Body.font(size)).color(color)).wrap());
    });
}

/// Una modifica: il nome, poi valore della scheda → valore nuovo; sotto, il segno del
/// collegamento e l'avviso dell'intervallo.
fn entry(ui: &mut Ui, t: &Tokens, e: &Entry, store: &ParamStore) {
    ui.add_space(4.0);
    // Nome e valori sono pezzi interi: se non ci stanno sulla riga, i valori vanno a
    // capo interi, senza spezzare un nome o un numero.
    ui.horizontal_wrapped(|ui| {
        ui.spacing_mut().item_spacing.x = 10.0;
        let name = RichText::new(&e.name)
            .font(Face::NumStrong.font(12.5))
            .color(t.tx);
        ui.add(Label::new(name).extend());
        let old = store
            .get(&e.name)
            .map_or_else(|| MISSING.to_string(), |p| it_num(p.value));
        let values = format!("{old} → {}", it_num(e.new));
        let values = RichText::new(values)
            .font(Face::Num.font(12.5))
            .color(t.acc);
        ui.add(Label::new(values).extend());
    });
    if e.cuts_link {
        icon_line(ui, (Icon::Alert, t.warn), LINK_MARK, (12.5, t.warn));
    }
    if let Some(warning) = &e.warning {
        icon_line(ui, (Icon::Alert, t.warn), warning, (12.5, t.warn));
    }
}

#[cfg(test)]
mod tests {
    use mavlink::dialects::ardupilotmega::MavParamType;

    use super::*;
    use crate::pages::parametri::store_with;

    fn store() -> ParamStore {
        let real = MavParamType::MAV_PARAM_TYPE_REAL32;
        store_with(&[
            ("ATC_RAT_RLL_P", 0.135, real),
            ("BATT_CAPACITY", 3300.0, real),
            ("BATT_CRT_VOLT", 0.0, real),
            ("BATT_LOW_VOLT", 10.5, real),
            ("BATT_FS_LOW_ACT", 0.0, real),
            ("MAV_SYSID", 1.0, real),
            ("RC_SPEED", 490.0, real),
            ("SERIAL1_BAUD", 57.0, real),
        ])
    }

    fn edits(values: &[(&str, f32)]) -> Edits {
        let mut edits = Edits::default();
        for (name, v) in values {
            edits.set(name, *v);
        }
        edits
    }

    fn on_board(store: &ParamStore) -> impl Fn(&str) -> bool + '_ {
        |n| store.get(n).is_some()
    }

    #[test]
    fn one_small_hand_edit_writes_with_one_click() {
        let store = store();
        let one = edits(&[("BATT_CAPACITY", 5000.0)]);
        assert_eq!(
            review(&one, &store, MetaDb::embedded(), None, on_board(&store)),
            None
        );
        // Anche cinque: la soglia è "più di cinque".
        let five = edits(&[
            ("ATC_RAT_RLL_P", 0.15),
            ("BATT_CAPACITY", 5000.0),
            ("BATT_CRT_VOLT", 10.2),
            ("BATT_LOW_VOLT", 10.8),
            ("BATT_FS_LOW_ACT", 2.0),
        ]);
        assert_eq!(
            review(&five, &store, MetaDb::embedded(), None, on_board(&store)),
            None
        );
        // Sei sì.
        let mut six = five.clone();
        six.set("RC_SPEED", 400.0);
        let r = review(&six, &store, MetaDb::embedded(), None, on_board(&store)).unwrap();
        assert_eq!(r.entries.len(), 6);
        assert_eq!(
            r.lead(),
            "6 modifiche da scrivere sulla scheda. Non è stato mandato ancora niente."
        );
        assert_eq!(r.write_label(), "Scrivi 6 modifiche");
    }

    #[test]
    fn edits_from_a_file_are_reviewed_even_when_one() {
        let store = store();
        let one = edits(&[("BATT_CAPACITY", 5000.0)]);
        let r = review(
            &one,
            &store,
            MetaDb::embedded(),
            Some("ieri.parm"),
            on_board(&store),
        )
        .unwrap();
        assert_eq!(
            r.lead(),
            "1 modifica da scrivere sulla scheda, caricata da ieri.parm. Non è stato \
             mandato ancora niente."
        );
        assert_eq!(r.write_label(), "Scrivi 1 modifica");
        // Senza modifiche da mandare non c'è niente da rivedere.
        let none = Edits::default();
        assert_eq!(
            review(
                &none,
                &store,
                MetaDb::embedded(),
                Some("ieri.parm"),
                on_board(&store)
            ),
            None
        );
    }

    #[test]
    fn the_list_is_in_write_order_with_new_values_warnings_and_link_marks() {
        let store = store();
        let values = edits(&[
            ("SERIAL1_BAUD", 115.0),
            ("BATT_CAPACITY", 5000.0),
            ("MAV_SYSID", 2.0),
            ("RC_SPEED", 1600.0),
            ("NOT_ON_BOARD", 1.0),
        ]);
        let r = review(&values, &store, MetaDb::embedded(), None, |_| true).unwrap();
        let names: Vec<&str> = r.entries.iter().map(|e| e.name.as_str()).collect();
        // Prima gli altri in ordine alfabetico, poi quelli che toccano il collegamento;
        // un nome che la scheda non ha non c'è.
        assert_eq!(
            names,
            ["BATT_CAPACITY", "RC_SPEED", "MAV_SYSID", "SERIAL1_BAUD"]
        );
        assert_eq!(
            r.entries[1],
            Entry {
                name: "RC_SPEED".to_string(),
                new: 1600.0,
                warning: Some(
                    "Fuori dall'intervallo dei metadati, da 50 a 490: si può scrivere".to_string()
                ),
                cuts_link: false,
            }
        );
        assert_eq!(r.entries[0].warning, None);
        assert!(r.entries[2].cuts_link && r.entries[3].cuts_link);
        // L'avviso conta, i nomi sono segnati nell'elenco.
        assert_eq!(
            r.link_warning().as_deref(),
            Some(
                "2 parametri possono interrompere il collegamento con la scheda: si \
                 scrivono per ultimi, uno alla volta, quando le altre modifiche sono \
                 confermate. Sono segnati nell'elenco."
            )
        );
    }

    #[test]
    fn a_single_edit_that_can_cut_the_link_is_reviewed() {
        let store = store();
        let one = edits(&[("MAV_SYSID", 2.0)]);
        let r = review(&one, &store, MetaDb::embedded(), None, on_board(&store)).unwrap();
        assert_eq!(
            r.link_warning().as_deref(),
            Some(
                "1 parametro può interrompere il collegamento con la scheda: si scrive per \
                 ultimo, quando le altre modifiche sono confermate. È segnato nell'elenco."
            )
        );
        let other = edits(&[("BATT_CAPACITY", 5000.0)]);
        let r = review(
            &other,
            &store,
            MetaDb::embedded(),
            Some("a.parm"),
            on_board(&store),
        )
        .unwrap();
        assert_eq!(r.link_warning(), None);
    }

    #[test]
    fn the_threshold_is_explained_as_a_choice_of_the_program() {
        assert!(Review::why().contains("più di 5 (scelta del programma)"));
    }

    #[test]
    fn the_line_under_the_list_says_how_many_are_hidden() {
        assert_eq!(more_below(1), "Ancora 1 modifica sotto: scorri l'elenco.");
        assert_eq!(more_below(24), "Altre 24 modifiche sotto: scorri l'elenco.");
    }
}
