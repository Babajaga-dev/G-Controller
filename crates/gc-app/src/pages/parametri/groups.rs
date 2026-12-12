//! I gruppi dei parametri: quelli dei metadati che hanno parametri sulla scheda, con
//! i conteggi, nella colonna accanto alla tabella o, con la finestra stretta, in un
//! menu; in cima alla colonna, sotto "Del profilo", i gruppi del profilo.

use std::collections::HashMap;
use std::sync::Arc;

use eframe::egui::{
    pos2, vec2, Align, Color32, ComboBox, CornerRadius, Galley, Layout, Painter, Rect, RichText,
    ScrollArea, Sense, Stroke, StrokeKind, TextStyle, TextWrapMode, Ui, Vec2, WidgetText,
};
use gc_core::params::meta::MetaDb;
use gc_core::params::ParamStore;
use gc_core::profile::Profile;

use super::edits::{differs_from_recommended, Edits, Filter};
use super::fit;
use crate::table::Verdict;
use crate::theme::{Face, Tokens};
use crate::widgets::ShowSettled;
use crate::widgets::{self, Icon, PANEL_PAD};

/// La larghezza della colonna dei gruppi.
pub const COLUMN_W: f32 = 220.0;
/// La prima riga di una voce della colonna e l'altezza di una sezione.
const ITEM: f32 = 30.0;
const SECTION: f32 = 30.0;
/// Il testo di una voce sta a questa distanza dai lati della colonna; tra il nome
/// e il numero dei parametri, e tra il nome e il nome italiano, questi spazi.
const INSET: f32 = 16.0;
const COUNT_GAP: f32 = 8.0;
const LABEL_GAP: f32 = 6.0;
/// L'icona di un conteggio e lo stacco tra due conteggi.
const NOTE_ICON: f32 = 12.0;
const NOTE_GAP: f32 = 10.0;
/// Il menu dei gruppi quando la colonna non ci sta.
const MENU_W: f32 = 220.0;

/// Quanti parametri ha un gruppo sulla scheda, quanti hanno una modifica (o un valore
/// non valido) e quanti sono diversi dal consigliato del profilo.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Tally {
    pub params: usize,
    pub modified: usize,
    pub differs: usize,
}

impl Tally {
    /// I conteggi non a zero, ognuno con l'aspetto della sua pastiglia nella tabella
    /// (icona e colore: "Da scrivere", "Diverso") e la sua parola: "1 modificato",
    /// "4 diversi".
    fn parts(self) -> Vec<(Verdict, String)> {
        let mut parts = Vec::new();
        let set = Verdict::Set("Da scrivere");
        match self.modified {
            0 => {}
            1 => parts.push((set, "1 modificato".to_string())),
            n => parts.push((set, format!("{n} modificati"))),
        }
        let warn = Verdict::Warn("Diverso");
        match self.differs {
            0 => {}
            1 => parts.push((warn, "1 diverso".to_string())),
            n => parts.push((warn, format!("{n} diversi"))),
        }
        parts
    }

    /// I conteggi non a zero in una riga di testo: "1 modificato · 4 diversi".
    pub fn note(self) -> Option<String> {
        let parts: Vec<String> = self.parts().into_iter().map(|(_, text)| text).collect();
        (!parts.is_empty()).then(|| parts.join(" · "))
    }

    /// Il numero di parametri con la sua parola, "1 parametro" o "N parametri".
    pub fn params_text(self) -> String {
        match self.params {
            1 => "1 parametro".to_string(),
            n => format!("{n} parametri"),
        }
    }
}

/// Un gruppo dei metadati con parametri sulla scheda; `None` raccoglie quelli che i
/// metadati non conoscono.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct GroupRow<'m> {
    pub key: Option<&'m str>,
    pub tally: Tally,
}

/// I gruppi dei metadati con almeno un parametro sulla scheda: "" (i parametri senza
/// prefisso) prima, poi gli altri in ordine alfabetico senza distinguere maiuscole e
/// minuscole, in fondo i parametri senza metadati.
pub fn group_rows<'m>(
    store: &ParamStore,
    meta: &'m MetaDb,
    prof: &Profile,
    edits: &Edits,
) -> Vec<GroupRow<'m>> {
    let mut tallies: HashMap<Option<&'m str>, Tally> = HashMap::new();
    for p in store.iter() {
        tallies.entry(meta.group(&p.name)).or_default().params += 1;
    }
    let modified = edits
        .names()
        .chain(edits.draft_names().filter(|n| edits.get(n).is_none()));
    for name in modified {
        if store.get(name).is_some() {
            tallies.entry(meta.group(name)).or_default().modified += 1;
        }
    }
    for rec in &prof.recommended {
        if let Some(p) = store.get(&rec.param) {
            if differs_from_recommended(p, prof, edits) {
                tallies.entry(meta.group(&p.name)).or_default().differs += 1;
            }
        }
    }
    let mut rows: Vec<GroupRow> = tallies
        .into_iter()
        .map(|(key, tally)| GroupRow { key, tally })
        .collect();
    rows.sort_by_key(|r| order(r.key));
    rows
}

/// Dove sta un gruppo nell'elenco: "" prima, poi per nome, poi i senza metadati.
fn order(key: Option<&str>) -> (u8, String, String) {
    match key {
        Some("") => (0, String::new(), String::new()),
        Some(k) => (1, k.to_lowercase(), k.to_string()),
        None => (2, String::new(), String::new()),
    }
}

/// I conteggi di ogni gruppo del profilo, nell'ordine del profilo.
pub fn profile_tallies(store: &ParamStore, prof: &Profile, edits: &Edits) -> Vec<Tally> {
    prof.groups
        .iter()
        .map(|g| {
            let mut tally = Tally::default();
            for p in g.params.iter().filter_map(|n| store.get(n)) {
                tally.params += 1;
                tally.modified += usize::from(edits.modified(&p.name));
                tally.differs += usize::from(differs_from_recommended(p, prof, edits));
            }
            tally
        })
        .collect()
}

/// Il nome di un gruppo dei metadati: il prefisso stesso (anche quello del veicolo,
/// "Copter"), "Senza prefisso" per `""`, che raccoglie i parametri senza prefisso (in
/// buona parte quelli degli script), "Senza metadati" per i parametri che i metadati
/// non conoscono.
pub fn group_title(key: Option<&str>) -> &str {
    match key {
        Some("") => "Senza prefisso",
        Some(prefix) => prefix,
        None => "Senza metadati",
    }
}

/// Il nome italiano del gruppo, se il profilo ne dà uno.
fn group_label<'p>(prof: &'p Profile, key: Option<&str>) -> Option<&'p str> {
    key.filter(|k| !k.is_empty())
        .and_then(|k| prof.group_label(k))
}

/// Il filtro di un gruppo dei metadati.
fn filter_of(key: Option<&str>) -> Filter {
    Filter::MetaGroup(key.map(str::to_string))
}

/// Una voce della colonna.
enum Item<'a, 'm> {
    Section(&'static str),
    Profile(usize, Tally),
    Meta(&'a GroupRow<'m>),
}

/// Una voce della colonna già composta, con la sua altezza. Niente si accorcia:
/// - il nome (prefisso o gruppo del profilo) sta intero sulla prima riga, con il
///   numero dei parametri a destra;
/// - il nome italiano sta accanto se ci sta, se no va sotto, a capo tra parole;
/// - i conteggi ("N modificati", "N diversi"), ognuno con la sua icona, vanno a
///   capo interi quando non ci stanno sulla riga.
struct Laid {
    title: Arc<Galley>,
    count: Arc<Galley>,
    /// Il nome italiano e dove sta, rispetto all'angolo della voce.
    label: Option<(Arc<Galley>, Vec2)>,
    /// I conteggi: dove sta l'icona, l'icona, il colore e il testo.
    parts: Vec<(Vec2, Icon, Color32, Arc<Galley>)>,
    height: f32,
}

/// Il nome, il nome italiano e i conteggi di una voce (non di una sezione).
struct Words<'p> {
    filter: Filter,
    title: &'p str,
    mono: bool,
    label: Option<&'p str>,
    tally: Tally,
}

impl<'a, 'm> Item<'a, 'm> {
    fn words<'p>(&self, prof: &'p Profile) -> Option<Words<'p>>
    where
        'm: 'p,
        'a: 'p,
    {
        match self {
            Item::Section(_) => None,
            Item::Profile(i, tally) => Some(Words {
                filter: Filter::Group(*i),
                title: prof.groups[*i].name.as_str(),
                mono: false,
                label: None,
                tally: *tally,
            }),
            Item::Meta(row) => Some(Words {
                filter: filter_of(row.key),
                title: group_title(row.key),
                mono: row.key.is_some_and(|k| !k.is_empty()),
                label: group_label(prof, row.key),
                tally: row.tally,
            }),
        }
    }
}

/// La voce `w` composta in una colonna larga `width` (il testo sta tra `INSET` e
/// `width - INSET`).
fn lay_out(painter: &Painter, t: &Tokens, w: &Words, width: f32, on: bool) -> Laid {
    let color = if on { t.acc } else { t.tx };
    let left = INSET;
    let right = width - INSET;
    let font = if w.mono {
        Face::NumStrong.font(12.0)
    } else {
        Face::Semibold.font(13.0)
    };
    let title = fit::whole(painter, w.title, font, color);
    let count = fit::whole(
        painter,
        &w.tally.params.to_string(),
        Face::Num.font(11.5),
        t.tx3,
    );
    let first_room = right - count.size().x - COUNT_GAP - left;
    let mut y = ITEM - 4.0;
    let label = w.label.map(|label| {
        let font = Face::Body.font(12.5);
        let beside = first_room - title.size().x - LABEL_GAP;
        let one = fit::whole(painter, label, font.clone(), t.tx2);
        if one.size().x <= beside {
            let at = vec2(left + title.size().x + LABEL_GAP, ITEM / 2.0 - 1.0);
            (one, at)
        } else {
            let galley = fit::paragraph(painter, label, font, t.tx2, right - left);
            let at = vec2(left, y);
            y += galley.size().y;
            (galley, at)
        }
    });
    let mut parts = Vec::new();
    let mut x = left;
    let mut line = 0.0_f32;
    for (verdict, text) in w.tally.parts() {
        let look = verdict.look(t);
        let galley = fit::whole(painter, &text, Face::Body.font(11.5), look.color);
        let width = NOTE_ICON + 4.0 + galley.size().x;
        if x > left && x + NOTE_GAP + width > right {
            // Non ci sta sulla riga: va a capo, intero.
            x = left;
            y += line;
            line = 0.0;
        } else if x > left {
            x += NOTE_GAP;
        }
        parts.push((vec2(x, y), look.icon, look.color, galley.clone()));
        x += width;
        line = line.max(galley.size().y);
    }
    let bottom = if parts.is_empty() { y } else { y + line };
    let height = if parts.is_empty() && label.as_ref().is_none_or(|(_, at)| at.y < ITEM - 4.0) {
        ITEM
    } else {
        bottom + 4.0
    };
    Laid {
        title,
        count,
        label,
        parts,
        height,
    }
}

/// L'altezza di una voce larga `width`. L'etichetta di una sezione va a capo tra
/// parole e la voce cresce: `SECTION` con una riga, una riga in più per ognuna.
fn item_height(ui: &Ui, t: &Tokens, prof: &Profile, item: &Item, width: f32) -> f32 {
    match (item, item.words(prof)) {
        (Item::Section(name), _) => {
            let text = section_galley(ui, t, name, width);
            let first = text.rows.first().map_or(0.0, |r| r.height());
            SECTION - first + text.size().y
        }
        (_, None) => SECTION,
        (_, Some(w)) => lay_out(ui.painter(), t, &w, width, false).height,
    }
}

/// L'etichetta di una sezione in una voce larga `width`, a capo tra parole.
fn section_galley(ui: &Ui, t: &Tokens, name: &str, width: f32) -> std::sync::Arc<Galley> {
    WidgetText::from(widgets::caps_label(t, name)).into_galley(
        ui,
        Some(TextWrapMode::Wrap),
        width - 2.0 * PANEL_PAD,
        TextStyle::Body,
    )
}

/// La colonna dei gruppi, alta `height`: in cima i gruppi del profilo, poi quelli dei
/// metadati. Restituisce il filtro scelto con un clic.
pub fn column(
    ui: &mut Ui,
    t: &Tokens,
    prof: &Profile,
    lists: (&[Tally], &[GroupRow]),
    selected: &Filter,
    height: f32,
) -> Option<Filter> {
    let (profile, rows) = lists;
    let mut items: Vec<Item> = vec![Item::Section("Del profilo")];
    items.extend(
        profile
            .iter()
            .enumerate()
            .map(|(i, t)| Item::Profile(i, *t)),
    );
    items.push(Item::Section("Gruppi dei metadati"));
    items.extend(rows.iter().map(Item::Meta));
    let mut chosen = None;
    widgets::panel(ui, t, |ui| {
        let inner = height - 2.0;
        ScrollArea::vertical()
            .id_salt("param-groups")
            .auto_shrink([false, false])
            .min_scrolled_height(inner)
            .max_height(inner)
            .show_viewport_settled(ui, |ui, viewport| {
                let origin = ui.max_rect().min;
                let width = ui.max_rect().width();
                let heights: Vec<f32> = items
                    .iter()
                    .map(|item| item_height(ui, t, prof, item, width))
                    .collect();
                let total: f32 = heights.iter().sum::<f32>() + 8.0;
                ui.set_height(total.max(inner));
                let mut y = 4.0;
                for (item, h) in items.iter().zip(heights) {
                    if y + h >= viewport.min.y && y <= viewport.max.y {
                        let rect = Rect::from_min_size(origin + vec2(0.0, y), vec2(width, h));
                        if let Some(f) = draw_item(ui, t, prof, item, rect, selected) {
                            chosen = Some(f);
                        }
                    }
                    y += h;
                }
            });
    });
    chosen
}

fn draw_item(
    ui: &mut Ui,
    t: &Tokens,
    prof: &Profile,
    item: &Item,
    rect: Rect,
    selected: &Filter,
) -> Option<Filter> {
    let Some(words) = item.words(prof) else {
        if let Item::Section(name) = item {
            let text = section_galley(ui, t, name, rect.width());
            let at = pos2(rect.left() + PANEL_PAD, rect.bottom() - 8.0 - text.size().y);
            ui.painter().galley(at, text, t.tx3);
        }
        return None;
    };
    let on = *selected == words.filter;
    let area = rect.shrink2(vec2(8.0, 1.0));
    let response = ui.interact(
        area,
        ui.scope_id().with(("param-group", words.title)),
        Sense::click(),
    );
    let painter = ui.painter();
    if on {
        painter.rect_filled(area, CornerRadius::same(5), t.acc_soft);
    } else if response.hovered() {
        painter.rect_stroke(
            area,
            CornerRadius::same(5),
            Stroke::new(1.0, t.acc),
            StrokeKind::Inside,
        );
    }
    let laid = lay_out(painter, t, &words, rect.width(), on);
    let origin = rect.min.to_vec2();
    let cy = rect.top() + 1.0 + ITEM / 2.0 - 1.0;
    let color = if on { t.acc } else { t.tx };
    let right = rect.right() - INSET;
    painter.galley(
        pos2(right - laid.count.size().x, cy - laid.count.size().y / 2.0),
        laid.count.clone(),
        t.tx3,
    );
    painter.galley(
        pos2(rect.left() + INSET, cy - laid.title.size().y / 2.0),
        laid.title.clone(),
        color,
    );
    if let Some((label, at)) = &laid.label {
        let pos = if at.y < ITEM - 4.0 {
            pos2(rect.left() + at.x, cy - label.size().y / 2.0)
        } else {
            (origin + *at).to_pos2()
        };
        painter.galley(pos, label.clone(), t.tx2);
    }
    // Ogni conteggio ha l'icona e la parola della sua pastiglia: il colore aiuta, non
    // è l'unico segno.
    for (at, icon, color, galley) in &laid.parts {
        let at = (origin + *at).to_pos2();
        let icon_rect = Rect::from_center_size(
            pos2(at.x + NOTE_ICON / 2.0, at.y + galley.size().y / 2.0),
            Vec2::splat(NOTE_ICON),
        );
        widgets::paint_icon(painter, icon_rect, *icon, *color);
        painter.galley(pos2(at.x + NOTE_ICON + 4.0, at.y), galley.clone(), *color);
    }
    response.clicked().then_some(words.filter)
}

/// Il testo del menu dei gruppi chiuso in una riga larga `room`: il gruppo scelto
/// con il nome italiano e i conteggi; se non ci sta, senza i conteggi; se no il
/// solo prefisso. Ogni forma è intera; i conteggi sono nel menu aperto.
pub fn closed_fitting(
    ui: &Ui,
    prof: &Profile,
    rows: &[GroupRow],
    selected: &Filter,
    room: f32,
) -> String {
    let forms = closed_forms(prof, rows, selected);
    let last = forms.len() - 1;
    forms
        .into_iter()
        .enumerate()
        .find(|(i, text)| *i == last || closed_width(ui, text) <= room)
        .map(|(_, text)| text)
        .unwrap_or_default()
}

/// La larghezza del menu dei gruppi chiuso con `text`: quanta ne serve al testo,
/// almeno `MENU_W`.
pub fn dropdown_width(ui: &Ui, text: &str) -> f32 {
    closed_width(ui, text).max(MENU_W)
}

/// La larghezza naturale di un menu chiuso con `text`: il testo, i margini del
/// pulsante, l'icona e il suo spazio.
fn closed_width(ui: &Ui, text: &str) -> f32 {
    let galley = ui.painter().layout_no_wrap(
        text.to_string(),
        Face::Body.font(12.5),
        Color32::PLACEHOLDER,
    );
    let s = ui.spacing();
    galley.size().x + 2.0 * s.button_padding.x + s.icon_width + s.icon_spacing
}

/// Il menu dei gruppi con il testo `current` (`closed_fitting`), largo `width`
/// (`dropdown_width`).
pub fn dropdown(
    ui: &mut Ui,
    t: &Tokens,
    (prof, rows): (&Profile, &[GroupRow]),
    selected: &Filter,
    current: &str,
    width: f32,
) -> Option<Filter> {
    // Da quanti giri il menu è aperto: nei primi due si porta in vista la voce scelta
    // (il primo può servire solo a misurare il menu), poi si lascia scorrere.
    let frames_id = ui.make_persistent_id("param-group-menu-frames");
    let frames: u8 = ui.data(|d| d.get_temp(frames_id)).unwrap_or(0);
    let mut chosen = None;
    let room = vec2(width, 28.0);
    ui.allocate_ui_with_layout(room, Layout::left_to_right(Align::Center), |ui| {
        ui.set_max_width(width);
        ui.spacing_mut().interact_size.y = 28.0;
        // Il menu non arriva mai sotto la fascia d'allarme (`app::popup_height`).
        let menu = crate::app::popup_height(ui.ctx(), ui.max_rect(), 420.0);
        let combo = ComboBox::from_id_salt("param-group-menu")
            .width(width)
            .selected_text(
                RichText::new(current)
                    .font(Face::Body.font(12.5))
                    .color(t.tx),
            )
            .wrap_mode(TextWrapMode::Extend)
            .height(menu)
            .show_ui(ui, |ui| {
                ui.set_min_width(width);
                ui.set_max_width(width.max(360.0));
                let entries = std::iter::once((Filter::All, "Tutti i gruppi".to_string()))
                    .chain(rows.iter().map(|r| (filter_of(r.key), entry_text(prof, r))));
                for (filter, text) in entries {
                    let on = match filter {
                        Filter::All => !matches!(selected, Filter::MetaGroup(_)),
                        _ => *selected == filter,
                    };
                    let response = ui.selectable_label(on, text);
                    if on && frames < 2 {
                        response.scroll_to_me(Some(Align::Center));
                    }
                    if response.clicked() {
                        chosen = Some(filter);
                    }
                }
            });
        let frames = if combo.inner.is_some() {
            frames.saturating_add(1)
        } else {
            0
        };
        ui.data_mut(|d| d.insert_temp(frames_id, frames));
        if combo.inner.is_none() {
            widgets::tip(combo.response, closed_text(prof, rows, selected));
        }
    });
    chosen
}

/// Le forme del menu chiuso, dalla più lunga: il gruppo con i conteggi, senza i
/// conteggi, il solo prefisso; "Tutti i gruppi" senza un gruppo scelto.
fn closed_forms(prof: &Profile, rows: &[GroupRow], selected: &Filter) -> Vec<String> {
    let Filter::MetaGroup(key) = selected else {
        return vec!["Tutti i gruppi".to_string()];
    };
    let key = key.as_deref();
    let title = group_title(key);
    let mut forms = vec![closed_text(prof, rows, selected)];
    if let Some(label) = group_label(prof, key) {
        forms.push(format!("Gruppo {title} · {label}"));
    }
    forms.push(format!("Gruppo {title}"));
    forms.dedup();
    forms
}

/// Il menu chiuso: il gruppo scelto con i suoi conteggi, o "Tutti i gruppi".
fn closed_text(prof: &Profile, rows: &[GroupRow], selected: &Filter) -> String {
    match selected {
        Filter::MetaGroup(key) => {
            let key = key.as_deref();
            match rows.iter().find(|r| r.key == key) {
                Some(row) => format!("Gruppo {}", entry_text(prof, row)),
                None => format!("Gruppo {}", group_title(key)),
            }
        }
        _ => "Tutti i gruppi".to_string(),
    }
}

/// Una voce del menu dei gruppi: "BATT_ · Batteria · 20 parametri · 5 diversi".
fn entry_text(prof: &Profile, row: &GroupRow) -> String {
    let mut text = group_title(row.key).to_string();
    if let Some(label) = group_label(prof, row.key) {
        text += &format!(" · {label}");
    }
    text += &format!(" · {}", row.tally.params_text());
    if let Some(note) = row.tally.note() {
        text += &format!(" · {note}");
    }
    text
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pages::parametri::baseline_store;

    fn tally_of<'m>(rows: &[GroupRow<'m>], key: &str) -> Tally {
        rows.iter().find(|r| r.key == Some(key)).unwrap().tally
    }

    #[test]
    fn groups_with_board_parameters_are_counted_and_ordered() {
        let store = baseline_store();
        let meta = MetaDb::embedded();
        let prof = Profile::embedded();
        let mut edits = Edits::default();
        let rows = group_rows(&store, meta, &prof, &edits);
        assert_eq!(rows[0].key, Some(""));
        assert_eq!(rows.iter().map(|r| r.tally.params).sum::<usize>(), 1000);
        // In ordine alfabetico senza distinguere maiuscole e minuscole.
        let keys: Vec<&str> = rows.iter().filter_map(|r| r.key).collect();
        let at = |k: &str| keys.iter().position(|x| *x == k).unwrap();
        assert!(at("COMPASS_PMOT") < at("Copter") && at("Copter") < at("CUST_ROT"));
        let batt = tally_of(&rows, "BATT_");
        assert_eq!(batt.params, 20);
        assert_eq!(batt.modified, 0);
        assert_eq!(batt.differs, 5);
        assert_eq!(batt.note().as_deref(), Some("5 diversi"));
        // Una modifica al consigliato: modificato e non più diverso.
        edits.set("BATT_CAPACITY", 5000.0);
        let rows = group_rows(&store, meta, &prof, &edits);
        let batt = tally_of(&rows, "BATT_");
        assert_eq!((batt.modified, batt.differs), (1, 4));
        assert_eq!(batt.note().as_deref(), Some("1 modificato · 4 diversi"));
        // Il profilo vuole AHRS_ORIENTATION 4 (la scheda montata ruotata), la scheda
        // letta ha 0; un gruppo senza modifiche né differenze non ha la nota.
        assert_eq!(
            tally_of(&rows, "AHRS_").note().as_deref(),
            Some("1 diverso")
        );
        let calm = rows
            .iter()
            .find(|r| r.tally.modified == 0 && r.tally.differs == 0)
            .expect("un gruppo senza modifiche né differenze");
        assert_eq!(calm.tally.note(), None);
        assert_eq!(batt.params_text(), "20 parametri");
        assert_eq!(rows[0].tally.params_text(), "1 parametro");
        // Ogni conteggio ha l'aspetto della sua pastiglia: icona e parola.
        let looks: Vec<Verdict> = batt.parts().into_iter().map(|(v, _)| v).collect();
        assert_eq!(
            looks,
            [Verdict::Set("Da scrivere"), Verdict::Warn("Diverso")]
        );
    }

    #[test]
    fn the_closed_menu_shows_the_chosen_group_with_its_counts() {
        let store = baseline_store();
        let meta = MetaDb::embedded();
        let prof = Profile::embedded();
        let rows = group_rows(&store, meta, &prof, &Edits::default());
        assert_eq!(closed_text(&prof, &rows, &Filter::All), "Tutti i gruppi");
        let batt = Filter::MetaGroup(Some("BATT_".to_string()));
        assert_eq!(
            closed_text(&prof, &rows, &batt),
            "Gruppo BATT_ · Batteria · 20 parametri · 5 diversi"
        );
        let gone = Filter::MetaGroup(Some("NOPE_".to_string()));
        assert_eq!(closed_text(&prof, &rows, &gone), "Gruppo NOPE_");
    }

    #[test]
    fn profile_groups_have_their_counts() {
        let store = baseline_store();
        let prof = Profile::embedded();
        let edits = Edits::default();
        let tallies = profile_tallies(&store, &prof, &edits);
        let battery = prof
            .groups
            .iter()
            .position(|g| g.name == "Batteria")
            .unwrap();
        assert_eq!(
            tallies[battery],
            Tally {
                params: 9,
                modified: 0,
                differs: 7
            }
        );
    }

    #[test]
    fn the_closed_menu_is_as_wide_as_its_text() {
        let ctx = eframe::egui::Context::default();
        crate::theme::install_fonts(&ctx);
        crate::theme::apply(&ctx, crate::theme::ThemeKind::Dark);
        let texts = [
            "Tutti i gruppi",
            "Gruppo BATT_ · Batteria · 20 parametri · 5 diversi",
        ];
        // Il primo passo applica i caratteri, il secondo misura.
        for _ in 0..2 {
            let mut output = ctx.run_ui(Default::default(), |ui| {
                ui.spacing_mut().interact_size.y = 28.0;
                for text in texts {
                    let natural = ComboBox::from_id_salt(text)
                        .width(0.0)
                        .selected_text(RichText::new(text).font(Face::Body.font(12.5)))
                        .show_ui(ui, |_| {})
                        .response
                        .rect
                        .width();
                    assert!((closed_width(ui, text) - natural).abs() < 0.01, "{text}");
                }
            });
            output.textures_delta.clear();
        }
    }

    #[test]
    fn a_section_label_that_wraps_makes_its_item_taller() {
        let ctx = eframe::egui::Context::default();
        crate::theme::install_fonts(&ctx);
        crate::theme::apply(&ctx, crate::theme::ThemeKind::Dark);
        let t = crate::theme::tokens(crate::theme::ThemeKind::Dark);
        let prof = Profile::embedded();
        let item = Item::Section("Gruppi dei metadati");
        for _ in 0..2 {
            let mut output = ctx.run_ui(Default::default(), |ui| {
                // Nella colonna vera sta su una riga: l'altezza fissa di una sezione.
                assert_eq!(item_height(ui, &t, &prof, &item, COLUMN_W), SECTION);
                // Stretta va a capo e la voce cresce di quanto serve.
                let narrow = 2.0 * PANEL_PAD + 60.0;
                let text = section_galley(ui, &t, "Gruppi dei metadati", narrow);
                assert!(text.rows.len() > 1);
                let h = item_height(ui, &t, &prof, &item, narrow);
                assert!(h > SECTION);
                assert!(h >= text.size().y + 8.0);
            });
            output.textures_delta.clear();
        }
    }

    #[test]
    fn group_names_are_the_prefix_with_two_names_of_ours() {
        assert_eq!(group_title(Some("")), "Senza prefisso");
        assert_eq!(group_title(Some("BATT_")), "BATT_");
        assert_eq!(group_title(Some("Copter")), "Copter");
        assert_eq!(group_title(None), "Senza metadati");
        let prof = Profile::embedded();
        assert_eq!(group_label(&prof, Some("BATT_")), Some("Batteria"));
        assert_eq!(group_label(&prof, Some("Copter")), Some("Veicolo"));
        assert_eq!(group_label(&prof, Some("")), None);
        assert_eq!(group_label(&prof, Some("AHRS_")), None);
    }
}
