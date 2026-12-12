//! Il controllo del valore nella riga (DESIGN.md, Inputs / Fields):
//! - un parametro senza lista di valori ha il campo numerico;
//! - un parametro reale con una lista ha il campo numerico e, accanto, il menu dei
//!   valori suggeriti dai metadati: si può sempre scrivere un valore proprio;
//! - un parametro intero con una lista ha solo il menu: i valori sono codici.
//!
//! In tutti i casi un valore che non è nella lista si mostra com'è, con la nota
//! "non in elenco" sotto la riga.

use eframe::egui::{
    vec2, Align, Align2, Color32, ComboBox, Key, Layout, Margin, Rect, RichText, TextEdit,
    TextWrapMode, Ui, UiBuilder,
};
use gc_core::params::meta::ParamMeta;
use gc_core::text::it_num;

use super::detail::lock_lines;
use super::edits::is_integer;
use super::fit;
use super::table::{choice_text, Action, Input, RowView};
use crate::theme::{Face, Tokens};
use crate::widgets;

use crate::fields::{self, FIELD_MARGIN, FIELD_W};
/// Il corpo del numero nel campo, nel menu e nelle sue scelte.
const VALUE_SIZE: f32 = 12.0;
/// Il menu di un parametro intero con una lista, più largo del campo numerico.
const MENU_W: f32 = 140.0;
/// Il margine ai lati del testo nei pulsanti del controllo (menu e valori suggeriti).
const BUTTON_PAD: f32 = 8.0;
/// Il pulsante dei valori suggeriti accanto al campo di un parametro reale.
const PRESETS_W: f32 = 28.0;
const PRESETS_GAP: f32 = 4.0;
/// Il posto del pulsante dei valori suggeriti a destra del campo: anche i campi senza
/// lo lasciano libero, così i numeri di tutti i campi finiscono alla stessa x.
pub const PRESETS_SLOT: f32 = PRESETS_GAP + PRESETS_W;
/// La larghezza del controllo più largo, per la colonna Valore.
pub const MAX_W: f32 = MENU_W;
/// La larghezza minima del menu aperto, perché le etichette si leggano.
const POPUP_MIN: f32 = 180.0;
const POPUP_MAX: f32 = 360.0;

/// Quale controllo ha una riga.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Control {
    Field,
    /// Campo numerico e menu dei valori suggeriti.
    Presets,
    /// Solo il menu delle scelte.
    Menu,
}

impl Control {
    pub fn for_row(view: &RowView) -> Control {
        match view.meta.filter(|m| !m.values.is_empty()) {
            None => Control::Field,
            Some(_) if is_integer(view.p.kind) => Control::Menu,
            Some(_) => Control::Presets,
        }
    }

    pub fn width(self) -> f32 {
        match self {
            Control::Field => FIELD_W,
            Control::Presets => FIELD_W + PRESETS_SLOT,
            Control::Menu => MENU_W,
        }
    }
}

/// Il campo è nel suo stato normale, modificato o non valido.
#[derive(Clone, Copy, PartialEq, Eq)]
enum FieldLook {
    Normal,
    Modified,
    Invalid,
}

/// I colori del campo di un valore: incasso con il filetto forte; modificato in
/// `*-set`; non valido con il bordo rosso. Restituisce il colore del testo.
fn style_field(ui: &mut Ui, t: &Tokens, look: FieldLook) -> Color32 {
    let (fill, stroke, text) = match look {
        FieldLook::Normal => (t.inset, t.line2, t.tx),
        FieldLook::Modified => (t.acc_soft, t.acc, t.acc),
        FieldLook::Invalid => (t.inset, t.bad, t.bad),
    };
    fields::style_field(ui, t, fill, stroke, text);
    ui.spacing_mut().button_padding = vec2(BUTTON_PAD, 0.0);
    text
}

/// Il controllo `control` della riga `view`, dentro `rect`.
pub fn draw(
    ui: &mut Ui,
    t: &Tokens,
    view: &RowView,
    control: Control,
    rect: Rect,
    input: &mut Input,
) {
    let look = if view.draft.is_some() {
        FieldLook::Invalid
    } else if view.edit.is_some() {
        FieldLook::Modified
    } else {
        FieldLook::Normal
    };
    let face = if look == FieldLook::Modified {
        Face::NumStrong
    } else {
        Face::Num
    };
    let name = view.p.name.as_str();
    let child_at = |ui: &mut Ui, r: Rect, salt: &str| {
        let mut child = ui.new_child(
            UiBuilder::new()
                .max_rect(r)
                .layout(Layout::left_to_right(Align::Center))
                .id_salt((salt, name)),
        );
        let color = style_field(&mut child, t, look);
        // Di sola lettura o volatile: il campo è spento, la colonna Stato ha il
        // lucchetto con la parola e il dettaglio dice perché.
        if view.writing || view.locked() {
            child.disable();
        }
        (child, color)
    };
    let off = off_reason(view);
    match control {
        Control::Field => {
            let (mut child, color) = child_at(ui, rect, "param-field");
            field(&mut child, view, rect, (face, color), off.as_deref(), input);
        }
        Control::Presets => {
            let field_w = rect.width() - PRESETS_GAP - PRESETS_W;
            let field_rect = Rect::from_min_size(rect.min, vec2(field_w, rect.height()));
            let (mut child, color) = child_at(ui, field_rect, "param-field");
            let look = (face, color);
            field(&mut child, view, field_rect, look, off.as_deref(), input);
            let button = Rect::from_min_size(
                rect.min + vec2(field_w + PRESETS_GAP, 0.0),
                vec2(PRESETS_W, rect.height()),
            );
            let (mut child, _) = child_at(ui, button, "param-presets");
            let mut chosen = None;
            // Il menu non arriva mai sotto la fascia d'allarme (`app::popup_height`).
            let menu = crate::app::popup_height(ui.ctx(), button, ui.spacing().combo_height);
            let combo = ComboBox::from_id_salt(("param-presets", name))
                .width(PRESETS_W)
                .height(menu)
                .selected_text("")
                .show_ui(&mut child, |ui| {
                    chosen = choices(ui, view.meta, view.value());
                });
            let open = combo.inner.is_some();
            let response = combo.response;
            let response = match (&off, open) {
                (_, true) => response,
                (Some(why), false) => widgets::tip(response, why.as_str()),
                (None, false) => widgets::tip(response, "Valori suggeriti dai metadati"),
            };
            if response.clicked() {
                input.actions.push(Action::Select(name.to_string()));
            }
            if let Some(value) = chosen {
                input.actions.push(Action::Choose {
                    name: name.to_string(),
                    value,
                });
            }
        }
        Control::Menu => {
            let (mut child, color) = child_at(ui, rect, "param-menu");
            let full = choice_text(view.value(), view.meta);
            let face = menu_face(view);
            let selected = menu_text(&child, view, face, rect.width());
            let mut chosen = None;
            let menu = crate::app::popup_height(ui.ctx(), rect, ui.spacing().combo_height);
            let combo = ComboBox::from_id_salt(("param-choice", name))
                .width(rect.width())
                .height(menu)
                .selected_text(
                    RichText::new(&selected)
                        .font(face.font(VALUE_SIZE))
                        .color(color),
                )
                .wrap_mode(TextWrapMode::Extend)
                .show_ui(&mut child, |ui| {
                    chosen = choices(ui, view.meta, view.value());
                });
            let open = combo.inner.is_some();
            let response = combo.response;
            let response = match (&off, open) {
                (_, true) => response,
                (Some(why), false) => widgets::tip(response, why.as_str()),
                (None, false) => widgets::tip(response, full),
            };
            if response.clicked() {
                input.actions.push(Action::Select(name.to_string()));
            }
            if let Some(value) = chosen {
                input.actions.push(Action::Choose {
                    name: name.to_string(),
                    value,
                });
            }
        }
    }
}

/// Perché il controllo della riga è spento: sola lettura o volatile (le frasi del
/// dettaglio), o una scrittura in corso; `None` se è acceso.
fn off_reason(view: &RowView) -> Option<String> {
    if view.locked() {
        Some(lock_lines(&view.p.name, view.meta).join("\n"))
    } else if view.writing {
        Some("Scrittura in corso: il valore si cambia quando la scheda ha risposto".to_string())
    } else {
        None
    }
}

/// Il testo del menu chiuso largo `width`: "numero · etichetta" se ci sta intero,
/// se no il numero, intero (l'etichetta è nel dettaglio e nel menu aperto).
pub fn menu_text(ui: &Ui, view: &RowView, face: Face, width: f32) -> String {
    let full = choice_text(view.value(), view.meta);
    if menu_label_width(ui, &full, face) <= menu_room(ui, width) {
        full
    } else {
        it_num(view.value())
    }
}

/// Lo spazio per il testo in un menu chiuso largo `width`: senza i margini del
/// pulsante e la freccia.
fn menu_room(ui: &Ui, width: f32) -> f32 {
    let s = ui.spacing();
    width - 2.0 * BUTTON_PAD - s.icon_width - s.icon_spacing
}

/// La larghezza del testo del menu chiuso nel carattere `face`.
fn menu_label_width(ui: &Ui, text: &str, face: Face) -> f32 {
    fit::whole(
        ui.painter(),
        text,
        face.font(VALUE_SIZE),
        Color32::PLACEHOLDER,
    )
    .size()
    .x
}

/// Il testo del campo quando nessuno ci scrive: il valore non valido scritto
/// dall'utente, la modifica o il valore della scheda.
fn resting_text(view: &RowView) -> String {
    match (view.draft, view.edit) {
        (Some(draft), _) => draft.text.clone(),
        (None, Some(v)) => it_num(v),
        (None, None) => it_num(view.p.value),
    }
}

/// Il carattere del numero nel campo: semigrassetto per una modifica.
fn field_face(view: &RowView) -> Face {
    if view.edit.is_some() && view.draft.is_none() {
        Face::NumStrong
    } else {
        Face::Num
    }
}

/// Il controllo ha bisogno di tutta la colonna Valore (il valore della scheda
/// barrato, se c'è, va nella riga sotto): il numero non ci sta nel campo largo
/// `FIELD_W`, o "numero · etichetta" non ci sta nel menu largo `MENU_W` di una riga
/// senza modifica. Il menu di una riga modificata resta largo `MENU_W`, con accanto
/// il valore della scheda barrato, e mostra la forma breve se l'etichetta non ci sta.
pub fn needs_room(ui: &Ui, view: &RowView) -> bool {
    if Control::for_row(view) == Control::Menu {
        let unchanged = view.edit.is_none() && view.draft.is_none();
        let full = choice_text(view.value(), view.meta);
        let face = menu_face(view);
        return unchanged && menu_label_width(ui, &full, face) > menu_room(ui, MENU_W);
    }
    let font = field_face(view).font(VALUE_SIZE);
    let width = fit::whole(
        ui.painter(),
        &resting_text(view),
        font,
        Color32::PLACEHOLDER,
    )
    .size()
    .x;
    width > FIELD_W - 2.0 * FIELD_MARGIN
}

/// Un numero in forma esponenziale, esatta come `it_num` (la rappresentazione più
/// breve dell'f32), con la virgola e il meno tipografico: "3,4028235e38".
pub fn sci_num(v: f32) -> String {
    format!("{v:e}").replace('.', ",").replace('-', "−")
}

/// Le scelte della lista dei metadati, "numero · etichetta", con quella di `current`
/// evidenziata; restituisce quella cliccata. Il menu è largo quanto la scelta più
/// lunga, tra `POPUP_MIN` e `POPUP_MAX`: oltre, l'etichetta va a capo.
fn choices(ui: &mut Ui, meta: Option<&ParamMeta>, current: f32) -> Option<f32> {
    let values = meta.map(|m| m.values.as_slice()).unwrap_or_default();
    let font = Face::Num.font(12.0);
    let texts: Vec<String> = values
        .iter()
        .map(|(k, label)| format!("{} · {label}", it_num(*k as f32)))
        .collect();
    let widest = texts
        .iter()
        .map(|text| {
            ui.painter()
                .layout_no_wrap(text.clone(), font.clone(), Color32::PLACEHOLDER)
                .size()
                .x
        })
        .fold(0.0, f32::max);
    let padding = 2.0 * ui.spacing().button_padding.x;
    ui.set_width((widest + padding).clamp(POPUP_MIN, POPUP_MAX));
    let mut chosen = None;
    for ((k, _), text) in values.iter().zip(texts) {
        let on = *k as f32 == current;
        if ui
            .selectable_label(on, RichText::new(text).font(font.clone()))
            .clicked()
        {
            chosen = Some(*k as f32);
        }
    }
    chosen
}

/// Il carattere del menu chiuso: "numero · etichetta" è un testo, nel carattere del
/// testo (più stretto di quello dei numeri, così più etichette stanno intere);
/// semigrassetto per una modifica.
fn menu_face(view: &RowView) -> Face {
    if view.edit.is_some() {
        Face::Semibold
    } else {
        Face::Body
    }
}

/// Il campo numerico: il testo dell'utente mentre scrive, altrimenti il valore non
/// valido, la modifica o il valore della scheda.
fn field(
    ui: &mut Ui,
    view: &RowView,
    rect: Rect,
    (face, color): (Face, Color32),
    off: Option<&str>,
    input: &mut Input,
) {
    let name = view.p.name.as_str();
    let inner = rect.width() - 2.0 * FIELD_MARGIN;
    let mut text = match &input.editing {
        Some((n, buffer)) if n == name => buffer.clone(),
        _ => {
            // Un numero che non ci sta neanche nella colonna intera si mostra in
            // forma esponenziale, esatta e intera.
            let text = resting_text(view);
            let font = face.font(VALUE_SIZE);
            let wide = fit::whole(ui.painter(), &text, font, color).size().x > inner;
            match (wide, view.draft) {
                (true, None) => sci_num(view.value()),
                _ => text,
            }
        }
    };
    let edit = TextEdit::singleline(&mut text)
        .id_salt(("param-value", name))
        .font(face.font(VALUE_SIZE))
        .text_color(color)
        .align(Align2::RIGHT_CENTER)
        .margin(Margin::symmetric(FIELD_MARGIN as i8, 0))
        .desired_width(inner)
        .min_size(rect.size());
    let response = ui.add(edit);
    let response = match off {
        Some(why) => widgets::tip(response, why),
        None => response,
    };
    if response.gained_focus() {
        input.actions.push(Action::Select(name.to_string()));
    }
    if response.has_focus() {
        input.focus_seen = true;
        *input.editing = Some((name.to_string(), text.clone()));
    }
    if response.lost_focus() {
        let escaped = ui.input(|i| i.key_pressed(Key::Escape));
        if input.editing.as_ref().is_some_and(|(n, _)| n == name) {
            *input.editing = None;
        }
        if !escaped {
            input.actions.push(Action::Commit {
                name: name.to_string(),
                text,
            });
        }
    }
}

#[cfg(test)]
mod tests {
    use gc_core::params::Param;
    use mavlink::dialects::ardupilotmega::MavParamType;

    use super::*;

    fn view<'a>(p: &'a Param, meta: Option<&'a ParamMeta>) -> RowView<'a> {
        RowView {
            p,
            meta,
            rec: None,
            edit: None,
            draft: None,
            writing: false,
            result: None,
            selected: false,
        }
    }

    #[test]
    fn a_disabled_control_says_why() {
        let meta = gc_core::params::meta::MetaDb::embedded();
        let param = |name: &str| Param {
            name: name.to_string(),
            value: 1.0,
            kind: MavParamType::MAV_PARAM_TYPE_REAL32,
            index: 0,
        };
        let reason = |name: &str| {
            let p = param(name);
            off_reason(&view(&p, meta.get(name)))
        };
        assert_eq!(
            reason("STAT_BOOTCNT").as_deref(),
            Some(
                "Sola lettura: la scheda lo imposta da sé. Qui non si modifica e un file non \
                 lo propone."
            )
        );
        // Di sola lettura e volatile: le due frasi, una per riga.
        let both = reason("BARO1_GND_PRESS").expect("spento");
        assert_eq!(both.lines().count(), 2);
        assert!(both
            .lines()
            .nth(1)
            .is_some_and(|l| l.starts_with("Volatile:")));
        assert!(
            reason("FORMAT_VERSION").is_some_and(|r| r.starts_with("FORMAT_VERSION non si scrive"))
        );
        assert_eq!(reason("BATT_CAPACITY"), None);
        let p = param("BATT_CAPACITY");
        let writing = RowView {
            writing: true,
            ..view(&p, meta.get("BATT_CAPACITY"))
        };
        assert_eq!(
            off_reason(&writing).as_deref(),
            Some("Scrittura in corso: il valore si cambia quando la scheda ha risposto")
        );
    }

    #[test]
    fn a_real_parameter_with_a_list_keeps_its_field_and_an_integer_gets_a_menu() {
        let presets = ParamMeta {
            values: vec![(0.15, "Medium".to_string())],
            ..ParamMeta::default()
        };
        let param = |kind| Param {
            name: "P".to_string(),
            value: 0.0,
            kind,
            index: 0,
        };
        let real = param(MavParamType::MAV_PARAM_TYPE_REAL32);
        let int = param(MavParamType::MAV_PARAM_TYPE_INT8);
        assert_eq!(
            Control::for_row(&view(&real, Some(&presets))),
            Control::Presets
        );
        assert_eq!(Control::for_row(&view(&int, Some(&presets))), Control::Menu);
        assert_eq!(Control::for_row(&view(&real, None)), Control::Field);
        let plain = ParamMeta::default();
        assert_eq!(Control::for_row(&view(&int, Some(&plain))), Control::Field);
        assert!(Control::Presets.width() <= MAX_W);
        assert!(Control::Field.width() <= MAX_W);
    }
}
