//! I campi dove si scrivono i valori e i cursori, con una misura sola per tutte le
//! pagine (DESIGN.md, «Inputs / Fields»): campo 96 × 28, angoli 5 px, fondo incassato,
//! filetto forte, numero allineato a destra; cursore con la rotaia piena, il tratto
//! impostato e la manopola nel colore dei valori impostati. Le etichette davanti ai
//! campi stanno in una colonna larga quanto la più larga, così i campi partono tutti
//! dalla stessa x.

use std::ops::RangeInclusive;
use std::sync::Arc;

use eframe::egui::style::HandleShape;
use eframe::egui::{
    pos2, vec2, Align2, AsIdSalt, Color32, CornerRadius, Galley, Margin, Response, RichText, Sense,
    Slider, Stroke, TextEdit, TextStyle, TextWrapMode, Ui, WidgetText,
};

use crate::theme::{Face, Tokens};

/// Il campo di un valore: largo e alto come quello della tabella dei parametri.
pub const FIELD_W: f32 = 96.0;
pub const FIELD_H: f32 = 28.0;
/// Il margine del testo ai lati del campo.
pub const FIELD_MARGIN: f32 = 8.0;
/// Il corpo del numero nei campi fuori dalla tabella dei parametri.
const FIELD_SIZE: f32 = 14.0;
/// La rotaia dei cursori: lunga uguale su ogni pagina.
pub const SLIDER_W: f32 = 220.0;
/// Lo spessore della rotaia e l'altezza del cursore (la manopola ha il raggio di
/// un quinto di due altezze, 8 px).
const RAIL_H: f32 = 4.0;
const SLIDER_H: f32 = 20.0;

/// I colori di un campo: incasso con il filetto forte, o il bordo rosso se quello che
/// c'è scritto non va. Vale per il campo disegnato dentro `ui` dopo la chiamata.
pub fn style_field(ui: &mut Ui, t: &Tokens, fill: Color32, stroke: Color32, text: Color32) {
    let v = ui.visuals_mut();
    v.text_edit_bg_color = Some(fill);
    let w = &mut v.widgets;
    for state in [
        &mut w.noninteractive,
        &mut w.inactive,
        &mut w.hovered,
        &mut w.active,
        &mut w.open,
    ] {
        state.corner_radius = CornerRadius::same(5);
        state.bg_fill = fill;
        state.weak_bg_fill = fill;
        state.fg_stroke = Stroke::new(1.0, text);
    }
    w.noninteractive.bg_stroke = Stroke::new(1.0, stroke);
    w.inactive.bg_stroke = Stroke::new(1.0, stroke);
    w.hovered.bg_stroke = Stroke::new(1.0, if stroke == t.bad { t.bad } else { t.acc });
    ui.spacing_mut().interact_size.y = FIELD_H;
}

/// Un campo di testo per un numero: `FIELD_W` × `FIELD_H`, il numero a destra, il
/// suggerimento `hint` quando è vuoto, il bordo rosso con `invalid`.
pub fn text_field(
    ui: &mut Ui,
    t: &Tokens,
    text: &mut String,
    id: impl AsIdSalt,
    hint: &str,
    invalid: bool,
) -> Response {
    ui.scope(|ui| {
        let stroke = if invalid { t.bad } else { t.line2 };
        style_field(ui, t, t.inset, stroke, t.tx);
        ui.add(
            TextEdit::singleline(text)
                .id_salt(id)
                .font(Face::Num.font(FIELD_SIZE))
                .text_color(t.tx)
                .hint_text(hint)
                .align(Align2::RIGHT_CENTER)
                .margin(Margin::symmetric(FIELD_MARGIN as i8, 0))
                .desired_width(FIELD_W - 2.0 * FIELD_MARGIN)
                .min_size(vec2(FIELD_W, FIELD_H)),
        )
    })
    .inner
}

/// Un campo per un numero già nel modello: mostra `shown` (il valore scritto come lo
/// scrive la pagina) e, mentre si scrive, il testo scritto; un numero valido dentro
/// `range` (con la virgola o il punto) diventa subito il valore, uno che non va
/// accende il bordo rosso e lascia il valore com'era. Uscendo dal campo torna `shown`.
/// Dà vero quando ha cambiato `value`.
pub fn value_field(
    ui: &mut Ui,
    t: &Tokens,
    id: impl AsIdSalt,
    value: &mut f32,
    range: RangeInclusive<f32>,
    shown: &str,
) -> bool {
    let key = ui.make_persistent_id(("campo-valore", id));
    let typed: Option<String> = ui.data(|d| d.get_temp(key));
    let mut text = typed.clone().unwrap_or_else(|| shown.to_string());
    let read = |text: &str| parse_num(text).filter(|v| range.contains(v));
    let invalid = typed.is_some() && read(&text).is_none();
    let response = text_field(ui, t, &mut text, key, "", invalid);
    let mut changed = false;
    if response.has_focus() {
        if let Some(v) = read(&text) {
            if v != *value {
                *value = v;
                changed = true;
            }
        }
        ui.data_mut(|d| d.insert_temp(key, text));
    } else if typed.is_some() {
        ui.data_mut(|d| d.remove::<String>(key));
    }
    changed
}

/// Un numero scritto con la virgola o con il punto.
fn parse_num(text: &str) -> Option<f32> {
    text.trim()
        .replace(',', ".")
        .parse::<f32>()
        .ok()
        .filter(|v| v.is_finite())
}

/// Un cursore: rotaia piena lunga `SLIDER_W`, il tratto fino alla manopola e il bordo
/// della manopola nel colore dei valori impostati.
pub fn slider(ui: &mut Ui, t: &Tokens, enabled: bool, slider: Slider) -> Response {
    ui.scope(|ui| {
        let s = ui.spacing_mut();
        s.slider_width = SLIDER_W;
        s.slider_rail_height = RAIL_H;
        s.interact_size.y = SLIDER_H;
        let v = ui.visuals_mut();
        v.slider_trailing_fill = true;
        v.handle_shape = HandleShape::Circle;
        v.selection.bg_fill = t.acc;
        let w = &mut v.widgets;
        w.inactive.bg_fill = t.line2;
        w.inactive.fg_stroke = Stroke::new(2.0, t.acc);
        for state in [&mut w.hovered, &mut w.active] {
            state.bg_fill = t.acc;
            state.fg_stroke = Stroke::new(2.0, t.acc);
        }
        ui.add_enabled(enabled, slider)
    })
    .inner
}

fn galley(ui: &Ui, text: RichText) -> Arc<Galley> {
    WidgetText::from(text).into_galley(
        ui,
        Some(TextWrapMode::Extend),
        f32::INFINITY,
        TextStyle::Body,
    )
}

/// La larghezza di un testo su una riga.
pub fn text_width(ui: &Ui, text: RichText) -> f32 {
    galley(ui, text).size().x
}

/// Una cella larga `width`, con il testo a sinistra o a destra: un valore più corto non
/// sposta quello che segue.
pub fn cell(ui: &mut Ui, width: f32, text: RichText, right: bool) {
    let g = galley(ui, text);
    let width = width.max(g.size().x);
    let (rect, _) = ui.allocate_exact_size(vec2(width, g.size().y), Sense::hover());
    let x = if right {
        rect.right() - g.size().x
    } else {
        rect.left()
    };
    ui.painter()
        .galley(pos2(x, rect.top()), g, Color32::PLACEHOLDER);
}

#[cfg(test)]
mod tests {
    use super::parse_num;

    #[test]
    fn numeri_con_la_virgola_o_il_punto() {
        assert_eq!(parse_num("0,15"), Some(0.15));
        assert_eq!(parse_num(" 0.3 "), Some(0.3));
        assert_eq!(parse_num(""), None);
        assert_eq!(parse_num("abc"), None);
        assert_eq!(parse_num("inf"), None);
    }
}
