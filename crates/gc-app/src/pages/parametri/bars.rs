//! Le barre della pagina: gli strumenti in alto (ricerca e file), gli avvisi dei
//! file e la barra di scrittura in fondo alla tabella.

use std::sync::Arc;

use eframe::egui::{
    text::LayoutJob, vec2, Align, Align2, Atom, Button, CornerRadius, Galley, Label, Layout,
    Margin, Pos2, Rect, Response, RichText, Sense, Stroke, StrokeKind, TextEdit, TextFormat, Ui,
    UiBuilder, Vec2,
};

use super::files::{Notice, Tone};
use super::fit;
use super::model::Cancel;
use crate::theme::{Face, Tokens};
use crate::widgets::{self, Icon, PANEL_PAD};

pub const TOOLS_HEIGHT: f32 = 36.0;
/// Il pulsante che chiude un avviso, e quello di un avviso con un'azione.
const CLOSE: f32 = 24.0;
const ACTION_HEIGHT: f32 = 28.0;
pub const SEARCH_MAX: f32 = 420.0;
const BUTTON_HEIGHT: f32 = 32.0;
/// La barra di scrittura: margini; lo spazio dopo la pastiglia e prima dei
/// pulsanti; il motivo sotto i pulsanti, con la sua icona.
const BAR_PAD: f32 = 12.0;
const LEAD_GAP: f32 = 10.0;
const BUTTONS_GAP: f32 = 12.0;
const REASON_TOP: f32 = 6.0;
const REASON_ICON: f32 = 14.0;
const REASON_GAP: f32 = 6.0;

/// La ricerca da 36 px con l'icona (DESIGN.md, Inputs / Fields). Il suggerimento si
/// accorcia se il campo è stretto, così non viene mai tagliato.
pub fn search(ui: &mut Ui, t: &Tokens, query: &mut String, count: usize, width: f32) {
    let (rect, _) = ui.allocate_exact_size(vec2(width, TOOLS_HEIGHT), Sense::hover());
    let room = width - 34.0 - 10.0;
    let hints = [
        format!("Cerca tra {count} parametri: nome o descrizione"),
        "Cerca: nome o descrizione".to_string(),
        "Cerca".to_string(),
    ];
    let hint = hints
        .iter()
        .find(|h| {
            let galley = ui
                .painter()
                .layout_no_wrap(h.to_string(), Face::Body.font(14.0), t.tx3);
            galley.size().x <= room
        })
        .map_or("", String::as_str);
    let mut child = ui.new_child(
        UiBuilder::new()
            .max_rect(rect)
            .layout(Layout::left_to_right(Align::Center)),
    );
    let v = child.visuals_mut();
    v.text_edit_bg_color = Some(t.panel);
    v.widgets.inactive.bg_stroke = Stroke::new(1.0, t.line2);
    for state in [
        &mut v.widgets.inactive,
        &mut v.widgets.hovered,
        &mut v.widgets.active,
    ] {
        state.corner_radius = CornerRadius::same(6);
    }
    child.spacing_mut().interact_size.y = TOOLS_HEIGHT;
    child.add(
        TextEdit::singleline(query)
            .id_salt("param-search")
            .hint_text(RichText::new(hint).color(t.tx3))
            .font(Face::Body.font(14.0))
            .margin(Margin {
                left: 34,
                right: 10,
                top: 0,
                bottom: 0,
            })
            .align(Align2::LEFT_CENTER)
            .desired_width(f32::INFINITY)
            .min_size(rect.size()),
    );
    widgets::paint_icon(
        ui.painter(),
        Rect::from_center_size(
            Pos2::new(rect.left() + 21.0, rect.center().y),
            Vec2::splat(16.0),
        ),
        Icon::Search,
        t.tx3,
    );
}

/// Un pulsante secondario con l'icona; compatto mostra solo l'icona e il nome va nel
/// suggerimento. `why` dice perché è spento: compatto, il suggerimento lo dà insieme
/// al nome.
pub fn tool_button(
    ui: &mut Ui,
    icon: Icon,
    label: &str,
    compact: bool,
    why: Option<&str>,
) -> Response {
    let glyph = Atom::paint(Vec2::splat(14.0), move |ui: &Ui, args| {
        widgets::paint_icon(ui.painter(), args.rect, icon, args.fallback_text_color);
    });
    let button = if compact {
        Button::new(glyph)
    } else {
        Button::new((glyph, label))
    };
    let response = ui.add_enabled(why.is_none(), button.min_size(vec2(0.0, BUTTON_HEIGHT)));
    match (compact, why) {
        (true, Some(why)) => widgets::tip(response, format!("{label}: {why}")),
        (true, None) => widgets::tip(response, label),
        (false, Some(why)) => widgets::tip(response, why),
        (false, None) => response,
    }
}

/// Un avviso con l'icona del suo tono. A destra la croce per chiuderlo o, con
/// `action`, un pulsante con quel nome; `true` se l'utente lo preme.
pub fn notice_line(ui: &mut Ui, t: &Tokens, notice: &Notice, action: Option<&str>) -> bool {
    let (icon, color) = match notice.tone {
        Tone::Ok => (Icon::Check, t.ok),
        Tone::Warn => (Icon::Alert, t.warn),
        Tone::Bad => (Icon::Cross, t.bad),
    };
    let mut pressed = false;
    let lead = match action {
        Some(_) => ACTION_HEIGHT,
        None => CLOSE,
    };
    ui.horizontal_top(|ui| {
        ui.with_layout(Layout::right_to_left(Align::Min), |ui| {
            pressed = match action {
                // Il testo del pulsante a metà altezza: la riga allinea in alto.
                Some(label) => {
                    let room = vec2(ui.available_width(), ACTION_HEIGHT);
                    ui.allocate_ui_with_layout(room, Layout::right_to_left(Align::Center), |ui| {
                        ui.add(Button::new(label).min_size(vec2(0.0, ACTION_HEIGHT)))
                            .clicked()
                    })
                    .inner
                }
                None => close_button(ui, t),
            };
            // Icona e prima riga del testo a metà del pulsante.
            ui.with_layout(Layout::left_to_right(Align::Min), |ui| {
                ui.spacing_mut().item_spacing.x = 8.0;
                ui.vertical(|ui| {
                    ui.add_space((lead - 14.0) / 2.0);
                    widgets::icon(ui, icon, 14.0, color);
                });
                ui.vertical(|ui| {
                    ui.add_space((lead - 18.0) / 2.0);
                    let label = ui.add(
                        Label::new(
                            RichText::new(&notice.text)
                                .font(Face::Body.font(13.0))
                                .color(t.tx),
                        )
                        .wrap(),
                    );
                    if let Some(more) = &notice.more {
                        widgets::tip(label, more.as_str());
                    }
                });
            });
        });
    });
    pressed
}

/// Il motivo di un pulsante spento che la pagina non dice altrove, in una riga sotto
/// la barra degli strumenti: l'icona del pulsante e il testo in caption testo 2,
/// intero, che va a capo se non ci sta.
pub fn reason_line(ui: &mut Ui, t: &Tokens, icon: Icon, why: &str) {
    ui.horizontal_top(|ui| {
        ui.spacing_mut().item_spacing.x = 8.0;
        ui.vertical(|ui| {
            // L'icona a metà della prima riga del testo (18 px).
            ui.add_space(2.0);
            widgets::icon(ui, icon, 14.0, t.tx2);
        });
        ui.add(Label::new(RichText::new(why).font(Face::Body.font(12.5)).color(t.tx2)).wrap());
    });
}

/// La croce che chiude un avviso: 12 px in un quadrato da 24, con il bordo `*-set` al
/// passaggio del mouse come gli altri controlli.
fn close_button(ui: &mut Ui, t: &Tokens) -> bool {
    let (rect, response) = ui.allocate_exact_size(Vec2::splat(CLOSE), Sense::click());
    if response.hovered() {
        ui.painter().rect_stroke(
            rect,
            CornerRadius::same(5),
            Stroke::new(1.0, t.acc),
            StrokeKind::Inside,
        );
    }
    widgets::paint_icon(
        ui.painter(),
        Rect::from_center_size(rect.center(), Vec2::splat(12.0)),
        Icon::Cross,
        t.tx2,
    );
    widgets::tip(response, "Chiudi l'avviso").clicked()
}

/// Quello che mostra la barra di scrittura.
pub struct BarState<'a> {
    pub edits: usize,
    /// Esiti arrivati sulle modifiche mandate, durante una scrittura.
    pub progress: Option<(usize, usize)>,
    /// Perché "Scrivi sulla scheda" è spento.
    pub reason: Option<&'a str>,
    pub armed: bool,
    /// Che cosa fa Annulla.
    pub cancel: Cancel,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BarAction {
    Write,
    Cancel,
}

/// Come si dispone la barra di scrittura in una larghezza data, misurato prima di
/// disegnarla: la frase a sinistra va a capo tra parole nello spazio che i pulsanti
/// lasciano, il motivo sotto i pulsanti va a capo su tutta la larghezza; la barra è
/// alta quanto serve.
pub struct BarPlan {
    lead: Arc<Galley>,
    reason: Option<Arc<Galley>>,
    /// La larghezza dei pulsanti, misurata.
    buttons: f32,
    line: f32,
    pub height: f32,
}

/// La frase della barra: quante modifiche (o la scrittura in corso) e che ogni
/// valore viene riletto.
fn lead_job(t: &Tokens, s: &BarState) -> LayoutJob {
    let lead = match (s.progress, s.edits) {
        (Some((done, total)), _) => format!("Scrittura in corso: {done} di {total}."),
        (None, 0) => "Nessuna modifica.".to_string(),
        (None, 1) => "1 modifica non scritta.".to_string(),
        (None, n) => format!("{n} modifiche non scritte."),
    };
    let mut job = LayoutJob::default();
    job.append(
        &lead,
        0.0,
        TextFormat::simple(Face::Semibold.font(13.0), t.tx),
    );
    job.append(
        "Ogni valore viene riletto dalla scheda dopo la scrittura.",
        6.0,
        TextFormat::simple(Face::Body.font(13.0), t.tx2),
    );
    job
}

/// La misura della barra di scrittura larga `width`, con quello che mostra `s`.
pub fn bar_plan(ui: &mut Ui, t: &Tokens, s: &BarState, width: f32) -> BarPlan {
    let inner = width - 2.0 * PANEL_PAD;
    let buttons = widgets::measure(ui, "param-write-buttons", inner, |ui| {
        write_buttons(ui, t, s, false);
    })
    .x;
    let chip = if s.edits > 0 {
        widgets::chip_width(ui, &s.edits.to_string()) + LEAD_GAP
    } else {
        0.0
    };
    let room = (inner - buttons - BUTTONS_GAP - chip).max(1.0);
    let painter = ui.painter();
    let lead = fit::wrapped_job(painter, lead_job(t, s), room, usize::MAX)
        .unwrap_or_else(|| painter.layout_job(lead_job(t, s)));
    let line = lead.size().y.max(BUTTON_HEIGHT);
    let reason = s.reason.map(|reason| {
        let font = Face::Body.font(12.5);
        fit::paragraph(
            painter,
            reason,
            font,
            t.tx2,
            inner - REASON_ICON - REASON_GAP,
        )
    });
    let below = reason
        .as_ref()
        .map_or(0.0, |g| REASON_TOP + g.size().y.max(REASON_ICON));
    BarPlan {
        lead,
        reason,
        buttons,
        line,
        height: 2.0 * BAR_PAD + line + below,
    }
}

/// Annulla e "Scrivi sulla scheda", da sinistra a destra; `live` falso per la sola
/// misura (niente suggerimenti). Restituisce il pulsante premuto.
fn write_buttons(ui: &mut Ui, t: &Tokens, s: &BarState, live: bool) -> Option<BarAction> {
    let mut action = None;
    ui.spacing_mut().item_spacing.x = 8.0;
    let cancel = ui.add_enabled(
        s.cancel.enabled(),
        Button::new("Annulla").min_size(vec2(0.0, BUTTON_HEIGHT)),
    );
    if live && widgets::tip(cancel, s.cancel.hint()).clicked() {
        action = Some(BarAction::Cancel);
    }
    let ink = t.acc_ink;
    let glyph = Atom::paint(Vec2::splat(14.0), move |ui: &Ui, args| {
        widgets::paint_icon(ui.painter(), args.rect, Icon::Upload, ink);
    });
    let label = RichText::new("Scrivi sulla scheda")
        .font(Face::Semibold.font(13.0))
        .color(ink);
    let write = Button::new((glyph, label))
        .fill(t.acc)
        .stroke(Stroke::NONE)
        .min_size(vec2(0.0, BUTTON_HEIGHT));
    if ui.add_enabled(s.reason.is_none(), write).clicked() && live {
        action = Some(BarAction::Write);
    }
    action
}

/// La barra in fondo alla tabella, come la misura `plan`: quante modifiche
/// aspettano, Annulla e "Scrivi sulla scheda" con, sotto, il motivo se il pulsante
/// è spento. Nessun testo si accorcia: va a capo tra parole e la barra cresce.
pub fn write_bar(ui: &mut Ui, t: &Tokens, s: &BarState, plan: &BarPlan) -> Option<BarAction> {
    let (rect, _) = ui.allocate_exact_size(vec2(ui.available_width(), plan.height), Sense::hover());
    let painter = ui.painter();
    if s.edits > 0 {
        painter.rect_filled(
            rect,
            CornerRadius {
                nw: 0,
                ne: 0,
                sw: 7,
                se: 7,
            },
            t.acc_soft,
        );
    }
    painter.hline(rect.x_range(), rect.top() + 0.5, Stroke::new(1.0, t.line));
    let inner = rect.shrink2(vec2(PANEL_PAD, BAR_PAD));
    let line = Rect::from_min_size(inner.min, vec2(inner.width(), plan.line));
    // I pulsanti contro il bordo destro, a metà della riga, nell'ordine della
    // misura: Annulla, poi "Scrivi sulla scheda".
    let buttons = Rect::from_min_max(Pos2::new(line.right() - plan.buttons, line.top()), line.max);
    let mut right = ui.new_child(
        UiBuilder::new()
            .max_rect(buttons)
            .layout(Layout::left_to_right(Align::Center)),
    );
    let action = write_buttons(&mut right, t, s, true);
    let mut x = line.left();
    if s.edits > 0 {
        let mut left = ui.new_child(
            UiBuilder::new()
                .max_rect(line)
                .layout(Layout::left_to_right(Align::Center)),
        );
        let chip = widgets::chip(&mut left, t.acc, Icon::Upload, &s.edits.to_string());
        x = chip.rect.right() + LEAD_GAP;
    }
    ui.painter().galley(
        Pos2::new(x, line.center().y - plan.lead.size().y / 2.0),
        plan.lead.clone(),
        t.tx,
    );
    if let Some(reason) = &plan.reason {
        let top = line.bottom() + REASON_TOP;
        let left = inner.right() - reason.size().x;
        let first = reason.rows.first().map_or(reason.size().y, |r| r.height());
        let icon = if s.armed { Icon::Lock } else { Icon::Dash };
        widgets::paint_icon(
            ui.painter(),
            Rect::from_center_size(
                Pos2::new(left - REASON_GAP - REASON_ICON / 2.0, top + first / 2.0),
                Vec2::splat(REASON_ICON),
            ),
            icon,
            t.tx2,
        );
        ui.painter()
            .galley(Pos2::new(left, top), reason.clone(), t.tx2);
    }
    action
}
