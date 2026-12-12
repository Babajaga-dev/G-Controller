//! La prova dal vivo del verso (decisione 7 del piano della Configurazione): si
//! alza il muso del drone e si guarda l'assetto vero della scheda (ATTITUDE) e il
//! drone di `drone.rs` che lo segue. L'esito, «il disegno si muove come il drone»,
//! è un'osservazione dell'operatore e non entra nel giudizio del pezzo.

use eframe::egui::{vec2, Align2, Checkbox, CornerRadius, RichText, Sense, Stroke, StrokeKind, Ui};
use gc_core::vehicle::Attitude;

use crate::calib_ui::{self, TagKind};
use crate::drone::{draw_drone, fit_camera, label_sizes, Att, DroneStyle};
use crate::fmt::{num, MISSING};
use crate::theme::{Face, Tokens};
use crate::widgets;

use super::{note, text};

/// L'altezza del riquadro del drone.
const BOX_HEIGHT: f32 = 230.0;
/// Quanto va alzato il muso, in gradi.
const NOSE_UP_DEG: u32 = 20;
/// L'etichetta della casella dell'operatore.
pub(super) const OBSERVED: &str = "Il disegno si muove come il drone";
/// Perché la casella è spenta con un verso scritto e non ancora in uso.
pub(super) const PENDING_NOTE: &str =
    "La casella è spenta: il nuovo verso vale dopo il riavvio, la prova si fa dopo.";
/// Quello che il riquadro dice senza un assetto fresco: mai un disegno inventato.
const NO_ATTITUDE: &str = "Nessun assetto dalla scheda";

/// Un angolo di ATTITUDE in gradi con una cifra, o «—» senza assetto.
pub(super) fn degrees_text(radians: Option<f32>) -> String {
    match radians {
        Some(r) => format!("{}°", num(Some(f64::from(r.to_degrees())), 1)),
        None => MISSING.to_string(),
    }
}

/// Quello che la prova mostra in un giro.
pub(super) struct Live {
    /// L'assetto fresco (`None` senza collegamento o se è scaduto).
    pub attitude: Option<Attitude>,
    /// L'operatore ha già detto che il disegno si muove come il drone, per il
    /// verso letto adesso.
    pub observed: bool,
    /// La casella si può usare: assetto fresco, verso letto e già in uso sulla
    /// scheda (`pending` falso).
    pub can_observe: bool,
    /// Il verso scelto è scritto ma vale dopo il riavvio: l'assetto è ancora quello
    /// del verso di prima.
    pub pending: bool,
}

/// Il pannello della prova. Dà il nuovo valore della casella quando cambia.
pub(super) fn panel(ui: &mut Ui, t: &Tokens, live: &Live) -> Option<bool> {
    let mut toggled = None;
    widgets::titled_panel(
        ui,
        t,
        "Prova dal vivo",
        "assetto dalla scheda",
        |_| {},
        |ui| {
            widgets::panel_body(ui, 16, |ui| {
                ui.spacing_mut().item_spacing.y = 10.0;
                text(
                    ui,
                    t,
                    &format!(
                        "Alza il muso del drone di circa {NOSE_UP_DEG}° e tienilo fermo: il \
                         beccheggio deve diventare positivo (muso in su) e il disegno deve \
                         alzare il muso come il drone. Se si muove il rollio al suo posto, o \
                         il beccheggio va dalla parte opposta, il verso scelto non è quello \
                         giusto."
                    ),
                );
                readouts(ui, t, live.attitude);
                drone_box(ui, t, live.attitude);
                let mut observed = live.observed;
                ui.horizontal_wrapped(|ui| {
                    ui.spacing_mut().item_spacing.x = 10.0;
                    let changed = ui
                        .add_enabled(live.can_observe, Checkbox::new(&mut observed, OBSERVED))
                        .changed();
                    if changed {
                        toggled = Some(observed);
                    }
                    calib_ui::procedure_tag(ui, t, TagKind::Operator);
                });
                if live.pending {
                    note(ui, t, PENDING_NOTE);
                } else if !live.can_observe {
                    note(
                        ui,
                        t,
                        "La casella si usa con l'assetto della scheda e il verso letto.",
                    );
                }
            });
        },
    );
    toggled
}

/// Beccheggio e rollio, uno sotto l'altro, con l'etichetta in maiuscolo.
fn readouts(ui: &mut Ui, t: &Tokens, attitude: Option<Attitude>) {
    let widest = ui
        .painter()
        .layout_no_wrap("-188,8°".to_string(), Face::Num.font(17.0), t.tx)
        .size()
        .x;
    ui.horizontal_wrapped(|ui| {
        ui.spacing_mut().item_spacing.x = 18.0;
        for (label, value) in [
            ("Beccheggio", attitude.map(|a| a.pitch)),
            ("Rollio", attitude.map(|a| a.roll)),
        ] {
            ui.vertical(|ui| {
                ui.set_min_width(widest);
                ui.spacing_mut().item_spacing.y = 0.0;
                ui.label(widgets::caps_label(t, label));
                ui.label(
                    RichText::new(degrees_text(value))
                        .font(Face::Num.font(17.0))
                        .color(t.tx),
                );
            });
        }
    });
}

/// Il drone con l'assetto vero, o «Nessun assetto dalla scheda».
fn drone_box(ui: &mut Ui, t: &Tokens, attitude: Option<Attitude>) {
    let (rect, _) = ui.allocate_exact_size(vec2(ui.available_width(), BOX_HEIGHT), Sense::hover());
    let painter = ui.painter().with_clip_rect(rect);
    painter.rect_filled(rect, CornerRadius::same(6), t.inset);
    painter.rect_stroke(
        rect,
        CornerRadius::same(6),
        Stroke::new(1.0, t.line),
        StrokeKind::Inside,
    );
    match attitude {
        Some(a) => {
            let cam = fit_camera(rect, &label_sizes(&painter));
            draw_drone(
                &painter,
                Att::from_roll_pitch(a.roll, a.pitch),
                &cam,
                DroneStyle::live(t),
            );
        }
        None => {
            painter.text(
                rect.center(),
                Align2::CENTER_CENTER,
                NO_ATTITUDE,
                Face::Body.font(13.0),
                t.tx3,
            );
        }
    }
}
