//! I pezzi comuni delle schede della pagina del joypad: le schede, le colonne, la riga
//! di un controllo e la data di oggi.

use eframe::egui::{self, vec2, Label, RichText, Sense, Ui};
use gc_core::pilot::preflight::{CheckItem, CheckState};

use crate::theme::{Face, Tokens};
use crate::widgets::{self, Icon, CHIP_HEIGHT};

/// Le schede della pagina, nell'ordine del selettore. Ogni task del piano che ne fa
/// una la aggiunge qui.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Tab {
    Flight,
    Sticks,
    Curves,
    Buttons,
    Board,
    Bench,
    Sleep,
}

impl Tab {
    pub const ALL: [Tab; 7] = [
        Tab::Flight,
        Tab::Sticks,
        Tab::Curves,
        Tab::Buttons,
        Tab::Board,
        Tab::Bench,
        Tab::Sleep,
    ];

    /// Il nome nel selettore.
    pub fn label(self) -> &'static str {
        match self {
            Tab::Flight => "Volo",
            Tab::Sticks => "Levette",
            Tab::Curves => "Curve",
            Tab::Buttons => "Pulsanti",
            Tab::Board => "Scheda",
            Tab::Bench => "Prova al banco",
            Tab::Sleep => "Prova del sonno",
        }
    }
}

/// Da questa larghezza dell'area di lavoro la scheda «Volo» sta in due colonne.
pub const TWO_COLUMNS_FROM: f32 = 940.0;
/// La larghezza della colonna di supporto, a destra.
pub const SIDE: f32 = 380.0;

/// Come si dispone una scheda: in due colonne (principale e supporto, larga `side`) o
/// in una.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Columns {
    pub two: bool,
    pub side: f32,
}

/// Le colonne per un'area di lavoro larga `width`.
pub fn columns(width: f32) -> Columns {
    Columns {
        two: width >= TWO_COLUMNS_FROM,
        side: SIDE,
    }
}

/// La data di oggi, `AAAA-MM-GG`, sull'ora locale: per le conferme dell'utente.
pub fn today() -> String {
    chrono::Local::now().format("%Y-%m-%d").to_string()
}

/// Da dove viene un dato, in caption testo 3.
pub fn source_line(ui: &mut Ui, t: &Tokens, text: &str) {
    ui.add(
        Label::new(
            RichText::new(format!("Fonte: {text}"))
                .font(Face::Body.font(12.0))
                .color(t.tx3),
        )
        .wrap(),
    );
}

/// L'icona, il colore e la parola dell'esito di un controllo: mai il solo colore.
pub fn check_look(t: &Tokens, s: CheckState) -> (Icon, egui::Color32, &'static str) {
    match s {
        CheckState::Ok => (Icon::Check, t.ok, "Ok"),
        CheckState::Fail => (Icon::Cross, t.bad, "Da sistemare"),
        CheckState::Warn => (Icon::Alert, t.warn, "Attenzione"),
        CheckState::Info => (Icon::Dash, t.tx2, "Info"),
    }
}

/// La larghezza della colonna delle pastiglie: la parola più larga.
pub fn chip_column(ui: &Ui, t: &Tokens) -> f32 {
    [
        CheckState::Ok,
        CheckState::Fail,
        CheckState::Warn,
        CheckState::Info,
    ]
    .into_iter()
    .map(|s| widgets::chip_width(ui, check_look(t, s).2))
    .fold(0.0, f32::max)
}

/// Una voce dei controlli: la pastiglia con icona e parola in una colonna fissa, poi il
/// nome, il dettaglio e la fonte, che vanno a capo.
pub fn check_row(ui: &mut Ui, t: &Tokens, c: &CheckItem) {
    let (icon, color, word) = check_look(t, c.state);
    let column = chip_column(ui, t);
    ui.horizontal_top(|ui| {
        ui.spacing_mut().item_spacing.x = 10.0;
        let (rect, _) = ui.allocate_exact_size(vec2(column, CHIP_HEIGHT), Sense::hover());
        let painter = ui.painter().clone();
        widgets::paint_chip(ui, &painter, rect.left_center(), color, icon, word);
        ui.vertical(|ui| {
            ui.set_width(ui.available_width());
            ui.spacing_mut().item_spacing.y = 2.0;
            ui.add(
                Label::new(
                    RichText::new(c.label)
                        .font(Face::Semibold.font(13.0))
                        .color(t.tx),
                )
                .wrap(),
            );
            ui.add(
                Label::new(
                    RichText::new(&c.detail)
                        .font(Face::Body.font(12.5))
                        .color(t.tx2),
                )
                .wrap(),
            );
            source_line(ui, t, c.source);
        });
    });
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::theme::{self, ThemeKind};
    use crate::widgets::PANEL_PAD;

    #[test]
    fn tab_labels_fit_at_minimum_width() {
        let ctx = egui::Context::default();
        theme::install_fonts(&ctx);
        theme::apply(&ctx, ThemeKind::Dark);
        // L'area di lavoro della finestra minima: 1000 meno il binario (232) e i
        // margini della pagina (2 × 22).
        let room = 1000.0 - crate::app::RAIL_WIDTH - 44.0 - 2.0 * PANEL_PAD;
        let mut widest = 0.0f32;
        let mut out = ctx.run_ui(Default::default(), |ui| {
            let options: Vec<(Option<Icon>, &str)> =
                Tab::ALL.iter().map(|t| (None, t.label())).collect();
            for selected in 0..options.len() {
                widest = widest.max(widgets::segmented_width(ui, &options, selected, true));
            }
        });
        out.textures_delta.clear();
        assert!(widest > 0.0);
        assert!(widest <= room, "{widest} > {room}");
    }

    #[test]
    fn columns_split() {
        assert!(!columns(939.0).two);
        let two = columns(940.0);
        assert!(two.two);
        assert_eq!(two.side, 380.0);
    }

    #[test]
    fn today_is_iso() {
        let d = today();
        assert_eq!(d.len(), 10, "{d}");
        for (i, c) in d.chars().enumerate() {
            match i {
                4 | 7 => assert_eq!(c, '-', "{d}"),
                _ => assert!(c.is_ascii_digit(), "{d}"),
            }
        }
    }
}
