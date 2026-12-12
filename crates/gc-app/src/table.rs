//! La tabella dei controlli: Controllo / Valore / Da dove arriva / Esito. Il testo
//! va a capo dentro la sua colonna e la riga cresce; nulla viene tagliato.

use std::sync::Arc;

use eframe::egui::{
    pos2, vec2, Galley, RichText, Sense, Stroke, TextStyle, TextWrapMode, Ui, WidgetText,
};

use gc_core::vehicle::SensorState;

use crate::theme::{Face, Tokens};
use crate::widgets::{self, Icon, StatusLook, PANEL_PAD};

/// Margine del testo tra due colonne.
const PAD_INNER: f32 = 12.0;
const ROW_MIN: f32 = 38.0;
/// Altezza della riga delle intestazioni, uguale in tutte le tabelle.
pub const HEAD_HEIGHT: f32 = 30.0;
/// Come si divide tra Controllo, Valore e Da dove arriva la larghezza che l'Esito lascia.
const SHARES: [f32; 3] = [0.30, 0.20, 0.50];
const MIN_VERDICT_COLUMN: f32 = 70.0;
const HEADS: [&str; 4] = ["Controllo", "Valore", "Da dove arriva", "Esito"];

/// Come finisce un controllo: icona, colore e parola vengono dallo stato.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Verdict {
    Ok,
    Warn(&'static str),
    Bad(&'static str),
    /// Un valore impostato e non ancora scritto sulla scheda (`*-set`).
    Set(&'static str),
    /// La salute di un sensore, con lo stesso aspetto che ha nella Panoramica.
    Health(SensorState),
}

impl Verdict {
    pub(crate) fn look(self, t: &Tokens) -> StatusLook {
        let (icon, color, word) = match self {
            Verdict::Ok => (Icon::Check, t.ok, "Ok"),
            Verdict::Warn(word) => (Icon::Half, t.warn, word),
            Verdict::Bad(word) => (Icon::Cross, t.bad, word),
            Verdict::Set(word) => (Icon::Upload, t.acc, word),
            Verdict::Health(state) => return widgets::sensor_look(t, state),
        };
        StatusLook { icon, color, word }
    }
}

/// Una riga della tabella.
#[derive(Debug, PartialEq)]
pub struct Row {
    pub check: &'static str,
    pub value: String,
    pub source: String,
    /// Il valore consigliato dal profilo, in magenta sotto "Da dove arriva".
    pub hint: Option<String>,
    pub verdict: Option<Verdict>,
}

impl Row {
    pub fn new(check: &'static str, value: String, source: String) -> Row {
        Row {
            check,
            value,
            source,
            hint: None,
            verdict: None,
        }
    }
}

/// L'intestazione di una colonna: maiuscolo, Barlow Semi Condensed 11 px, testo 3.
pub fn head_galley(ui: &Ui, t: &Tokens, text: &str) -> Arc<Galley> {
    galley(
        ui,
        widgets::spaced(&text.to_uppercase(), Face::Label, 11.0, 0.09, t.tx3),
        f32::INFINITY,
    )
}

/// Un testo già composto, con la spaziatura tra le lettere di `widgets::spaced`.
fn galley(ui: &Ui, text: RichText, wrap: f32) -> Arc<Galley> {
    WidgetText::from(text).into_galley(ui, Some(TextWrapMode::Wrap), wrap, TextStyle::Body)
}

/// Le larghezze comuni a tutte le tabelle di una pagina: quella dell'Esito segue
/// la pastiglia più larga di tutte, così le colonne stanno allineate da una tabella
/// all'altra.
#[derive(Debug, Clone, Copy)]
pub struct Columns {
    verdict: f32,
}

impl Columns {
    pub fn new<'a>(ui: &Ui, t: &Tokens, rows: impl Iterator<Item = &'a Row>) -> Columns {
        let widest = rows
            .filter_map(|r| r.verdict)
            .map(|v| widgets::chip_width(ui, v.look(t).word))
            .fold(0.0, f32::max);
        Columns {
            verdict: (widest + PAD_INNER + PANEL_PAD).max(MIN_VERDICT_COLUMN),
        }
    }

    fn widths(self, total: f32) -> [f32; 4] {
        let rest = total - self.verdict;
        [
            rest * SHARES[0],
            rest * SHARES[1],
            rest * SHARES[2],
            self.verdict,
        ]
    }
}

/// Dove comincia il testo di una colonna e quanto è largo prima di andare a capo.
fn cell(left: f32, widths: &[f32; 4], column: usize) -> (f32, f32) {
    let lead = if column == 0 { PANEL_PAD } else { PAD_INNER };
    let x = left + widths[..column].iter().sum::<f32>() + lead;
    (x, widths[column] - lead - PAD_INNER)
}

pub fn table(ui: &mut Ui, t: &Tokens, columns: Columns, rows: &[Row]) {
    let width = ui.available_width();
    let widths = columns.widths(width);
    let line = Stroke::new(1.0, t.line);
    let (rect, _) = ui.allocate_exact_size(vec2(width, HEAD_HEIGHT), Sense::hover());
    let painter = ui.painter_at(rect);
    for (c, head) in HEADS.iter().enumerate() {
        let (x, _) = cell(rect.left(), &widths, c);
        let text = head_galley(ui, t, head);
        painter.galley(pos2(x, rect.center().y - text.size().y / 2.0), text, t.tx3);
    }
    painter.hline(rect.x_range(), rect.bottom() - 0.5, line);
    for row in rows {
        let wrap = |c| cell(0.0, &widths, c).1;
        let check = galley(
            ui,
            widgets::spaced(row.check, Face::Body, 13.0, 0.0, t.tx),
            wrap(0),
        );
        let value = galley(
            ui,
            widgets::spaced(&row.value, Face::Num, 12.5, 0.0, t.tx),
            wrap(1),
        );
        let source = galley(
            ui,
            widgets::spaced(&row.source, Face::Body, 13.0, 0.0, t.tx2),
            wrap(2),
        );
        let hint = row.hint.as_ref().map(|h| {
            galley(
                ui,
                widgets::spaced(h, Face::Body, 12.5, 0.0, t.tgt),
                wrap(2),
            )
        });
        let source_h = source.size().y + hint.as_ref().map_or(0.0, |h| h.size().y + 2.0);
        let tallest = check.size().y.max(value.size().y).max(source_h);
        let (rect, _) =
            ui.allocate_exact_size(vec2(width, (tallest + 16.0).max(ROW_MIN)), Sense::hover());
        let painter = ui.painter_at(rect);
        let centered =
            |c: usize, h: f32| pos2(cell(rect.left(), &widths, c).0, rect.center().y - h / 2.0);
        painter.galley(centered(0, check.size().y), check.clone(), t.tx);
        painter.galley(centered(1, value.size().y), value.clone(), t.tx);
        let source_at = centered(2, source_h);
        painter.galley(source_at, source.clone(), t.tx2);
        if let Some(hint) = hint {
            painter.galley(
                pos2(source_at.x, source_at.y + source.size().y + 2.0),
                hint,
                t.tgt,
            );
        }
        if let Some(v) = row.verdict {
            let at = pos2(cell(rect.left(), &widths, 3).0, rect.center().y);
            let look = v.look(t);
            widgets::paint_chip(ui, &painter, at, look.color, look.icon, look.word);
        }
        painter.hline(rect.x_range(), rect.bottom() - 0.5, line);
    }
}
