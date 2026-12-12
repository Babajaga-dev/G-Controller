//! Le sotto-azioni di un passo della prova al banco: la figura con le parole accanto e
//! l'elenco «Fatto / Adesso / Da fare» (icona e parola, mai solo il colore) con le misure
//! vere accanto a ogni riga. Le righe vengono tutte da `StepJudge::sub_steps`: la pagina non
//! decide niente, disegna.

use eframe::egui::{self, vec2, Color32, Label, Layout, RichText, Ui};
use gc_core::pilot::bench::{BenchSetup, BenchStep, SubKey, SubState, SubStep};
use gc_core::pilot::PadStyle;

use crate::fmt::MISSING;

use super::cue::Cue;
use super::figure;
use crate::theme::{Face, Tokens};
use crate::widgets::{self, Icon};

/// Le parole delle pastiglie.
pub const DONE: &str = "Fatto";
pub const DONE_SO_FAR: &str = "Fatto finora";
pub const NOW: &str = "Adesso";
pub const TODO: &str = "Da fare";
pub const WRONG: &str = "Sbagliata";
/// Il titolo dell'elenco.
pub const TITLE: &str = "Azioni del passo";
/// La nota di una riga che nessun dato prova.
pub const NO_DATA: &str = "non misurabile, nessun dato la prova";

/// L'aspetto della pastiglia di una riga.
pub fn look(t: &Tokens, state: &SubState, so_far: bool) -> (Icon, Color32, &'static str) {
    match state {
        SubState::Done if so_far => (Icon::Check, t.ok, DONE_SO_FAR),
        SubState::Done => (Icon::Check, t.ok, DONE),
        SubState::Now => (Icon::Half, t.acc, NOW),
        SubState::Todo => (Icon::Dash, t.tx3, TODO),
        SubState::Wrong(_) => (Icon::Cross, t.bad, WRONG),
    }
}

/// La larghezza della colonna delle pastiglie: la parola più larga.
pub fn column(ui: &Ui) -> f32 {
    [DONE, DONE_SO_FAR, NOW, TODO, WRONG]
        .into_iter()
        .map(|w| widgets::chip_width(ui, w))
        .fold(0.0, f32::max)
}

/// Le misure e, se la riga è sbagliata, il perché, in una riga di testo.
pub fn detail(r: &SubStep) -> String {
    let mut parts: Vec<String> = Vec::new();
    if let SubState::Wrong(why) = &r.state {
        parts.push(why.clone());
    }
    if r.key != SubKey::Ready {
        parts.extend(r.facts.iter().map(|f| f.words()));
    }
    parts.join(" · ")
}

/// L'elenco delle righe del passo `step`.
pub fn list(ui: &mut Ui, t: &Tokens, step: BenchStep, setup: &BenchSetup, rows: &[SubStep]) {
    let column = column(ui);
    ui.add(Label::new(widgets::caps_label(t, TITLE)));
    for r in rows {
        let label = r.key.label(step, setup);
        let now = r.state == SubState::Now;
        let fill = if now {
            t.acc_soft
        } else {
            Color32::TRANSPARENT
        };
        egui::Frame::new()
            .fill(fill)
            .corner_radius(6)
            .inner_margin(egui::Margin::symmetric(12, 4))
            .show(ui, |ui| {
                ui.set_width(ui.available_width());
                super::chip_row(
                    ui,
                    t,
                    column,
                    look(t, &r.state, r.so_far),
                    &label,
                    &detail(r),
                );
            });
    }
}

/// Le note sotto l'elenco: quello che il giudice non pretende o non può osservare, come testo
/// con la misura vera (o «—»), mai una spunta.
pub fn notes(ui: &mut Ui, t: &Tokens, step: BenchStep, setup: &BenchSetup, notes: &[SubStep]) {
    for n in notes {
        let label = n.key.label(step, setup);
        let value = match (n.key, n.facts.is_empty()) {
            (SubKey::GcsHeartbeat, _) => NO_DATA.to_owned(),
            (_, true) => MISSING.to_owned(),
            (_, false) => detail(n),
        };
        ui.add(
            Label::new(
                RichText::new(format!("{label}: {value}"))
                    .font(Face::Body.font(12.5))
                    .color(t.tx2),
            )
            .wrap(),
        );
    }
}

/// La nota di un joypad che dal nome è Nintendo ma che SDL non riconosce come tale: i nomi
/// dei pulsanti restano in stile Xbox, e si dice che A e B, X e Y sono scambiati. Un joypad
/// che SDL riconosce (Switch Pro, Joy-Con) ha già le scritte Nintendo e nessuna nota.
pub fn style_note(pad_name: &str, style: PadStyle) -> Option<&'static str> {
    let n = pad_name.to_lowercase();
    let named = ["nintendo", "switch", "pro controller", "joy-con", "joycon"]
        .iter()
        .any(|k| n.contains(k));
    (named && style != PadStyle::Nintendo).then_some(NINTENDO_NOTE)
}

/// La nota dei joypad Nintendo.
pub const NINTENDO_NOTE: &str = "Nomi dei pulsanti in stile Xbox: su un joypad Nintendo A e B, X e Y sono scambiati (SDL: sud B, est A, ovest Y, nord X)";

/// La figura con le parole accanto (o sotto, dove non c'è posto): quale levetta, il verbo,
/// le misure vere.
pub fn figure_block(ui: &mut Ui, t: &Tokens, cue: &Cue) {
    let side_by_side = ui.available_width() >= figure::WIDTH + 220.0;
    if side_by_side {
        ui.horizontal_top(|ui| {
            ui.spacing_mut().item_spacing.x = 16.0;
            figure::draw(ui, t, cue);
            // Nella riga l'ultimo spazio fra i pezzi non è ancora tolto dalla larghezza.
            let rest = ui.available_width() - ui.spacing().item_spacing.x;
            ui.allocate_ui_with_layout(vec2(rest, 0.0), Layout::top_down(egui::Align::Min), |ui| {
                ui.set_width(rest);
                words(ui, t, cue);
            });
        });
    } else {
        figure::draw(ui, t, cue);
        words(ui, t, cue);
    }
}

/// Le scritte della figura.
fn words(ui: &mut Ui, t: &Tokens, cue: &Cue) {
    ui.spacing_mut().item_spacing.y = 4.0;
    let (icon, color, word) = look(t, &cue.state, false);
    widgets::chip(ui, color, icon, word);
    if !cue.which.is_empty() {
        ui.add(
            Label::new(
                RichText::new(&cue.which)
                    .font(Face::Body.font(12.5))
                    .color(t.tx2),
            )
            .wrap(),
        );
    }
    let head = if matches!(cue.state, SubState::Wrong(_)) {
        t.bad
    } else {
        t.tx
    };
    ui.add(
        Label::new(
            RichText::new(&cue.headline)
                .font(Face::Semibold.font(17.0))
                .color(head),
        )
        .wrap(),
    );
    for m in &cue.measures {
        ui.add(Label::new(RichText::new(m).font(Face::Body.font(12.5)).color(t.tx)).wrap());
    }
}
