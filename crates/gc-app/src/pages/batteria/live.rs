//! La colonna di supporto («Dal vivo») e le soglie con i loro consigli.

use eframe::egui::{Label, RichText, Ui};
use gc_core::calc::battery::{per_cell, threshold_advice};
use gc_core::config::plan;
use gc_core::profile::Recommended;

use super::tare::digits;
use super::{Inputs, Out, Show, PIECE, STALE_AFTER};
use crate::calib_ui::{action_button, chip_line, rule, text, ADVICE};
use crate::config_ui::ParamRow;
use crate::fmt::MISSING;
use crate::pages::PageCx;
use crate::theme::{Face, Tokens};
use crate::widgets::{self, Icon};

/// Il pulsante delle soglie.
const PROPOSE_RECOMMENDED: &str = "Proponi i consigliati";

/// Una riga del pannello dal vivo: nome, valore in cifre e la sua fonte.
fn live_row(ui: &mut Ui, t: &Tokens, label: &str, value: &str, source: &str) {
    ui.add(
        Label::new(
            RichText::new(label)
                .font(Face::Semibold.font(13.0))
                .color(t.tx),
        )
        .wrap(),
    );
    let mut job = eframe::egui::text::LayoutJob::default();
    job.wrap.max_width = ui.available_width();
    job.append(
        value,
        0.0,
        eframe::egui::TextFormat::simple(Face::Num.font(14.0), t.tx),
    );
    job.append(
        &format!(" · {source}"),
        0.0,
        eframe::egui::TextFormat::simple(Face::Body.font(12.0), t.tx2),
    );
    ui.add(Label::new(job).wrap());
}

/// «Dal vivo»: tensione, tensione per cella, corrente e mAh consumati, con la
/// fonte; «—» quando BATTERY_STATUS non parla da più di `STALE_AFTER`. Sotto,
/// il fatto del profilo sul sensore di corrente.
pub fn live_panel(ui: &mut Ui, cx: &PageCx, inp: &Inputs) {
    let t = cx.tokens;
    let battery = inp.battery();
    let cells = cx.profile.airframe.cells;
    widgets::titled_panel(
        ui,
        t,
        "Dal vivo",
        "la batteria letta dalla scheda",
        |_| {},
        |ui| {
            widgets::panel_body(ui, 14, |ui| {
                ui.spacing_mut().item_spacing.y = 6.0;
                if battery.is_none() {
                    chip_line(
                        ui,
                        t,
                        (Icon::Dash, t.off, MISSING),
                        &format!(
                            "Nessuna lettura recente: né BATTERY_STATUS né SYS_STATUS da più \
                             di {} s, o la scheda non è collegata",
                            STALE_AFTER.as_secs()
                        ),
                    );
                    rule(ui, t);
                }
                let volt = battery.map(|b| b.volt);
                let shown = |v: Option<f32>, unit: &str, decimals: i32| {
                    v.filter(|v| v.is_finite()).map_or_else(
                        || MISSING.to_string(),
                        |v| format!("{} {unit}", digits(v, decimals)),
                    )
                };
                live_row(
                    ui,
                    t,
                    "Tensione",
                    &shown(volt, "V", 2),
                    "BATTERY_STATUS (SYS_STATUS se tace)",
                );
                let cell = volt.and_then(|v| per_cell(v, cells));
                live_row(
                    ui,
                    t,
                    "Tensione per cella",
                    &shown(cell, "V", 2),
                    &format!("calcolata: tensione ÷ {cells} celle del profilo"),
                );
                live_row(
                    ui,
                    t,
                    "Corrente",
                    &shown(inp.current(), "A", 2),
                    "BATTERY_STATUS",
                );
                live_row(
                    ui,
                    t,
                    "Consumati",
                    &shown(battery.and_then(|b| b.consumed_mah), "mAh", 0),
                    "BATTERY_STATUS · solo il ramo della FC",
                );
                if let Some(note) = &cx.profile.board.current_note {
                    rule(ui, t);
                    text(ui, t, note, false);
                }
            });
        },
    );
}

/// I significati delle righe delle soglie.
const MEANINGS: [(&str, &str); 9] = [
    ("BATT_MONITOR", "Tipo di sensore della batteria"),
    ("BATT_CAPACITY", "Capacità della batteria"),
    ("BATT_ARM_VOLT", "Tensione minima per armare"),
    ("BATT_LOW_VOLT", "Soglia di batteria bassa"),
    ("BATT_CRT_VOLT", "Soglia di batteria critica"),
    ("BATT_FS_LOW_ACT", "Azione a batteria bassa"),
    ("BATT_FS_CRT_ACT", "Azione a batteria critica"),
    (
        "MOT_BAT_VOLT_MAX",
        "Tensione piena per la compensazione dei motori",
    ),
    (
        "MOT_BAT_VOLT_MIN",
        "Tensione vuota per la compensazione dei motori",
    ),
];

/// Le tensioni: accanto a ognuna si scrive il valore per cella.
fn is_voltage(name: &str) -> bool {
    name.ends_with("_VOLT") || name.contains("_VOLT_")
}

/// Il valore per cella di una tensione, o «spenta» se è 0 (le soglie a 0 sono
/// spente, la compensazione dei motori a 0 anche), o «—» se non c'è.
fn cell_text(v: Option<f32>, cells: u8) -> String {
    match v {
        Some(0.0) => "spenta".to_string(),
        Some(v) => per_cell(v, cells)
            .filter(|c| c.is_finite())
            .map_or_else(|| MISSING.to_string(), |c| format!("{} V", digits(c, 2))),
        None => MISSING.to_string(),
    }
}

/// Il significato di una riga, con il valore per cella accanto alle tensioni.
fn meaning(name: &str, base: &str, board: Option<f32>, rec: Option<f32>, cells: u8) -> String {
    if !is_voltage(name) {
        return base.to_string();
    }
    format!(
        "{base} · per cella: scheda {}, consigliato {}",
        cell_text(board, cells),
        cell_text(rec, cells)
    )
}

/// «Soglie»: le righe dei consigliati del pezzo, i consigli di
/// `threshold_advice`, il fatto sui mAh e «Proponi i consigliati».
pub(super) fn thresholds(
    ui: &mut Ui,
    cx: &mut PageCx,
    inp: &Inputs,
    show: &mut dyn Show,
    out: &mut Out,
) {
    let t = cx.tokens;
    let cells = cx.profile.airframe.cells;
    let spec = cx.profile.pieces.iter().find(|p| p.id == PIECE);
    let recs: Vec<(&str, &str, Option<&Recommended>)> = MEANINGS
        .iter()
        .filter(|(name, _)| spec.is_some_and(|s| s.params.iter().any(|p| p == name)))
        .map(|&(name, base)| (name, base, cx.profile.recommended_for(name)))
        .collect();
    let labels: Vec<String> = recs
        .iter()
        .map(|&(name, base, rec)| {
            meaning(
                name,
                base,
                inp.param(name).ok(),
                rec.map(|r| r.value),
                cells,
            )
        })
        .collect();
    let rows: Vec<ParamRow> = recs
        .iter()
        .zip(&labels)
        .map(|(&(name, _, rec), label)| ParamRow {
            name,
            label,
            recommended: rec,
            tag: None,
        })
        .collect();
    let wanted: Vec<(String, f32)> = recs
        .iter()
        .filter_map(|&(name, _, rec)| rec.map(|r| (name.to_string(), r.value)))
        .collect();
    let changes = plan(&wanted, inp.params).changes.len();
    let advice = threshold_advice(inp.params, cells);
    let read = inp.params.all_read();
    widgets::titled_panel(
        ui,
        t,
        "Soglie",
        "i consigliati del profilo, con la tensione per cella",
        |_| {},
        |ui| {
            show.rows(ui, cx, &rows);
            widgets::panel_body(ui, 16, |ui| {
                ui.spacing_mut().item_spacing.y = 10.0;
                rule(ui, t);
                if !read {
                    chip_line(
                        ui,
                        t,
                        (Icon::Dash, t.off, MISSING),
                        "Parametri non ancora scaricati: nessun consiglio",
                    );
                } else if advice.is_empty() {
                    chip_line(
                        ui,
                        t,
                        (Icon::Check, t.ok, "Ok"),
                        "Le soglie accese sono in ordine",
                    );
                }
                for a in &advice {
                    chip_line(ui, t, (Icon::Alert, t.warn, ADVICE), a);
                }
                text(
                    ui,
                    t,
                    "Nessuna soglia sui mAh consumati: il sensore di corrente non vede il \
                     ramo degli ESC, quindi il consumo dei motori non è misurato \
                     (rapporto del 01/12).",
                    false,
                );
                let block = if !inp.connected || !read {
                    Some("Parametri non ancora scaricati")
                } else if changes == 0 {
                    Some("Niente da cambiare")
                } else {
                    None
                };
                if action_button(ui, t, PROPOSE_RECOMMENDED, Some(Icon::Params), true, block) {
                    out.propose = Some(wanted.clone());
                }
            });
        },
    );
}
