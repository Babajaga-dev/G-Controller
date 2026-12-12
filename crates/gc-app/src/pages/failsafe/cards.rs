//! Le schede degli eventi della pagina «Failsafe»: una per evento, nell'ordine
//! di `gc_core::failsafe::Trigger`. Ogni frase su che cosa fa il drone viene da
//! `gc_core::failsafe` (`Line`, `options_text`, `fence_types_text`): qui si
//! mostra, non si scrive.

use eframe::egui::text::LayoutJob;
use eframe::egui::{self, Label, TextFormat, Ui};
use gc_core::config::{hold_text, Hold};
use gc_core::failsafe::{
    action_param, fence_types_text, fence_types_unknown, not_a_mask, options_text, options_unknown,
    Line, Trigger,
};
use gc_core::params::meta::MetaDb;
use gc_core::profile::{Profile, Recommended};

use super::Snapshot;
use crate::calib_ui::{action_button, chip_line, rule, ADVICE};
use crate::config_ui::{rows_view, ParamRow};
use crate::theme::{Face, Tokens};
use crate::widgets::{self, Icon};

/// La nota del recinto: è solo un consiglio, fuori dal giudizio del pezzo.
pub const FENCE_NOTE: &str = "Il recinto è solo un consiglio e non entra nel giudizio del pezzo. \
                              Oggi il GPS della scheda non è affidabile (problema hardware noto, \
                              HW-13): con un recinto a cerchio o a poligono acceso la scheda \
                              chiede la posizione per armare.";

/// L'id del pezzo del joypad: la prova al banco del failsafe radio è lì.
pub const JOYPAD: &str = "joypad";

/// Un parametro di una scheda: il nome e che cos'è, in italiano.
pub struct Row {
    pub name: &'static str,
    pub label: &'static str,
}

/// I parametri che una scheda mostra.
pub fn rows(t: Trigger) -> &'static [Row] {
    match t {
        Trigger::Radio => &[
            Row {
                name: "FS_THR_ENABLE",
                label: "azione se si perde il joypad",
            },
            Row {
                name: "RC_FS_TIMEOUT",
                label: "tempo senza comandi dal joypad",
            },
            Row {
                name: "FS_THR_VALUE",
                label: "gas sotto il quale scatta",
            },
        ],
        Trigger::BatteryLow => &[
            Row {
                name: "BATT_MONITOR",
                label: "sensore della batteria",
            },
            Row {
                name: "BATT_FS_LOW_ACT",
                label: "azione a batteria bassa",
            },
            Row {
                name: "BATT_LOW_VOLT",
                label: "tensione di batteria bassa",
            },
            Row {
                name: "BATT_LOW_TIMER",
                label: "tempo sotto la tensione",
            },
        ],
        Trigger::BatteryCritical => &[
            Row {
                name: "BATT_FS_CRT_ACT",
                label: "azione a batteria critica",
            },
            Row {
                name: "BATT_CRT_VOLT",
                label: "tensione di batteria critica",
            },
            Row {
                name: "BATT_LOW_TIMER",
                label: "tempo sotto la tensione",
            },
        ],
        Trigger::Gcs => &[
            Row {
                name: "FS_GCS_ENABLE",
                label: "azione se si perde G-Controller",
            },
            Row {
                name: "FS_GCS_TIMEOUT",
                label: "tempo senza G-Controller",
            },
            Row {
                name: "FS_OPTIONS",
                label: "opzioni dei failsafe (maschera di bit)",
            },
        ],
        Trigger::Ekf => &[
            Row {
                name: "FS_EKF_ACTION",
                label: "azione se la stima della posizione si perde",
            },
            Row {
                name: "FS_EKF_THRESH",
                label: "soglia di varianza della stima",
            },
        ],
        Trigger::Fence => &[
            Row {
                name: "FENCE_ENABLE",
                label: "recinto acceso",
            },
            Row {
                name: "FENCE_AUTOENABLE",
                label: "accensione automatica del recinto",
            },
            Row {
                name: "FENCE_TYPE",
                label: "tipi di recinto (maschera di bit)",
            },
            Row {
                name: "FENCE_ACTION",
                label: "azione fuori dal recinto",
            },
            Row {
                name: "FENCE_ALT_MAX",
                label: "quota massima",
            },
            Row {
                name: "FENCE_RADIUS",
                label: "raggio attorno al punto di decollo",
            },
        ],
        Trigger::Crash => &[Row {
            name: "FS_CRASH_CHECK",
            label: "controllo d'urto",
        }],
    }
}

/// Tutti i nomi che le schede mostrano.
pub fn names() -> Vec<&'static str> {
    let mut out: Vec<&'static str> = Vec::new();
    for t in ALL {
        for r in rows(t) {
            if !out.contains(&r.name) {
                out.push(r.name);
            }
        }
    }
    out
}

pub const ALL: [Trigger; 7] = [
    Trigger::Radio,
    Trigger::BatteryLow,
    Trigger::BatteryCritical,
    Trigger::Gcs,
    Trigger::Ekf,
    Trigger::Fence,
    Trigger::Crash,
];

/// Il consigliato che questa pagina propone per `name`: quelli del pezzo
/// «Failsafe» e i `FENCE_*`. Le soglie della batteria e il gas del failsafe
/// radio (`FS_THR_VALUE`) non sono del pezzo: qui si leggono senza consigliato.
/// Le azioni della batteria, `FS_GCS_*`, `FS_OPTIONS` e `RC_FS_TIMEOUT` sono
/// anche delle pagine Batteria e Joypad: il consigliato è lo stesso del profilo
/// e la proposta può ripetersi, ma il giudizio è uno solo, quello di `checks`.
pub fn recommended<'a>(profile: &'a Profile, name: &str) -> Option<&'a Recommended> {
    let own = name.starts_with("FENCE_")
        || profile
            .pieces
            .iter()
            .any(|p| p.id == "failsafe" && p.params.iter().any(|n| n == name));
    own.then(|| profile.recommended.iter().find(|r| r.param == name))
        .flatten()
}

/// I valori consigliati di una scheda, per la proposta.
pub fn wanted(profile: &Profile, t: Trigger) -> Vec<(String, f32)> {
    rows(t)
        .iter()
        .filter_map(|r| recommended(profile, r.name))
        .map(|r| (r.param.clone(), r.value))
        .collect()
}

/// Quello che serve a disegnare le schede.
pub struct Cards<'a> {
    pub t: &'a Tokens,
    pub meta: &'a MetaDb,
    pub profile: &'a Profile,
    pub snap: &'a Snapshot,
}

fn job(width: f32) -> LayoutJob {
    let mut j = LayoutJob::default();
    j.wrap.max_width = width;
    j
}

/// «Se» o «Allora» in grassetto e, dopo, il testo, che va a capo.
fn lead_line(ui: &mut Ui, t: &Tokens, lead: &str, text: &str) {
    let mut j = job(ui.available_width());
    j.append(
        lead,
        0.0,
        TextFormat::simple(Face::Semibold.font(13.0), t.tx2),
    );
    j.append(text, 8.0, TextFormat::simple(Face::Body.font(13.0), t.tx));
    ui.add(Label::new(j).wrap());
}

fn note(ui: &mut Ui, t: &Tokens, s: &str) {
    ui.add(
        Label::new(
            egui::RichText::new(s)
                .font(Face::Body.font(12.5))
                .color(t.tx2),
        )
        .wrap(),
    );
}

fn body(ui: &mut Ui, t: &Tokens, s: &str) {
    ui.add(
        Label::new(
            egui::RichText::new(s)
                .font(Face::Body.font(13.0))
                .color(t.tx),
        )
        .wrap(),
    );
}

/// Un valore che non ha un testo italiano: il numero e, se i metadati lo
/// nominano, il loro nome, detto per quello che è.
pub fn unrecognized(value: f32, firmware_name: Option<&str>) -> String {
    let base = format!("valore {} (non riconosciuto)", gc_core::text::it_num(value));
    match firmware_name {
        Some(n) => format!("{base}, «{n}»: nome del firmware, senza traduzione"),
        None => base,
    }
}

/// Il nome che i metadati danno a `value` di `param`.
pub(super) fn firmware_name<'a>(meta: &'a MetaDb, param: &str, value: f32) -> Option<&'a str> {
    meta.get(param)?
        .values
        .iter()
        .find(|(v, _)| *v == f64::from(value))
        .map(|(_, n)| n.as_str())
}

/// «Allora»: l'azione di `gc_core::failsafe`, o perché non c'è.
pub fn then_text(meta: &MetaDb, line: &Line) -> String {
    match (&line.then, line.action) {
        (Some(text), _) => text.clone(),
        (None, Ok(v)) => {
            let param = action_param(line.trigger);
            unrecognized(v, firmware_name(meta, param, v))
        }
        (None, Err(h)) => format!("— ({})", hold_text(h)),
    }
}

/// La pastiglia di «scatta davvero»: icona e parola, mai il solo colore.
pub fn active_look(t: &Tokens, active: Option<bool>) -> (Icon, egui::Color32, &'static str) {
    match active {
        Some(true) => (Icon::Check, t.ok, "Attivo"),
        Some(false) => (Icon::Cross, t.off, "Non attivo"),
        None => (Icon::Dash, t.off, "Non si sa"),
    }
}

/// Le righe dei bit accesi di una maschera: le parole di `gc_core::failsafe`, i
/// bit senza testo detti «non riconosciuti», e per un valore non noto il motivo.
pub fn mask_lines(
    value: &Result<f32, Hold>,
    texts: fn(f32) -> Vec<&'static str>,
    unknown: fn(f32) -> Vec<u8>,
) -> Vec<String> {
    let v = match value {
        Ok(v) => *v,
        Err(h) => return vec![format!("— ({})", hold_text(*h))],
    };
    if let Some(why) = not_a_mask(v) {
        return vec![format!("— ({why})")];
    }
    let mut out: Vec<String> = texts(v).into_iter().map(str::to_string).collect();
    out.extend(
        unknown(v)
            .into_iter()
            .map(|b| format!("bit {b} (non riconosciuto)")),
    );
    if out.is_empty() {
        out.push("nessun bit acceso".to_string());
    }
    out
}

fn bit_list(ui: &mut Ui, t: &Tokens, title: &str, lines: &[String]) {
    note(ui, t, title);
    ui.vertical(|ui| {
        ui.spacing_mut().item_spacing.y = 3.0;
        for l in lines {
            body(ui, t, &format!("· {l}"));
        }
    });
}

impl Cards<'_> {
    /// Le sette schede; `true` se si preme il rimando alla pagina del joypad.
    pub fn show(&self, ui: &mut Ui) -> bool {
        let mut goto = false;
        for line in &self.snap.lines {
            if self.card(ui, line) {
                goto = true;
            }
        }
        goto
    }

    fn card(&self, ui: &mut Ui, line: &Line) -> bool {
        let t = self.t;
        let look = active_look(t, line.active);
        let mut goto = false;
        widgets::titled_panel(
            ui,
            t,
            line.trigger.title(),
            "",
            |ui| {
                widgets::chip(ui, look.1, look.0, look.2);
            },
            |ui| {
                widgets::panel_body(ui, 0, |ui| {
                    ui.spacing_mut().item_spacing.y = 8.0;
                    lead_line(ui, t, "Se", &line.when);
                    lead_line(ui, t, "Allora", &then_text(self.meta, line));
                    goto = self.extra(ui, line.trigger);
                    ui.add_space(4.0);
                });
                rule(ui, t);
                let rows: Vec<ParamRow> = rows(line.trigger)
                    .iter()
                    .map(|r| ParamRow {
                        name: r.name,
                        label: r.label,
                        recommended: recommended(self.profile, r.name),
                        tag: None,
                    })
                    .collect();
                rows_view(ui, t, self.meta, &self.snap.params, &self.snap.due, &rows);
            },
        );
        goto
    }

    /// Quello che una scheda aggiunge sotto le due frasi.
    fn extra(&self, ui: &mut Ui, trigger: Trigger) -> bool {
        let t = self.t;
        let mut goto = false;
        match trigger {
            Trigger::Radio => {
                let title = self
                    .profile
                    .pieces
                    .iter()
                    .find(|p| p.id == JOYPAD)
                    .map_or(JOYPAD, |p| p.title.as_str());
                note(
                    ui,
                    t,
                    &format!("La prova al banco di questo failsafe sta nella pagina «{title}»."),
                );
                goto = action_button(ui, t, &format!("Apri «{title}»"), None, false, None);
            }
            Trigger::Gcs => {
                let lines = mask_lines(&self.snap.options, options_text, options_unknown);
                bit_list(ui, t, "Opzioni accese (FS_OPTIONS):", &lines);
            }
            Trigger::Fence => {
                let lines =
                    mask_lines(&self.snap.fence_type, fence_types_text, fence_types_unknown);
                bit_list(ui, t, "Tipi di recinto accesi (FENCE_TYPE):", &lines);
                chip_line(ui, t, (Icon::Alert, t.warn, ADVICE), FENCE_NOTE);
            }
            _ => {}
        }
        goto
    }
}
