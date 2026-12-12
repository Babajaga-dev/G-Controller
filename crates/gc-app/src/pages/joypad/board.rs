//! La scheda «Scheda» della pagina del joypad: il cancello dei parametri come lo
//! pubblica il runtime (`PilotStatus::gate`, con «Identità della scheda confermata»), le
//! proposte dei parametri del pezzo «Joypad e modi di volo» e le note.
//!
//! Le proposte non scrivono niente: «Porta N modifiche nei Parametri» le passa alla pagina
//! Parametri come modifiche non scritte (`Handoff::Edits`, decisione 7 del piano), che le
//! scrive solo con «Scrivi sulla scheda» e la rilettura. Il pulsante è spento con lo
//! stesso motivo di «Scrivi sulla scheda» quando la scheda non si può scrivere
//! (`parametri::Link::block`: scollegata, armata, identità non confermata, parametri non
//! scaricati).

use std::collections::HashMap;

use eframe::egui::{self, vec2, Label, Layout, RichText, Sense, Ui};
use gc_core::checks::{Doubt, ParamLookup};
use gc_core::link::Shared;
use gc_core::params::same_value;
use gc_core::pilot::preflight::{CheckState, GateItem};
use gc_core::pilot::runtime::{PilotHandle, PILOT_STARTING};
use gc_core::profile::{Profile, Recommended};
use gc_core::text::it_num;

use super::ui::{self as jui, Columns};
use super::{JoypadView, ID, TITLE};
use crate::banner::ClickGuard;
use crate::calib_ui;
use crate::fmt::MISSING;
use crate::pages::parametri::Link;
use crate::pages::{Handoff, PageCx};
use crate::theme::{Face, Tokens};
use crate::widgets::{self, Icon, CHIP_HEIGHT, PANEL_GAP};

/// Il pulsante di una voce del cancello incerta.
pub const REREAD: &str = "Rileggi i parametri";
/// Il motivo del pulsante spento quando nessuna proposta è scelta.
pub const NONE_CHOSEN: &str = "Nessuna proposta scelta";
/// La parola di un valore letto ma in dubbio (`ParamLookup::doubt`).
pub const IN_DOUBT: &str = "in dubbio";
/// La parola di un parametro che la scheda, con l'elenco completo, non ha.
pub const ABSENT: &str = "assente sulla scheda";
/// La chiave della guardia di «Porta N modifiche nei Parametri».
const KEY_BRING: &str = "porta-nei-parametri";
/// L'id della pagina Parametri nella barra laterale.
const PARAMS_PAGE: &str = "parametri";

/// Che cosa è un valore proposto: il tipo del consigliato nel profilo
/// (`Recommended::kind`), lo stesso tipo, senza copie.
pub use gc_core::profile::ProposalKind as Kind;

/// Il tipo con cui `r` si propone; `None` per un consigliato che non si propone
/// (`nessuno`, per esempio `THR_DZ`) o senza tipo: niente si propone, e tanto meno si
/// sceglie, per difetto.
pub fn kind_of(r: &Recommended) -> Option<Kind> {
    r.kind.filter(|k| *k != Kind::NotProposed)
}

/// La parola a schermo del tipo.
pub fn kind_text(k: Kind) -> &'static str {
    match k {
        Kind::Safety => "sicurezza",
        Kind::Procedure => "scelta della procedura",
        Kind::ToVerify => "da verificare",
        Kind::NotProposed => "non si propone",
    }
}

/// Una proposta: un parametro del pezzo «joypad» che non vale il consigliato, o il cui
/// valore non è noto (`current` `None`).
#[derive(Debug, Clone, PartialEq)]
pub struct Proposal {
    pub name: String,
    pub current: Option<f32>,
    pub proposed: f32,
    pub kind: Kind,
    pub why: String,
}

/// Le proposte: i parametri del pezzo «joypad» con un consigliato da proporre nel
/// profilo (`kind_of`), nel loro ordine, salvo quelli che valgono già il consigliato
/// (`params::same_value`; senza tipo si confrontano come float).
pub fn proposals(p: &Profile, params: &dyn ParamLookup) -> Vec<Proposal> {
    let Some(piece) = p.pieces.iter().find(|x| x.id == ID) else {
        return Vec::new();
    };
    piece
        .params
        .iter()
        .filter_map(|name| {
            let rec = p.recommended_for(name)?;
            let kind = kind_of(rec)?;
            let current = params.value(name);
            let same = current.is_some_and(|v| match params.kind(name) {
                Some(kind) => same_value(rec.value, v, kind),
                None => v == rec.value,
            });
            (!same).then(|| Proposal {
                name: name.clone(),
                current,
                proposed: rec.value,
                kind,
                why: rec.why.clone(),
            })
        })
        .collect()
}

/// Scelta in partenza: solo una proposta di sicurezza con il valore attuale noto e
/// diverso. Un valore non noto non si sceglie mai da solo.
pub fn preselected(p: &Proposal) -> bool {
    p.current.is_some() && p.kind == Kind::Safety
}

/// Il valore attuale a schermo: il numero, «in dubbio», «assente sulla scheda» o «—».
pub fn current_text(name: &str, current: Option<f32>, params: &dyn ParamLookup) -> String {
    match current {
        Some(v) => it_num(v),
        None if params.doubt(name).is_some() => IN_DOUBT.to_string(),
        None if params.all_read() => ABSENT.to_string(),
        None => MISSING.to_string(),
    }
}

/// `MAV_OPTIONS` a parole: il bit 0 acceso o spento, con il valore letto; «in dubbio»,
/// «assente sulla scheda» o «—» come gli altri valori non noti.
pub fn mav_options_text(params: &dyn ParamLookup) -> String {
    match params.value("MAV_OPTIONS") {
        Some(v) if v.fract() == 0.0 && (0.0..=u32::MAX as f32).contains(&v) => {
            let bit = if (v as u32) & 1 == 1 {
                "acceso"
            } else {
                "spento"
            };
            format!("bit 0 {bit} (valore {})", it_num(v))
        }
        v => current_text("MAV_OPTIONS", v, params),
    }
}

/// Il canale di `RCn_MIN`, `RCn_MAX` o `RCn_TRIM` (n da 1 a 4): le sue tre proposte si
/// scelgono insieme, perché il cancello vuole TRIM = (MIN + MAX)/2 e una scrittura a metà
/// lo farebbe fallire.
pub fn channel_of(name: &str) -> Option<&str> {
    let (ch, field) = name.split_once('_')?;
    (matches!(ch, "RC1" | "RC2" | "RC3" | "RC4") && matches!(field, "MIN" | "MAX" | "TRIM"))
        .then_some(ch)
}

/// La nota delle proposte dei canali.
pub const CHANNEL_NOTE: &str = "MIN, MAX e TRIM di uno stesso canale si scelgono insieme: il \
     cancello vuole TRIM = (MIN + MAX)/2. Un canale con un valore non noto non si sceglie.";

/// Le proposte che si scelgono insieme a `p` (il suo canale, o lei sola) e la chiave
/// della loro scelta.
fn together<'a>(rows: &'a [Row], p: &'a Proposal) -> (&'a str, Vec<&'a Proposal>) {
    match channel_of(&p.name) {
        Some(ch) => (
            ch,
            rows.iter()
                .map(|r| &r.proposal)
                .filter(|q| channel_of(&q.name) == Some(ch))
                .collect(),
        ),
        None => (p.name.as_str(), vec![p]),
    }
}

/// Il testo del pulsante che porta `n` proposte scelte nei Parametri.
pub fn bring_label(n: usize) -> String {
    match n {
        1 => "Porta 1 modifica nei Parametri".to_string(),
        n => format!("Porta {n} modifiche nei Parametri"),
    }
}

/// Una voce del cancello offre «Rileggi i parametri»: un suo parametro è incerto e il
/// runtime lo pubblica (`PilotStatus::reread_params`). Con una scrittura aperta
/// (`Doubt::Writing`) la lettura dice già di aspettare la scheda, senza pulsante.
pub fn offers_reread(g: &GateItem, reread: bool) -> bool {
    reread && g.doubt == Some(Doubt::Uncertain)
}

/// Le uscite della scheda verso il runtime.
pub trait BoardControls {
    fn reread_params(&self);
}

impl BoardControls for PilotHandle {
    fn reread_params(&self) {
        PilotHandle::reread_params(self);
    }
}

/// Una proposta con il suo valore attuale a parole.
#[derive(Debug, Clone, PartialEq)]
pub struct Row {
    pub proposal: Proposal,
    pub current: String,
}

/// Quello che la scheda legge dal collegamento in un giro.
#[derive(Debug, Clone, Default)]
pub struct Facts {
    pub rows: Vec<Row>,
    /// L'elenco dei parametri è completo.
    pub all_read: bool,
    /// Perché adesso non si portano modifiche nei Parametri: il motivo di «Scrivi sulla
    /// scheda» (`parametri::Link::block`); `None` se si può.
    pub block: Option<String>,
    /// `MAV_OPTIONS` sulla scheda, a parole.
    pub mav_options: String,
}

impl Facts {
    pub fn read(profile: &Profile, s: &Shared) -> Facts {
        Facts::of(profile, &s.params, Link::read(s).block())
    }

    pub fn of(profile: &Profile, params: &dyn ParamLookup, block: Option<String>) -> Facts {
        let rows = proposals(profile, params)
            .into_iter()
            .map(|p| Row {
                current: current_text(&p.name, p.current, params),
                proposal: p,
            })
            .collect();
        Facts {
            rows,
            all_read: params.all_read(),
            block,
            mav_options: mav_options_text(params),
        }
    }
}

/// La scheda «Scheda».
#[derive(Default)]
pub struct BoardTab {
    /// Le scelte dell'utente, per nome o per canale (`together`), con i valori attuali
    /// (i bit) di quando ha scelto: un valore cambiato fa tornare la scelta in partenza
    /// (`preselected`).
    chosen: HashMap<String, (Vec<u32>, bool)>,
    guard: ClickGuard,
}

impl BoardTab {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn ui(&mut self, ui: &mut Ui, cx: &mut PageCx, v: &JoypadView) {
        let profile = cx.profile;
        let facts = cx.gcs.read(|s| Facts::read(profile, s));
        if let Some(values) = self.draw(ui, cx.tokens, v, &facts, cx.pilot) {
            cx.handoff = Some(Handoff::Edits {
                from: TITLE.to_string(),
                values,
            });
            cx.goto = Some(PARAMS_PAGE.to_string());
        }
    }

    /// La proposta è scelta: solo con i valori attuali noti di tutte quelle che si
    /// scelgono con lei (`together`).
    fn is_chosen(&self, rows: &[Row], p: &Proposal) -> bool {
        let (key, group) = together(rows, p);
        let Some(bits) = group_bits(&group) else {
            return false;
        };
        match self.chosen.get(key) {
            Some((was, on)) if *was == bits => *on,
            _ => preselected(p),
        }
    }

    /// Il disegno, con le uscite `ctl`. Le modifiche da portare nei Parametri, quando
    /// l'utente preme il pulsante.
    pub fn draw(
        &mut self,
        ui: &mut Ui,
        t: &Tokens,
        v: &JoypadView,
        f: &Facts,
        ctl: &dyn BoardControls,
    ) -> Option<Vec<(String, f32)>> {
        self.guard.begin(ui);
        let cols: Columns = jui::columns(v.width);
        let mut out = None;
        if cols.two {
            let main = (ui.available_width() - cols.side - PANEL_GAP).max(0.0);
            ui.horizontal_top(|ui| {
                ui.spacing_mut().item_spacing.x = 0.0;
                ui.allocate_ui_with_layout(
                    vec2(main, 0.0),
                    Layout::top_down(egui::Align::Min),
                    |ui| {
                        ui.set_width(main);
                        out = self.main(ui, t, v, f, ctl);
                    },
                );
                ui.add_space(PANEL_GAP);
                ui.allocate_ui_with_layout(
                    vec2(cols.side, 0.0),
                    Layout::top_down(egui::Align::Min),
                    |ui| {
                        ui.set_width(cols.side);
                        notes(ui, t, f);
                    },
                );
            });
        } else {
            out = self.main(ui, t, v, f, ctl);
            ui.add_space(PANEL_GAP);
            notes(ui, t, f);
        }
        out
    }

    /// La colonna principale: il cancello e le proposte.
    fn main(
        &mut self,
        ui: &mut Ui,
        t: &Tokens,
        v: &JoypadView,
        f: &Facts,
        ctl: &dyn BoardControls,
    ) -> Option<Vec<(String, f32)>> {
        ui.spacing_mut().item_spacing.y = PANEL_GAP;
        let s = v.status;
        let guard = &mut self.guard;
        widgets::titled_panel(
            ui,
            t,
            "Cancello",
            "le regole dei parametri prima di attivare il joypad",
            |_| {},
            |ui| {
                widgets::panel_body(ui, 14, |ui| {
                    ui.spacing_mut().item_spacing.y = 10.0;
                    if s.gate.is_empty() {
                        body(ui, t, PILOT_STARTING);
                    }
                    for g in &s.gate {
                        gate_row(ui, t, g, s.reread_params, guard, ctl);
                    }
                });
            },
        );
        self.proposals_panel(ui, t, f)
    }

    /// Le proposte, le caselle e il pulsante.
    fn proposals_panel(
        &mut self,
        ui: &mut Ui,
        t: &Tokens,
        f: &Facts,
    ) -> Option<Vec<(String, f32)>> {
        widgets::titled_panel(
            ui,
            t,
            "Proposte",
            "parametri del pezzo diversi dal consigliato",
            |_| {},
            |ui| {
                let mut out = None;
                widgets::panel_body(ui, 14, |ui| {
                    ui.spacing_mut().item_spacing.y = 10.0;
                    if !f.all_read {
                        body(
                            ui,
                            t,
                            "L'elenco dei parametri non è completo: un valore non letto si \
                             mostra «—» e non si sceglie.",
                        );
                    }
                    if f.rows.is_empty() {
                        body(
                            ui,
                            t,
                            "Nessuna proposta: i parametri letti valgono il consigliato.",
                        );
                    }
                    if f.rows
                        .iter()
                        .any(|r| channel_of(&r.proposal.name).is_some())
                    {
                        note(ui, t, CHANNEL_NOTE);
                    }
                    for row in &f.rows {
                        let p = &row.proposal;
                        let on = self.is_chosen(&f.rows, p);
                        let (key, group) = together(&f.rows, p);
                        let bits = group_bits(&group);
                        if let Some(new) = proposal_row(ui, t, row, on, bits.is_some()) {
                            if let Some(bits) = bits {
                                self.chosen.insert(key.to_string(), (bits, new));
                            }
                        }
                    }
                    let values: Vec<(String, f32)> = f
                        .rows
                        .iter()
                        .map(|r| &r.proposal)
                        .filter(|p| self.is_chosen(&f.rows, p))
                        .map(|p| (p.name.clone(), p.proposed))
                        .collect();
                    let blocked = f
                        .block
                        .clone()
                        .or_else(|| values.is_empty().then(|| NONE_CHOSEN.to_string()));
                    let key = (&mut self.guard, KEY_BRING);
                    let label = bring_label(values.len());
                    if calib_ui::guarded_button(ui, t, key, &label, None, true, blocked.as_deref())
                    {
                        out = Some(values);
                    }
                    note(
                        ui,
                        t,
                        "Le modifiche vanno fra quelle non scritte della pagina Parametri: \
                         si scrivono solo con «Scrivi sulla scheda», che le rilegge.",
                    );
                });
                out
            },
        )
    }
}

/// Una voce del cancello: la pastiglia Ok o «Da sistemare» in una colonna fissa, poi il
/// nome, il valore letto, il requisito e, con un parametro incerto, «Rileggi i
/// parametri».
fn gate_row(
    ui: &mut Ui,
    t: &Tokens,
    g: &GateItem,
    reread: bool,
    guard: &mut ClickGuard,
    ctl: &dyn BoardControls,
) {
    let state = if g.ok {
        CheckState::Ok
    } else {
        CheckState::Fail
    };
    let (icon, color, word) = jui::check_look(t, state);
    let column = jui::chip_column(ui, t);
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
                    RichText::new(g.id)
                        .font(Face::Semibold.font(13.0))
                        .color(t.tx),
                )
                .wrap(),
            );
            pair(ui, "Letto", &g.read, t.tx);
            pair(ui, "Richiesto", g.want, t.tx2);
            if offers_reread(g, reread) {
                ui.add_space(4.0);
                if calib_ui::guarded_button(ui, t, (guard, g.id), REREAD, None, false, None) {
                    ctl.reread_params();
                }
            }
        });
    });
}

/// I bit dei valori attuali di `group`; `None` se uno non è noto.
fn group_bits(group: &[&Proposal]) -> Option<Vec<u32>> {
    group.iter().map(|q| q.current.map(f32::to_bits)).collect()
}

/// Una proposta: la casella con il nome (spenta con `enabled` falso: un valore attuale
/// non noto, suo o del suo canale), sotto attuale e proposto (in magenta), il tipo e il
/// perché. `Some(nuova scelta)` quando cambia.
fn proposal_row(ui: &mut Ui, t: &Tokens, row: &Row, on: bool, enabled: bool) -> Option<bool> {
    let p = &row.proposal;
    ui.vertical(|ui| {
        ui.spacing_mut().item_spacing.y = 2.0;
        let name = RichText::new(&p.name)
            .font(Face::Semibold.font(13.0))
            .color(t.tx);
        let changed = calib_ui::checkbox(ui, enabled, on, name);
        let indent = ui.spacing().icon_width + ui.spacing().icon_spacing;
        ui.horizontal_top(|ui| {
            ui.add_space(indent);
            ui.vertical(|ui| {
                ui.set_width(ui.available_width());
                ui.spacing_mut().item_spacing.y = 2.0;
                ui.horizontal_wrapped(|ui| {
                    ui.spacing_mut().item_spacing.x = 4.0;
                    small(ui, "Attuale:", t.tx2);
                    small(ui, &row.current, t.tx);
                    ui.add_space(8.0);
                    small(ui, "Proposto:", t.tx2);
                    small(ui, &it_num(p.proposed), t.tgt);
                });
                pair(ui, "Tipo", kind_text(p.kind), t.tx2);
                ui.add(
                    Label::new(
                        RichText::new(&p.why)
                            .font(Face::Body.font(12.5))
                            .color(t.tx2),
                    )
                    .wrap(),
                );
            });
        });
        changed
    })
    .inner
}

/// Le note: `MAV_OPTIONS` (decisione 6) e la radio da non calibrare.
fn notes(ui: &mut Ui, t: &Tokens, f: &Facts) {
    widgets::titled_panel(
        ui,
        t,
        "Note",
        "",
        |_| {},
        |ui| {
            widgets::panel_body(ui, 14, |ui| {
                ui.spacing_mut().item_spacing.y = 10.0;
                body(
                    ui,
                    t,
                    "MAV_OPTIONS, bit 0: acceso, la scheda accetta MAVLink solo dai sysid \
                     della GCS. Non si propone: taglierebbe fuori gli script del banco, che \
                     usano il sysid 250. Si accende a mano nei Parametri, se nessun altro \
                     mittente deve comandare.",
                );
                pair(ui, "MAV_OPTIONS sulla scheda", &f.mav_options, t.tx);
                widgets::notice(
                    ui,
                    t,
                    t.warn,
                    Icon::Alert,
                    "Non calibrare mai la radio con il joypad.",
                    false,
                );
            });
        },
    );
}

/// Un testo che va a capo.
fn body(ui: &mut Ui, t: &Tokens, text: &str) {
    ui.add(Label::new(RichText::new(text).font(Face::Body.font(13.0)).color(t.tx)).wrap());
}

/// Una nota in caption testo 2.
fn note(ui: &mut Ui, t: &Tokens, text: &str) {
    ui.add(Label::new(RichText::new(text).font(Face::Body.font(12.0)).color(t.tx2)).wrap());
}

/// «nome: valore», che va a capo.
fn pair(ui: &mut Ui, name: &str, value: &str, color: egui::Color32) {
    ui.add(
        Label::new(
            RichText::new(format!("{name}: {value}"))
                .font(Face::Body.font(12.5))
                .color(color),
        )
        .wrap(),
    );
}

/// Un pezzo di riga in un `horizontal_wrapped`.
fn small(ui: &mut Ui, text: &str, color: egui::Color32) {
    ui.add(Label::new(
        RichText::new(text).font(Face::Body.font(12.5)).color(color),
    ));
}

#[cfg(test)]
mod tests;
