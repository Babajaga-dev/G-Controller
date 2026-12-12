//! Pezzi comuni delle pagine di configurazione (Telaio, Batteria, Failsafe,
//! Parametri iniziali, Filtro notch): l'intestazione con il giudizio del pezzo,
//! le righe dei parametri (scheda, consigliato, stato), il pannello della
//! proposta con i valori di prima e il pannello del riavvio.
//!
//! Le pagine non scrivono mai sulla scheda: preparano un `config::Plan` e lo
//! mandano alla pagina Parametri (`Handoff::Edits`), che ha la revisione, il
//! blocco a scheda armata e la rilettura. Il riavvio passa da
//! `CalRequest::Reboot`, con le condizioni delle calibrazioni.

use std::collections::BTreeSet;
use std::time::SystemTime;

use eframe::egui::{self, text::LayoutJob, vec2, Label, RichText, Sense, TextFormat, Ui};
use gc_core::calib::{CalRequest, RebootTrack};
use gc_core::checks::{ParamLookup, PieceReport};
use gc_core::config::{hold_of, hold_text, plan, refusal_text, Before, Hold, Plan, Revert};
use gc_core::link::{BoardIdentity, Command, Gcs, LinkState, Shared};
use gc_core::params::meta::MetaDb;
use gc_core::profile::{PieceSpec, Recommended};
use gc_core::text::it_num;

use crate::calib_ui::{
    self, action_button, chip_line, condition_rows, reboot_button, reboot_state, BoardState,
    CalLayout, Condition, ParamCopy, TagKind, ADVICE, NEED_REBOOT,
};
use crate::fmt::{clock, MISSING};
use crate::pages::{choice_text, Handoff, PageCx};
use crate::theme::{Face, Tokens};
use crate::widgets::{self, status_look, Icon};

/// L'id della pagina Parametri, dove vanno le proposte.
const PARAMETRI: &str = "parametri";
/// Sopra queste modifiche la pagina consiglia di salvare i parametri in un file
/// (la stessa soglia della revisione dei Parametri, decisione 2 del piano).
pub const SAVE_ABOVE: usize = 5;

/// Le due colonne di DESIGN «Layout»: le stesse delle calibrazioni.
pub fn layout(work_width: f32) -> CalLayout {
    calib_ui::cal_layout(work_width)
}

/// Quello che i pezzi comuni leggono dallo stato condiviso in un giro, per i
/// soli nomi della pagina. I parametri ci sono solo a collegamento `Connected`
/// (altrimenti sono «non letti», mai vecchi), e la scheda solo con l'identità
/// confermata.
pub(crate) struct Facts {
    params: ParamCopy,
    board: Option<BoardIdentity>,
    /// I nomi della pagina che aspettano il riavvio (`Shared::reboot_due`).
    due: BTreeSet<String>,
    pub(crate) state: BoardState,
    reboot: RebootTrack,
}

impl Facts {
    fn read(s: &Shared, names: &[String]) -> Facts {
        let connected = s.link.state == LinkState::Connected;
        Facts {
            params: if connected {
                ParamCopy::of(&s.params, names.iter().cloned())
            } else {
                ParamCopy::default()
            },
            board: s
                .link
                .board
                .filter(|_| connected && s.link.identity_confirmed),
            due: names
                .iter()
                .filter(|n| s.reboot_due.contains(*n))
                .cloned()
                .collect(),
            state: BoardState::read(s),
            reboot: s.calib.reboot.clone(),
        }
    }

    pub(crate) fn of(gcs: &Gcs, names: &[String]) -> Facts {
        gcs.read(|s| Facts::read(s, names))
    }
}

// ---- Intestazione ----

/// La parola dell'intestazione senza giudizio.
const NOT_DOWNLOADED: &str = "Parametri non ancora scaricati";

/// L'intestazione della pagina del pezzo `id`: titolo, numero e rimando al
/// piano delle prove, e la pastiglia del suo `PieceReport` (`cx.pieces`, lo
/// stesso giudizio della Panoramica) con il dettaglio, che va a capo. Senza
/// giudizio: «—» con «Parametri non ancora scaricati».
pub fn piece_header(ui: &mut Ui, cx: &PageCx, id: &str) {
    let spec = cx.profile.pieces.iter().find(|p| p.id == id);
    let report = cx.pieces.and_then(|p| p.iter().find(|r| r.id == id));
    header(ui, cx.tokens, id, spec, report);
}

fn header(ui: &mut Ui, t: &Tokens, id: &str, spec: Option<&PieceSpec>, r: Option<&PieceReport>) {
    let title = spec.map_or(id, |s| s.title.as_str());
    let note = spec.map_or_else(String::new, |s| {
        format!("Pezzo {} · piano {}", s.number, s.plan_ref)
    });
    widgets::titled_panel(
        ui,
        t,
        title,
        &note,
        |_| {},
        |ui| {
            widgets::panel_body(ui, 14, |ui| match r {
                Some(r) => {
                    let look = status_look(t, r.status);
                    chip_text(ui, t, (look.icon, look.color, look.word), &r.detail);
                }
                None => chip_text(ui, t, (Icon::Dash, t.off, MISSING), NOT_DOWNLOADED),
            });
        },
    );
}

/// Una pastiglia e, accanto, un testo che va a capo.
fn chip_text(ui: &mut Ui, t: &Tokens, look: (Icon, egui::Color32, &str), s: &str) {
    ui.horizontal_top(|ui| {
        ui.spacing_mut().item_spacing.x = 10.0;
        widgets::chip(ui, look.1, look.0, look.2);
        body_label(ui, t, s);
    });
}

/// Un testo del corpo, in testo principale, che va a capo.
pub(crate) fn body_label(ui: &mut Ui, t: &Tokens, s: &str) {
    ui.add(Label::new(RichText::new(s).font(Face::Body.font(13.0)).color(t.tx)).wrap());
}

/// Un testo secondario, che va a capo.
pub(crate) fn note_label(ui: &mut Ui, t: &Tokens, s: &str) {
    ui.add(Label::new(RichText::new(s).font(Face::Body.font(12.5)).color(t.tx2)).wrap());
}

// ---- Righe dei parametri ----

/// Una riga di `param_rows`: il nome del parametro, il suo significato, il
/// consigliato del profilo (con `why` e `source`) e, se il numero consigliato
/// è di G-Controller o dell'operatore, la sua etichetta.
pub struct ParamRow<'a> {
    pub name: &'a str,
    pub label: &'a str,
    pub recommended: Option<&'a Recommended>,
    pub tag: Option<TagKind>,
}

/// Lo stato di una riga: uguale o diverso dal consigliato, letto (senza
/// consigliato) o senza valore noto, con il motivo di `config`.
#[derive(Debug, Clone, Copy, PartialEq)]
enum RowState {
    Same,
    Different,
    Read,
    Held(Hold),
}

/// Lo stato di `name` con le regole di `config`: lo stesso motivo (non letto,
/// in dubbio, assente, non finito) che ferma una proposta (`config::hold_of`),
/// e il confronto con il consigliato di `config::plan`.
fn row_state(params: &dyn ParamLookup, name: &str, recommended: Option<f32>) -> RowState {
    match (hold_of(params, name), recommended) {
        (Some(h), _) => RowState::Held(h),
        (None, None) => RowState::Read,
        (None, Some(r)) if plan(&[(name.to_string(), r)], params).same.is_empty() => {
            RowState::Different
        }
        (None, Some(_)) => RowState::Same,
    }
}

/// Icona, colore e parola di uno stato: mai il solo colore.
fn row_look(t: &Tokens, s: RowState) -> (Icon, egui::Color32, &'static str) {
    match s {
        RowState::Same => (Icon::Check, t.ok, "Uguale"),
        RowState::Different => (Icon::Alert, t.warn, "Diverso"),
        RowState::Read => (Icon::Info, t.off, "Letto"),
        RowState::Held(Hold::NotRead) => (Icon::Dash, t.off, "Non letto"),
        RowState::Held(Hold::InDoubt(_)) => (Icon::Alert, t.warn, "In dubbio"),
        RowState::Held(Hold::Absent) => (Icon::Cross, t.off, "Assente"),
        RowState::Held(Hold::NotFinite | Hold::BoardNotFinite) => {
            (Icon::Alert, t.warn, "Non finito")
        }
    }
}

/// Tutte le parole di `row_look`: la colonna delle pastiglie è larga quanto la
/// più larga, così i nomi partono tutti dalla stessa x.
const ROW_WORDS: [&str; 7] = [
    "Uguale",
    "Diverso",
    "Letto",
    "Non letto",
    "In dubbio",
    "Assente",
    "Non finito",
];

/// I nomi italiani dei soli valori che le pagine di configurazione propongono
/// (il telaio Quad X): una fonte sola per le righe, il pannello della proposta
/// e i testi delle pagine. Gli altri valori restano con il nome dei metadati.
const ITALIAN_NAMES: [(&str, f32, &str); 2] = [
    ("FRAME_CLASS", 1.0, "Quadricottero"),
    ("FRAME_TYPE", 1.0, "X"),
];

/// Il nome italiano di `v` per `name`, se la tabella lo ha.
pub fn italian_name(name: &str, v: f32) -> Option<&'static str> {
    ITALIAN_NAMES
        .iter()
        .find(|(n, k, _)| *n == name && *k == v)
        .map(|(_, _, word)| *word)
}

/// Un valore come lo scrive la pagina Parametri: con il nome del valore per i
/// parametri a scelta («4 · Yaw270»), altrimenti il numero con l'unità dei
/// metadati. Un valore non finito è «—».
pub fn value_text(meta: &MetaDb, name: &str, v: f32) -> String {
    if !v.is_finite() {
        return MISSING.to_string();
    }
    if let Some(word) = italian_name(name, v) {
        return format!("{} · {word}", it_num(v));
    }
    let m = meta.get(name);
    if m.is_some_and(|m| !m.values.is_empty()) {
        return choice_text(v, m);
    }
    match m.and_then(|m| m.units.as_deref()) {
        Some(unit) => format!("{} {unit}", it_num(v)),
        None => it_num(v),
    }
}

/// Le righe dei parametri `rows`, senza il pannello attorno (la pagina le mette
/// in un suo `widgets::titled_panel`), separate da un filetto. Per ogni riga:
/// la pastiglia dello stato (uguale, diverso, letto, non letto, in dubbio,
/// assente, non finito), il nome e il significato, il valore della scheda in
/// ciano e il consigliato in magenta, il perché e la fonte, e «Serve il
/// riavvio» se il nome è in `Shared::reboot_due`. Tutto va a capo.
pub fn param_rows(ui: &mut Ui, cx: &PageCx, rows: &[ParamRow]) {
    let names: Vec<String> = rows.iter().map(|r| r.name.to_string()).collect();
    let facts = Facts::of(cx.gcs, &names);
    rows_view(ui, cx.tokens, cx.meta, &facts.params, &facts.due, rows);
}

pub(crate) fn rows_view(
    ui: &mut Ui,
    t: &Tokens,
    meta: &MetaDb,
    params: &dyn ParamLookup,
    due: &BTreeSet<String>,
    rows: &[ParamRow],
) {
    let column = ROW_WORDS
        .iter()
        .map(|w| widgets::chip_width(ui, w))
        .fold(0.0, f32::max);
    for (i, row) in rows.iter().enumerate() {
        if i > 0 {
            calib_ui::rule(ui, t);
        }
        widgets::panel_body(ui, 0, |ui| {
            ui.add_space(8.0);
            ui.horizontal_top(|ui| {
                ui.spacing_mut().item_spacing.x = 12.0;
                let state = row_state(params, row.name, row.recommended.map(|r| r.value));
                let (icon, color, word) = row_look(t, state);
                let (cell, _) =
                    ui.allocate_exact_size(vec2(column, widgets::CHIP_HEIGHT), Sense::hover());
                widgets::paint_chip(ui, ui.painter(), cell.left_center(), color, icon, word);
                ui.vertical(|ui| {
                    ui.spacing_mut().item_spacing.y = 3.0;
                    row_text(ui, t, meta, params, row, due.contains(row.name));
                });
            });
            ui.add_space(8.0);
        });
    }
}

/// Il testo di una riga: nome e significato, poi scheda e consigliato, poi il
/// perché, la fonte e l'etichetta, poi «Serve il riavvio».
fn row_text(
    ui: &mut Ui,
    t: &Tokens,
    meta: &MetaDb,
    params: &dyn ParamLookup,
    row: &ParamRow,
    due: bool,
) {
    let width = ui.available_width();
    let mut head = job(width);
    head.append(
        row.name,
        0.0,
        TextFormat::simple(Face::Num.font(12.5), t.tx),
    );
    head.append(
        row.label,
        10.0,
        TextFormat::simple(Face::Semibold.font(13.0), t.tx),
    );
    ui.add(Label::new(head).wrap());

    let board = params
        .doubt(row.name)
        .is_none()
        .then(|| params.value(row.name))
        .flatten()
        .map_or_else(|| MISSING.to_string(), |v| value_text(meta, row.name, v));
    let mut values = job(width);
    values.append(
        "Scheda ",
        0.0,
        TextFormat::simple(Face::Body.font(12.5), t.tx2),
    );
    values.append(&board, 0.0, TextFormat::simple(Face::Num.font(12.5), t.acc));
    if let Some(r) = row.recommended {
        values.append(
            " · consigliato ",
            0.0,
            TextFormat::simple(Face::Body.font(12.5), t.tx2),
        );
        values.append(
            &value_text(meta, row.name, r.value),
            0.0,
            TextFormat::simple(Face::Num.font(12.5), t.tgt),
        );
    }
    ui.add(Label::new(values).wrap());

    let mut why: Vec<&str> = Vec::new();
    if let Some(r) = row.recommended {
        why.push(&r.why);
        why.push(&r.source);
        if r.verify {
            why.push("consigliato da verificare");
        }
    }
    if let Some(tag) = row.tag {
        why.push(tag.text());
    }
    if !why.is_empty() {
        note_label(ui, t, &why.join(" · "));
    }
    if due {
        widgets::chip(ui, t.warn, Icon::Restart, NEED_REBOOT);
    }
}

fn job(width: f32) -> LayoutJob {
    let mut j = LayoutJob::default();
    j.wrap.max_width = width;
    j
}

// ---- Proposta ----

/// Il nome del pulsante della proposta.
const PROPOSE: &str = "Proponi ai Parametri";
/// Il nome del pulsante dei valori di prima.
const REVERT: &str = "Riproponi i valori di prima";
/// Il motivo del pulsante dei valori di prima spento. Il rifiuto, se c'è, lo
/// dice la pastiglia «Rifiutato» sopra, una volta sola.
const NOTHING_TO_REVERT: &str = "Niente da riproporre";
/// La riga dei valori di prima non presi, senza valori di prima.
const UNKEPT: &str = "Valori di prima non presi: l'identità della scheda non era confermata \
                      quando la proposta è partita, quindi non si possono riproporre";
/// La riga dei valori di prima non presi, con quelli di prima tenuti.
const UNKEPT_KEPT: &str = "Valori di prima dell'ultima proposta non presi: l'identità della \
                           scheda non era confermata. Restano quelli presi prima";
/// La riga della scheda cambiata fra due proposte.
const RESTARTED: &str = "L'ultima proposta è partita su un'altra scheda: i valori di prima \
                         ripartono da quella, quelli della scheda precedente non valgono più";

/// Le proposte di una pagina e i valori di prima, per la sessione (decisione 2
/// del piano: niente su disco). Una proposta nuova non perde mai i valori di
/// prima: sulla stessa scheda si uniscono per nome (per un nome già preso vince
/// il valore di prima più vecchio), senza identità confermata restano quelli
/// che c'erano, con un'altra scheda si riparte e la pagina lo dice.
#[derive(Debug, Default)]
pub struct Proposer {
    /// Il nome del pulsante della pagina, se non è quello comune (`PROPOSE`).
    label: Option<&'static str>,
    /// I valori della scheda presi dalle proposte, con la scheda.
    before: Option<Before>,
    /// L'ultima proposta mandata ai Parametri.
    last: Option<Plan>,
    /// L'ultima proposta è partita senza prendere i valori di prima (identità
    /// della scheda non confermata): la pagina lo dice.
    unkept: bool,
    /// L'ultima proposta è partita su un'altra scheda: i valori di prima sono
    /// ripartiti da quella, e la pagina lo dice.
    restarted: bool,
    /// Quando una proposta più recente ha aggiunto valori di prima a quelli presi
    /// alle `Before::taken_at`.
    added_at: Option<SystemTime>,
}

/// Che cosa il pannello della proposta ha premuto.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Click {
    Propose,
    Revert,
}

/// Quello che il pannello della proposta mostra in un giro.
struct ProposalView<'a> {
    plan: Plan,
    /// Il nome del pulsante che propone.
    label: &'a str,
    before: Option<&'a Before>,
    /// Che cosa si ripropone adesso dai valori di prima (con `before`).
    revert: Option<Revert>,
    /// La riga dell'armato delle calibrazioni (`BoardState::armed_row`).
    armed: Condition,
    unkept: bool,
    restarted: bool,
    added_at: Option<SystemTime>,
    last: Option<&'a Plan>,
}

/// Il motivo per cui «Proponi ai Parametri» è spento: niente da cambiare.
pub(crate) fn propose_block(p: &Plan) -> Option<&'static str> {
    if !p.changes.is_empty() {
        None
    } else if !p.held.is_empty() {
        Some("Niente da proporre: i nomi senza valore noto restano fermi")
    } else if !p.same.is_empty() {
        Some("Niente da proporre: la scheda ha già i valori voluti")
    } else {
        Some("Niente da proporre")
    }
}

/// Il motivo per cui «Riproponi i valori di prima» è spento: niente da
/// riproporre, per un rifiuto di `Before::revert` (detto dalla pastiglia
/// «Rifiutato») o perché nessun nome ha ancora il valore scritto.
fn revert_block(r: &Revert) -> Option<&'static str> {
    (r.refused.is_some() || r.values.is_empty()).then_some(NOTHING_TO_REVERT)
}

/// Che cosa comporta l'armato per una proposta: sempre scritto, così la riga
/// non cambia altezza fra armato e disarmato.
pub(crate) const ARMED_NOTE: &str = "da armato la scrittura sarà rifiutata nei Parametri";

/// La riga dell'armato delle calibrazioni con ciò che comporta.
fn armed_row(state: &BoardState) -> Condition {
    Condition {
        note: Some(ARMED_NOTE),
        ..state.armed_row()
    }
}

/// I valori di prima dopo una proposta nuova che ha preso `newer` (`None`
/// senza identità confermata), con quelli di prima `older`: sulla stessa
/// scheda l'unione per nome di `Before::merge` (resta il valore di prima più
/// vecchio e si tengono tutti i valori proposti; un nome non esce mai); un
/// `Some` non diventa mai `None`; con un'altra scheda si riparte da `newer`.
fn merged(older: Option<Before>, newer: Option<Before>) -> (Option<Before>, Merge) {
    match (older, newer) {
        (Some(mut old), Some(new)) if old.board == new.board => {
            let at = new.taken_at;
            old.merge(new);
            (Some(old), Merge::Added(at))
        }
        (Some(_), Some(new)) => (Some(new), Merge::Restarted),
        (Some(old), None) => (Some(old), Merge::Unkept),
        (None, None) => (None, Merge::Unkept),
        (None, Some(new)) => (Some(new), Merge::First),
    }
}

/// Che cosa ha fatto `merged`.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Merge {
    First,
    Added(SystemTime),
    Restarted,
    Unkept,
}

fn capitalized(s: &str) -> String {
    let mut chars = s.chars();
    chars.next().map_or_else(String::new, |c| {
        c.to_uppercase().chain(chars).collect::<String>()
    })
}

impl Proposer {
    /// Un `Proposer` il cui pulsante porta il nome `label` invece di «Proponi ai
    /// Parametri»: per le pagine che nominano quello che propongono.
    pub fn labelled(label: &'static str) -> Proposer {
        Proposer {
            label: Some(label),
            ..Proposer::default()
        }
    }

    /// Manda ai Parametri le modifiche di `wanted` rispetto alla scheda
    /// (`config::plan`): `cx.handoff = Some(Handoff::Edits { from, values })` e
    /// `cx.goto = Some("parametri")`. Tiene i valori di prima (`Before::of`,
    /// unione di `merged`) solo con l'identità della scheda confermata; senza,
    /// non li prende e il pannello lo dice. Non controlla l'armato: lo fanno i
    /// Parametri e il worker. Senza modifiche non fa niente.
    pub(crate) fn propose_with(
        &mut self,
        cx: &mut PageCx,
        from: &str,
        wanted: &[(String, f32)],
        params: &dyn ParamLookup,
        board: Option<BoardIdentity>,
        now: SystemTime,
    ) {
        let p = plan(wanted, params);
        if p.changes.is_empty() {
            return;
        }
        let (before, merge) = merged(self.before.take(), Before::of(&p, now, board));
        self.before = before;
        self.unkept = merge == Merge::Unkept;
        self.restarted = merge == Merge::Restarted;
        self.added_at = match merge {
            Merge::Added(at) => Some(at),
            Merge::Unkept => self.added_at,
            Merge::First | Merge::Restarted => None,
        };
        cx.handoff = Some(Handoff::Edits {
            from: from.to_string(),
            values: p.values(),
        });
        cx.goto = Some(PARAMETRI.to_string());
        self.last = Some(p);
    }

    /// Ripropone ai Parametri i valori di prima dei nomi che la scheda ha ancora
    /// al valore scritto da noi (`Before::revert`), da «`from`, valori di
    /// prima». Con un rifiuto (scheda non confermata o un'altra) o niente da
    /// riproporre non fa niente: il pannello dice perché.
    fn revert_with(
        &mut self,
        cx: &mut PageCx,
        from: &str,
        params: &dyn ParamLookup,
        board: Option<BoardIdentity>,
    ) {
        let Some(before) = &self.before else { return };
        let r = before.revert(params, board);
        if revert_block(&r).is_some() {
            return;
        }
        cx.handoff = Some(Handoff::Edits {
            from: format!("{from}, valori di prima"),
            values: r.values,
        });
        cx.goto = Some(PARAMETRI.to_string());
    }

    /// Manda ai Parametri `wanted` da `from` (`Handoff::Edits`) con i fatti di
    /// adesso: per i pulsanti e le tessere di una pagina, che propongono senza
    /// passare dal pannello. Con i valori non letti o già uguali non fa niente
    /// (`propose_with`).
    pub fn propose(&mut self, cx: &mut PageCx, from: &str, wanted: &[(String, f32)]) {
        let names: Vec<String> = wanted.iter().map(|(n, _)| n.clone()).collect();
        let facts = Facts::of(cx.gcs, &names);
        let now = cx.wall;
        self.propose_with(cx, from, wanted, &facts.params, facts.board, now);
    }

    /// Il pannello «Proposta» di `wanted`: le differenze (nome, scheda →
    /// proposto), i nomi già uguali, quelli fermi con il motivo, il consiglio
    /// di salvare i parametri sopra `SAVE_ABOVE` modifiche, «Proponi ai
    /// Parametri» (spento con il motivo accanto), la riga dell'armato delle
    /// calibrazioni (`BoardState::armed_row`) e il riquadro «Valori di prima»
    /// con l'ora, «Riproponi i valori di prima» e i nomi cambiati altrove, non
    /// scritti o senza valore, per nome.
    pub fn ui(&mut self, ui: &mut Ui, cx: &mut PageCx, from: &str, wanted: &[(String, f32)]) {
        let mut names: Vec<String> = wanted.iter().map(|(n, _)| n.clone()).collect();
        if let Some(b) = &self.before {
            names.extend(b.changes.iter().map(|c| c.name.clone()));
        }
        let facts = Facts::of(cx.gcs, &names);
        let now = cx.wall;
        self.ui_with(
            ui,
            cx,
            from,
            wanted,
            &facts.params,
            facts.board,
            &facts.state,
            now,
        );
    }

    /// Il corpo di `ui`, con i fatti già letti.
    #[expect(clippy::too_many_arguments, reason = "i fatti di un giro, uno per uno")]
    pub(crate) fn ui_with(
        &mut self,
        ui: &mut Ui,
        cx: &mut PageCx,
        from: &str,
        wanted: &[(String, f32)],
        params: &dyn ParamLookup,
        board: Option<BoardIdentity>,
        state: &BoardState,
        now: SystemTime,
    ) {
        let view = ProposalView {
            plan: plan(wanted, params),
            label: self.label.unwrap_or(PROPOSE),
            before: self.before.as_ref(),
            revert: self.before.as_ref().map(|b| b.revert(params, board)),
            armed: armed_row(state),
            unkept: self.unkept,
            restarted: self.restarted,
            added_at: self.added_at,
            last: self.last.as_ref(),
        };
        match proposal_panel(ui, cx.tokens, cx.meta, &view) {
            Some(Click::Propose) => self.propose_with(cx, from, wanted, params, board, now),
            Some(Click::Revert) => self.revert_with(cx, from, params, board),
            None => {}
        }
    }
}

/// Il pannello della proposta; `Some` con il pulsante premuto.
fn proposal_panel(ui: &mut Ui, t: &Tokens, meta: &MetaDb, v: &ProposalView) -> Option<Click> {
    let mut click = None;
    widgets::titled_panel(
        ui,
        t,
        "Proposta",
        "la scrive la pagina Parametri, dopo la revisione",
        |_| {},
        |ui| {
            widgets::panel_body(ui, 16, |ui| {
                ui.spacing_mut().item_spacing.y = 10.0;
                changes_list(ui, t, meta, &v.plan);
                if v.plan.changes.len() > SAVE_ABOVE {
                    chip_line(
                        ui,
                        t,
                        (Icon::Alert, t.warn, ADVICE),
                        &format!(
                            "Più di {SAVE_ABOVE} modifiche: prima salva i parametri della \
                             scheda in un file («Salva su file…» nella pagina Parametri)"
                        ),
                    );
                }
                let block = propose_block(&v.plan);
                if action_button(ui, t, v.label, Some(Icon::Params), true, block) {
                    click = Some(Click::Propose);
                }
                // Sempre presente e alta sempre uguale: quando l'HEARTBEAT cambia
                // non sposta niente. La scrittura a drone armato la rifiutano i
                // Parametri e il worker.
                ui.vertical(|ui| condition_rows(ui, t, std::slice::from_ref(&v.armed)));
                if let Some(last) = v.last {
                    note_label(
                        ui,
                        t,
                        &match last.changes.len() {
                            1 => "Ultima proposta mandata ai Parametri: 1 modifica".to_string(),
                            n => format!("Ultima proposta mandata ai Parametri: {n} modifiche"),
                        },
                    );
                }
                calib_ui::rule(ui, t);
                if before_box(ui, t, meta, v) {
                    click = Some(Click::Revert);
                }
            });
        },
    );
    click
}

/// Le differenze, i nomi già uguali e quelli fermi.
fn changes_list(ui: &mut Ui, t: &Tokens, meta: &MetaDb, p: &Plan) {
    if !p.changes.is_empty() {
        note_label(ui, t, "Da cambiare: valore della scheda → proposto");
        ui.vertical(|ui| {
            ui.spacing_mut().item_spacing.y = 4.0;
            for c in &p.changes {
                arrow_line(
                    ui,
                    t,
                    &c.name,
                    &value_text(meta, &c.name, c.before),
                    &value_text(meta, &c.name, c.after),
                );
            }
        });
    }
    if !p.same.is_empty() {
        note_label(
            ui,
            t,
            &format!("Già come voluti sulla scheda: {}", p.same.join(", ")),
        );
    }
    held_lines(ui, t, &p.held, "Fermi, non si propongono");
}

/// «NOME  prima → dopo», con il valore della scheda in ciano e quello
/// proposto in magenta; va a capo.
fn arrow_line(ui: &mut Ui, t: &Tokens, name: &str, from: &str, to: &str) {
    let mut j = job(ui.available_width());
    j.append(name, 0.0, TextFormat::simple(Face::Num.font(12.5), t.tx));
    j.append(from, 10.0, TextFormat::simple(Face::Num.font(12.5), t.acc));
    j.append(" → ", 0.0, TextFormat::simple(Face::Body.font(12.5), t.tx2));
    j.append(to, 0.0, TextFormat::simple(Face::Num.font(12.5), t.tgt));
    ui.add(Label::new(j).wrap());
}

/// I nomi senza valore noto, ognuno con il motivo di `hold_text`, dopo il
/// titolo `lead`.
fn held_lines(ui: &mut Ui, t: &Tokens, held: &[(String, Hold)], lead: &str) {
    if held.is_empty() {
        return;
    }
    note_label(ui, t, &format!("{lead}:"));
    ui.vertical(|ui| {
        ui.spacing_mut().item_spacing.y = 4.0;
        for (name, h) in held {
            let (icon, color, word) = row_look(t, RowState::Held(*h));
            chip_text(
                ui,
                t,
                (icon, color, word),
                &format!("{name}: {}", hold_text(*h)),
            );
        }
    });
}

/// Il riquadro «Valori di prima»; `true` se si preme «Riproponi».
fn before_box(ui: &mut Ui, t: &Tokens, meta: &MetaDb, v: &ProposalView) -> bool {
    ui.label(
        RichText::new("Valori di prima")
            .font(Face::Semibold.font(14.0))
            .color(t.tx),
    );
    if v.restarted {
        chip_line(ui, t, (Icon::Info, t.warn, "Scheda cambiata"), RESTARTED);
    }
    let (Some(before), Some(r)) = (v.before, v.revert.as_ref()) else {
        if v.unkept {
            chip_line(ui, t, (Icon::Alert, t.warn, "Non presi"), UNKEPT);
        } else {
            note_label(
                ui,
                t,
                "Nessuna proposta in questa sessione: i valori di prima si prendono dalla \
                 scheda quando la proposta parte",
            );
        }
        return false;
    };
    if v.unkept {
        chip_line(ui, t, (Icon::Alert, t.warn, "Non presi"), UNKEPT_KEPT);
    }
    let taken = match v.added_at {
        Some(at) => format!(
            "Presi alle {} dalla scheda, aggiunti alle {}",
            clock(before.taken_at),
            clock(at)
        ),
        None => format!("Presi alle {} dalla scheda", clock(before.taken_at)),
    };
    note_label(
        ui,
        t,
        &format!("{taken}: valore di prima → proposto più recente"),
    );
    ui.vertical(|ui| {
        ui.spacing_mut().item_spacing.y = 4.0;
        for c in &before.changes {
            arrow_line(
                ui,
                t,
                &c.name,
                &value_text(meta, &c.name, c.before),
                &value_text(meta, &c.name, c.after),
            );
        }
    });
    if let Some(refusal) = r.refused {
        chip_text(
            ui,
            t,
            (Icon::Cross, t.bad, "Rifiutato"),
            &capitalized(refusal_text(refusal)),
        );
    }
    let names = |list: &[String], lead: &str| {
        (!list.is_empty()).then(|| format!("{lead}: {}", list.join(", ")))
    };
    if let Some(s) = names(&r.changed_elsewhere, "Cambiati altrove, non si toccano") {
        chip_text(ui, t, (Icon::Alert, t.warn, "Cambiati"), &s);
    }
    if let Some(s) = names(
        &r.not_written,
        "Ancora al valore di prima (scrittura non avvenuta o già tornata)",
    ) {
        chip_text(ui, t, (Icon::Info, t.off, "Non scritti"), &s);
    }
    held_lines(ui, t, &r.held, "Senza valore noto, non si ripropongono");
    action_button(ui, t, REVERT, Some(Icon::Restart), false, revert_block(r))
}

// ---- Disegno dei pannelli con i fatti della scheda ----

/// Il disegno dei pannelli di una pagina di configurazione che leggono i fatti
/// della scheda (parametri, stato e riavvio). Ogni metodo fa, se non è dato,
/// quello della pagina vera, dal `Gcs` del `PageCx` (`FromGcs`); le prove danno i
/// fatti del caso (`rows_view`, `Proposer::ui_with`, `reboot_view`), così la
/// spazzata fotografa anche la scheda collegata con valori diversi, il riavvio
/// dovuto e il drone armato. Un solo meccanismo per tutte le pagine.
pub(crate) trait Show {
    /// Le righe dei parametri (`param_rows`).
    fn rows(&mut self, ui: &mut Ui, cx: &PageCx, rows: &[ParamRow]) {
        param_rows(ui, cx, rows);
    }

    /// Il pannello «Proposta» di `wanted` (`Proposer::ui`).
    fn proposal(
        &mut self,
        proposer: &mut Proposer,
        ui: &mut Ui,
        cx: &mut PageCx,
        from: &str,
        wanted: &[(String, f32)],
    ) {
        proposer.ui(ui, cx, from, wanted);
    }

    /// Il pannello «Serve il riavvio» (`reboot_panel`).
    fn reboot(&mut self, ui: &mut Ui, cx: &PageCx, names: &[&str]) {
        reboot_panel(ui, cx, names, Facts::of);
    }
}

/// I fatti dal `Gcs` di `PageCx`: quello che disegna la pagina vera.
pub(crate) struct FromGcs;

impl Show for FromGcs {}

// ---- Riavvio ----

/// La chiave della guardia dei clic del pannello del riavvio.
fn reboot_guard_key() -> egui::Id {
    egui::Id::NULL.with("config-ui-riavvio")
}

/// Il pannello «Serve il riavvio», solo se uno dei nomi della pagina `names` è
/// in `Shared::reboot_due`: i nomi, la casella delle eliche
/// (`calib_ui::props_switch`), «Riavvia la FC» (`CalRequest::Reboot`) con il
/// motivo quando è spento, e le condizioni del riavvio (`BoardState`), come
/// nelle calibrazioni. La casella e il pulsante stanno sopra le condizioni,
/// così le righe che cambiano non li spostano; comparsi o spostati sotto il
/// puntatore, hanno la guardia dei clic (`app::spot_guard`). I fatti della scheda
/// li dà `read` (`Facts::of` per la pagina vera): chi disegna da `Show::reboot`
/// lascia alle prove di fissare quello che si muove da solo, come l'età
/// dell'ultimo heartbeat (`Frozen`).
pub(crate) fn reboot_panel(
    ui: &mut Ui,
    cx: &PageCx,
    names: &[&str],
    read: fn(&Gcs, &[String]) -> Facts,
) {
    let names: Vec<String> = names.iter().map(|n| n.to_string()).collect();
    let facts = read(cx.gcs, &names);
    if facts.due.is_empty() {
        return;
    }
    if reboot_view(
        ui,
        cx.tokens,
        cx.gcs,
        &facts.due,
        &facts.state,
        &facts.reboot,
    ) {
        cx.gcs.send(Command::Calib(CalRequest::Reboot));
    }
}

/// I fatti della scheda come li legge una pagina, con l'età dell'ultimo
/// heartbeat fissa, per le prove: sul caso peggiore, dove il pannello del
/// riavvio la scrive, quella viva cambia ogni decimo di secondo e, con i disegni
/// lenti di una macchina carica, il disegno non si fermerebbe. 7,3 s: un'età che
/// la scheda finta, viva nella prova, non raggiunge mai, così il testo atteso
/// non può venire dall'orologio per caso.
#[cfg(test)]
fn frozen_facts(gcs: &Gcs, names: &[String]) -> Facts {
    let mut facts = Facts::of(gcs, names);
    facts.state.heartbeat_age = facts
        .state
        .heartbeat_age
        .map(|_| std::time::Duration::from_millis(7300));
    facts
}

/// Il disegno della pagina vera, salvo il riavvio, che legge i fatti con l'età
/// dell'heartbeat fissa (`frozen_facts`): il meccanismo unico con cui le prove dei
/// pannelli del riavvio fermano il disegno (Telaio e Filtro notch; le altre pagine
/// danno i fatti del caso con un loro `Show`).
#[cfg(test)]
pub(crate) struct Frozen;

#[cfg(test)]
impl Show for Frozen {
    fn reboot(&mut self, ui: &mut Ui, cx: &PageCx, names: &[&str]) {
        reboot_panel(ui, cx, names, frozen_facts);
    }
}

/// Il corpo di `reboot_panel`; `true` se «Riavvia la FC» è premuto e la guardia
/// lo prende.
pub(crate) fn reboot_view(
    ui: &mut Ui,
    t: &Tokens,
    gcs: &Gcs,
    due: &BTreeSet<String>,
    board: &BoardState,
    reboot: &RebootTrack,
) -> bool {
    let mut pressed = false;
    widgets::titled_panel(
        ui,
        t,
        NEED_REBOOT,
        "",
        |_| {},
        |ui| {
            widgets::panel_body(ui, 16, |ui| {
                ui.spacing_mut().item_spacing.y = 10.0;
                let list: Vec<&str> = due.iter().map(String::as_str).collect();
                chip_text(
                    ui,
                    t,
                    (Icon::Restart, t.warn, NEED_REBOOT),
                    &format!(
                        "Scritti e confermati dalla scheda, valgono dal prossimo avvio: {}",
                        list.join(", ")
                    ),
                );
                pressed = guarded_reboot(ui, t, gcs, board);
                if let Some(line) = reboot_state(reboot) {
                    note_label(ui, t, line);
                }
            });
            calib_ui::rule(ui, t);
            condition_rows(ui, t, &board.reboot_rows());
        },
    );
    pressed
}

/// La casella delle eliche e «Riavvia la FC», con la guardia dei clic del loro
/// posto (`calib_ui::guarded_block`). La casella c'è sempre, così confermarla
/// non sposta il pulsante.
fn guarded_reboot(ui: &mut Ui, t: &Tokens, gcs: &Gcs, board: &BoardState) -> bool {
    calib_ui::guarded_block(ui, t, reboot_guard_key(), |ui, guard| {
        ui.spacing_mut().item_spacing.y = 10.0;
        calib_ui::props_switch(ui, t, gcs, board.props_removed, Some(guard));
        reboot_button(ui, t, gcs, board, false, Some(guard))
    })
}

#[cfg(test)]
mod tests;
