//! La pagina «Filtro notch» (pezzo `notch`, prova 11.5 del piano): il notch
//! armonico si imposta a mano con l'aiuto della pagina, senza analisi automatica
//! del log (scelta S6). Tre passi: preparare (accensione e log dei campioni
//! grezzi), fare l'hover e leggere la frequenza dal log fuori da G-Controller
//! (prova 11.4), impostare i parametri calcolati dalla frequenza scritta.
//!
//! La pagina non scrive sulla scheda: ogni scelta («Proponi l'attivazione e il
//! log», «Proponi il notch») va ai Parametri come proposta (`config_ui::Proposer`),
//! che hanno la revisione, il blocco a drone armato e la rilettura. I calcoli sono
//! di `gc_core::calc::notch`; il giudizio del pezzo è di `gc-core::checks`.

#[cfg(test)]
mod tests;

use eframe::egui::{self, Label, RichText, ScrollArea, Ui};
use gc_core::calc::notch::{enable_step, log_step, proposal, NotchInputs};
use gc_core::checks::{ParamLookup, PieceStatus};
use gc_core::config::{hold_of, hold_words, plan, Hold};
use gc_core::link::{Command, LinkState, Shared};
use gc_core::params::meta::MetaDb;
use gc_core::text::it_num;

use super::{Page, PageCx};
use crate::calib_ui::{
    self, action_button, blocked_by, chip_line, condition_rows, step_map, Condition, ParamCopy,
    TagKind, ADVICE,
};
use crate::config_ui::{
    layout, piece_header, propose_block, value_text, FromGcs, ParamRow, Proposer, Show,
};
use crate::fields;
use crate::fmt::MISSING;
use crate::theme::{Face, Tokens};
use crate::widgets::ShowSettled;
use crate::widgets::{self, Icon, PANEL_GAP};

/// L'id del pezzo nel profilo, e il titolo della pagina (da dove partono le proposte).
const ID: &str = "notch";
const TITLE: &str = "Filtro notch";

const GYRO_RATE: &str = "INS_GYRO_RATE";
const ENABLE: &str = "INS_HNTCH_ENABLE";
const MODE: &str = "INS_HNTCH_MODE";
const FREQ: &str = "INS_HNTCH_FREQ";
const BANDWIDTH: &str = "INS_HNTCH_BW";
const REFERENCE: &str = "INS_HNTCH_REF";
const FLOOR_RATIO: &str = "INS_HNTCH_FM_RAT";
const ATTENUATION: &str = "INS_HNTCH_ATT";
const HARMONICS: &str = "INS_HNTCH_HMNCS";
const OPTIONS: &str = "INS_HNTCH_OPTS";
const LOG_MASK: &str = "INS_LOG_BAT_MASK";
const LOG_OPTIONS: &str = "INS_LOG_BAT_OPT";
const THRUST: &str = "MOT_THST_HOVER";
const LEARN: &str = "MOT_HOVER_LEARN";
/// I parametri del notch oltre all'accensione: compaiono alla rilettura o, se
/// no, solo dopo il riavvio della scheda.
const GROUP: [&str; 8] = [
    MODE,
    FREQ,
    BANDWIDTH,
    REFERENCE,
    FLOOR_RATIO,
    ATTENUATION,
    HARMONICS,
    OPTIONS,
];
/// Tutto quello che la pagina legge.
const READ: [&str; 14] = [
    GYRO_RATE,
    ENABLE,
    MODE,
    FREQ,
    BANDWIDTH,
    REFERENCE,
    FLOOR_RATIO,
    ATTENUATION,
    HARMONICS,
    OPTIONS,
    LOG_MASK,
    LOG_OPTIONS,
    THRUST,
    LEARN,
];
/// I nomi che valgono dal riavvio e che la pagina mostra o propone.
const REBOOT_NAMES: [&str; 12] = [
    GYRO_RATE,
    ENABLE,
    MODE,
    FREQ,
    BANDWIDTH,
    REFERENCE,
    FLOOR_RATIO,
    ATTENUATION,
    HARMONICS,
    OPTIONS,
    LOG_MASK,
    LOG_OPTIONS,
];

const STEPS: [&str; 3] = ["Prepara", "Hover e log", "Imposta"];
const PROPOSE_PREPARE: &str = "Proponi l'attivazione e il log";
const PROPOSE_NOTCH: &str = "Proponi il notch";
const REREAD: &str = "Rileggi i parametri";
/// La rilettura del passo 2, dopo il volo, prima di confermare l'hover.
const REREAD_THRUST: &str = "Rileggi i parametri dopo il volo";
/// Perché la rilettura del passo 2 è spenta.
const NO_BOARD: &str = "Nessuna scheda collegata";
const HOVER_CHECK: &str = "Ho fatto l'hover con questo peso";
/// I parametri del notch assenti a notch acceso: il pezzo dice lo stesso (`checks`).
const MISSING_HINT: &str = "Rileggi i parametri; se mancano ancora, riavvia la scheda";
/// La regola del firmware, scritta per esteso (ArduPilot master,
/// `AP_Vehicle::update_throttle_notch` e `HarmonicNotchFilter`).
const RULE: &str = "Con INS_HNTCH_MODE 1 il firmware sposta il centro del notch con i gas: \
    FREQ × √(gas ÷ REF). Non lo porta sotto FREQ × INS_HNTCH_FM_RAT. La banda è metà della \
    frequenza in hover. Se scrivi una frequenza minima, FREQ è la minima e REF = spinta in \
    hover × (minima ÷ hover)²: a gas di hover il centro torna sulla frequenza in hover. \
    Il bit «EnableOnAllIMUs» di INS_HNTCH_OPTS applica il notch a tutte le IMU.";

// ---- Funzioni pure ----

/// Dove sono i parametri del notch sulla scheda.
#[derive(Debug, Clone, PartialEq)]
enum Group {
    /// `INS_HNTCH_ENABLE` letto e diverso da 1: gli altri non ci sono.
    Off,
    /// Acceso, e tutti i parametri del gruppo hanno un valore.
    On,
    /// Acceso, scaricamento finito, e questi nomi mancano ancora dall'elenco.
    Missing(Vec<&'static str>),
    /// Un nome senza valore noto (non letto, in dubbio, non finito).
    Unknown(&'static str, Hold),
}

fn group_state(params: &dyn ParamLookup) -> Group {
    if let Some(h) = hold_of(params, ENABLE) {
        return Group::Unknown(ENABLE, h);
    }
    if params.value(ENABLE) != Some(1.0) {
        return Group::Off;
    }
    let absent: Vec<&'static str> = GROUP
        .into_iter()
        .filter(|n| hold_of(params, n) == Some(Hold::Absent))
        .collect();
    if !absent.is_empty() {
        return Group::Missing(absent);
    }
    match GROUP
        .into_iter()
        .find_map(|n| hold_of(params, n).map(|h| (n, h)))
    {
        Some((n, h)) => Group::Unknown(n, h),
        None => Group::On,
    }
}

/// Perché la spinta in hover non si passa al calcolo.
#[derive(Debug, Clone, Copy, PartialEq)]
enum ThrustBlock {
    /// `MOT_THST_HOVER` non ha un valore noto.
    Unknown(Hold),
    /// L'operatore non ha confermato l'hover con il valore che c'è sulla scheda.
    NotConfirmed,
}

/// La spinta in hover da dare a `NotchInputs::hover_thrust`: quella letta dalla
/// scheda, solo se l'operatore ha confermato l'hover proprio con quel valore
/// (`confirmed`). Senza hover la scheda non l'ha imparata e `REF` sarebbe un
/// numero senza base.
fn thrust_for_notch(params: &dyn ParamLookup, confirmed: Option<f32>) -> Result<f32, ThrustBlock> {
    if let Some(h) = hold_of(params, THRUST) {
        return Err(ThrustBlock::Unknown(h));
    }
    match params.value(THRUST) {
        Some(v) if confirmed == Some(v) => Ok(v),
        Some(_) => Err(ThrustBlock::NotConfirmed),
        None => Err(ThrustBlock::Unknown(Hold::NotRead)),
    }
}

/// Un campo in Hz come scritto.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Field {
    Empty,
    Bad(&'static str),
    Value(f32),
}

/// Una frequenza scritta nel campo, in Hz: virgola o punto. Il campo vuoto non
/// vale 0. Gli intervalli li giudica `calc::notch`, con il testo per esteso.
fn parse_hz(text: &str) -> Field {
    let clean = text.trim().replace(',', ".");
    if clean.is_empty() {
        return Field::Empty;
    }
    match clean.parse::<f32>() {
        Ok(v) if v.is_finite() => Field::Value(v),
        Ok(_) => Field::Bad("non è un numero finito"),
        Err(_) => Field::Bad("non è un numero"),
    }
}

/// `INS_LOG_BAT_MASK` con il bit della IMU 1 acceso.
fn log_on(params: &dyn ParamLookup) -> bool {
    hold_of(params, LOG_MASK).is_none()
        && params.value(LOG_MASK).is_some_and(|v| {
            v.fract() == 0.0 && (0.0..16_777_216.0).contains(&v) && (v as u32) & 1 != 0
        })
}

/// Il passo di adesso e quali passi sono fatti: preparato (notch acceso con i
/// suoi parametri e log della IMU 1), hover confermato sul valore letto, e il
/// pezzo `Fatto` dei controlli.
fn steps_state(
    params: &dyn ParamLookup,
    confirmed: Option<f32>,
    piece_done: bool,
) -> (usize, [bool; 3]) {
    let done = [
        group_state(params) == Group::On && log_on(params),
        thrust_for_notch(params, confirmed).is_ok(),
        piece_done,
    ];
    let current = done.iter().position(|d| !d).unwrap_or(done.len() - 1);
    (current, done)
}

/// I bit accesi di `v` con il nome che i metadati danno loro (senza traduzione),
/// o il valore con la sua unità se il parametro non ha maschera.
fn bits_text(meta: &MetaDb, name: &str, v: f32) -> String {
    let Some(m) = meta.get(name).filter(|m| !m.bitmask.is_empty()) else {
        return value_text(meta, name, v);
    };
    match m.set_bits(v) {
        None => "valore non scomponibile in bit".to_string(),
        Some(bits) if bits.is_empty() => "nessun bit acceso".to_string(),
        Some(bits) => bits
            .iter()
            .map(|b| match b.name {
                Some(name) => format!("bit {} · {name}", b.bit),
                None => format!("bit {} senza nome nei metadati", b.bit),
            })
            .collect::<Vec<_>>()
            .join(", "),
    }
}

/// L'etichetta di una riga con la maschera: con il valore letto, i suoi bit.
fn bits_label(params: &dyn ParamLookup, meta: &MetaDb, name: &str, label: &str) -> String {
    match (hold_of(params, name), params.value(name)) {
        (None, Some(v)) => format!("{label}: {}", bits_text(meta, name, v)),
        _ => label.to_string(),
    }
}

/// I valori calcolati, con il perché di ognuno, per l'elenco della pagina.
fn computed_lines(
    meta: &MetaDb,
    values: &[(String, f32)],
    has_min: bool,
) -> Vec<(String, String, &'static str)> {
    values
        .iter()
        .map(|(name, v)| {
            let why = match (name.as_str(), has_min) {
                (FREQ, false) => "la frequenza in hover che hai scritto",
                (FREQ, true) => "la frequenza minima che hai scritto",
                (BANDWIDTH, _) => "metà della frequenza in hover",
                (REFERENCE, false) => "la spinta in hover letta dalla scheda",
                (REFERENCE, true) => "spinta in hover × (minima ÷ hover)²",
                (MODE, _) => "il centro del notch segue i gas",
                (ENABLE, _) => "notch acceso",
                (OPTIONS, _) => "bit «EnableOnAllIMUs» acceso, gli altri restano",
                _ => "",
            };
            let shown = if name == OPTIONS {
                format!(
                    "{} ({})",
                    value_text(meta, name, *v),
                    bits_text(meta, name, *v)
                )
            } else {
                value_text(meta, name, *v)
            };
            (name.clone(), shown, why)
        })
        .collect()
}

// ---- Lo stato letto in un giro ----

/// Quello che la pagina legge dallo stato condiviso in un giro: i suoi parametri
/// solo a collegamento `Connected` (senza, sono «non letti», mai vecchi).
struct Snap {
    /// Il collegamento è `Connected`: solo allora si può chiedere una rilettura.
    connected: bool,
    params: ParamCopy,
}

impl Snap {
    fn read(s: &Shared) -> Snap {
        let connected = s.link.state == LinkState::Connected;
        Snap {
            connected,
            params: if connected {
                ParamCopy::of(&s.params, READ.into_iter().map(str::to_string))
            } else {
                ParamCopy::default()
            },
        }
    }
}

/// La pagina: i due campi in Hz come scritti, l'hover confermato dall'operatore e
/// l'ultima proposta, che il pannello «Proposta» tiene d'occhio.
pub struct Notch {
    proposer: Proposer,
    wanted: Vec<(String, f32)>,
    hover_text: String,
    min_text: String,
    /// La spinta letta per cui l'operatore ha detto di aver fatto l'hover:
    /// cambiando il valore letto l'osservazione non vale più.
    confirmed: Option<f32>,
}

/// Che cosa un giro della pagina ha chiesto.
#[derive(Default)]
struct Asked {
    propose: Option<Vec<(String, f32)>>,
    reread: bool,
}

impl Notch {
    pub fn new() -> Notch {
        Notch {
            proposer: Proposer::default(),
            wanted: Vec::new(),
            hover_text: String::new(),
            min_text: String::new(),
            confirmed: None,
        }
    }

    /// Manda ai Parametri `wanted` e lo tiene per il pannello della proposta.
    fn propose(&mut self, cx: &mut PageCx, wanted: Vec<(String, f32)>) {
        self.proposer.propose(cx, TITLE, &wanted);
        self.wanted = wanted;
    }

    /// La pagina dentro la sua barra di scorrimento, su quello che si è letto.
    /// Righe, proposta e riavvio passano da `show` (`config_ui::Show`): dal vivo
    /// `FromGcs`, nelle prove con i fatti fissati.
    fn scrolled(&mut self, ui: &mut Ui, cx: &mut PageCx, snap: &Snap, show: &mut dyn Show) {
        ScrollArea::vertical()
            .auto_shrink([false, false])
            .show_settled(ui, |ui| self.body(ui, cx, snap, show));
    }

    fn body(&mut self, ui: &mut Ui, cx: &mut PageCx, snap: &Snap, show: &mut dyn Show) {
        ui.spacing_mut().item_spacing.y = PANEL_GAP;
        piece_header(ui, cx, ID);
        let piece_done = cx
            .pieces
            .and_then(|p| p.iter().find(|r| r.id == ID))
            .is_some_and(|r| r.status == PieceStatus::Done);
        let (current, done) = steps_state(&snap.params, self.confirmed, piece_done);
        step_map(ui, cx.tokens, &STEPS, current, &done);
        let mut asked = Asked::default();
        match layout(ui.available_width()) {
            calib_ui::CalLayout::Side { main } => {
                ui.horizontal_top(|ui| {
                    ui.spacing_mut().item_spacing.x = PANEL_GAP;
                    ui.vertical(|ui| {
                        ui.set_width(main);
                        ui.spacing_mut().item_spacing.y = PANEL_GAP;
                        asked = self.main_column(ui, cx, snap, show);
                    });
                    ui.vertical(|ui| {
                        ui.set_width(ui.available_width());
                        ui.spacing_mut().item_spacing.y = PANEL_GAP;
                        self.side_column(ui, cx, show);
                    });
                });
            }
            calib_ui::CalLayout::Stacked => {
                asked = self.main_column(ui, cx, snap, show);
                self.side_column(ui, cx, show);
            }
        }
        if asked.reread {
            cx.gcs.send(Command::RequestParams);
        }
        if let Some(wanted) = asked.propose {
            self.propose(cx, wanted);
        }
    }

    /// I tre passi.
    fn main_column(&mut self, ui: &mut Ui, cx: &PageCx, snap: &Snap, show: &mut dyn Show) -> Asked {
        let prepare = prepare_panel(ui, cx, snap, show);
        let hover_reread = self.hover_panel(ui, cx, snap, show);
        let set = self.set_panel(ui, cx, snap, show);
        Asked {
            propose: prepare.propose.or(set),
            reread: prepare.reread || hover_reread,
        }
    }

    /// La proposta di adesso e il riavvio.
    fn side_column(&mut self, ui: &mut Ui, cx: &mut PageCx, show: &mut dyn Show) {
        if !self.wanted.is_empty() {
            let wanted = self.wanted.clone();
            show.proposal(&mut self.proposer, ui, cx, TITLE, &wanted);
        }
        show.reboot(ui, cx, &REBOOT_NAMES);
    }

    /// Passo 2: l'hover e il log, fuori da G-Controller, e la conferma dell'operatore.
    /// Dà se l'operatore ha chiesto di rileggere i parametri, per vedere la spinta in
    /// hover imparata in volo prima di confermare.
    fn hover_panel(&mut self, ui: &mut Ui, cx: &PageCx, snap: &Snap, show: &mut dyn Show) -> bool {
        let t = cx.tokens;
        let mut reread = false;
        let read = match hold_of(&snap.params, THRUST) {
            None => snap.params.value(THRUST),
            Some(_) => None,
        };
        if self.confirmed.is_some() && self.confirmed != read {
            self.confirmed = None;
        }
        widgets::titled_panel(
            ui,
            t,
            "Hover e log",
            "passo 2 di 3 · fuori da G-Controller, prova 11.4",
            |_| {},
            |ui| {
                widgets::panel_body(ui, 16, |ui| {
                    ui.spacing_mut().item_spacing.y = 10.0;
                    text(
                        ui,
                        t,
                        "Fai almeno un minuto di hover: la scheda impara la spinta in \
                         hover (MOT_HOVER_LEARN 2, impara e salva). Poi scarica il log e \
                         analizzalo con Filter Review, fra i WebTools di ArduPilot: la frequenza del \
                         rumore dei motori in hover, letta lì, si scrive nel passo 3.",
                    );
                    // Sempre qui, acceso o spento: non si sposta con quello che segue.
                    if action_button(
                        ui,
                        t,
                        REREAD_THRUST,
                        Some(Icon::Restart),
                        false,
                        (!snap.connected).then_some(NO_BOARD),
                    ) {
                        reread = true;
                    }
                    if let Some(v) = snap.params.value(LEARN).filter(|v| *v != 2.0) {
                        chip_line(
                            ui,
                            t,
                            (Icon::Alert, t.warn, ADVICE),
                            &format!(
                                "MOT_HOVER_LEARN è {}: per fidarsi della spinta in hover \
                                 serve 2 (con 0 non impara, con 1 non la salva)",
                                value_text(cx.meta, LEARN, v)
                            ),
                        );
                    }
                    note(
                        ui,
                        t,
                        "Dopo il volo rileggi i parametri, per confermare la spinta imparata \
                         in quel volo. La conferma vale solo per il valore letto in quel \
                         momento.",
                    );
                    ui.horizontal_wrapped(|ui| {
                        ui.spacing_mut().item_spacing.x = 10.0;
                        let label = RichText::new(HOVER_CHECK)
                            .font(Face::Semibold.font(13.0))
                            .color(t.tx);
                        if let Some(on) =
                            calib_ui::checkbox(ui, read.is_some(), self.confirmed.is_some(), label)
                        {
                            self.confirmed = if on { read } else { None };
                        }
                        calib_ui::procedure_tag(ui, t, TagKind::Operator);
                    });
                    if read.is_none() {
                        note(
                            ui,
                            t,
                            "La casella si usa con MOT_THST_HOVER letto dalla scheda.",
                        );
                    }
                });
                calib_ui::rule(ui, t);
                show.rows(
                    ui,
                    cx,
                    &[
                        ParamRow {
                            name: THRUST,
                            label: "Spinta in hover, imparata in volo solo se hai fatto l'hover",
                            recommended: None,
                            tag: None,
                        },
                        ParamRow {
                            name: LEARN,
                            label: "Apprendimento della spinta in hover: 2 impara e salva",
                            recommended: None,
                            tag: None,
                        },
                    ],
                );
            },
        );
        reread
    }

    /// Passo 3: le frequenze del log, i valori calcolati e «Proponi il notch».
    /// Dà i valori da proporre se il pulsante è premuto.
    fn set_panel(
        &mut self,
        ui: &mut Ui,
        cx: &PageCx,
        snap: &Snap,
        show: &mut dyn Show,
    ) -> Option<Vec<(String, f32)>> {
        let t = cx.tokens;
        let params = &snap.params;
        let hover = parse_hz(&self.hover_text);
        let min = parse_hz(&self.min_text);
        let group = group_state(params);
        let thrust = thrust_for_notch(params, self.confirmed);
        let rows = set_conditions(params, &group, thrust, hover, min);
        let blocker = blocked_by(&rows);
        let inputs = match (&blocker, thrust, hover, params.value(OPTIONS)) {
            (None, Ok(hover_thrust), Field::Value(hover_hz), Some(opts)) => Some(NotchInputs {
                hover_hz,
                min_hz: match min {
                    Field::Value(m) => Some(m),
                    _ => None,
                },
                hover_thrust,
                opts,
            }),
            _ => None,
        };
        let (values, error) = match inputs.as_ref().map(|i| (proposal(i), i.min_hz.is_some())) {
            Some((Ok(v), has_min)) => (Some((v, has_min)), None),
            Some((Err(e), _)) => (None, Some(e)),
            None => (None, None),
        };
        let block = match (&error, &values) {
            (Some(_), _) => Some("Correggi i valori scritti".to_string()),
            (None, Some((v, _))) => propose_block(&plan(v, params)).map(str::to_string),
            (None, None) => blocker,
        };
        let mut ask = None;
        widgets::titled_panel(
            ui,
            t,
            "Imposta",
            "passo 3 di 3 · frequenze dal log, valori calcolati",
            |_| {},
            |ui| {
                widgets::panel_body(ui, 16, |ui| {
                    ui.spacing_mut().item_spacing.y = 10.0;
                    note(ui, t, RULE);
                    let labels = [HOVER_LABEL, MIN_LABEL];
                    let label_w = labels
                        .iter()
                        .map(|l| fields::text_width(ui, hz_label(t, l)))
                        .fold(0.0, f32::max);
                    hz_field(
                        ui,
                        t,
                        (HOVER_LABEL, label_w),
                        &mut self.hover_text,
                        hover,
                        0,
                    );
                    hz_field(ui, t, (MIN_LABEL, label_w), &mut self.min_text, min, 1);
                    if let Some(e) = error {
                        chip_line(
                            ui,
                            t,
                            (Icon::Alert, t.warn, "Da correggere"),
                            &e.to_string(),
                        );
                    }
                });
                calib_ui::rule(ui, t);
                condition_rows(ui, t, &rows);
                calib_ui::rule(ui, t);
                widgets::panel_body(ui, 16, |ui| {
                    ui.add_space(10.0);
                    ui.spacing_mut().item_spacing.y = 10.0;
                    if let Some((v, has_min)) = &values {
                        for (name, shown, why) in computed_lines(cx.meta, v, *has_min) {
                            computed_line(ui, t, &name, &shown, why);
                        }
                    }
                    if action_button(
                        ui,
                        t,
                        PROPOSE_NOTCH,
                        Some(Icon::Params),
                        block.is_none(),
                        block.as_deref(),
                    ) {
                        ask = values.map(|(v, _)| v);
                    }
                });
                calib_ui::rule(ui, t);
                show.rows(
                    ui,
                    cx,
                    &[
                        ParamRow {
                            name: OPTIONS,
                            label: &bits_label(params, cx.meta, OPTIONS, "Opzioni del notch"),
                            recommended: None,
                            tag: None,
                        },
                        ParamRow {
                            name: HARMONICS,
                            label: &bits_label(
                                params,
                                cx.meta,
                                HARMONICS,
                                "Armoniche filtrate (non si toccano)",
                            ),
                            recommended: None,
                            tag: None,
                        },
                        ParamRow {
                            name: ATTENUATION,
                            label: "Attenuazione, in dB (non si tocca)",
                            recommended: None,
                            tag: None,
                        },
                        ParamRow {
                            name: FLOOR_RATIO,
                            label: "Rapporto minimo del centro: 1 non lo porta sotto FREQ",
                            recommended: None,
                            tag: None,
                        },
                        ParamRow {
                            name: LOG_OPTIONS,
                            label: &bits_label(
                                params,
                                cx.meta,
                                LOG_OPTIONS,
                                "Come si campiona il log (non si tocca)",
                            ),
                            recommended: None,
                            tag: None,
                        },
                    ],
                );
                widgets::panel_body(ui, 16, |ui| {
                    ui.add_space(8.0);
                    note(
                        ui,
                        t,
                        "I nomi dei bit sono quelli del firmware, senza traduzione.",
                    );
                });
            },
        );
        ask
    }
}

/// Le condizioni di «Proponi il notch»: quello che manca, per nome.
fn set_conditions(
    params: &dyn ParamLookup,
    group: &Group,
    thrust: Result<f32, ThrustBlock>,
    hover: Field,
    min: Field,
) -> Vec<Condition> {
    let (group_ok, group_value) = match group {
        Group::On => (Some(true), "presenti sulla scheda".to_string()),
        Group::Off => (
            Some(false),
            "notch spento: si accende nel passo 1".to_string(),
        ),
        Group::Missing(names) => (
            Some(false),
            format!("assenti: {}. {MISSING_HINT}", names.join(", ")),
        ),
        Group::Unknown(name, h) => (None, format!("{name} {}", hold_words(*h, false))),
    };
    let (thrust_ok, thrust_value) = match (hold_of(params, THRUST), params.value(THRUST)) {
        (None, Some(v)) => (Some(true), it_num(v)),
        (Some(h), _) => (None, format!("{THRUST} {}", hold_words(h, false))),
        (None, None) => (None, MISSING.to_string()),
    };
    let confirmed = match thrust {
        Ok(_) => Some(true),
        Err(ThrustBlock::NotConfirmed) => Some(false),
        Err(ThrustBlock::Unknown(_)) => None,
    };
    let ratio = match (hold_of(params, FLOOR_RATIO), params.value(FLOOR_RATIO)) {
        (None, Some(v)) => (Some(v == 1.0), it_num(v)),
        (Some(h), _) => (None, format!("{FLOOR_RATIO} {}", hold_words(h, false))),
        (None, None) => (None, MISSING.to_string()),
    };
    vec![
        Condition {
            ok: group_ok,
            label: "Parametri del notch sulla scheda".to_string(),
            value: group_value,
            source: "scheda",
            note: None,
            advice: false,
        },
        Condition {
            ok: thrust_ok,
            label: "Spinta in hover letta".to_string(),
            value: thrust_value,
            source: "scheda",
            note: None,
            advice: false,
        },
        Condition {
            ok: confirmed,
            label: "Hover fatto con questo peso".to_string(),
            value: if confirmed == Some(true) {
                "sì"
            } else {
                "non confermato"
            }
            .to_string(),
            source: "passo 2",
            note: Some(TagKind::Operator.text()),
            advice: false,
        },
        Condition {
            ok: Some(matches!(hover, Field::Value(_))),
            label: "Frequenza in hover scritta".to_string(),
            value: field_value(hover, "da scrivere"),
            source: "dal log",
            note: Some(TagKind::Operator.text()),
            advice: false,
        },
        Condition {
            ok: Some(!matches!(min, Field::Bad(_))),
            label: "Frequenza minima, se la scrivi, valida".to_string(),
            value: field_value(min, "non scritta"),
            source: "dal log",
            note: Some(TagKind::Operator.text()),
            advice: false,
        },
        Condition {
            ok: ratio.0,
            label: "INS_HNTCH_FM_RAT a 1: il centro non scende sotto FREQ".to_string(),
            value: ratio.1,
            source: "scheda",
            note: None,
            advice: true,
        },
    ]
}

/// Il valore di un campo per la riga della condizione.
fn field_value(f: Field, empty: &str) -> String {
    match f {
        Field::Empty => empty.to_string(),
        Field::Bad(why) => why.to_string(),
        Field::Value(v) => format!("{} Hz", it_num(v)),
    }
}

/// Le etichette dei due campi in Hz.
const HOVER_LABEL: &str = "Frequenza in hover";
const MIN_LABEL: &str = "Frequenza minima, facoltativa";

fn hz_label(t: &Tokens, label: &str) -> RichText {
    RichText::new(label).font(Face::Body.font(13.0)).color(t.tx)
}

/// Un campo in Hz con la sua etichetta, nella colonna larga `label_w`, e sotto, se
/// scritto male, il motivo.
fn hz_field(
    ui: &mut Ui,
    t: &Tokens,
    (label, label_w): (&str, f32),
    field: &mut String,
    parsed: Field,
    i: usize,
) {
    ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing.x = 10.0;
        fields::cell(ui, label_w, hz_label(t, label), false);
        let invalid = matches!(parsed, Field::Bad(_));
        fields::text_field(ui, t, field, ("notch-hz", i), "", invalid);
        ui.label(RichText::new("Hz").font(Face::Body.font(12.5)).color(t.tx2));
        calib_ui::procedure_tag(ui, t, TagKind::Operator);
    });
    if let Field::Bad(why) = parsed {
        chip_line(ui, t, (Icon::Alert, t.warn, "Da correggere"), why);
    }
}

/// Una riga dell'elenco dei valori calcolati: nome, valore e perché.
fn computed_line(ui: &mut Ui, t: &Tokens, name: &str, shown: &str, why: &str) {
    let mut job = egui::text::LayoutJob::default();
    job.wrap.max_width = ui.available_width();
    job.append(
        name,
        0.0,
        egui::TextFormat::simple(Face::Semibold.font(13.0), t.tx),
    );
    job.append(
        &format!("  {shown}"),
        0.0,
        egui::TextFormat::simple(Face::Num.font(13.0), t.tgt),
    );
    job.append(
        &format!(" · {why}"),
        0.0,
        egui::TextFormat::simple(Face::Body.font(12.0), t.tx2),
    );
    ui.add(Label::new(job).wrap());
}

/// Passo 1: accensione, log e rilettura. Dà la proposta e la richiesta di rilettura.
fn prepare_panel(ui: &mut Ui, cx: &PageCx, snap: &Snap, show: &mut dyn Show) -> Asked {
    let t = cx.tokens;
    let params = &snap.params;
    let group = group_state(params);
    let wanted: Vec<(String, f32)> = enable_step().into_iter().chain(log_step()).collect();
    let block = propose_block(&plan(&wanted, params));
    let mut asked = Asked::default();
    widgets::titled_panel(
        ui,
        t,
        "Prepara",
        "passo 1 di 3 · accensione e log dei campioni grezzi",
        |_| {},
        |ui| {
            widgets::panel_body(ui, 16, |ui| {
                ui.spacing_mut().item_spacing.y = 10.0;
                text(
                    ui,
                    t,
                    "Il notch si accende con INS_HNTCH_ENABLE; gli altri suoi parametri \
                     compaiono alla rilettura o, se no, solo dopo il riavvio della scheda. \
                     INS_LOG_BAT_MASK fa registrare nel log i campioni grezzi dei \
                     giroscopi, da guardare nel passo 2. Per il campionamento \
                     veloce dei giroscopi (INS_GYRO_RATE) il profilo consiglia 1, cioè 2 kHz.",
                );
            });
            calib_ui::rule(ui, t);
            show.rows(
                ui,
                cx,
                &[
                    ParamRow {
                        name: GYRO_RATE,
                        label: "Campionamento dei giroscopi: 1 è 2 kHz",
                        recommended: cx.profile.recommended_for(GYRO_RATE),
                        tag: None,
                    },
                    ParamRow {
                        name: ENABLE,
                        label: "Filtro notch armonico acceso",
                        recommended: None,
                        tag: None,
                    },
                    ParamRow {
                        name: LOG_MASK,
                        label: &bits_label(
                            params,
                            cx.meta,
                            LOG_MASK,
                            "Campioni grezzi nel log, per IMU",
                        ),
                        recommended: None,
                        tag: None,
                    },
                ],
            );
            calib_ui::rule(ui, t);
            widgets::panel_body(ui, 16, |ui| {
                ui.add_space(10.0);
                ui.spacing_mut().item_spacing.y = 10.0;
                if action_button(
                    ui,
                    t,
                    PROPOSE_PREPARE,
                    Some(Icon::Params),
                    block.is_none(),
                    block,
                ) {
                    asked.propose = Some(wanted.clone());
                }
                // Il pulsante sta sopra la riga di stato, che va a capo con i nomi
                // assenti: il clic che riesce cambia la riga e non sposta il pulsante.
                let missing = matches!(group, Group::Missing(_));
                let none = "Niente da rileggere: nessun parametro del notch manca";
                if action_button(
                    ui,
                    t,
                    REREAD,
                    Some(Icon::Restart),
                    false,
                    (!missing).then_some(none),
                ) {
                    asked.reread = true;
                }
                group_line(ui, t, &group);
            });
        },
    );
    asked
}

/// Dove sono i parametri del notch, a parole e con la pastiglia.
fn group_line(ui: &mut Ui, t: &Tokens, group: &Group) {
    match group {
        Group::On => chip_line(
            ui,
            t,
            (Icon::Check, t.ok, "Presenti"),
            "I parametri del notch sono sulla scheda",
        ),
        Group::Off => chip_line(
            ui,
            t,
            (Icon::Info, t.off, "Spento"),
            "Il notch è spento: i suoi parametri non ci sono finché non si accende",
        ),
        Group::Missing(names) => chip_line(
            ui,
            t,
            (Icon::Alert, t.warn, "Assenti"),
            &format!(
                "Il notch è acceso, ma sulla scheda mancano: {}. {MISSING_HINT}",
                names.join(", ")
            ),
        ),
        Group::Unknown(name, h) => chip_line(
            ui,
            t,
            (Icon::Dash, t.off, MISSING),
            &format!("{name} {}", hold_words(*h, false)),
        ),
    }
}

/// Un testo del corpo, che va a capo.
fn text(ui: &mut Ui, t: &Tokens, s: &str) {
    ui.add(Label::new(RichText::new(s).font(Face::Body.font(13.0)).color(t.tx)).wrap());
}

/// Un testo secondario, che va a capo.
fn note(ui: &mut Ui, t: &Tokens, s: &str) {
    ui.add(Label::new(RichText::new(s).font(Face::Body.font(12.5)).color(t.tx2)).wrap());
}

impl Default for Notch {
    fn default() -> Self {
        Self::new()
    }
}

impl Page for Notch {
    fn id(&self) -> &'static str {
        ID
    }

    fn title(&self) -> &'static str {
        TITLE
    }

    fn ui(&mut self, ui: &mut Ui, cx: &mut PageCx) {
        let snap = cx.gcs.read(Snap::read);
        self.scrolled(ui, cx, &snap, &mut FromGcs);
    }
}
