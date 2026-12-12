//! La scheda «Pulsanti» della pagina del joypad: il disegno del joypad con le luci dei
//! pulsanti dallo stato vero del joypad e i richiami di ogni pulsante (azione, gesto,
//! tempo), le corone delle tenute in corso dall'avanzamento che il runtime pubblica,
//! l'ultimo gesto riconosciuto, la prova a secco e l'elenco delle azioni con il loro gesto.
//!
//! I gesti, i tempi e le regole sono del nucleo (`gc_core::pilot::gestures`): la scheda li
//! mostra. Un gesto si cambia come le curve: «Cambia», il comando premuto sul joypad, il
//! tipo di gesto fra quelli che `allowed` ammette, la bozza con i problemi di `validate`,
//! la conferma che dice prima che cosa succede alla prova al banco, e il salvataggio dal
//! runtime (`PilotHandle::save_buttons`), che rivalida e rifiuta con il motivo.

use std::sync::mpsc::Receiver;
use std::time::{Duration, Instant};

use eframe::egui::{
    pos2, vec2, Key, Label, Modifiers, Rect, Response, RichText, Sense, Shape, Stroke, Ui, Vec2,
};
use gc_core::pilot::config::{ConfigError, PadConfig};
use gc_core::pilot::gestures::{allowed, default_map, hold_time, validate, MapIssue, COMBO_WINDOW};
use gc_core::pilot::runtime::{PilotHandle, PilotStatus};
use gc_core::pilot::{
    Action, Binding, ButtonEdge, ButtonMap, FlightMode, Gesture, GestureKind, Intent, PadButton,
    PadHealth, PadStyle, CAPTURE_TIMEOUT,
};

use super::curves::{
    capture_hint, in_thread, no_config, BenchTexts, EditFlow, Proposal, NEEDS_LIVE_PAD, READ_ONLY,
    SAVING,
};
use super::drawing::{
    callout_layout, draw_hold_ring, draw_ignored_ring, draw_pad, geometry, label_in, side_buttons,
    uncrossed, CalloutLayout, UNIT,
};
use super::sticks::{body_text, caps, cell, num_text, num_width, MOVING_REPAINT};
use super::JoypadView;
use crate::calib_ui::{self, TagKind};
use crate::fmt::{self, MISSING};
use crate::pages::PageCx;
use crate::theme::{Face, Tokens};
use crate::widgets::{self, Icon, CHIP_HEIGHT, PANEL_GAP};

/// I testi della scheda.
pub const PAD_NOTE: &str =
    "luci dal joypad vero; i gesti si riconoscono da attivato e a secco, dove non agiscono";
pub const PRESSED: &str = "premuto";
/// La parola di un pulsante giù che il motore dei gesti ignora fino al rilascio.
pub const IGNORED: &str = "ignorato";
/// La frase di un pulsante ignorato fino al rilascio, nella scheda e nello stato del joypad.
pub const RELEASE_AGAIN: &str = "premuto, ignorato: rilascia e ripremi";
pub const IGNORED_ROW: &str = "Pulsanti ignorati";
/// Accanto all'ultimo gesto riconosciuto nella prova a secco, che non ha agito.
pub const DRY_MARK: &str = "(a secco)";
pub const HELD: &str = "tenuto";
pub const NO_ACTION: &str = "nessuna azione";
pub const NO_GESTURE: &str = "nessun gesto";
pub const IN_PROGRESS: &str = "Gesto in corso";
pub const LAST_GESTURE: &str = "Ultimo gesto riconosciuto";
pub const DRY_RUN: &str = "Prova a secco";
pub const DRY_RUN_STOP: &str = "Ferma la prova a secco";
pub const DRY_RUN_ON: &str = "Prova a secco in corso: il joypad non manda niente";
pub const DRY_RUN_NOTE: &str =
    "La prova a secco non manda niente alla scheda, né MANUAL_CONTROL né i comandi dei gesti";
pub const CHANGE: &str = "Cambia";
pub const REMOVE: &str = "Togli";
pub const CANCEL: &str = "Annulla";
pub const PRESS_PROMPT: &str = "Premi il comando sul joypad: un pulsante, o due insieme";
pub const RESET: &str = "Ripristina i predefiniti";
pub const ALREADY_DEFAULT: &str = "è già la mappa predefinita";
pub const HAS_ISSUES: &str = "la mappa ha dei problemi";
pub const BLOCKS: &str = "Blocca";
pub const BUSY: &str = "c'è già un comando da premere o da scegliere";
pub const TIMES: &str = "Tempi delle tenute e delle combinazioni:";
/// Le frasi sulla prova al banco della scheda (decisione 9 del piano).
pub const BENCH_WILL_REDO: &str = "La prova al banco andrà rifatta: i gesti di Spegni i motori, \
     Arma / disarma e Riprendi il comando sono nell'impronta della prova";
pub const BENCH_STAYS: &str =
    "La prova al banco resta valida: i gesti cambiati non sono nell'impronta della prova";
pub const BENCH_UNCHANGED: &str =
    "La prova al banco non cambia con questa modifica: i gesti cambiati non sono nell'impronta";
pub const BUTTONS_BENCH: BenchTexts = BenchTexts {
    will_redo: BENCH_WILL_REDO,
    stays: BENCH_STAYS,
    unchanged: BENCH_UNCHANGED,
};

/// La chiave del sì nella guardia.
const KEY_CONFIRM: &str = "pulsanti-applica";

/// Il comando premuto sul joypad per un gesto nuovo.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Capture {
    /// Ancora niente, o la prima pressione aspetta la seconda.
    Pending,
    One(PadButton),
    Two(PadButton, PadButton),
    /// Niente premuto per `CAPTURE_TIMEOUT`.
    Cancelled,
}

/// Il comando dai fronti `edges` dei pulsanti dall'istante `started`: la prima pressione;
/// un altro pulsante premuto entro `COMBO_WINDOW` (300 ms, la finestra delle combinazioni
/// del nucleo) ne fa due. Niente per `CAPTURE_TIMEOUT` (5 s) annulla.
pub fn capture_from_edges(edges: &[ButtonEdge], started: Instant, now: Instant) -> Capture {
    let mut presses = edges.iter().filter(|e| e.pressed && e.at >= started);
    let Some(first) = presses.next() else {
        return if now.saturating_duration_since(started) >= CAPTURE_TIMEOUT {
            Capture::Cancelled
        } else {
            Capture::Pending
        };
    };
    match presses.find(|e| e.button != first.button) {
        Some(second) if second.at.saturating_duration_since(first.at) <= COMBO_WINDOW => {
            Capture::Two(first.button, second.button)
        }
        _ if now.saturating_duration_since(first.at) > COMBO_WINDOW => Capture::One(first.button),
        _ => Capture::Pending,
    }
}

/// I secondi di una durata, «1 s» o «1,5 s».
pub fn secs_text(d: Duration) -> String {
    let s = d.as_secs_f64();
    if s.fract() == 0.0 {
        format!("{s:.0} s")
    } else {
        format!("{} s", fmt::num(Some(s), 1))
    }
}

/// Il gesto in breve, per le righe di quello che cambia.
fn short_gesture(g: Option<&Gesture>, style: Option<PadStyle>) -> String {
    let l = |b: PadButton| label_in(b, style);
    match g {
        None => NO_GESTURE.to_string(),
        Some(Gesture::Press(b)) => l(*b),
        Some(Gesture::DoublePress(b)) => format!("doppia {}", l(*b)),
        Some(Gesture::Hold(b)) => format!("{} tenuto", l(*b)),
        Some(Gesture::Combo(a, b)) => crate::fmt::together(&l(*a), &l(*b)),
    }
}

/// Il gesto per intero, con il tempo dove c'è.
pub fn gesture_text(a: &Action, g: Option<&Gesture>, style: Option<PadStyle>) -> String {
    let l = |b: PadButton| label_in(b, style);
    let time = secs_text(hold_time(a));
    match g {
        None => NO_GESTURE.to_string(),
        Some(Gesture::Press(b)) => format!("pressione di {}", l(*b)),
        Some(Gesture::DoublePress(b)) => format!("doppia pressione di {}", l(*b)),
        Some(Gesture::Hold(b)) => format!("{} tenuto {time}", l(*b)),
        Some(Gesture::Combo(x, y)) => {
            format!("{}, {time}", crate::fmt::together(&l(*x), &l(*y)))
        }
    }
}

/// I gesti di un'azione nella mappa, nell'ordine della mappa: di norma uno, ma una mappa
/// scritta a mano può darne di più.
fn gestures_of(m: &ButtonMap, a: &Action) -> Vec<Gesture> {
    m.bindings
        .iter()
        .filter(|b| &b.action == a)
        .map(|b| b.gesture)
        .collect()
}

/// I gesti in breve, uniti con «e»; nessuno: «nessun gesto».
fn short_gestures(gs: &[Gesture], style: Option<PadStyle>) -> String {
    if gs.is_empty() {
        return short_gesture(None, style);
    }
    gs.iter()
        .map(|g| short_gesture(Some(g), style))
        .collect::<Vec<_>>()
        .join(" e ")
}

/// Quello che cambia da `old` a `new`, una riga per azione con tutti i suoi gesti:
/// «Modo Loiter: Y → Touchpad». Le scritte dei pulsanti sono quelle dell'aspetto `style`
/// (le due senza un joypad).
pub fn diff_maps(old: &ButtonMap, new: &ButtonMap, style: Option<PadStyle>) -> Vec<String> {
    let mut actions: Vec<&Action> = Vec::new();
    for b in old.bindings.iter().chain(&new.bindings) {
        if !actions.contains(&&b.action) {
            actions.push(&b.action);
        }
    }
    actions
        .into_iter()
        .filter_map(|a| {
            let (x, y) = (gestures_of(old, a), gestures_of(new, a));
            (x != y).then(|| {
                format!(
                    "{}: {} → {}",
                    a.name(),
                    short_gestures(&x, style),
                    short_gestures(&y, style)
                )
            })
        })
        .collect()
}

/// Il nome del tipo di gesto, sui pulsanti della scelta.
pub fn kind_label(k: GestureKind) -> &'static str {
    match k {
        GestureKind::Press => "Pressione",
        GestureKind::DoublePress => "Doppia pressione",
        GestureKind::Hold => "Tenuta",
        GestureKind::Combo => "Combinazione",
    }
}

/// I gesti che il comando premuto può dare all'azione, fra quelli che `allowed` ammette;
/// se nessuno, il motivo con le parole del nucleo (`MapIssue::NotAllowed`).
pub fn choices(a: &Action, c: Capture) -> Result<Vec<Gesture>, String> {
    let kinds = allowed(a);
    let (out, tried) = match c {
        Capture::One(b) => (
            kinds
                .iter()
                .filter_map(|k| match k {
                    GestureKind::Press => Some(Gesture::Press(b)),
                    GestureKind::DoublePress => Some(Gesture::DoublePress(b)),
                    GestureKind::Hold => Some(Gesture::Hold(b)),
                    GestureKind::Combo => None,
                })
                .collect::<Vec<_>>(),
            Gesture::Press(b),
        ),
        Capture::Two(x, y) => (
            if kinds.contains(&GestureKind::Combo) {
                vec![Gesture::Combo(x, y)]
            } else {
                Vec::new()
            },
            Gesture::Combo(x, y),
        ),
        Capture::Pending | Capture::Cancelled => return Ok(Vec::new()),
    };
    if out.is_empty() {
        let b = Binding {
            action: a.clone(),
            gesture: tried,
        };
        Err(MapIssue::NotAllowed(b).text())
    } else {
        Ok(out)
    }
}

/// Le azioni dell'elenco: le obbligatorie, i modi, Cine / Normale, il decollo, le funzioni
/// ausiliarie del profilo e ogni altra azione che le mappe `maps` hanno.
pub fn all_actions(aux: &[Action], maps: &[&ButtonMap]) -> Vec<Action> {
    let mut out = vec![
        Action::Kill,
        Action::ArmDisarm,
        Action::Resume,
        Action::Takeoff,
    ];
    out.extend(FlightMode::ALL.into_iter().map(Action::Mode));
    out.push(Action::DriveToggle);
    for a in aux.iter().chain(
        maps.iter()
            .flat_map(|m| m.bindings.iter().map(|b| &b.action)),
    ) {
        if !out.contains(a) {
            out.push(a.clone());
        }
    }
    out
}

/// Le azioni ausiliarie del profilo.
pub fn aux_actions(aux: &[gc_core::profile::AuxSpec]) -> Vec<Action> {
    aux.iter()
        .map(|x| Action::Aux {
            function: x.function,
            position: x.position,
        })
        .collect()
}

/// Cambia l'associazione dell'azione `a` con il gesto `old` (una riga dell'elenco) nel
/// gesto `new`, al suo posto nella mappa; `new` `None` la toglie, `old` `None` ne aggiunge
/// una.
fn set_binding(m: &mut ButtonMap, a: &Action, old: Option<Gesture>, new: Option<Gesture>) {
    let at = old.and_then(|o| {
        m.bindings
            .iter()
            .position(|b| &b.action == a && b.gesture == o)
    });
    match (at, new) {
        (Some(i), Some(g)) => {
            if let Some(b) = m.bindings.get_mut(i) {
                b.gesture = g;
            }
        }
        (Some(i), None) => {
            m.bindings.remove(i);
        }
        (None, Some(g)) => m.bindings.push(Binding {
            action: a.clone(),
            gesture: g,
        }),
        (None, None) => {}
    }
}

/// I pulsanti del joypad vivo, freschi; `None` senza un joypad vivo: il disegno è spento.
pub fn live_buttons(s: &PilotStatus) -> Option<u32> {
    s.snapshot
        .as_ref()
        .filter(|snap| snap.pad.is_some() && s.health == PadHealth::Alive)
        .map(|snap| snap.buttons)
}

/// Perché il disegno è spento, dalla salute del joypad.
pub fn no_pad_text(h: PadHealth) -> &'static str {
    match h {
        PadHealth::Absent => "Nessun joypad collegato: il disegno resta spento",
        PadHealth::Disconnected => "Joypad scollegato: il disegno resta spento",
        PadHealth::Stale | PadHealth::Silent | PadHealth::Alive => {
            "Il joypad non dà il segnale di vita: il disegno resta spento"
        }
    }
}

/// La percentuale di un avanzamento, «40 %».
fn pct_text(f: f32) -> String {
    format!("{} %", (f.clamp(0.0, 1.0) * 100.0).floor() as u32)
}

/// Le righe del richiamo di un pulsante: un'azione per riga con il gesto e il tempo, e se
/// almeno una ha un tempo.
fn callout_lines(m: &ButtonMap, b: PadButton, style: Option<PadStyle>) -> (Vec<String>, bool) {
    let mut timed = false;
    let lines = m
        .bindings
        .iter()
        .filter_map(|x| {
            let name = x.action.name();
            let time = secs_text(hold_time(&x.action));
            match x.gesture {
                Gesture::Press(p) if p == b => Some(format!("{name} · pressione")),
                Gesture::DoublePress(p) if p == b => Some(format!("{name} · doppia pressione")),
                Gesture::Hold(p) if p == b => {
                    timed = true;
                    Some(format!("{name} · tenuto {time}"))
                }
                Gesture::Combo(p, q) if p == b || q == b => {
                    timed = true;
                    let other = if p == b { q } else { p };
                    Some(format!("{name} · con {}, {time}", label_in(other, style)))
                }
                _ => None,
            }
        })
        .collect();
    (lines, timed)
}

/// Le tenute e le combinazioni in corso, dal runtime, sui pulsanti del gesto che il
/// runtime sta seguendo: il pulsante e l'avanzamento.
fn rings(s: &PilotStatus) -> Vec<(PadButton, f32)> {
    s.progress
        .iter()
        .flat_map(|p| {
            p.gesture
                .buttons()
                .into_iter()
                .map(move |b| (b, p.fraction))
        })
        .collect()
}

/// I pulsanti che il motore dei gesti ignora fino al rilascio (`PilotStatus::muted`), a
/// joypad vivo; senza, nessuno.
fn ignored(s: &PilotStatus) -> &[PadButton] {
    if live_buttons(s).is_some() {
        &s.muted
    } else {
        &[]
    }
}

/// La frase dei pulsanti ignorati fino al rilascio, con i loro nomi: «LB, RB · premuto,
/// ignorato: rilascia e ripremi»; `None` se non ce n'è. La dicono la scheda «Pulsanti» e lo
/// stato del joypad nella scheda «Volo».
pub fn ignored_text(s: &PilotStatus) -> Option<String> {
    let muted = ignored(s);
    if muted.is_empty() {
        return None;
    }
    let style = s
        .snapshot
        .as_ref()
        .and_then(|x| x.pad.as_ref())
        .map(|p| p.style);
    let names: Vec<String> = muted.iter().map(|b| label_in(*b, style)).collect();
    Some(format!("{} · {RELEASE_AGAIN}", names.join(", ")))
}

/// Il salvataggio e gli intenti verso il runtime. `PilotHandle` salva in un thread suo;
/// le prove li annotano.
pub trait ButtonControls {
    fn save_buttons(&self, m: ButtonMap) -> Receiver<Result<(), ConfigError>>;
    fn send(&self, i: Intent);
}

impl ButtonControls for PilotHandle {
    fn save_buttons(&self, m: ButtonMap) -> Receiver<Result<(), ConfigError>> {
        let pilot = self.clone();
        in_thread(move || pilot.save_buttons(m))
    }

    fn send(&self, i: Intent) {
        PilotHandle::send(self, i);
    }
}

/// Una riga dell'elenco delle azioni: l'azione e il suo gesto (`None`: nessun gesto).
type Row = (Action, Option<Gesture>);

/// «Cambia» in corso: la riga, l'ora, i pulsanti dell'ultimo giro e i fronti visti.
#[derive(Debug, Clone)]
struct Listening {
    row: Row,
    since: Instant,
    last: u32,
    edges: Vec<ButtonEdge>,
}

/// La scheda «Pulsanti».
pub struct ButtonsTab {
    /// La bozza: solo la mappa dei pulsanti con le modifiche non applicate.
    draft: Option<ButtonMap>,
    /// Il joypad (GUID) della bozza.
    pad: Option<String>,
    flow: EditFlow,
    listening: Option<Listening>,
    /// Il comando premuto che aspetta la scelta del tipo di gesto, per la riga.
    choice: Option<(Row, Capture)>,
    /// I pulsanti dell'ultimo giro: il ridisegno veloce solo quando cambiano.
    shown: Option<u32>,
    /// L'ora da cui contano i tempi dei giri.
    base: Instant,
}

impl Default for ButtonsTab {
    fn default() -> Self {
        Self::new()
    }
}

/// Quello che le parti della scheda leggono in un giro.
struct Look<'a> {
    stored: &'a PadConfig,
    shown: &'a ButtonMap,
    style: Option<PadStyle>,
    live: Option<u32>,
    read_only: bool,
}

impl ButtonsTab {
    pub fn new() -> Self {
        Self {
            draft: None,
            pad: None,
            flow: EditFlow::new(KEY_CONFIRM),
            listening: None,
            choice: None,
            shown: None,
            base: Instant::now(),
        }
    }

    /// L'esito del salvataggio, se è arrivato: vero se la configurazione è salvata.
    pub fn poll(&mut self) -> bool {
        let saved = self.flow.poll();
        if saved {
            self.draft = None;
        }
        saved
    }

    pub fn ui(&mut self, ui: &mut Ui, cx: &mut PageCx, v: &JoypadView) {
        let aux = aux_actions(&cx.profile.aux);
        self.draw(ui, cx.tokens, v, &aux, cx.pilot);
    }

    /// Il disegno, con le azioni ausiliarie `aux` del profilo e il runtime `ctl`.
    pub fn draw(
        &mut self,
        ui: &mut Ui,
        t: &Tokens,
        v: &JoypadView,
        aux: &[Action],
        ctl: &dyn ButtonControls,
    ) {
        self.flow.begin(ui);
        ui.spacing_mut().item_spacing.y = PANEL_GAP;
        let s = v.status;
        let at = self.base + Duration::from_secs_f64(ui.input(|i| i.time).max(0.0));
        let live = live_buttons(s);
        let changed = live != self.shown;
        self.shown = live;
        let Some(stored) = v.config else {
            self.forget();
            no_config(ui, t, s);
            return;
        };
        if self.pad.as_ref().is_some_and(|g| *g != stored.guid) {
            self.forget();
        }
        let blocker = s.config_edit_blocker().map(|e| e.to_string());
        if blocker.is_some() {
            self.listening = None;
            self.choice = None;
        }
        self.follow(ui, live, at);
        if changed || !s.progress.is_empty() || self.listening.is_some() || self.flow.saving() {
            ui.ctx().request_repaint_after(MOVING_REPAINT);
        }
        if let Some(why) = &blocker {
            widgets::notice(
                ui,
                t,
                t.tx2,
                Icon::Lock,
                &format!("Sola lettura: {why}"),
                false,
            );
        }
        let shown = self.draft.clone().unwrap_or_else(|| stored.buttons.clone());
        let look = Look {
            stored,
            shown: &shown,
            style: s
                .snapshot
                .as_ref()
                .and_then(|x| x.pad.as_ref())
                .map(|p| p.style),
            live,
            read_only: blocker.is_some(),
        };
        self.pad_panel(ui, t, s, &look, ctl);
        self.state(ui, t, s, &look, ctl);
        self.actions_panel(ui, t, &look, aux);
    }

    /// Via la bozza e quello che le sta attorno (un altro joypad, nessun joypad).
    fn forget(&mut self) {
        self.draft = None;
        self.pad = None;
        self.flow.forget();
        self.listening = None;
        self.choice = None;
    }

    /// La bozza, fatta dalla mappa salvata alla prima modifica.
    fn edit(&mut self, stored: &PadConfig) -> &mut ButtonMap {
        self.flow.outcome = None;
        self.pad = Some(stored.guid.clone());
        self.draft.get_or_insert_with(|| stored.buttons.clone())
    }

    /// Dopo una modifica: una bozza uguale alla mappa salvata non è una bozza.
    fn settle(&mut self, stored: &PadConfig) {
        if self.draft.as_ref() == Some(&stored.buttons) {
            self.draft = None;
            self.flow.ask = false;
        }
    }

    /// «Cambia» in corso: i fronti dei pulsanti del joypad vivo, fino al comando; Esc,
    /// `CAPTURE_TIMEOUT` o il joypad che smette di essere vivo lo annullano.
    fn follow(&mut self, ui: &mut Ui, live: Option<u32>, at: Instant) {
        let Some(l) = self.listening.as_mut() else {
            return;
        };
        let escape = ui.input_mut(|i| i.consume_key(Modifiers::NONE, Key::Escape));
        let Some(mask) = live.filter(|_| !escape) else {
            self.listening = None;
            return;
        };
        for b in PadButton::ALL {
            if (mask ^ l.last) & b.bit() != 0 {
                l.edges.push(ButtonEdge {
                    button: b,
                    pressed: mask & b.bit() != 0,
                    at,
                });
            }
        }
        l.last = mask;
        match capture_from_edges(&l.edges, l.since, at) {
            Capture::Pending => {}
            Capture::Cancelled => self.listening = None,
            got => {
                self.choice = Some((l.row.clone(), got));
                self.listening = None;
            }
        }
    }

    /// Il pannello del disegno: i richiami, le corone, il gesto in corso, l'ultimo
    /// riconosciuto e la prova a secco.
    fn pad_panel(
        &mut self,
        ui: &mut Ui,
        t: &Tokens,
        s: &PilotStatus,
        l: &Look,
        ctl: &dyn ButtonControls,
    ) {
        widgets::titled_panel(
            ui,
            t,
            "Il joypad",
            PAD_NOTE,
            |_| {},
            |ui| {
                widgets::panel_body(ui, 14, |ui| {
                    ui.spacing_mut().item_spacing.y = 10.0;
                    if l.live.is_none() {
                        widgets::notice(ui, t, t.tx2, Icon::Dash, no_pad_text(s.health), false);
                    }
                    pad_drawing(ui, t, s, l);
                    progress_row(ui, t, s);
                    ui.horizontal_wrapped(|ui| {
                        ui.add(Label::new(caps(t, IGNORED_ROW)));
                        let text = ignored_text(s);
                        ui.add(Label::new(body_text(t, text.as_deref().unwrap_or(MISSING))).wrap());
                    });
                    ui.horizontal_wrapped(|ui| {
                        ui.add(Label::new(caps(t, LAST_GESTURE)));
                        let last = s.last_gesture.as_ref().map(|g| {
                            if g.dry {
                                format!("{} {DRY_MARK}", g.action.name())
                            } else {
                                g.action.name()
                            }
                        });
                        ui.add(Label::new(body_text(t, last.as_deref().unwrap_or(MISSING))));
                    });
                    if s.dry_run {
                        widgets::notice(ui, t, t.acc, Icon::Alert, DRY_RUN_ON, false);
                        if calib_ui::action_button(ui, t, DRY_RUN_STOP, None, false, None) {
                            ctl.send(Intent::DryRun(false));
                        }
                    } else if calib_ui::action_button(
                        ui,
                        t,
                        DRY_RUN,
                        None,
                        false,
                        s.dry_run_blocker.as_deref(),
                    ) {
                        ctl.send(Intent::DryRun(true));
                    }
                    ui.add(
                        Label::new(
                            RichText::new(DRY_RUN_NOTE)
                                .font(Face::Body.font(12.5))
                                .color(t.tx2),
                        )
                        .wrap(),
                    );
                });
            },
        );
    }

    /// Il pannello della modifica, con «Ripristina i predefiniti» nella riga dei pulsanti.
    fn state(
        &mut self,
        ui: &mut Ui,
        t: &Tokens,
        s: &PilotStatus,
        l: &Look,
        ctl: &dyn ButtonControls,
    ) {
        let stored = l.stored;
        let draft = self.draft.clone();
        let applied = draft.as_ref().map(|d| PadConfig {
            buttons: d.clone(),
            ..stored.clone()
        });
        let issues = !validate(l.shown).is_empty();
        let p = Proposal {
            stored,
            note: "un gesto cambia nella bozza; quello che il joypad usa cambia solo con la \
                 conferma",
            applied: applied.as_ref(),
            lines: draft
                .as_ref()
                .map(|d| diff_maps(&stored.buttons, d, l.style))
                .unwrap_or_default(),
            texts: &BUTTONS_BENCH,
            blocked: if l.read_only {
                Some(READ_ONLY)
            } else {
                issues.then_some(HAS_ISSUES)
            },
        };
        let defaults = default_map();
        let reset_off = if l.read_only {
            Some(READ_ONLY)
        } else if self.flow.saving() {
            Some(SAVING)
        } else if *l.shown == defaults {
            Some(ALREADY_DEFAULT)
        } else {
            None
        };
        let mut reset = false;
        let extra = |ui: &mut Ui| {
            reset = calib_ui::action_button(ui, t, RESET, None, false, reset_off);
        };
        let save = |a: &PadConfig| ctl.save_buttons(a.buttons.clone());
        if self.flow.panel(ui, t, s, p, extra, save) {
            self.draft = None;
        }
        if reset {
            *self.edit(stored) = defaults;
            self.settle(stored);
            self.flow.ask = self.draft.is_some();
        }
    }

    /// L'elenco delle azioni con il loro gesto, i problemi della mappa e il cambio di un
    /// gesto.
    fn actions_panel(&mut self, ui: &mut Ui, t: &Tokens, l: &Look, aux: &[Action]) {
        let actions = all_actions(aux, &[&l.stored.buttons, l.shown]);
        let off = if l.read_only {
            Some(READ_ONLY)
        } else if self.flow.saving() {
            Some(SAVING)
        } else if self.listening.is_some() || self.choice.is_some() {
            Some(BUSY)
        } else if l.live.is_none() {
            Some(NEEDS_LIVE_PAD)
        } else {
            None
        };
        let mut picked: Option<(Row, Option<Gesture>)> = None;
        let mut listen: Option<Row> = None;
        let mut cancel = false;
        let issues = validate(l.shown);
        widgets::titled_panel(
            ui,
            t,
            "Le azioni",
            "ogni azione con il suo gesto",
            |_| {},
            |ui| {
                widgets::panel_body(ui, 14, |ui| {
                    ui.spacing_mut().item_spacing.y = 10.0;
                    for i in &issues {
                        issue_row(ui, t, &i.text());
                    }
                    ui.horizontal_wrapped(|ui| {
                        ui.add(Label::new(body_text(t, TIMES)));
                        calib_ui::procedure_tag(ui, t, TagKind::Choice);
                    });
                    if let Some(why) = off.filter(|_| !l.read_only) {
                        ui.add(
                            Label::new(body_text(t, &format!("Per cambiare un gesto: {why}")))
                                .wrap(),
                        );
                    }
                    let name_w = actions
                        .iter()
                        .map(|a| super::sticks::text_width(ui, name_text(t, a)))
                        .fold(0.0, f32::max)
                        .min(ui.available_width() * 0.4);
                    let rows: Vec<Row> = actions
                        .iter()
                        .flat_map(|a| {
                            let gs = gestures_of(l.shown, a);
                            if gs.is_empty() {
                                vec![(a.clone(), None)]
                            } else {
                                gs.into_iter().map(|g| (a.clone(), Some(g))).collect()
                            }
                        })
                        .collect();
                    for row in &rows {
                        let (a, g) = row;
                        ui.horizontal_wrapped(|ui| {
                            ui.spacing_mut().item_spacing = vec2(10.0, 6.0);
                            cell(ui, name_w, name_text(t, a), false);
                            ui.add(
                                Label::new(
                                    RichText::new(gesture_text(a, g.as_ref(), l.style))
                                        .font(Face::Body.font(13.0))
                                        .color(t.tx2),
                                )
                                .wrap(),
                            );
                            if off.is_none() {
                                if calib_ui::action_button(ui, t, CHANGE, None, false, None) {
                                    listen = Some(row.clone());
                                }
                                if g.is_some()
                                    && calib_ui::action_button(ui, t, REMOVE, None, false, None)
                                {
                                    picked = Some((row.clone(), None));
                                }
                            }
                        });
                        if self.listening.as_ref().is_some_and(|x| &x.row == row) {
                            ui.add(Label::new(body_text(t, PRESS_PROMPT)).wrap());
                            ui.horizontal_wrapped(|ui| {
                                ui.add(Label::new(body_text(t, &capture_hint())).wrap());
                                if calib_ui::action_button(ui, t, CANCEL, None, false, None) {
                                    cancel = true;
                                }
                            });
                        }
                        if let Some((_, c)) = self.choice.as_ref().filter(|(x, _)| x == row) {
                            choice_rows(ui, t, row, *c, l.style, &mut picked, &mut cancel);
                        }
                    }
                });
            },
        );
        if cancel {
            self.listening = None;
            self.choice = None;
        }
        if let Some(row) = listen {
            self.listening = Some(Listening {
                row,
                since: self.base + Duration::from_secs_f64(ui.input(|i| i.time).max(0.0)),
                last: l.live.unwrap_or(0),
                edges: Vec::new(),
            });
        }
        if let Some(((a, old), new)) = picked {
            self.choice = None;
            set_binding(self.edit(l.stored), &a, old, new);
            self.settle(l.stored);
        }
    }
}

/// Il nome di un'azione nell'elenco.
fn name_text(t: &Tokens, a: &Action) -> RichText {
    RichText::new(a.name())
        .font(Face::Semibold.font(13.0))
        .color(t.tx)
}

/// Il comando premuto e i tipi di gesto da scegliere per la riga, o il motivo del nucleo.
fn choice_rows(
    ui: &mut Ui,
    t: &Tokens,
    row: &Row,
    c: Capture,
    style: Option<PadStyle>,
    picked: &mut Option<(Row, Option<Gesture>)>,
    cancel: &mut bool,
) {
    let a = &row.0;
    let pressed = match c {
        Capture::One(b) => format!("Premuto: {}", label_in(b, style)),
        Capture::Two(x, y) => format!("Premuti: {} e {}", label_in(x, style), label_in(y, style)),
        Capture::Pending | Capture::Cancelled => return,
    };
    ui.add(Label::new(body_text(t, &pressed)).wrap());
    match choices(a, c) {
        Ok(gs) => {
            ui.horizontal_wrapped(|ui| {
                ui.spacing_mut().item_spacing = vec2(10.0, 8.0);
                for g in gs {
                    if calib_ui::action_button(ui, t, kind_label(g.kind()), None, true, None) {
                        *picked = Some((row.clone(), Some(g)));
                    }
                }
                if calib_ui::action_button(ui, t, CANCEL, None, false, None) {
                    *cancel = true;
                }
            });
        }
        Err(why) => {
            issue_row(ui, t, &why);
            if calib_ui::action_button(ui, t, CANCEL, None, false, None) {
                *cancel = true;
            }
        }
    }
}

/// Un problema che blocca il salvataggio: la pastiglia rossa con la croce e la parola, poi
/// il testo, che va a capo.
fn issue_row(ui: &mut Ui, t: &Tokens, text: &str) {
    let column = widgets::chip_width(ui, BLOCKS);
    ui.horizontal_top(|ui| {
        ui.spacing_mut().item_spacing.x = 10.0;
        let (rect, _) = ui.allocate_exact_size(vec2(column, CHIP_HEIGHT), Sense::hover());
        let painter = ui.painter().clone();
        widgets::paint_chip(ui, &painter, rect.left_center(), t.bad, Icon::Cross, BLOCKS);
        ui.add(Label::new(RichText::new(text).font(Face::Body.font(13.0)).color(t.tx)).wrap());
    });
}

/// La riga del gesto in corso: le tenute e le combinazioni che il runtime pubblica, con
/// l'avanzamento in una cella fissa.
fn progress_row(ui: &mut Ui, t: &Tokens, s: &PilotStatus) {
    let w = num_width(ui, &pct_text(1.0));
    ui.horizontal_wrapped(|ui| {
        ui.add(Label::new(caps(t, IN_PROGRESS)));
        if s.progress.is_empty() {
            ui.add(Label::new(body_text(t, MISSING)));
        }
        for p in &s.progress {
            ui.add(Label::new(body_text(t, &p.action.name())));
            cell(ui, w, num_text(&pct_text(p.fraction), t.tx), true);
        }
    });
}

/// La parola di stato di un pulsante: ignorato fino al rilascio, tenuto con
/// l'avanzamento, premuto, o niente.
fn state_word(
    b: PadButton,
    live: Option<u32>,
    rings: &[(PadButton, f32)],
    muted: &[PadButton],
) -> String {
    match (live, rings.iter().find(|(x, _)| *x == b)) {
        (Some(_), _) if muted.contains(&b) => IGNORED.to_string(),
        (Some(_), Some((_, f))) => format!("{HELD} {}", pct_text(*f)),
        (Some(m), None) if m & b.bit() != 0 => PRESSED.to_string(),
        _ => String::new(),
    }
}

/// Lo spazio fra i richiami e il disegno.
const GAP: f32 = 18.0;
/// La linea di un richiamo: lo stacco dalla riga del nome e il raggio del punto sul
/// pulsante.
const LEADER_GAP: f32 = 8.0;
const LEADER_DOT: f32 = 2.0;

/// Lo stacco fra due richiami di una colonna.
const CALLOUT_GAP: f32 = 10.0;
/// Le misure di un richiamo prima di averlo disegnato: l'altezza di due righe e la metà
/// della riga del nome.
const CALLOUT_GUESS: (f32, f32) = (40.0, 8.5);

/// Le misure dei richiami del giro prima: pulsante, altezza e metà della riga del nome
/// dall'alto del richiamo.
type Sizes = Vec<(PadButton, f32, f32)>;

/// L'ordine dei richiami di un lato perché le linee non si incrocino, con le misure
/// `sizes` e il disegno grande `draw`, al centro della riga alta quanto la colonna più
/// alta (come lo dispone `pad_drawing`).
fn side_order(left: bool, sizes: &Sizes, draw: Vec2) -> Vec<PadButton> {
    let size = |b: PadButton| {
        sizes
            .iter()
            .find(|s| s.0 == b)
            .map_or(CALLOUT_GUESS, |s| (s.1, s.2))
    };
    let column = |side: &[PadButton]| {
        let gaps = CALLOUT_GAP * side.len().saturating_sub(1) as f32;
        side.iter().map(|b| size(*b).0).sum::<f32>() + gaps
    };
    let (l, r) = (side_buttons(true), side_buttons(false));
    let row = column(&l).max(column(&r)).max(draw.y);
    let g = geometry(Rect::from_min_size(pos2(0.0, (row - draw.y) / 2.0), draw));
    let edge = if left { 0.0 } else { draw.x };
    uncrossed(if left { l } else { r }, |order| {
        let mut top = 0.0;
        order
            .iter()
            .map(|b| {
                let (h, mid) = size(*b);
                let knee = pos2(edge, top + mid);
                top += h + CALLOUT_GAP;
                (knee, g.anchor(*b).unwrap_or(knee))
            })
            .collect()
    })
}

/// Il disegno con i richiami, sui lati o in elenco sotto, secondo la larghezza.
fn pad_drawing(ui: &mut Ui, t: &Tokens, s: &PilotStatus, l: &Look) {
    let rings = rings(s);
    let muted = ignored(s);
    let live = l.live;
    let pressed = live.unwrap_or(0);
    let state_w = [
        format!("{HELD} {}", pct_text(1.0)),
        IGNORED.into(),
        PRESSED.into(),
    ]
    .iter()
    .map(|w| num_width(ui, w))
    .fold(0.0, f32::max);
    let w = ui.available_width();
    let mut called: Vec<(PadButton, Response, Rect)> = Vec::new();
    let callouts =
        |ui: &mut Ui, order: &[PadButton], called: &mut Vec<(PadButton, Response, Rect)>| {
            ui.spacing_mut().item_spacing.y = CALLOUT_GAP;
            for &b in order {
                let word = state_word(b, live, &rings, muted);
                let (r, name_row) = callout(ui, t, b, l, &word, state_w);
                called.push((b, r, name_row));
            }
        };
    let (rect, sides) = match callout_layout(w) {
        CalloutLayout::Sides => {
            let draw_w = (w * 0.36).clamp(240.0, 360.0);
            let col = ((w - draw_w) / 2.0 - GAP).max(0.0);
            let draw_h = draw_w * UNIT.y / UNIT.x;
            let sizes_id = ui.scope_id().with("misure dei richiami");
            let sizes: Sizes = ui.data(|d| d.get_temp(sizes_id)).unwrap_or_default();
            let draw = vec2(draw_w, draw_h);
            let (left, right) = (
                side_order(true, &sizes, draw),
                side_order(false, &sizes, draw),
            );
            let row = ui.horizontal_top(|ui| {
                ui.spacing_mut().item_spacing.x = GAP;
                ui.vertical(|ui| {
                    ui.set_width(col);
                    callouts(ui, &left, &mut called);
                });
                let (mid, _) = ui.allocate_exact_size(draw, Sense::hover());
                ui.vertical(|ui| {
                    ui.set_width(col);
                    callouts(ui, &right, &mut called);
                });
                mid
            });
            // L'ordine si sceglie con le misure dei richiami del giro prima: se sono
            // cambiate, il giro si rifà subito con quelle nuove.
            let measured: Sizes = called
                .iter()
                .map(|(b, r, name)| (*b, r.rect.height(), name.center().y - r.rect.top()))
                .collect();
            let total = measured.iter().map(|(_, h, m)| h + m).sum::<f32>();
            ui.data_mut(|d| d.insert_temp(sizes_id, measured));
            widgets::redo_if_resized(
                ui.ctx(),
                sizes_id.with("somma"),
                total,
                "richiami del joypad",
            );
            let mid = row.inner;
            let drop = ((row.response.rect.height() - draw_h) / 2.0).max(0.0);
            (mid.translate(vec2(0.0, drop)), true)
        }
        CalloutLayout::ListBelow => {
            let draw_w = w.min(UNIT.x);
            let draw_h = draw_w * UNIT.y / UNIT.x;
            let (row, _) = ui.allocate_exact_size(vec2(w, draw_h), Sense::hover());
            let rect = Rect::from_center_size(row.center(), vec2(draw_w, draw_h));
            if w >= 2.0 * 220.0 + GAP {
                ui.columns(2, |cols| {
                    if let [left, right] = cols {
                        callouts(left, &side_buttons(true), &mut called);
                        callouts(right, &side_buttons(false), &mut called);
                    }
                });
            } else {
                callouts(ui, &side_buttons(true), &mut called);
                callouts(ui, &side_buttons(false), &mut called);
            }
            (rect, false)
        }
    };
    let highlight = called
        .iter()
        .find(|(_, r, _)| r.hovered())
        .map(|(b, _, _)| *b);
    let painter = ui.painter().clone();
    let g = super::drawing::geometry(rect);
    if sides {
        // Ogni richiamo: un tratto orizzontale dal nome fino al bordo del disegno, poi
        // diritto al pulsante, che ha un punto. I tratti orizzontali sono paralleli e
        // finiscono tutti alla stessa x, e i richiami vanno nell'ordine dei pulsanti
        // dall'alto: le linee si aprono a ventaglio invece di incrociarsi.
        for (b, r, name_row) in &called {
            let Some(end) = g.anchor(*b) else {
                continue;
            };
            let y = name_row.center().y;
            let (start, knee) = if end.x > r.rect.center().x {
                (pos2(name_row.right() + LEADER_GAP, y), pos2(rect.left(), y))
            } else {
                (pos2(name_row.left() - LEADER_GAP, y), pos2(rect.right(), y))
            };
            let color = if highlight == Some(*b) { t.acc } else { t.tx3 };
            painter.add(Shape::line(vec![start, knee, end], Stroke::new(1.0, color)));
            painter.circle_filled(end, LEADER_DOT, color);
        }
    }
    draw_pad(&painter, rect, t, pressed, highlight);
    if live.is_some() {
        for (b, f) in &rings {
            draw_hold_ring(&painter, &g, *b, *f, t);
        }
        for b in muted {
            draw_ignored_ring(&painter, &g, *b, t);
        }
    }
}

/// Il richiamo di un pulsante: il nome con la parola di stato in una cella fissa, poi
/// un'azione per riga, e l'etichetta della procedura se c'è un tempo.
fn callout(
    ui: &mut Ui,
    t: &Tokens,
    b: PadButton,
    l: &Look,
    word: &str,
    state_w: f32,
) -> (Response, Rect) {
    let (lines, timed) = callout_lines(l.shown, b, l.style);
    let r = ui.vertical(|ui| {
        ui.spacing_mut().item_spacing.y = 2.0;
        // Dove parte la linea: subito dopo il nome, o dopo la parola di stato quando c'è.
        let name_row = ui
            .horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 8.0;
                let name = ui.add(Label::new(
                    RichText::new(label_in(b, l.style))
                        .font(Face::Semibold.font(13.0))
                        .color(t.tx),
                ));
                let x = ui.cursor().left();
                cell(ui, state_w, num_text(word, t.acc), false);
                let end = if word.is_empty() {
                    name.rect.right()
                } else {
                    x + crate::fields::text_width(ui, num_text(word, t.acc))
                };
                Rect::from_x_y_ranges(name.rect.left()..=end, name.rect.y_range())
            })
            .inner;
        if lines.is_empty() {
            ui.add(Label::new(
                RichText::new(NO_ACTION)
                    .font(Face::Body.font(12.5))
                    .color(t.tx3),
            ));
        }
        for line in &lines {
            ui.add(Label::new(RichText::new(line).font(Face::Body.font(12.5)).color(t.tx2)).wrap());
        }
        if timed {
            calib_ui::procedure_tag(ui, t, TagKind::Choice);
        }
        name_row
    });
    let hover = ui.interact(
        r.response.rect,
        ui.scope_id().with(("richiamo", b)),
        Sense::hover(),
    );
    (hover, r.inner)
}

#[cfg(test)]
mod tests;
