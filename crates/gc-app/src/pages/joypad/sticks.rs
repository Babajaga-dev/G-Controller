//! La scheda «Levette» della pagina del joypad: le due levette dal vivo (l'eco della
//! scheda, il valore mandato, il valore letto dal joypad e la zona morta della scheda),
//! i grilletti, la tabella dell'eco e il flusso di MANUAL_CONTROL.
//!
//! Tutto viene dallo stato del pilota del giro (`PageCx::pilot_status`, lo stesso della
//! fascia d'allarme): il valore letto dalla fotografia del joypad, il mandato
//! dall'ultimo MANUAL_CONTROL, l'eco e il suo confronto dagli ingressi che il runtime ha
//! confrontato (`PilotStatus::echo_sent`, `echo_rc`, `echo`), il flusso dagli invii del
//! worker (`PilotStatus::manual`). Un dato che manca è «—» e il suo segno non si disegna.

use std::collections::VecDeque;
use std::time::{Duration, Instant};

use eframe::egui::{
    self, pos2, vec2, Color32, CornerRadius, Label, Layout, Pos2, Rect, RichText, Sense, Stroke,
    StrokeKind, TextStyle, TextWrapMode, Ui, Vec2, WidgetText,
};
use gc_core::link::{ManualStats, GAP_LIMIT, GAP_WINDOW};
use gc_core::pilot::board::{BoardModel, Channel, FirstLive};
use gc_core::pilot::preflight::{echo_channel_ok, echo_unknown_reasons, EchoVerdict};
use gc_core::pilot::runtime::PilotStatus;
use gc_core::pilot::shaping::{AttitudeDead, AxisMap, AxisSource, ShapingConfig};
use gc_core::pilot::{
    ManualControl, PadAxis, PadHealth, AXES, ECHO_STABLE, ECHO_STILL_US, ECHO_TOLERANCE_US,
};
use mavlink::dialects::ardupilotmega::RC_CHANNELS_DATA;
use mavlink::MessageData;

use super::fakepad::signed;
use super::ui::{self as jui, Columns};
use super::JoypadView;
pub(crate) use crate::fields::{cell, text_width};
use crate::fmt::{self, MISSING};
use crate::theme::{Face, Tokens};
use crate::widgets::{self, Icon, PANEL_GAP};

/// Il lato del disegno di una levetta.
pub const FIELD: f32 = 168.0;
/// Il margine fra il quadrato del disegno e il cerchio della corsa.
const FIELD_MARGIN: f32 = 8.0;
/// I punti del letto si ridisegnano solo per variazioni oltre questa soglia *(scelta
/// della procedura)*: il disegno sta fermo con il rumore della levetta. È una soglia
/// della sola visualizzazione.
pub const READ_STEP: f32 = 0.01;
/// Il ridisegno mentre qualcosa si muove: 30 Hz.
pub const MOVING_REPAINT: Duration = Duration::from_millis(33);
/// La finestra del ritmo di MANUAL_CONTROL: al secondo.
pub const RATE_WINDOW: Duration = Duration::from_secs(1);
/// Le parole della pastiglia di un canale dell'eco giusto e sbagliato.
pub const ECHO_OK: &str = "Ok";
pub const ECHO_DIFFERENT: &str = "Diverso";
/// L'etichetta del valore letto.
pub const READ_LABEL: &str = "letto dal joypad (diagnostica)";
/// L'etichetta della zona morta della scheda.
pub const ZONE_LABEL: &str = "zona morta della scheda";
/// L'etichetta della zona morta del joypad.
pub const PAD_ZONE_LABEL: &str = "zona morta del joypad";
/// Quello che la distinzione fra le due zone vuole dire: lo zero della levetta lo fa
/// G-Controller, non la scheda.
pub const ZONE_TRUTH: &str = "G-Controller salta la zona morta del joypad prima di mandare: lo zero della levetta lo fa lui, quindi la zona morta della scheda non va allargata per nascondere la deriva del joypad";
/// La nota dei grilletti.
pub const TRIGGERS_NOTE: &str = "non mandati alla scheda";

/// La posizione sulla corsa di un canale per un PWM letto in RC_CHANNELS:
/// (pwm − trim)/((max − min)/2), limitata a ±1. Con una corsa nulla o rovescia
/// (`max` ≤ `min`) dà 0: chi disegna lo esclude prima (`echo_point`).
pub fn echo_to_stick(pwm: u16, ch: &Channel) -> f32 {
    let half = (ch.max as f32 - ch.min as f32) / 2.0;
    if half <= 0.0 {
        return 0.0;
    }
    ((f32::from(pwm) - ch.trim as f32) / half).clamp(-1.0, 1.0)
}

/// MANUAL_CONTROL al secondo fra due letture del contatore degli invii (l'ora e
/// `ManualStats::sent`). Con un tempo nullo o rovescio dà 0; un contatore che torna
/// indietro (un worker nuovo) conta 0 invii.
pub fn send_rate(prev: (Instant, u64), now: (Instant, u64)) -> f32 {
    let secs = now.0.saturating_duration_since(prev.0).as_secs_f32();
    if secs <= 0.0 {
        return 0.0;
    }
    now.1.saturating_sub(prev.1) as f32 / secs
}

/// Un punto di una levetta: `x` a destra, `y` in alto, tutti e due fra −1 e 1.
pub type Point = Vec2;

/// La zona morta della scheda su un disegno: quanto si va a destra, a sinistra, in alto
/// e in basso prima che la scheda risponda, nelle unità del disegno.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Zone {
    pub right: f32,
    pub left: f32,
    pub up: f32,
    pub down: f32,
}

/// La zona morta del joypad su un disegno, nelle unità del disegno: dove la levetta letta
/// non muove niente di quello che G-Controller manda.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum PadZone {
    /// Un cerchio di questo raggio (la forma radiale).
    Circle(f32),
    /// Un rettangolo: la metà della larghezza e quella dell'altezza (le fasce per asse).
    Rect { h: f32, v: f32 },
}

/// Quello che si disegna su una levetta.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Marks {
    pub echo: Option<Point>,
    pub sent: Option<Point>,
    pub read: Option<Point>,
    pub zone: Option<Zone>,
    pub pad_zone: Option<PadZone>,
}

/// Le due levette: a sinistra salita (in alto) e imbardata (a destra), a destra
/// beccheggio (avanti in alto) e rollio (a destra).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Side {
    Left,
    Right,
}

impl Side {
    pub const ALL: [Side; 2] = [Side::Left, Side::Right];

    pub fn title(self) -> &'static str {
        match self {
            Side::Left => "Levetta sinistra: salita e imbardata",
            Side::Right => "Levetta destra: beccheggio e rollio",
        }
    }

    /// I nomi dei due assi, l'orizzontale e il verticale.
    pub fn axes(self) -> [&'static str; 2] {
        match self {
            Side::Left => ["Imbardata", "Salita"],
            Side::Right => ["Rollio", "Beccheggio"],
        }
    }

    /// Le sorgenti degli assi (orizzontale, verticale) nella mappa del joypad.
    fn sources(self, map: &AxisMap) -> [AxisSource; 2] {
        match self {
            Side::Left => [map.yaw, map.climb],
            Side::Right => [map.roll, map.pitch],
        }
    }
}

/// Il valore letto di un asse del veicolo: l'asse del joypad che lo comanda, con
/// l'inversione della mappa e nessun'altra sagomatura.
fn read_axis(axes: &[f32; AXES], src: AxisSource) -> f32 {
    let v = axes.get(src.axis.index()).copied().unwrap_or(0.0);
    if src.invert {
        -v
    } else {
        v
    }
}

/// Il valore letto di una levetta, con la mappa degli assi.
pub fn read_point(side: Side, axes: &[f32; AXES], map: &AxisMap) -> Point {
    let [h, v] = side.sources(map);
    vec2(read_axis(axes, h), read_axis(axes, v))
}

/// Il valore mandato su una levetta: le unità di MANUAL_CONTROL in ±1 (la salita da
/// 500 a riposo).
pub fn sent_point(side: Side, mc: &ManualControl) -> Point {
    let unit = |v: i16| f32::from(v) / 1000.0;
    match side {
        Side::Left => vec2(unit(mc.r()), f32::from(mc.z() - 500) / 500.0),
        Side::Right => vec2(unit(mc.y()), unit(mc.x())),
    }
}

/// La posizione di un canale per l'eco, solo con una corsa vera e un PWM letto.
fn echo_axis(pwm: u16, ch: &Channel) -> Option<f32> {
    (ch.max > ch.min && pwm != 0 && pwm != u16::MAX).then(|| echo_to_stick(pwm, ch))
}

/// L'eco della scheda su una levetta, da RC_CHANNELS 1-4: il canale 2 rovesciato, così
/// avanti sta in alto.
pub fn echo_point(side: Side, rc: &[u16; 4], board: &BoardModel) -> Option<Point> {
    let [roll, pitch, throttle, yaw] = *rc;
    match side {
        Side::Left => Some(vec2(
            echo_axis(yaw, &board.yaw)?,
            echo_axis(throttle, &board.throttle)?,
        )),
        Side::Right => Some(vec2(
            echo_axis(roll, &board.roll)?,
            -echo_axis(pitch, &board.pitch)?,
        )),
    }
}

/// La zona morta della scheda su una levetta, dalle prime unità vive del modello:
/// fin lì il mandato non muove niente. Il beccheggio in alto è avanti.
pub fn zone(side: Side, live: &FirstLive) -> Zone {
    let unit = |v: i16| f32::from(v) / 1000.0;
    match side {
        Side::Left => Zone {
            right: unit(live.yaw.0),
            left: unit(live.yaw.1),
            up: f32::from(live.climb_up - 500) / 500.0,
            down: f32::from(500 - live.climb_down) / 500.0,
        },
        Side::Right => Zone {
            right: unit(live.roll.0),
            left: unit(live.roll.1),
            up: unit(live.pitch.0),
            down: unit(live.pitch.1),
        },
    }
}

/// La zona morta del joypad su una levetta, forma e misura dalla sagomatura del nucleo
/// (`ShapingConfig::attitude_dead`, `climb_dead`, `yaw_dead`): a destra un cerchio se
/// beccheggio e rollio vengono dalla stessa levetta, altrimenti fasce; a sinistra salita e
/// imbardata sono sempre fasce.
pub fn pad_zone(side: Side, cfg: &ShapingConfig) -> PadZone {
    match side {
        Side::Left => PadZone::Rect {
            h: cfg.yaw_dead(),
            v: cfg.climb_dead(),
        },
        Side::Right => match cfg.attitude_dead() {
            AttitudeDead::Radial(r) => PadZone::Circle(r),
            AttitudeDead::Axial { pitch, roll } => PadZone::Rect { h: roll, v: pitch },
        },
    }
}

/// I valori letti da mostrare: un asse cambia solo oltre `READ_STEP`. Vero se qualcosa è
/// cambiato.
pub fn steady(shown: &mut Option<[f32; AXES]>, now: Option<[f32; AXES]>) -> bool {
    match (shown.as_mut(), now) {
        (Some(old), Some(new)) => {
            let mut changed = false;
            for (o, n) in old.iter_mut().zip(new) {
                if (n - *o).abs() > READ_STEP {
                    *o = n;
                    changed = true;
                }
            }
            changed
        }
        (None, None) => false,
        (_, now) => {
            *shown = now;
            true
        }
    }
}

/// Le unità mandate di un canale (1 rollio, 2 beccheggio, 3 salita, 4 imbardata).
fn units(mc: &ManualControl, channel: usize) -> i16 {
    match channel {
        0 => mc.y(),
        1 => mc.x(),
        2 => mc.z(),
        _ => mc.r(),
    }
}

/// Le unità mandate di un canale come si scrivono: con il segno, la salita da 0 a
/// 1000 senza.
fn units_text(mc: &ManualControl, channel: usize) -> String {
    let v = units(mc, channel);
    if channel == 2 {
        v.to_string()
    } else {
        signed_units(v)
    }
}

/// Unità di un asse d'angolo con il segno: «+53», «−1000», «0».
pub(crate) fn signed_units(v: i16) -> String {
    if v > 0 {
        format!("+{v}")
    } else {
        v.to_string().replace('-', "−")
    }
}

/// Una riga della tabella dell'eco.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct EchoRow {
    pub sent: String,
    pub expected: String,
    pub got: String,
    /// `Some(true)` giusto, `Some(false)` diverso, `None` senza confronto.
    pub ok: Option<bool>,
}

/// I nomi dei canali 1-4.
pub const CHANNELS: [&str; 4] = ["1 rollio", "2 beccheggio", "3 salita", "4 imbardata"];

/// Le righe della tabella dell'eco: il confronto che il runtime ha fatto, con i suoi
/// ingressi. Ogni riga ha la pastiglia solo quando il runtime ha confrontato (il verdetto
/// non è «non noto»); allora ogni canale con la stessa regola (`echo_channel_ok`).
pub fn echo_rows(s: &PilotStatus) -> [EchoRow; 4] {
    let expected = s.echo_sent.zip(s.board).map(|(mc, b)| b.pwm(&mc));
    let compared = !matches!(s.echo, EchoVerdict::Unknown(_));
    std::array::from_fn(|i| {
        let e = expected.and_then(|e| e.get(i).copied());
        let g = s.echo_rc.and_then(|r| r.get(i).copied());
        EchoRow {
            sent: s.echo_sent.map_or(MISSING.into(), |mc| units_text(&mc, i)),
            expected: e.map_or(MISSING.into(), |v| v.to_string()),
            got: g.map_or(MISSING.into(), |v| v.to_string()),
            ok: e
                .zip(g)
                .filter(|_| compared)
                .map(|(e, g)| echo_channel_ok(e, g)),
        }
    })
}

/// La riga sotto la tabella dell'eco: come si confronta o, senza confronto, il motivo
/// del runtime.
pub fn echo_note(s: &PilotStatus) -> String {
    match &s.echo {
        EchoVerdict::Unknown(why) => format!("Nessun confronto: {why}"),
        _ => compared_note(),
    }
}

/// La riga sotto la tabella dell'eco con il confronto fatto: che cosa vuol dire «ferma»
/// (`ECHO_STILL_US` dal PWM dell'àncora, per `ECHO_STABLE`).
fn compared_note() -> String {
    format!(
        "Confronto entro ± {ECHO_TOLERANCE_US} µs, con l'uscita ferma (entro ± {ECHO_STILL_US} µs) da almeno {} ms (scelte della procedura)",
        ECHO_STABLE.as_millis()
    )
}

/// Le righe sotto la tabella dell'eco che il runtime può dare senza confronto, per
/// misurare il posto della riga: mentre le levette si muovono il confronto va e viene, e la
/// riga non deve spostare quello che segue.
fn note_room() -> Vec<String> {
    echo_unknown_reasons()
        .into_iter()
        .map(|why| format!("Nessun confronto: {why}"))
        .chain([compared_note()])
        .collect()
}

/// La scheda «Levette».
pub struct SticksTab {
    /// I valori letti disegnati: cambiano solo oltre `READ_STEP`.
    shown: Option<[f32; AXES]>,
    /// Le letture del contatore degli invii (ora del giro, invii), per il ritmo.
    samples: VecDeque<(Instant, u64)>,
    /// L'ora da cui contano i tempi dei giri (`InputState::time`).
    base: Instant,
    /// Le prime unità vive del modello della scheda, rifatte quando il modello cambia.
    live: Option<(BoardModel, FirstLive)>,
    /// Il mandato e l'eco del giro prima: quando cambiano il disegno si muove.
    last: (Option<ManualControl>, Option<[u16; 4]>),
}

impl Default for SticksTab {
    fn default() -> Self {
        Self::new()
    }
}

impl SticksTab {
    pub fn new() -> Self {
        Self {
            shown: None,
            samples: VecDeque::new(),
            base: Instant::now(),
            live: None,
            last: (None, None),
        }
    }

    /// Il ritmo degli invii all'ora `at`: «—» senza un invio in corso e finché le letture
    /// non coprono `RATE_WINDOW`.
    pub fn rate(&mut self, at: Instant, m: &ManualStats) -> Option<f32> {
        if m.last_sent.is_none() {
            self.samples.clear();
            return None;
        }
        // Un contatore che torna indietro (un worker nuovo) o letture di prima che la
        // scheda fosse nascosta: la media sul tempo nascosto non è «al secondo».
        if self
            .samples
            .back()
            .is_some_and(|(t, n)| m.sent < *n || at.saturating_duration_since(*t) > RATE_WINDOW)
        {
            self.samples.clear();
        }
        if self.samples.back().is_none_or(|(t, _)| *t < at) {
            self.samples.push_back((at, m.sent));
        }
        while self
            .samples
            .get(1)
            .is_some_and(|(t, _)| at.saturating_duration_since(*t) >= RATE_WINDOW)
        {
            self.samples.pop_front();
        }
        let first = *self.samples.front()?;
        (at.saturating_duration_since(first.0) >= RATE_WINDOW)
            .then(|| send_rate(first, (at, m.sent)))
    }

    /// Le prime unità vive del modello `board`, rifatte solo quando cambia.
    fn first_live(&mut self, board: Option<BoardModel>) -> Option<FirstLive> {
        let board = board?;
        match &self.live {
            Some((b, live)) if *b == board => Some(*live),
            _ => {
                let live = board.first_live();
                self.live = Some((board, live));
                Some(live)
            }
        }
    }

    /// I valori letti del giro: solo dal joypad vivo, che dà letture di adesso.
    pub(crate) fn read_now(s: &PilotStatus) -> Option<[f32; AXES]> {
        s.snapshot
            .as_ref()
            .filter(|snap| snap.pad.is_some() && s.health == PadHealth::Alive)
            .map(|snap| snap.axes)
    }

    pub fn ui(&mut self, ui: &mut Ui, cx: &mut crate::pages::PageCx, v: &JoypadView) {
        self.draw(ui, cx.tokens, v);
    }

    /// Il disegno.
    pub fn draw(&mut self, ui: &mut Ui, t: &Tokens, v: &JoypadView) {
        let s = v.status;
        let moved = steady(&mut self.shown, Self::read_now(s));
        let now = (s.sent, s.echo_rc);
        if moved || now != self.last {
            ui.ctx().request_repaint_after(MOVING_REPAINT);
        }
        self.last = now;
        let at = self.base + Duration::from_secs_f64(ui.input(|i| i.time).max(0.0));
        let rate = self.rate(at, &s.manual);
        let live = self.first_live(s.board);
        let cols: Columns = jui::columns(v.width);
        if cols.two {
            let main = (ui.available_width() - cols.side - PANEL_GAP).max(0.0);
            ui.horizontal_top(|ui| {
                ui.spacing_mut().item_spacing.x = 0.0;
                ui.allocate_ui_with_layout(
                    vec2(main, 0.0),
                    Layout::top_down(egui::Align::Min),
                    |ui| {
                        ui.set_width(main);
                        self.main(ui, t, v, live);
                    },
                );
                ui.add_space(PANEL_GAP);
                ui.allocate_ui_with_layout(
                    vec2(cols.side, 0.0),
                    Layout::top_down(egui::Align::Min),
                    |ui| {
                        ui.set_width(cols.side);
                        support(ui, t, s, rate);
                    },
                );
            });
        } else {
            self.main(ui, t, v, live);
            ui.add_space(PANEL_GAP);
            support(ui, t, s, rate);
        }
    }

    /// La colonna principale: le due levette e i grilletti.
    fn main(&self, ui: &mut Ui, t: &Tokens, v: &JoypadView, live: Option<FirstLive>) {
        ui.spacing_mut().item_spacing.y = PANEL_GAP;
        let s = v.status;
        let map = v.config.map(|c| c.shaping.map);
        widgets::titled_panel(
            ui,
            t,
            "Le levette, dal vivo",
            "quello che il joypad dà, che G-Controller manda e che la scheda riceve",
            |_| {},
            |ui| {
                widgets::panel_body(ui, 14, |ui| {
                    ui.spacing_mut().item_spacing.y = 12.0;
                    ui.horizontal_wrapped(|ui| {
                        ui.spacing_mut().item_spacing = vec2(PANEL_GAP, 12.0);
                        for side in Side::ALL {
                            let marks = Marks {
                                echo: s
                                    .echo_rc
                                    .zip(s.board)
                                    .and_then(|(rc, b)| echo_point(side, &rc, &b)),
                                sent: s.sent.map(|mc| sent_point(side, &mc)),
                                read: self
                                    .shown
                                    .zip(map)
                                    .map(|(axes, m)| read_point(side, &axes, &m)),
                                zone: live.map(|l| zone(side, &l)),
                                pad_zone: v.config.map(|c| pad_zone(side, &c.shaping)),
                            };
                            stick_block(ui, t, side, &marks, s.sent.as_ref());
                        }
                    });
                    legend(ui, t);
                    jui::source_line(
                        ui,
                        t,
                        "letto: fotografia del joypad; mandato: MANUAL_CONTROL; eco: \
                         RC_CHANNELS; zona morta della scheda: RCn_DZ e THR_DZ (la banda \
                         della salita, in AltHold, Loiter e PosHold); zona morta del joypad: \
                         la sagomatura di G-Controller",
                    );
                    ui.add(
                        Label::new(
                            RichText::new(ZONE_TRUTH)
                                .font(Face::Body.font(12.5))
                                .color(t.tx2),
                        )
                        .wrap(),
                    );
                });
            },
        );
        triggers(ui, t, self.shown);
    }
}

/// Quale asse di un punto mostra una riga.
type Pick = fn(Point) -> f32;

/// Il disegno di un segno della legenda, attorno a un centro.
type PaintMark = fn(&egui::Painter, Pos2, &Tokens);

/// Una levetta: il titolo, il disegno e i valori letto e mandato dei due assi.
fn stick_block(ui: &mut Ui, t: &Tokens, side: Side, marks: &Marks, sent: Option<&ManualControl>) {
    ui.vertical(|ui| {
        ui.spacing_mut().item_spacing.y = 8.0;
        ui.add(Label::new(
            RichText::new(side.title())
                .font(Face::Semibold.font(13.0))
                .color(t.tx),
        ));
        field(ui, t, marks);
        let [h, v] = side.axes();
        // L'asse del disegno (orizzontale, verticale) e il canale delle sue unità.
        let rows: [(&str, Pick, usize); 2] = match side {
            Side::Left => [(h, |p| p.x, 3), (v, |p| p.y, 2)],
            Side::Right => [(h, |p| p.x, 0), (v, |p| p.y, 1)],
        };
        let name_w = side
            .axes()
            .iter()
            .map(|n| text_width(ui, body_text(t, n)))
            .fold(0.0, f32::max);
        let read_w = text_width(ui, caps(t, "letto")).max(num_width(ui, "−1,00"));
        let sent_w = text_width(ui, caps(t, "mandato")).max(num_width(ui, "−1000"));
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 12.0;
            cell(ui, name_w, RichText::new(""), false);
            cell(ui, read_w, caps(t, "letto"), true);
            cell(ui, sent_w, caps(t, "mandato"), true);
        });
        for (name, axis, channel) in rows {
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 12.0;
                cell(ui, name_w, body_text(t, name), false);
                let read = marks.read.map_or(MISSING.to_string(), |p| signed(axis(p)));
                cell(ui, read_w, num_text(&read, t.tx2), true);
                let sent = sent.map_or(MISSING.to_string(), |mc| units_text(mc, channel));
                cell(ui, sent_w, num_text(&sent, t.tx), true);
            });
        }
    });
}

/// Il disegno di una levetta, sempre della stessa misura: il quadrato incassato, il
/// cerchio della corsa e la croce, la zona morta della scheda, il letto, il mandato e
/// l'eco. I segni che non hanno un dato non si disegnano.
fn field(ui: &mut Ui, t: &Tokens, m: &Marks) {
    let (rect, _) = ui.allocate_exact_size(Vec2::splat(FIELD), Sense::hover());
    let p = ui.painter();
    p.rect_filled(rect, CornerRadius::same(6), t.inset);
    let c = rect.center();
    // Il cerchio è la corsa della levetta; un angolo (1, 1) cade ancora nel quadrato.
    let r = FIELD / 2.0 - FIELD_MARGIN;
    let thin = Stroke::new(1.0, t.line);
    p.circle_stroke(c, r, thin);
    p.line_segment([c - vec2(r, 0.0), c + vec2(r, 0.0)], thin);
    p.line_segment([c - vec2(0.0, r), c + vec2(0.0, r)], thin);
    let at = |v: Point| c + vec2(v.x.clamp(-1.0, 1.0) * r, -v.y.clamp(-1.0, 1.0) * r);
    if let Some(z) = m.zone {
        let zone = Rect::from_min_max(
            pos2(c.x - z.left * r, c.y - z.up * r),
            pos2(c.x + z.right * r, c.y + z.down * r),
        );
        p.rect_stroke(
            zone,
            CornerRadius::ZERO,
            Stroke::new(1.5, t.line2),
            StrokeKind::Middle,
        );
    }
    if let Some(z) = m.pad_zone {
        paint_pad_zone(p, c, r, z, t);
    }
    if let Some(v) = m.read {
        p.circle_stroke(at(v), 3.5, Stroke::new(1.2, t.tx3));
    }
    if let Some(v) = m.sent {
        p.circle_stroke(at(v), 7.0, Stroke::new(2.0, t.acc));
    }
    if let Some(v) = m.echo {
        p.circle_filled(at(v), 4.5, t.tx);
    }
}

/// Il tratteggio della zona morta del joypad: lunghezza del tratto e del vuoto.
const PAD_DASH: (f32, f32) = (4.0, 3.0);

/// La zona morta del joypad, tratteggiata (la scheda ha il rettangolo pieno): un cerchio o
/// un rettangolo attorno al centro `c`, con `r` pixel per unità.
fn paint_pad_zone(p: &egui::Painter, c: Pos2, r: f32, z: PadZone, t: &Tokens) {
    let points: Vec<Pos2> = match z {
        PadZone::Circle(radius) => (0..=48)
            .map(|k| {
                let a = k as f32 / 48.0 * std::f32::consts::TAU;
                c + vec2(a.cos(), a.sin()) * radius.max(0.0) * r
            })
            .collect(),
        PadZone::Rect { h, v } => {
            let (h, v) = (h.max(0.0) * r, v.max(0.0) * r);
            vec![
                pos2(c.x - h, c.y - v),
                pos2(c.x + h, c.y - v),
                pos2(c.x + h, c.y + v),
                pos2(c.x - h, c.y + v),
                pos2(c.x - h, c.y - v),
            ]
        }
    };
    p.extend(egui::Shape::dashed_line(
        &points,
        Stroke::new(1.5, t.tx3),
        PAD_DASH.0,
        PAD_DASH.1,
    ));
}

/// Il posto di un segno della legenda e lo stacco fra segno e parole.
const MARK: f32 = 16.0;
const MARK_GAP: f32 = 6.0;

/// La legenda dei segni, sotto le due levette.
fn legend(ui: &mut Ui, t: &Tokens) {
    ui.horizontal_wrapped(|ui| {
        ui.spacing_mut().item_spacing = vec2(6.0, 6.0);
        let items: [(PaintMark, &str); 5] = [
            (
                |p, c, t| {
                    p.circle_filled(c, 4.5, t.tx);
                },
                "eco della scheda",
            ),
            (
                |p, c, t| {
                    p.circle_stroke(c, 6.0, Stroke::new(2.0, t.acc));
                },
                "mandato",
            ),
            (
                |p, c, t| {
                    p.circle_stroke(c, 3.5, Stroke::new(1.2, t.tx3));
                },
                READ_LABEL,
            ),
            (
                |p, c, t| {
                    p.rect_stroke(
                        Rect::from_center_size(c, Vec2::splat(11.0)),
                        CornerRadius::ZERO,
                        Stroke::new(1.5, t.line2),
                        StrokeKind::Middle,
                    );
                },
                ZONE_LABEL,
            ),
            (
                |p, c, t| {
                    p.extend(egui::Shape::dashed_line(
                        &[c - vec2(7.0, 0.0), c + vec2(7.0, 0.0)],
                        Stroke::new(1.5, t.tx3),
                        PAD_DASH.0,
                        PAD_DASH.1,
                    ));
                },
                PAD_ZONE_LABEL,
            ),
        ];
        // Segno e parole sono un pezzo solo: va a capo intero, mai fra il segno e le
        // parole né dentro le parole.
        for (mark, label) in items {
            let g = WidgetText::from(RichText::new(label).font(Face::Body.font(12.5))).into_galley(
                ui,
                Some(TextWrapMode::Extend),
                f32::INFINITY,
                TextStyle::Body,
            );
            let size = vec2(MARK + MARK_GAP + g.size().x, MARK.max(g.size().y));
            let (rect, _) = ui.allocate_exact_size(size, Sense::hover());
            let mid = rect.center().y;
            mark(ui.painter(), pos2(rect.left() + MARK / 2.0, mid), t);
            let at = pos2(rect.left() + MARK + MARK_GAP, mid - g.size().y / 2.0);
            ui.painter().galley(at, g, t.tx2);
            ui.add_space(10.0);
        }
    });
}

/// I grilletti: due barre del letto, che non vanno alla scheda.
fn triggers(ui: &mut Ui, t: &Tokens, shown: Option<[f32; AXES]>) {
    widgets::titled_panel(
        ui,
        t,
        "Grilletti",
        TRIGGERS_NOTE,
        |_| {},
        |ui| {
            widgets::panel_body(ui, 14, |ui| {
                ui.spacing_mut().item_spacing.y = 8.0;
                let name_w = ["LT", "RT"]
                    .iter()
                    .map(|n| text_width(ui, body_text(t, n)))
                    .fold(0.0, f32::max);
                let value_w = num_width(ui, "1,00");
                for (name, axis) in [("LT", PadAxis::LeftTrigger), ("RT", PadAxis::RightTrigger)] {
                    let v = shown.and_then(|a| a.get(axis.index()).copied());
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 12.0;
                        cell(ui, name_w, body_text(t, name), false);
                        let bar_w = (ui.available_width() - value_w - 12.0).max(40.0);
                        let (rect, _) = ui.allocate_exact_size(vec2(bar_w, 10.0), Sense::hover());
                        let p = ui.painter();
                        p.rect_filled(rect, CornerRadius::same(2), t.inset);
                        p.rect_stroke(
                            rect,
                            CornerRadius::same(2),
                            Stroke::new(1.0, t.line),
                            StrokeKind::Inside,
                        );
                        if let Some(v) = v {
                            let fill = Rect::from_min_size(
                                rect.min,
                                vec2(rect.width() * v.clamp(0.0, 1.0), rect.height()),
                            );
                            p.rect_filled(fill, CornerRadius::same(2), t.tx3);
                        }
                        let text = fmt::num(v.map(f64::from), 2);
                        cell(ui, value_w, num_text(&text, t.tx2), true);
                    });
                }
            });
        },
    );
}

/// La colonna di supporto: la tabella dell'eco e il flusso.
fn support(ui: &mut Ui, t: &Tokens, s: &PilotStatus, rate: Option<f32>) {
    ui.spacing_mut().item_spacing.y = PANEL_GAP;
    let hz = gc_core::streams::base_rate(RC_CHANNELS_DATA::ID)
        .map_or(MISSING.to_string(), |hz| fmt::num(Some(f64::from(hz)), 0));
    widgets::titled_panel(
        ui,
        t,
        "Eco della scheda",
        &format!("eco della scheda, RC_CHANNELS a {hz} Hz"),
        |_| {},
        |ui| {
            widgets::panel_body(ui, 14, |ui| {
                ui.spacing_mut().item_spacing.y = 8.0;
                echo_table(ui, t, s);
                let note = echo_note(s);
                reserved_line(ui, t, &note, &note_room());
                jui::source_line(
                    ui,
                    t,
                    "mandato: unità di MANUAL_CONTROL; atteso: µs dal modello della scheda \
                     (RC1-4 e THR_DZ); eco: µs da RC_CHANNELS",
                );
            });
        },
    );
    widgets::titled_panel(
        ui,
        t,
        "Flusso",
        "MANUAL_CONTROL partiti dal collegamento",
        |_| {},
        |ui| {
            widgets::panel_body(ui, 14, |ui| {
                ui.spacing_mut().item_spacing.y = 8.0;
                let m = &s.manual;
                let rows = [
                    (
                        "MANUAL_CONTROL al secondo".to_string(),
                        fmt::num(rate.map(f64::from), 0),
                    ),
                    (
                        format!("Buchi oltre {} ms", GAP_LIMIT.as_millis()),
                        m.gaps_over_100ms.to_string(),
                    ),
                    (
                        format!("Buco peggiore negli ultimi {} s", GAP_WINDOW.as_secs()),
                        m.worst_gap
                            .map_or(MISSING.to_string(), |g| format!("{} ms", g.as_millis())),
                    ),
                ];
                for (name, value) in rows {
                    widgets::label_value(ui, t, &name, (&value, Face::Num));
                }
            });
        },
    );
}

/// La pastiglia di un canale: Ok, Diverso o il trattino senza confronto.
fn echo_look(t: &Tokens, ok: Option<bool>) -> (Icon, Color32, &'static str) {
    match ok {
        Some(true) => (Icon::Check, t.ok, ECHO_OK),
        Some(false) => (Icon::Alert, t.warn, ECHO_DIFFERENT),
        None => (Icon::Dash, t.off, MISSING),
    }
}

/// La tabella dell'eco: celle di larghezza fissa, così le righe non cambiano misura.
fn echo_table(ui: &mut Ui, t: &Tokens, s: &PilotStatus) {
    let rows = echo_rows(s);
    let name_w = CHANNELS
        .iter()
        .map(|n| text_width(ui, body_text(t, n)))
        .fold(text_width(ui, caps(t, "canale")), f32::max);
    let sent_w = text_width(ui, caps(t, "mandato")).max(num_width(ui, "−1000"));
    let exp_w = text_width(ui, caps(t, "atteso µs")).max(num_width(ui, "8888"));
    let got_w = text_width(ui, caps(t, "eco µs")).max(num_width(ui, "8888"));
    let chip_w = [Some(true), Some(false), None]
        .into_iter()
        .map(|ok| widgets::chip_width(ui, echo_look(t, ok).2))
        .fold(0.0, f32::max);
    ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing.x = 10.0;
        cell(ui, name_w, caps(t, "canale"), false);
        cell(ui, sent_w, caps(t, "mandato"), true);
        cell(ui, exp_w, caps(t, "atteso µs"), true);
        cell(ui, got_w, caps(t, "eco µs"), true);
    });
    for (name, row) in CHANNELS.iter().zip(rows) {
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 10.0;
            cell(ui, name_w, body_text(t, name), false);
            cell(ui, sent_w, num_text(&row.sent, t.tx), true);
            cell(ui, exp_w, num_text(&row.expected, t.tgt), true);
            cell(ui, got_w, num_text(&row.got, t.tx), true);
            let (rect, _) =
                ui.allocate_exact_size(vec2(chip_w, widgets::CHIP_HEIGHT), Sense::hover());
            let (icon, color, word) = echo_look(t, row.ok);
            let painter = ui.painter().clone();
            widgets::paint_chip(ui, &painter, rect.left_center(), color, icon, word);
        });
    }
}

/// Un testo che va a capo, alto quanto il più alto fra lui e `room` a questa larghezza:
/// un testo più corto non sposta quello che segue.
fn reserved_line(ui: &mut Ui, t: &Tokens, text: &str, room: &[String]) {
    let width = ui.available_width();
    let lay =
        |text: &str| {
            WidgetText::from(RichText::new(text).font(Face::Body.font(12.5)).color(t.tx2))
                .into_galley(ui, Some(TextWrapMode::Wrap), width, TextStyle::Body)
        };
    let g = lay(text);
    let height = room
        .iter()
        .map(|r| lay(r).size().y)
        .fold(g.size().y, f32::max);
    let (rect, _) = ui.allocate_exact_size(vec2(width, height), Sense::hover());
    ui.painter().galley(rect.min, g, t.tx2);
}

pub(crate) fn body_text(t: &Tokens, text: &str) -> RichText {
    RichText::new(text).font(Face::Body.font(13.0)).color(t.tx)
}

pub(crate) fn caps(t: &Tokens, text: &str) -> RichText {
    widgets::spaced(&text.to_uppercase(), Face::Label, 11.0, 0.09, t.tx3)
}

pub(crate) fn num_text(text: &str, color: Color32) -> RichText {
    RichText::new(text).font(Face::Num.font(13.0)).color(color)
}

pub(crate) fn num_width(ui: &Ui, text: &str) -> f32 {
    text_width(ui, RichText::new(text).font(Face::Num.font(13.0)))
}

#[cfg(test)]
mod tests {
    use gc_core::pilot::config::PadConfig;
    use gc_core::pilot::PadBattery;

    use super::*;
    use crate::pages::joypad::flight::tests::{alive, view};
    use crate::testkit;
    use crate::theme::{self, ThemeKind};

    fn ch(min: i32, max: i32, trim: i32, dz: i32) -> Channel {
        Channel { min, max, trim, dz }
    }

    /// La scheda dei valori proposti: 1100-1900, centro 1500, zona morta 20 µs, THR_DZ
    /// 100.
    fn board() -> BoardModel {
        let c = ch(1100, 1900, 1500, 20);
        BoardModel {
            roll: c,
            pitch: c,
            throttle: c,
            yaw: c,
            thr_dz: 100,
        }
    }

    #[test]
    fn echo_to_stick_maps_the_channel_travel() {
        let c = ch(1100, 1900, 1500, 20);
        assert_eq!(echo_to_stick(1900, &c), 1.0);
        assert_eq!(echo_to_stick(1100, &c), -1.0);
        assert_eq!(echo_to_stick(1500, &c), 0.0);
        assert_eq!(echo_to_stick(2000, &c), 1.0);
        assert_eq!(echo_to_stick(1000, &c), -1.0);
        assert_eq!(echo_to_stick(1700, &c), 0.5);
        // Una corsa nulla non va in panico e non si disegna.
        assert_eq!(echo_to_stick(1500, &ch(1500, 1500, 1500, 0)), 0.0);
        assert_eq!(echo_axis(1500, &ch(1500, 1500, 1500, 0)), None);
        assert_eq!(echo_axis(0, &c), None);
    }

    #[test]
    fn send_rate_from_counter() {
        let t0 = Instant::now();
        let t1 = t0 + Duration::from_secs(1);
        assert_eq!(send_rate((t0, 100), (t1, 150)), 50.0);
        assert_eq!(
            send_rate((t0, 0), (t0 + Duration::from_millis(500), 25)),
            50.0
        );
        assert_eq!(send_rate((t0, 100), (t0, 150)), 0.0, "tempo nullo");
        assert_eq!(send_rate((t1, 100), (t0, 150)), 0.0, "tempo rovescio");
        assert_eq!(send_rate((t0, 150), (t1, 10)), 0.0, "worker nuovo");
    }

    /// Su una scheda con il centro a metà corsa l'eco di un MANUAL_CONTROL sta dove sta
    /// il mandato, su ogni asse: avanti in alto (il canale 2 rovesciato), la salita da
    /// 500.
    #[test]
    fn echo_and_sent_agree_on_a_centred_board() {
        let b = board();
        for mc in [
            ManualControl::new(1000, 0, 500, 0),
            ManualControl::new(500, -300, 800, 200),
            ManualControl::new(-1000, 1000, 0, -1000),
        ] {
            let rc = b.pwm(&mc);
            for side in Side::ALL {
                let echo = echo_point(side, &rc, &b).expect("eco");
                let sent = sent_point(side, &mc);
                assert!(
                    (echo - sent).length() < 0.01,
                    "{side:?} {mc:?}: {echo:?} {sent:?}"
                );
            }
        }
        let forward = b.pwm(&ManualControl::new(1000, 0, 500, 0));
        assert_eq!(
            echo_point(Side::Right, &forward, &b).map(|p| p.y),
            Some(1.0)
        );
    }

    /// Il valore letto segue la mappa del joypad: SDL dà l'alto negativo, la mappa
    /// predefinita inverte salita e beccheggio, così l'alto del disegno è l'alto della
    /// levetta.
    #[test]
    fn the_read_point_follows_the_axis_map() {
        let map = gc_core::pilot::shaping::ShapingConfig::default().map;
        let mut axes = [0.0; AXES];
        axes[PadAxis::LeftX.index()] = 0.25;
        axes[PadAxis::LeftY.index()] = -0.5;
        axes[PadAxis::RightX.index()] = -0.75;
        axes[PadAxis::RightY.index()] = -1.0;
        assert_eq!(read_point(Side::Left, &axes, &map), vec2(0.25, 0.5));
        assert_eq!(read_point(Side::Right, &axes, &map), vec2(-0.75, 1.0));
    }

    /// La zona morta della scheda dalle prime unità vive: i quattro lati, la salita in
    /// unità da 500.
    #[test]
    fn the_board_zone_is_the_first_live_units() {
        let live = FirstLive {
            roll: (53, 51),
            pitch: (51, 53),
            yaw: (53, 51),
            climb_up: 598,
            climb_down: 403,
            descent_end: 10,
            climb_end: 990,
        };
        assert_eq!(
            zone(Side::Left, &live),
            Zone {
                right: 0.053,
                left: 0.051,
                up: 0.196,
                down: 0.194,
            }
        );
        assert_eq!(
            zone(Side::Right, &live),
            Zone {
                right: 0.053,
                left: 0.051,
                up: 0.051,
                down: 0.053,
            }
        );
    }

    /// I punti del letto si ridisegnano solo per variazioni oltre `READ_STEP`, asse per
    /// asse; il joypad che compare o sparisce si vede subito.
    #[test]
    fn read_marks_move_only_beyond_the_step() {
        let mut shown = None;
        assert!(!steady(&mut shown, None));
        let mut a = [0.0; AXES];
        assert!(steady(&mut shown, Some(a)));
        a[0] = 0.009;
        assert!(!steady(&mut shown, Some(a)));
        assert_eq!(shown.map(|s| s[0]), Some(0.0));
        a[0] = 0.02;
        assert!(steady(&mut shown, Some(a)));
        assert_eq!(shown.map(|s| s[0]), Some(0.02));
        assert!(steady(&mut shown, None));
        assert_eq!(shown, None);
    }

    /// Un joypad vivo, un MANUAL_CONTROL mandato e la sua eco, il modello della scheda.
    fn streaming(rc: [u16; 4], echo: EchoVerdict) -> PilotStatus {
        let mut s = alive(PadBattery::NoBattery);
        let mc = ManualControl::new(-1000, 1000, 0, -1000);
        s.sent = Some(mc);
        s.echo_sent = Some(mc);
        s.echo_rc = Some(rc);
        s.board = Some(board());
        s.echo = echo;
        s
    }

    /// Le pastiglie dicono il confronto del runtime: senza confronto il trattino e il suo
    /// motivo, con il confronto ogni canale con la stessa regola.
    #[test]
    fn echo_rows_follow_the_runtime_verdict() {
        let mc = ManualControl::new(-1000, 1000, 0, -1000);
        let rc = board().pwm(&mc);
        let s = streaming(rc, EchoVerdict::Ok);
        let rows = echo_rows(&s);
        assert!(rows.iter().all(|r| r.ok == Some(true)), "{rows:?}");
        assert_eq!(
            [&rows[0].sent, &rows[1].sent, &rows[2].sent, &rows[3].sent],
            ["+1000", "−1000", "0", "−1000"]
        );
        assert_eq!(rows[0].expected, rc[0].to_string());
        assert_eq!(echo_note(&s), compared_note());

        let mut wrong = rc;
        wrong[1] += 3;
        let s = streaming(
            wrong,
            EchoVerdict::Mismatch {
                channel: 2,
                expected: rc[1],
                got: wrong[1],
            },
        );
        let oks: Vec<Option<bool>> = echo_rows(&s).iter().map(|r| r.ok).collect();
        assert_eq!(oks, [Some(true), Some(false), Some(true), Some(true)]);

        let s = streaming(rc, EchoVerdict::Unknown("RC_CHANNELS non recente".into()));
        assert!(echo_rows(&s).iter().all(|r| r.ok.is_none()));
        assert_eq!(echo_note(&s), "Nessun confronto: RC_CHANNELS non recente");

        let rows = echo_rows(&crate::banner::tests::quiet());
        assert!(rows.iter().all(|r| r.sent == MISSING
            && r.expected == MISSING
            && r.got == MISSING
            && r.ok.is_none()));
    }

    /// Il ritmo: «—» finché le letture non coprono un secondo e senza un invio in corso;
    /// poi gli invii diviso il tempo vero fra le letture.
    #[test]
    fn the_rate_waits_a_window_and_forgets_a_paused_stream() {
        let mut tab = SticksTab::new();
        let t0 = Instant::now();
        let mut m = ManualStats {
            last_sent: Some(t0),
            ..ManualStats::default()
        };
        for k in 0..50u64 {
            m.sent = k;
            let at = t0 + Duration::from_millis(20 * k);
            assert_eq!(tab.rate(at, &m), None, "giro {k}");
        }
        m.sent = 50;
        assert_eq!(tab.rate(t0 + Duration::from_secs(1), &m), Some(50.0));
        m.sent = 75;
        assert_eq!(tab.rate(t0 + Duration::from_millis(1500), &m), Some(50.0));
        m.last_sent = None;
        assert_eq!(tab.rate(t0 + Duration::from_secs(2), &m), None);
        m.last_sent = Some(t0);
        assert_eq!(tab.rate(t0 + Duration::from_secs(3), &m), None, "riparte");
    }

    /// Un giro del disegno della scheda, con lo stato `s` al tempo `time`: l'uscita di
    /// egui.
    fn frame(
        ctx: &egui::Context,
        tab: &mut SticksTab,
        s: &PilotStatus,
        time: f64,
    ) -> egui::FullOutput {
        let t = theme::tokens(ThemeKind::Dark);
        let input = egui::RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, vec2(1000.0, 2000.0))),
            time: Some(time),
            ..Default::default()
        };
        let mut out = ctx.run_ui(input, |ui| tab.draw(ui, &t, &view(s, 724.0)));
        out.textures_delta.clear();
        out
    }

    fn repaint_delay(out: &egui::FullOutput) -> Option<Duration> {
        out.viewport_output
            .get(&egui::ViewportId::ROOT)
            .map(|v| v.repaint_delay)
    }

    /// Il joypad fermo non chiede ridisegni: basta il giro del guscio. Una levetta mossa
    /// oltre la soglia li chiede a 30 Hz, il rumore sotto la soglia no.
    #[test]
    fn only_a_moving_stick_asks_for_fast_repaints() {
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let mut tab = SticksTab::new();
        let mut s = alive(PadBattery::NoBattery);
        frame(&ctx, &mut tab, &s, 0.0);
        let still = frame(&ctx, &mut tab, &s, 0.1);
        assert!(
            repaint_delay(&still).is_none_or(|d| d > MOVING_REPAINT),
            "{:?}",
            repaint_delay(&still)
        );
        let set = |s: &mut PilotStatus, v: f32| {
            if let Some(snap) = s.snapshot.as_mut() {
                snap.axes[PadAxis::RightX.index()] = v;
            }
        };
        set(&mut s, 0.005);
        let noise = frame(&ctx, &mut tab, &s, 0.2);
        assert!(repaint_delay(&noise).is_none_or(|d| d > MOVING_REPAINT));
        set(&mut s, 0.5);
        let moved = frame(&ctx, &mut tab, &s, 0.3);
        assert!(
            repaint_delay(&moved).is_some_and(|d| d <= MOVING_REPAINT),
            "{:?}",
            repaint_delay(&moved)
        );
    }

    /// Le levette che si muovono cambiano solo i valori: ogni etichetta resta dove sta,
    /// la pagina resta alta uguale.
    #[test]
    fn the_layout_does_not_move_with_the_sticks() {
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let labels = |s: &PilotStatus| {
            let mut tab = SticksTab::new();
            let mut out = frame(&ctx, &mut tab, s, 0.0);
            for k in 1..4 {
                out = frame(&ctx, &mut tab, s, f64::from(k) * 0.1);
            }
            let shapes = testkit::shapes(&out.shapes);
            let mut texts: Vec<(String, [i32; 2])> = shapes
                .texts
                .iter()
                .filter(|d| {
                    !d.text.chars().any(|c| c.is_ascii_digit() || c == '—')
                        && !d.text.starts_with("Nessun confronto")
                        && !d.text.starts_with("Confronto")
                        && !d.text.starts_with(ECHO_OK.to_uppercase().as_str())
                        && !d.text.starts_with(ECHO_DIFFERENT.to_uppercase().as_str())
                })
                .map(|d| (d.text.clone(), [d.rect.left() as i32, d.rect.top() as i32]))
                .collect();
            texts.sort();
            texts
        };
        let mc = ManualControl::new(-1000, 1000, 0, -1000);
        let still = streaming(board().pwm(&mc), EchoVerdict::Ok);
        let mut moving = streaming(
            [1500; 4],
            EchoVerdict::Unknown(
                "uscita ferma da 20 ms: ne servono 500 (scelta della procedura)".into(),
            ),
        );
        moving.sent = Some(ManualControl::new(10, -20, 530, 40));
        if let Some(snap) = moving.snapshot.as_mut() {
            snap.axes = [-1.0, 1.0, -1.0, 1.0, 1.0, 1.0];
        }
        assert_eq!(labels(&still), labels(&moving));
    }

    /// Il caso peggiore: il joypad vivo con ogni valore al più largo, l'eco diversa, i
    /// buchi, il ritmo.
    fn worst() -> PilotStatus {
        let mut s = streaming(
            [1100, 1900, 1900, 1100],
            EchoVerdict::Mismatch {
                channel: 1,
                expected: 1100,
                got: 1900,
            },
        );
        if let Some(snap) = s.snapshot.as_mut() {
            snap.axes = [-1.0, -1.0, -1.0, -1.0, 1.0, 1.0];
        }
        s.manual = ManualStats {
            sent: 50_000,
            last_sent: Some(Instant::now()),
            gaps_over_100ms: u32::MAX,
            worst_gap: Some(Duration::from_millis(9999)),
            ..ManualStats::default()
        };
        s
    }

    /// Gli stati delle prove di disposizione.
    fn every_state() -> Vec<(&'static str, PilotStatus, Option<PadConfig>)> {
        let mut unknown = worst();
        unknown.echo = EchoVerdict::Unknown(
            "modello dei canali non noto: mancano parametri RC1-4 o THR_DZ".into(),
        );
        let mut frozen = worst();
        frozen.health = PadHealth::Stale;
        // Con la mappa predefinita la zona morta del joypad è un cerchio a destra; con
        // beccheggio e rollio da levette diverse è una fascia per asse, e la zona morta
        // della scheda (la sua misura vera) sta dentro o fuori dal disegno.
        let circle = PadConfig::defaults("g", "joypad");
        let mut bands = circle.clone();
        bands.shaping.map.roll.axis = PadAxis::LeftX;
        bands.shaping.pitch.dz.inner = 0.25;
        vec![
            ("partenza", crate::banner::tests::quiet(), None),
            ("caso peggiore", worst(), None),
            ("eco senza confronto", unknown, None),
            (
                "joypad fermo nella fotografia",
                frozen,
                Some(circle.clone()),
            ),
            ("zona morta del joypad, cerchio", worst(), Some(circle)),
            ("zona morta del joypad, fasce", worst(), Some(bands)),
        ]
    }

    /// Ogni stato della scheda «Levette», con il selettore delle schede sopra: nessun
    /// testo tagliato, accorciato o sovrapposto. Il ritmo è pieno (un secondo di letture).
    fn sweep(sizes: &[egui::Vec2], scales: &[f32]) {
        use crate::pages::joypad::ui::Tab;
        for kind in [ThemeKind::Dark, ThemeKind::Light] {
            let t = theme::tokens(kind);
            for &ppp in scales {
                let ctx = testkit::context(kind, ppp);
                for &size in sizes {
                    for (name, s, cfg) in every_state() {
                        let mut tab = SticksTab::new();
                        // Un secondo di letture: il ritmo pieno, 50, alla prima lettura.
                        tab.samples.push_back((tab.base - RATE_WINDOW, 50_000 - 50));
                        let case = testkit::case(size, kind, ppp, name);
                        let shot =
                            testkit::draw(&ctx, size, egui::style::ScrollStyle::solid(), |ui| {
                                let options: Vec<(Option<Icon>, &str)> =
                                    Tab::ALL.iter().map(|x| (None, x.label())).collect();
                                widgets::segmented(ui, &t, &options, 1, true);
                                ui.add_space(PANEL_GAP);
                                let mut v = view(&s, ui.available_width());
                                v.config = cfg.as_ref();
                                tab.draw(ui, &t, &v);
                            });
                        testkit::check(&shot, &case);
                    }
                }
            }
        }
    }

    #[test]
    fn the_sticks_tab_draws_whole_at_the_minimum_window() {
        sweep(&[testkit::SIZES[0]], &[1.0, 2.0]);
    }

    #[test]
    #[ignore = "lenta: le due finestre a tutte le scale, la fa girare il coordinatore"]
    fn the_sticks_tab_draws_whole_everywhere() {
        sweep(&testkit::SIZES, &testkit::SCALES);
    }

    /// La zona morta del joypad dalla sagomatura del nucleo: con la mappa predefinita la
    /// levetta destra è un cerchio e la sinistra un rettangolo; con beccheggio e rollio da
    /// levette diverse anche la destra è un rettangolo, fascia per asse.
    #[test]
    fn the_pad_zone_is_a_circle_on_the_right_and_a_rectangle_on_the_left() {
        let mut cfg = ShapingConfig::default();
        let inner = cfg.climb_dead();
        assert_eq!(pad_zone(Side::Right, &cfg), PadZone::Circle(inner));
        assert_eq!(
            pad_zone(Side::Left, &cfg),
            PadZone::Rect { h: inner, v: inner }
        );
        cfg.map.roll.axis = PadAxis::LeftX;
        cfg.roll.dz.inner = 0.1;
        cfg.pitch.dz.inner = 0.2;
        cfg.yaw.dz.inner = 0.07;
        assert_eq!(
            pad_zone(Side::Right, &cfg),
            PadZone::Rect { h: 0.1, v: 0.2 }
        );
        assert_eq!(
            pad_zone(Side::Left, &cfg),
            PadZone::Rect { h: 0.07, v: inner }
        );
    }

    /// Il disegno ha la zona morta del joypad solo con la configurazione, distinta dalla
    /// zona morta della scheda a parole (la legenda) e con la frase sulla deriva; e la
    /// riga della fonte scrive in quali modi vale THR_DZ.
    #[test]
    fn the_two_dead_zones_are_told_apart() {
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let s = streaming(
            board().pwm(&ManualControl::new(0, 0, 500, 0)),
            EchoVerdict::Ok,
        );
        let run = |cfg: Option<&PadConfig>| {
            let mut tab = SticksTab::new();
            let mut out = None;
            for k in 0..3 {
                let t = theme::tokens(ThemeKind::Dark);
                let input = egui::RawInput {
                    screen_rect: Some(Rect::from_min_size(Pos2::ZERO, vec2(1000.0, 2000.0))),
                    time: Some(f64::from(k) * 0.1),
                    ..Default::default()
                };
                let mut v = view(&s, 724.0);
                v.config = cfg;
                let mut o = ctx.run_ui(input, |ui| tab.draw(ui, &t, &v));
                o.textures_delta.clear();
                out = Some(o);
            }
            out.expect("un giro")
        };
        let cfg = PadConfig::defaults("g", "joypad");
        let (without, with) = (run(None), run(Some(&cfg)));
        let paths = |o: &egui::FullOutput| {
            fn count(s: &egui::Shape) -> usize {
                match s {
                    egui::Shape::Vec(v) => v.iter().map(count).sum(),
                    egui::Shape::Path(_) | egui::Shape::LineSegment { .. } => 1,
                    _ => 0,
                }
            }
            o.shapes.iter().map(|c| count(&c.shape)).sum::<usize>()
        };
        // Due levette: due tratteggi in più (la zona morta del joypad), a parità di resto.
        assert!(
            paths(&with) > paths(&without),
            "{} {}",
            paths(&with),
            paths(&without)
        );
        let shown = testkit::shapes(&with.shapes);
        let has = |part: &str| shown.texts.iter().any(|d| d.text.contains(part));
        assert!(has(PAD_ZONE_LABEL) && has(ZONE_LABEL));
        assert_ne!(PAD_ZONE_LABEL, ZONE_LABEL);
        assert!(has("non va allargata per nascondere la deriva del joypad"));
        assert!(has(
            "THR_DZ (la banda della salita, in AltHold, Loiter e PosHold)"
        ));
    }

    /// Nessun testo della scheda ha due spazi di seguito: si vedrebbero a schermo.
    #[test]
    fn no_text_of_the_tab_has_two_consecutive_spaces() {
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let mut seen = 0;
        for (name, s, cfg) in every_state() {
            let mut tab = SticksTab::new();
            let t = theme::tokens(ThemeKind::Dark);
            let mut out = None;
            for k in 0..3 {
                let input = egui::RawInput {
                    screen_rect: Some(Rect::from_min_size(Pos2::ZERO, vec2(1000.0, 2000.0))),
                    time: Some(f64::from(k) * 0.5),
                    ..Default::default()
                };
                let mut v = view(&s, 724.0);
                v.config = cfg.as_ref();
                let mut o = ctx.run_ui(input, |ui| tab.draw(ui, &t, &v));
                o.textures_delta.clear();
                out = Some(o);
            }
            let shapes = testkit::shapes(&out.expect("un giro").shapes);
            for d in &shapes.texts {
                seen += 1;
                assert!(!d.text.contains("  "), "{name}: {:?}", d.text);
            }
        }
        assert!(seen > 100, "{seen}");
        for text in note_room().into_iter().chain([
            ZONE_LABEL.into(),
            PAD_ZONE_LABEL.into(),
            ZONE_TRUTH.into(),
        ]) {
            assert!(!text.contains("  "), "{text:?}");
        }
    }

    /// Il posto riservato alla riga sotto la tabella ha i motivi del runtime, quelli veri:
    /// ogni motivo che `echo_verdict` dà sta fra quelli misurati.
    #[test]
    fn the_reserved_room_has_the_runtime_reasons() {
        use gc_core::pilot::preflight::{echo_verdict, EchoInputs};
        let room = note_room();
        let ok = EchoInputs {
            sent: Some(ManualControl::new(0, 0, 500, 0)),
            stable_for: Duration::from_millis(499),
            rc: Some([1500; 4]),
            rc_fresh: true,
            board: Some(board()),
        };
        let cases = [
            EchoInputs {
                sent: None,
                ..ok.clone()
            },
            EchoInputs {
                rc: None,
                ..ok.clone()
            },
            EchoInputs {
                rc_fresh: false,
                ..ok.clone()
            },
            EchoInputs {
                board: None,
                ..ok.clone()
            },
            ok,
        ];
        for i in cases {
            let verdict = echo_verdict(&i);
            let s = PilotStatus {
                echo: verdict,
                ..crate::banner::tests::quiet()
            };
            let note = echo_note(&s);
            assert!(room.contains(&note), "{note:?} non è fra {room:?}");
        }
    }

    /// Tornando sulla scheda dopo un'altra, le letture vecchie non fanno una media su tutto
    /// il tempo nascosto: il ritmo ricomincia da «—» e poi torna al secondo.
    #[test]
    fn the_rate_forgets_readings_from_before_the_tab_was_hidden() {
        let mut tab = SticksTab::new();
        let t0 = Instant::now();
        let mut m = ManualStats {
            last_sent: Some(t0),
            ..ManualStats::default()
        };
        m.sent = 0;
        assert_eq!(tab.rate(t0, &m), None);
        m.sent = 50;
        assert_eq!(tab.rate(t0 + Duration::from_secs(1), &m), Some(50.0));
        // Dieci secondi su un'altra scheda: 500 invii, il contatore ha continuato.
        m.sent = 550;
        let back = t0 + Duration::from_secs(11);
        assert_eq!(tab.rate(back, &m), None, "non la media dei dieci secondi");
        m.sent = 600;
        assert_eq!(tab.rate(back + Duration::from_secs(1), &m), Some(50.0));
    }

    /// Senza joypad, senza flusso e senza scheda ogni valore è «—» e nessun segno si
    /// disegna sulle levette.
    #[test]
    fn nothing_known_is_a_dash() {
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let mut tab = SticksTab::new();
        let s = crate::banner::tests::quiet();
        let out = frame(&ctx, &mut tab, &s, 0.0);
        let shapes = testkit::shapes(&out.shapes);
        let dashes = shapes.texts.iter().filter(|d| d.text == MISSING).count();
        // 2 × (letto, mandato) × 2 levette, 2 grilletti, 4 × 4 celle della tabella e
        // le pastiglie, il ritmo e il buco peggiore.
        assert!(dashes >= 8 + 2 + 12 + 2, "{dashes}");
    }
}
