//! La figura di un passo della prova al banco: il joypad con il comando da usare evidenziato
//! e, accanto, la levetta grande con la freccia del movimento da fare (pozzetto a cerchio,
//! cappuccio pieno nella posizione d'arrivo, contorno tratteggiato in quella di partenza) o
//! l'azione fuori dal joypad. Riempimenti piatti, rettangoli arrotondati, tratti: solo il
//! painter, nei colori del tema. Le scritte stanno accanto alla figura (`words`), non sopra.
//!
//! Lo stesso disegno serve la figura piccola dell'addestramento nel simulatore (`Mini`,
//! `paint_mini`): il joypad con l'evidenza dei pulsanti (`mark_controls`) e due pozzetti
//! (`stick_well`) con la freccia di ogni levetta, senza i campi del passo della prova.

use eframe::egui::{
    pos2, vec2, Align2, Color32, CornerRadius, Painter, Pos2, Rect, Sense, Shape, Stroke,
    StrokeKind, Ui, Vec2,
};
use gc_core::pilot::PadButton;
use gc_core::text::it_num;

use super::super::drawing::{draw_hold_ring, draw_pad, PadGeometry};
use super::super::sticks::Side;
use super::cue::{Cue, Motion, Scene, StickCue, Verb};
use crate::theme::{Face, Tokens};
use crate::widgets::{paint_icon, Icon};
use gc_core::pilot::bench::SubState;

/// L'altezza della figura.
pub const HEIGHT: f32 = 200.0;
/// La larghezza della figura intera: il joypad e, a destra, la levetta o la scena.
pub const WIDTH: f32 = 400.0;
/// Il raggio del cappuccio della levetta, in parti del pozzetto.
const CAP: f32 = 0.2;
/// Come si disegna un pozzetto: lo spazio fuori dal cerchio per la freccia di pressione
/// di «tieni», dove arriva il centro del cappuccio (in parti del pozzetto) e lo spessore
/// della freccia.
#[derive(Debug, Clone, Copy)]
struct WellStyle {
    out: f32,
    travel: f32,
    shaft: f32,
}

/// Il pozzetto grande della prova al banco.
const BENCH_WELL: WellStyle = WellStyle {
    out: OUT,
    travel: 0.74,
    shaft: 5.0,
};
/// La larghezza minima della scena a destra del joypad.
const ART_MIN: f32 = 170.0;
/// La larghezza minima del joypad.
const PAD_MIN: f32 = 90.0;
/// Lo spazio fuori dal pozzetto per la freccia di pressione di «tieni».
const OUT: f32 = 24.0;

/// Il colore dell'azione: quello dell'accento, rosso se è sbagliata.
fn tone(t: &Tokens, cue: &Cue) -> Color32 {
    if matches!(cue.state, SubState::Wrong(_)) {
        t.bad
    } else {
        t.acc
    }
}

/// La figura in uno spazio largo al più `WIDTH`: la riserva e la disegna.
pub fn draw(ui: &mut Ui, t: &Tokens, cue: &Cue) -> Rect {
    let width = ui.available_width().min(WIDTH);
    let (rect, _) = ui.allocate_exact_size(vec2(width, HEIGHT), Sense::hover());
    let painter = ui.painter().clone();
    paint(&painter, rect, t, cue);
    rect
}

/// Il disegno in `rect`.
pub fn paint(p: &Painter, rect: Rect, t: &Tokens, cue: &Cue) {
    // Alla scena resta almeno `ART_MIN`: sotto, il joypad si restringe.
    let pad_w = (rect.width() * 0.52)
        .min(HEIGHT * 320.0 / 220.0)
        .min(rect.height() * 320.0 / 220.0)
        .min(rect.width() - 14.0 - ART_MIN)
        .max(PAD_MIN);
    let pad_h = pad_w * 220.0 / 320.0;
    let pad_rect = Rect::from_min_size(
        pos2(rect.left(), rect.center().y - pad_h / 2.0),
        vec2(pad_w, pad_h),
    );
    let g = draw_pad(p, pad_rect, t, 0, None);
    mark_pad(p, &g, t, cue);
    let art = Rect::from_min_max(
        pos2(pad_rect.right() + 14.0, rect.top()),
        pos2(rect.right(), rect.bottom()),
    );
    art_in(p, art, t, cue);
}

/// Il pozzetto di una levetta nella figura piccola dell'addestramento.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Well {
    /// La levetta non c'entra, o non si sa: il cappuccio al centro, in grigio.
    Dim,
    /// Da tenere al centro: il cappuccio al centro, nel colore dell'accento.
    Rest,
    /// Da spingere nel verso dato (x a destra, y in giù, ±1 in fondo).
    Push(Vec2),
}

/// La figura piccola dell'addestramento: il joypad con i pulsanti da usare e, accanto, i
/// pozzetti delle due levette con la freccia della spinta.
#[derive(Debug, Clone, PartialEq)]
pub struct Mini {
    pub left: Well,
    pub right: Well,
    /// I pulsanti da usare (vuoto: nessuno acceso).
    pub buttons: Vec<PadButton>,
    /// Come si usano: `Press` o `HoldButtons` (le parole stanno accanto alla figura).
    pub verb: Verb,
    /// I pulsanti giù adesso, pieni come nella scheda «Pulsanti» (i bit di
    /// `PadButton::bit`; 0: nessuno).
    pub pressed: u32,
}

/// L'altezza della figura piccola.
pub const MINI_HEIGHT: f32 = 84.0;
/// La larghezza minima della figura piccola intera: il joypad più i due pozzetti.
pub const MINI_WIDTH: f32 = 236.0;
/// Il lato dei pozzetti piccoli.
const MINI_WELL: f32 = 52.0;
/// Lo spazio sopra il joypad piccolo per le frecce dei pulsanti in alto.
const MINI_HEADROOM: f32 = 10.0;
/// Lo spazio fra i pozzetti e fra il joypad e i pozzetti.
const MINI_GAP: f32 = 6.0;
/// L'altezza della scritta sotto un pozzetto.
const MINI_CAPTION_H: f32 = 14.0;
/// Il pozzetto piccolo: la freccia arriva quasi al bordo, spessa 3 punti.
const MINI_WELL_STYLE: WellStyle = WellStyle {
    out: 2.0,
    travel: 0.85,
    shaft: 3.0,
};

/// La figura piccola in `rect`: il joypad a sinistra con l'evidenza, i due pozzetti a
/// destra con la scritta del lato sotto ciascuno. Ogni stato si legge anche senza il
/// colore: la freccia c'è solo dove va spinta la levetta, e l'anello sul joypad solo sulla
/// levetta o sul pulsante da usare.
pub fn paint_mini(p: &Painter, rect: Rect, t: &Tokens, m: &Mini) {
    let well = (rect.height() - MINI_CAPTION_H - 2.0).clamp(0.0, MINI_WELL);
    let wells_w = 2.0 * well + MINI_GAP;
    // In alto resta spazio per le frecce sui pulsanti delle spalle.
    let room = (rect.height() - MINI_HEADROOM).max(0.0);
    let pad_w = (rect.width() - wells_w - 2.0 * MINI_GAP)
        .min(room * 320.0 / 220.0)
        .max(0.0);
    let pad_h = pad_w * 220.0 / 320.0;
    let pad_rect = Rect::from_min_size(
        pos2(
            rect.left(),
            rect.top() + MINI_HEADROOM + (room - pad_h) / 2.0,
        ),
        vec2(pad_w, pad_h),
    );
    let g = draw_pad(p, pad_rect, t, m.pressed, None);
    let pushed: Vec<PadButton> = [
        (m.left, PadButton::LeftStick),
        (m.right, PadButton::RightStick),
    ]
    .into_iter()
    .filter(|(w, _)| matches!(w, Well::Push(_)))
    .map(|(_, b)| b)
    .collect();
    mark_controls(
        p,
        &g,
        t,
        t.acc,
        &pushed,
        &m.buttons,
        (m.verb, None, MINI_REACH),
    );
    let top = rect.center().y - (well + MINI_CAPTION_H) / 2.0;
    let left = rect.right() - wells_w;
    for (k, (w, side, name)) in [
        (m.left, Side::Left, "Sinistra"),
        (m.right, Side::Right, "Destra"),
    ]
    .into_iter()
    .enumerate()
    {
        let area = Rect::from_min_size(
            pos2(left + k as f32 * (well + MINI_GAP), top),
            Vec2::splat(well),
        );
        let (color, motion) = match w {
            Well::Dim => (t.tx3, Motion::Rest),
            Well::Rest => (t.acc, Motion::Rest),
            Well::Push(v) => (t.acc, Motion::Push(v)),
        };
        let stick = StickCue {
            side: Some(side),
            motion,
        };
        stick_well(p, area, t, color, &stick, MINI_WELL_STYLE);
        // «Da tenere al centro» si distingue da «non c'entra» anche senza il colore: un
        // anello attorno al cappuccio.
        if w == Well::Rest {
            let r = (area.width().min(area.height()) / 2.0 - MINI_WELL_STYLE.out).max(8.0);
            p.circle_stroke(area.center(), r * CAP + 3.0, Stroke::new(1.5, color));
        }
        p.text(
            pos2(area.center().x, area.bottom() + 2.0),
            Align2::CENTER_TOP,
            name,
            Face::Body.font(11.0),
            t.tx2,
        );
    }
}

/// L'evidenza sul joypad: la levetta o i pulsanti da usare.
fn mark_pad(p: &Painter, g: &PadGeometry, t: &Tokens, cue: &Cue) {
    let sticks = cue.stick.as_ref().map_or(&[][..], |s| sticks_of(s.side));
    mark_controls(
        p,
        g,
        t,
        tone(t, cue),
        sticks,
        &cue.buttons,
        (cue.verb, cue.ring, BENCH_REACH),
    );
}

/// Le levette del joypad a cui va l'evidenza: quella del lato dato, o tutte e due se va
/// bene qualunque.
fn sticks_of(side: Option<Side>) -> &'static [PadButton] {
    match side {
        Some(Side::Left) => &[PadButton::LeftStick],
        Some(Side::Right) => &[PadButton::RightStick],
        None => &[PadButton::LeftStick, PadButton::RightStick],
    }
}

/// Quanto è lunga la freccia che scende su un pulsante da usare: da dove parte e dove
/// arriva sopra il suo centro, e di quanto sale quella del «lascia».
#[derive(Debug, Clone, Copy)]
struct Reach {
    far: f32,
    near: f32,
    away: f32,
}

/// Le frecce della prova al banco.
const BENCH_REACH: Reach = Reach {
    far: 30.0,
    near: 12.0,
    away: 28.0,
};

/// Le frecce della figura piccola: più corte, perché i pulsanti in alto del joypad
/// piccolo stanno vicino al bordo della figura.
const MINI_REACH: Reach = Reach {
    far: 18.0,
    near: 7.0,
    away: 16.0,
};

/// L'evidenza sul joypad, in `color`: un anello attorno alle `sticks` e a ogni pulsante di
/// `buttons`, con la freccia che ci scende sopra (che risale per lasciare); `how` dice il
/// verbo, l'anello di tenuta e la lunghezza delle frecce. Lo stesso disegno della prova al
/// banco e dell'addestramento.
fn mark_controls(
    p: &Painter,
    g: &PadGeometry,
    t: &Tokens,
    color: Color32,
    sticks: &[PadButton],
    buttons: &[PadButton],
    how: (Verb, Option<(PadButton, f32)>, Reach),
) {
    let (verb, ring, reach) = how;
    for b in sticks {
        if let Some(c) = g.anchor(*b) {
            p.circle_stroke(c, 16.0 * g.scale + 4.0, Stroke::new(3.0, color));
        }
    }
    for b in buttons {
        match (verb, ring) {
            (Verb::HoldButtons, Some((rb, f))) if rb == *b => draw_hold_ring(p, g, *b, f, t),
            (Verb::ReleaseButtons, _) => {
                p.extend(Shape::dashed_line(
                    &g.ring(*b, 1.0),
                    Stroke::new(3.0, color),
                    5.0,
                    3.0,
                ));
            }
            _ => {
                p.add(Shape::line(g.ring(*b, 1.0), Stroke::new(3.0, color)));
            }
        }
        if let Some(c) = g.anchor(*b) {
            let (from, to) = match verb {
                Verb::ReleaseButtons => (c, c - vec2(0.0, reach.away)),
                _ => (c - vec2(0.0, reach.far), c - vec2(0.0, reach.near)),
            };
            arrow(p, from, to, color, 3.0);
        }
    }
}

/// La parte destra: la levetta grande, la scena, la linea del tempo.
fn art_in(p: &Painter, art: Rect, t: &Tokens, cue: &Cue) {
    let mut art = art;
    if let Some((marks, limit)) = &cue.timeline {
        let line = Rect::from_min_max(
            pos2(art.left(), art.bottom() - TIMELINE_H),
            art.right_bottom(),
        );
        timeline(p, line, t, marks, *limit);
        art.max.y -= TIMELINE_H + 4.0;
    }
    match (&cue.stick, &cue.scene) {
        (Some(s), Scene::AppButton(label)) => {
            let pill_h = 30.0;
            let well = Rect::from_min_max(art.min, pos2(art.right(), art.bottom() - pill_h - 22.0));
            stick_well(p, well, t, tone(t, cue), s, BENCH_WELL);
            app_button(p, art, t, cue, label);
        }
        (None, Scene::AppButton(label)) => app_button(p, art, t, cue, label),
        (Some(s), Scene::Windows) => {
            // La levetta sopra, le finestre sotto.
            let split = art.top() + art.height() * 0.66;
            let well = Rect::from_min_max(art.min, pos2(art.right(), split));
            stick_well(p, well, t, tone(t, cue), s, BENCH_WELL);
            windows(
                p,
                Rect::from_min_max(pos2(art.left(), split + 2.0), art.right_bottom()),
                t,
            );
        }
        (_, Scene::Cut) => cut_tiles(p, art, t),
        (None, Scene::Away) => away_tiles(p, art, t),
        (None, Scene::Windows) => windows(p, art, t),
        (Some(s), _) => stick_well(p, art, t, tone(t, cue), s, BENCH_WELL),
        (None, Scene::None) => {
            if cue.timeline.is_none() {
                let side = art.height().min(art.width()).min(44.0);
                let r = Rect::from_center_size(art.center(), Vec2::splat(side));
                let icon = if cue.state == SubState::Done {
                    Icon::Check
                } else {
                    Icon::Clock
                };
                paint_icon(p, r, icon, t.tx3);
            }
        }
    }
}

// ---- Pezzi ----

/// Una freccia spessa con la punta, da `from` a `to`.
pub fn arrow(p: &Painter, from: Pos2, to: Pos2, color: Color32, width: f32) {
    let d = to - from;
    let len = d.length();
    if len < 1.0 {
        return;
    }
    let u = d / len;
    let n = vec2(-u.y, u.x);
    let head = (width * 3.0).min(len * 0.7);
    let base = to - u * head;
    p.line_segment([from, base + u * 1.0], Stroke::new(width, color));
    p.add(Shape::convex_polygon(
        vec![to, base + n * head * 0.55, base - n * head * 0.55],
        color,
        Stroke::NONE,
    ));
}

/// I punti di una circonferenza chiusa.
fn circle_points(c: Pos2, r: f32) -> Vec<Pos2> {
    let mut v: Vec<Pos2> = (0..=48)
        .map(|k| {
            let a = k as f32 / 48.0 * std::f32::consts::TAU;
            c + vec2(a.cos(), a.sin()) * r
        })
        .collect();
    if let Some(&first) = v.first() {
        v.push(first);
    }
    v
}

/// Il pozzetto di una levetta, grande al banco e piccolo nell'addestramento: il cerchio, il
/// cappuccio tratteggiato dove parte, quello pieno dove arriva, la freccia fra i due; per «tieni» la freccia di pressione dall'esterno; dove il
/// giudice accetta più versi, la freccia a due punte o le quattro frecce.
fn stick_well(p: &Painter, area: Rect, t: &Tokens, color: Color32, s: &StickCue, style: WellStyle) {
    let diameter = area.width().min(area.height()).max(0.0);
    let r = (diameter / 2.0 - style.out).max(8.0);
    let c = area.center();
    p.circle(c, r, t.inset, Stroke::new(2.0, t.line2));
    p.line_segment(
        [c - vec2(r * 0.9, 0.0), c + vec2(r * 0.9, 0.0)],
        Stroke::new(1.0, t.line),
    );
    p.line_segment(
        [c - vec2(0.0, r * 0.9), c + vec2(0.0, r * 0.9)],
        Stroke::new(1.0, t.line),
    );
    let cap = r * CAP;
    let at = |v: Vec2| c + v * (r * style.travel);
    let dashed = |at: Pos2| {
        p.extend(Shape::dashed_line(
            &circle_points(at, cap),
            Stroke::new(2.0, t.tx2),
            4.0,
            3.0,
        ));
    };
    let filled = |at: Pos2| {
        p.circle(at, cap, color, Stroke::new(2.0, t.tx));
    };
    match s.motion {
        Motion::Push(v) | Motion::Release(v) => {
            let release = matches!(s.motion, Motion::Release(_));
            let (from, to) = if release { (at(v), c) } else { (c, at(v)) };
            dashed(from);
            filled(to);
            let u = (to - from) / (to - from).length().max(1.0);
            arrow(p, from, to - u * (cap + 2.0), t.tx, style.shaft);
        }
        Motion::Hold(v) => {
            filled(at(v));
            let u = vec2(v.x, v.y);
            arrow(
                p,
                c + u * (r + style.out - 4.0),
                c + u * (r * style.travel + cap + 3.0),
                color,
                style.shaft * 0.7,
            );
        }
        Motion::Axis(v) => {
            filled(c);
            let reach = r * style.travel + cap * 0.5;
            arrow(p, c + v * (cap + 3.0), c + v * reach, t.tx, style.shaft);
            arrow(p, c - v * (cap + 3.0), c - v * reach, t.tx, style.shaft);
        }
        Motion::Any => {
            filled(c);
            let reach = r * style.travel + cap * 0.5;
            for v in [
                vec2(1.0, 0.0),
                vec2(-1.0, 0.0),
                vec2(0.0, 1.0),
                vec2(0.0, -1.0),
            ] {
                arrow(
                    p,
                    c + v * (cap + 3.0),
                    c + v * reach,
                    t.tx,
                    style.shaft * 0.8,
                );
            }
        }
        Motion::Rest => filled(c),
    }
}

/// Il pulsante dell'applicazione da premere, con la freccia che ci scende sopra.
fn app_button(p: &Painter, art: Rect, t: &Tokens, cue: &Cue, label: &str) {
    let color = tone(t, cue);
    let font = Face::Semibold.font(13.0);
    // Fra virgolette, come la scheda lo chiama nel testo: il pulsante vero resta uno solo.
    let label = format!("«{label}»");
    let label = label.as_str();
    let text_w = p
        .layout_no_wrap(label.to_owned(), font.clone(), t.tx)
        .size()
        .x;
    let w = (text_w + 28.0).min(art.width());
    let h = 30.0;
    let rect = Rect::from_center_size(pos2(art.center().x, art.bottom() - h / 2.0), vec2(w, h));
    p.rect(
        rect,
        CornerRadius::same(8),
        t.acc_soft,
        Stroke::new(2.0, color),
        StrokeKind::Middle,
    );
    p.text(rect.center(), Align2::CENTER_CENTER, label, font, t.tx);
    arrow(
        p,
        pos2(rect.center().x, rect.top() - 20.0),
        pos2(rect.center().x, rect.top() - 3.0),
        color,
        3.0,
    );
}

/// Tre quadrati di uguale lato in `area`, con la didascalia sotto ciascuno: il quadrato e la
/// larghezza a cui la didascalia va a capo (mai oltre il quadrato seguente).
fn tiles(area: Rect, n: usize) -> Vec<(Rect, f32)> {
    let gap = 8.0;
    let side = ((area.width() - gap * (n as f32 - 1.0)) / n as f32)
        .min(area.height() - CAPTION_H - 4.0)
        .max(0.0);
    let total = side * n as f32 + gap * (n as f32 - 1.0);
    let x0 = area.center().x - total / 2.0;
    let y0 = area.center().y - (side + CAPTION_H) / 2.0;
    (0..n)
        .map(|k| {
            let r = Rect::from_min_size(pos2(x0 + k as f32 * (side + gap), y0), Vec2::splat(side));
            (r, side + gap - 4.0)
        })
        .collect()
}

/// L'altezza riservata alla didascalia di un quadrato: due righe.
const CAPTION_H: f32 = 32.0;

/// La didascalia sotto il quadrato `r`: va a capo entro `wrap`.
fn caption(p: &Painter, r: Rect, wrap: f32, t: &Tokens, text: &str) {
    let galley = p.layout(text.to_owned(), Face::Body.font(11.0), t.tx2, wrap);
    p.galley(pos2(r.left(), r.bottom() + 3.0), galley, t.tx2);
}

fn tile_frame(p: &Painter, r: Rect, t: &Tokens, crossed: bool) {
    p.rect(
        r,
        CornerRadius::same(8),
        Color32::TRANSPARENT,
        Stroke::new(1.6, t.tx2),
        StrokeKind::Middle,
    );
    if crossed {
        let inner = r.shrink(r.width() * 0.12);
        p.line_segment(
            [inner.left_top(), inner.right_bottom()],
            Stroke::new(3.0, t.bad),
        );
    }
}

/// Il joypad perso: il cavo staccato, le batterie, il Bluetooth.
fn cut_tiles(p: &Painter, area: Rect, t: &Tokens) {
    let ts = tiles(area, 3);
    let words = ["cavo", "batterie", "Bluetooth"];
    for (k, (r, wrap)) in ts.iter().enumerate() {
        tile_frame(p, *r, t, false);
        match k {
            0 => cable(p, *r, t),
            1 => battery(p, *r, t),
            _ => bluetooth(p, *r, t),
        }
        caption(p, *r, *wrap, t, words[k]);
    }
}

/// Il joypad che si allontana, le batterie da togliere, il pulsante di spegnimento che non vale.
fn away_tiles(p: &Painter, area: Rect, t: &Tokens) {
    let ts = tiles(area, 3);
    let words = ["allontanati", "batterie", "non spegnerlo"];
    for (k, (r, wrap)) in ts.iter().enumerate() {
        tile_frame(p, *r, t, k == 2);
        match k {
            0 => away(p, *r, t),
            1 => battery(p, *r, t),
            _ => power(p, *r, t),
        }
        caption(p, *r, *wrap, t, words[k]);
    }
}

fn cable(p: &Painter, r: Rect, t: &Tokens) {
    let c = r.center();
    let w = r.width() * 0.34;
    let s = Stroke::new(2.4, t.tx);
    p.line_segment([c + vec2(-w, 0.0), c + vec2(-w * 0.25, 0.0)], s);
    p.line_segment([c + vec2(w * 0.25, 0.0), c + vec2(w, 0.0)], s);
    p.rect_stroke(
        Rect::from_center_size(c + vec2(-w * 0.35, 0.0), vec2(w * 0.4, w * 0.7)),
        CornerRadius::same(2),
        s,
        StrokeKind::Middle,
    );
    p.rect_stroke(
        Rect::from_center_size(c + vec2(w * 0.35, 0.0), vec2(w * 0.4, w * 0.7)),
        CornerRadius::same(2),
        s,
        StrokeKind::Middle,
    );
}

fn battery(p: &Painter, r: Rect, t: &Tokens) {
    let c = r.center();
    let w = r.width() * 0.5;
    let body = Rect::from_center_size(c, vec2(w, w * 0.55));
    let s = Stroke::new(2.4, t.tx);
    p.rect_stroke(body, CornerRadius::same(3), s, StrokeKind::Middle);
    p.rect_filled(
        Rect::from_center_size(pos2(body.right() + 3.0, c.y), vec2(5.0, w * 0.22)),
        CornerRadius::same(1),
        t.tx,
    );
    p.rect_filled(
        Rect::from_min_max(
            body.min + vec2(4.0, 4.0),
            pos2(body.left() + w * 0.4, body.bottom() - 4.0),
        ),
        CornerRadius::same(2),
        t.tx2,
    );
}

fn bluetooth(p: &Painter, r: Rect, t: &Tokens) {
    let c = r.center();
    let h = r.height() * 0.3;
    let w = h * 0.6;
    let pts = vec![
        c + vec2(-w, -h * 0.5),
        c + vec2(w, h * 0.5),
        c + vec2(0.0, h),
        c + vec2(0.0, -h),
        c + vec2(w, -h * 0.5),
        c + vec2(-w, h * 0.5),
    ];
    p.add(Shape::line(pts, Stroke::new(2.4, t.tx)));
}

fn away(p: &Painter, r: Rect, t: &Tokens) {
    let c = r.center();
    let w = r.width() * 0.3;
    p.rect_filled(
        Rect::from_center_size(c + vec2(-w * 0.6, 0.0), vec2(w * 0.7, w * 0.5)),
        CornerRadius::same(3),
        t.tx2,
    );
    arrow(p, c + vec2(-w * 0.1, 0.0), c + vec2(w, 0.0), t.tx, 3.0);
}

fn power(p: &Painter, r: Rect, t: &Tokens) {
    let c = r.center();
    let rad = r.width() * 0.2;
    let s = Stroke::new(2.4, t.tx);
    let mut arc: Vec<Pos2> = (0..=30)
        .map(|k| {
            let a = -std::f32::consts::FRAC_PI_2
                + 0.6
                + k as f32 / 30.0 * (std::f32::consts::TAU - 1.2);
            c + vec2(a.cos(), a.sin()) * rad
        })
        .collect();
    arc.dedup();
    p.add(Shape::line(arc, s));
    p.line_segment([c - vec2(0.0, rad * 1.1), c - vec2(0.0, rad * 0.1)], s);
}

/// Due finestre sovrapposte: G-Controller dietro (il nome sopra), un'altra davanti.
fn windows(p: &Painter, area: Rect, t: &Tokens) {
    let w = area.width().min(150.0);
    let h = area.height().min(104.0);
    let origin = pos2(area.center().x - w / 2.0, area.center().y - h / 2.0);
    let body = h - 18.0;
    let top = origin + vec2(0.0, 18.0);
    let back = Rect::from_min_size(top, vec2(w * 0.7, body * 0.7));
    let front = Rect::from_min_size(top + vec2(w * 0.3, body * 0.3), vec2(w * 0.7, body * 0.7));
    p.text(
        origin,
        Align2::LEFT_TOP,
        "G-Controller",
        Face::Body.font(11.0),
        t.tx2,
    );
    p.rect(
        back,
        CornerRadius::same(6),
        t.inset,
        Stroke::new(1.6, t.tx2),
        StrokeKind::Middle,
    );
    p.rect(
        front,
        CornerRadius::same(6),
        t.panel,
        Stroke::new(2.0, t.tx),
        StrokeKind::Middle,
    );
    p.text(
        pos2(front.center().x, top.y + body * 0.85),
        Align2::CENTER_CENTER,
        "Altra",
        Face::Semibold.font(12.0),
        t.tx,
    );
}

/// L'altezza della linea del tempo: le estremità, l'asse e tre righe di didascalie.
const TIMELINE_H: f32 = 80.0;

/// La linea del tempo dal comando al limite: le tappe che la scheda ha riportato, ognuna al
/// suo tempo vero.
fn timeline(p: &Painter, area: Rect, t: &Tokens, marks: &[super::cue::Milestone], limit_ms: u64) {
    let (x0, x1) = (area.left() + 4.0, area.right() - 4.0);
    p.text(
        pos2(x0, area.top()),
        Align2::LEFT_TOP,
        "0 s",
        Face::Body.font(11.0),
        t.tx2,
    );
    p.text(
        pos2(x1, area.top()),
        Align2::RIGHT_TOP,
        format!("{} s", it_num(limit_ms as f32 / 1000.0)),
        Face::Body.font(11.0),
        t.tx2,
    );
    let y = area.top() + 26.0;
    p.line_segment([pos2(x0, y), pos2(x1, y)], Stroke::new(2.0, t.line2));
    for x in [x0, x1] {
        p.line_segment(
            [pos2(x, y - 5.0), pos2(x, y + 5.0)],
            Stroke::new(2.0, t.tx2),
        );
    }
    let mut row = 0.0;
    for (name, at) in marks {
        let Some(ms) = at else { continue };
        let f = (*ms as f32 / limit_ms.max(1) as f32).clamp(0.0, 1.0);
        let x = x0 + (x1 - x0) * f;
        p.circle_filled(pos2(x, y), 5.0, t.ok);
        let (anchor, ax) = if f > 0.55 {
            (Align2::RIGHT_TOP, x + 3.0)
        } else {
            (Align2::LEFT_TOP, x - 3.0)
        };
        p.text(
            pos2(ax, y + 9.0 + row * 13.0),
            anchor,
            *name,
            Face::Body.font(11.0),
            t.tx2,
        );
        row += 1.0;
    }
}
