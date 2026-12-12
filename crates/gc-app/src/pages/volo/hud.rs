//! L'HUD della schermata di volo: orizzonte artificiale, rotta, nastri di velocità e quota (piano del volo, task 12).
//!
//! Due strati, in quest'ordine (spec §5): `paint_backdrop` (il video della telecamera della
//! scheda quando è vivo, `crate::video`; altrimenti cielo e terra, oppure il pieno `*-video`
//! senza un assetto fresco) e `paint_symbols` (tutto
//! il resto, linea dell'orizzonte compresa), che non legge i colori del tema ma solo
//! `HudTokens`. La disposizione è quella di `flight::layout::hud`, in coordinate
//! relative all'angolo dell'HUD; la scala di beccheggio si disegna solo dentro
//! `HudLayout::ladder_clip`, mai sopra l'arco di rollio o il simbolo dell'aereo.
//!
//! Niente valori inventati né ricordati: ogni numero viene dalla fotografia del quadro
//! (`FlightData`), «—» quando non è noto; l'orizzonte solo con `Att::Fresh`, dal suo
//! assetto `drawn` (che il core fa già scorrere fra gli ultimi due campioni); la prua,
//! come ogni numero, è l'ultimo campione vero.

use eframe::egui::{
    pos2, vec2, Align2, Color32, CornerRadius, FontId, Painter, Pos2, Rect, Shape, Stroke,
    StrokeKind, Ui, Vec2,
};
use gc_core::flight::gauges::{cardinal, heading_marks, tape_marks, wrap180};
use gc_core::flight::layout::{self, Box2, HudLayout, ROLL_INDEX, ROLL_TICK};
use gc_core::flight::view::{Att, FlightData, FlightParams, Remaining};

use crate::chrome::fix_name;
use crate::drone::{fill_polygon, loop_line};
use crate::fmt::{num, MISSING};
use crate::theme::{hud_tokens, Face, HudTokens, Tokens};
use crate::video::Shown;
use crate::widgets::{paint_icon, Icon};

/// Il fondo dell'HUD: l'orizzonte (rollio e beccheggio in gradi, dall'assetto `drawn`)
/// oppure il pieno senza assetto.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Backdrop {
    Horizon { roll: f32, pitch: f32 },
    Blank,
}

/// Quello che l'HUD mostra in un quadro: la fotografia, le soglie lette e il modo già
/// scritto (`chrome::mode_text`, `None` = non noto).
pub struct HudView<'a> {
    pub data: &'a FlightData,
    pub params: &'a FlightParams,
    pub mode: Option<&'a str>,
    /// Il video della scheda in questo quadro: vivo, è lo sfondo al posto di cielo e terra
    /// e i simboli ci stanno sopra (realtà aumentata).
    pub video: Shown,
}

/// L'orizzonte solo con `Att::Fresh`, dall'assetto `drawn`; altrimenti il pieno: mai
/// un orizzonte fermo (spec §5.1).
pub fn backdrop(data: &FlightData) -> Backdrop {
    match data.attitude {
        Att::Fresh { drawn, .. } => Backdrop::Horizon {
            roll: drawn.roll.to_degrees(),
            pitch: drawn.pitch.to_degrees(),
        },
        Att::Stale { .. } | Att::Missing => Backdrop::Blank,
    }
}

/// Le linee dei simboli e il loro contorno, più largo di `HALO_EXTRA` (DESIGN.md).
const LINE: f32 = 1.5;
const HALO_EXTRA: f32 = 2.4;
/// La linea dell'orizzonte (spec §5.1).
const HORIZON: f32 = 2.0;
/// Il simbolo dell'aereo (spec §5.1).
const AIRCRAFT_LINE: f32 = 3.5;
/// Lo spostamento delle otto copie del contorno di un testo.
const HALO_SHIFT: f32 = 1.2;
/// Bordo e angoli delle finestrelle dei valori.
const BOX_BORDER: f32 = 1.4;
const BOX_RADIUS: u8 = 4;
/// Il tratteggio delle linee di beccheggio sotto l'orizzonte (spec §5.1): 6 pieni, 5 vuoti.
const DASH: (f32, f32) = (6.0, 5.0);
/// Mezza lunghezza delle linee di beccheggio ogni 10° e di quelle a 5°.
const LADDER_MAJOR: f32 = 44.0;
const LADDER_MINOR: f32 = 24.0;
/// Spazio fra il capo di una linea di beccheggio e il suo numero.
const LADDER_NUMBER_GAP: f32 = 6.0;
/// Le tacche minori dell'arco di rollio (±10, ±20, ±45); le maggiori sono `ROLL_TICK`.
const ROLL_TICK_MINOR: f32 = 8.0;
/// Mezza base del triangolo dell'indice del rollio: con 5 px, a ±60° lo spigolo
/// più basso sta 8,7 px sopra il semipiano della scala (cos 60° · 10 + 8 − sin 60° · 5).
const ROLL_INDEX_HALF: f32 = 5.0;
/// I gradi di rollio dove l'arco finisce e l'indice si ferma.
const ROLL_LIMIT: f32 = 60.0;
/// I gradi che il nastro di rotta mostra (spec §5.2).
const HEADING_SPAN: f32 = 70.0;
/// Margine del nastro di rotta attorno ai 70° (`flight::layout::hud`: 8 per parte).
const HEADING_SIDE: f32 = 8.0;
/// Punti per unità dei nastri: almeno questi, così i numeri (ogni 5 unità) non si
/// toccano; nell'HUD alto il nastro mostra ±10 unità.
const TAPE_MIN_PX: f32 = 4.4;
const TAPE_UNITS: f32 = 20.0;
/// Le tacche dei nastri: lunghezza delle maggiori (ogni 5) e delle minori.
const TAPE_MAJOR: f32 = 11.0;
const TAPE_MINOR: f32 = 6.0;
/// La barra del variometro è piena a questa velocità verticale (spec §5.3).
const VARIO_FULL: f32 = 3.0;
/// Spazio fra una riga di testo e la pastiglia negli angoli.
const ROW_GAP: f32 = 1.0;
/// Spazio fra due righe di testo con il contorno: le copie spostate di 1,2 px di due
/// righe vicine si sfiorano appena, e le tre righe dell'angolo destro stanno nei suoi
/// 50 px.
const TEXT_ROW_GAP: f32 = 1.6;
/// La pastiglia dell'armamento negli angoli.
const CHIP_H: f32 = 18.0;
const CHIP_PAD: f32 = 6.0;
const CHIP_ICON: f32 = 12.0;
const CHIP_SPACE: f32 = 4.0;
/// Le icone accanto a un testo: lato e spazio.
const ICON: f32 = 16.0;
const ICON_GAP: f32 = 8.0;
/// L'icona accanto alla riga della batteria.
const SMALL_ICON: f32 = 12.0;
/// La freccia di casa: lato del quadrato che la contiene.
const HOME_ARROW: f32 = 20.0;

/// I valori più larghi di ogni finestrella: il numero ha il loro posto, allineato a
/// destra, così le cifre non ballano quando il valore cambia.
const WIDEST_SPEED: &str = "88,8";
const WIDEST_ALT: &str = "−888,8";
const WIDEST_VARIO: &str = "+88,8";
const WIDEST_HEADING: &str = "888°";
const WIDEST_TIME: &str = "888:88";
const WIDEST_DISTANCE: &str = "88888 m";

/// Le etichette dei nastri (spec §5.3) e del video (spec §5.4).
const SPEED_LABEL: &str = "VEL. SUOLO m/s";
const ALT_LABEL: &str = "QUOTA m · VARIO m/s";
const VIDEO_TAG: &str = "Video non collegato · orizzonte artificiale";
/// L'opacità (0-255) del velo scuro sopra il video, sotto i simboli: circa un terzo.
const VIDEO_DIM: u8 = 80;
const VIDEO_LIVE_TAG: &str = "Video della telecamera";
const VIDEO_STALE_TAG: &str = "Video fermo · orizzonte artificiale";
const DISARMED_LINE: &str = "Disarmato: nessun volo in corso";
const NO_ATTITUDE: &str = "Assetto non disponibile";

/// I caratteri dell'HUD (DESIGN.md: «Number readout» 600 15 px, «HUD mode» 700 18 px,
/// punti cardinali 700 13 px, numeri 500 12 px).
fn readout_font() -> FontId {
    Face::NumStrong.font(15.0)
}
fn small_readout_font() -> FontId {
    Face::NumStrong.font(13.0)
}
fn number_font() -> FontId {
    Face::Num.font(12.0)
}
fn label_font() -> FontId {
    Face::Label.font(11.0)
}
fn mode_font() -> FontId {
    Face::Chip.font(18.0)
}
fn cardinal_font() -> FontId {
    Face::Chip.font(13.0)
}
fn chip_font() -> FontId {
    Face::Chip.font(11.0)
}
fn text_font() -> FontId {
    Face::Body.font(13.0)
}
fn warning_font() -> FontId {
    Face::Body.font(14.0)
}

/// Disegna l'HUD nel rettangolo `rect`, ritagliato lì dentro. La disposizione viene da
/// `flight::layout::hud` con la larghezza e l'altezza del rettangolo; se non c'è (HUD
/// più piccolo dei minimi) non disegna niente.
pub fn draw_hud(ui: &mut Ui, rect: Rect, t: &Tokens, v: &HudView) {
    let Some(l) = layout::hud(rect.width(), rect.height()) else {
        return;
    };
    let painter = ui.painter_at(rect);
    let back = backdrop(v.data);
    let geo = Geo { o: rect.min, l };
    match v.video {
        Shown::Live { texture, size } => {
            painter.image(texture, rect, cover_uv(rect.size(), size), Color32::WHITE);
            // Un velo scuro: i simboli bianchi restano leggibili anche su un cielo chiaro.
            painter.rect_filled(
                rect,
                CornerRadius::ZERO,
                Color32::from_black_alpha(VIDEO_DIM),
            );
        }
        Shown::Stale | Shown::Absent => paint_backdrop(&painter, rect, t, &geo, back),
    }
    paint_symbols(&painter, &geo, &hud_tokens(), v, back);
}

/// La disposizione nelle coordinate della pagina: `o` è l'angolo dell'HUD.
struct Geo {
    o: Pos2,
    l: HudLayout,
}

impl Geo {
    fn rect(&self, b: Box2) -> Rect {
        Rect::from_min_size(self.o + vec2(b.x, b.y), vec2(b.w, b.h))
    }

    /// Il centro dell'HUD, dove sta il simbolo dell'aereo.
    fn center(&self) -> Pos2 {
        let (x, y) = self.l.ladder_clip.center;
        self.o + vec2(x, y)
    }

    /// Il punto `p` della pagina in coordinate dell'HUD.
    fn local(&self, p: Pos2) -> (f32, f32) {
        (p.x - self.o.x, p.y - self.o.y)
    }

    fn local_box(&self, r: Rect) -> Box2 {
        Box2 {
            x: r.min.x - self.o.x,
            y: r.min.y - self.o.y,
            w: r.width(),
            h: r.height(),
        }
    }
}

/// La parte dell'immagine `size` (pixel) che riempie un rettangolo di misura `area` senza
/// deformarla: l'immagine si ingrandisce finché copre tutto e si taglia, centrata, quello
/// che avanza (coordinate di texture 0-1). Un'immagine o un'area vuota: tutta l'immagine.
fn cover_uv(area: Vec2, size: [usize; 2]) -> Rect {
    let (iw, ih) = (size[0] as f32, size[1] as f32);
    let whole = Rect::from_min_max(Pos2::ZERO, pos2(1.0, 1.0));
    if iw <= 0.0 || ih <= 0.0 || area.x <= 0.0 || area.y <= 0.0 {
        return whole;
    }
    let scale = (area.x / iw).max(area.y / ih);
    let seen = vec2(area.x / (iw * scale), area.y / (ih * scale));
    Rect::from_center_size(pos2(0.5, 0.5), seen).intersect(whole)
}

/// La direzione dell'orizzonte sullo schermo (verso destra) e la normale verso la
/// terra, per il rollio `roll` in gradi: col rollio a destra il capo destro sale.
fn horizon_axes(roll: f32) -> (Vec2, Vec2) {
    let r = roll.to_radians();
    (vec2(r.cos(), -r.sin()), vec2(r.sin(), r.cos()))
}

/// Il punto dell'orizzonte sotto il centro: il beccheggio in su lo porta in giù.
fn horizon_point(geo: &Geo, roll: f32, pitch: f32) -> Pos2 {
    let (_, down) = horizon_axes(roll);
    geo.center() + down * pitch * geo.l.px_per_deg
}

/// Primo strato: cielo e terra con l'orizzonte, oppure il pieno `*-video`. L'unico
/// strato che legge i colori del tema.
fn paint_backdrop(p: &Painter, rect: Rect, t: &Tokens, geo: &Geo, back: Backdrop) {
    match back {
        Backdrop::Blank => {
            p.rect_filled(rect, CornerRadius::ZERO, t.video);
        }
        Backdrop::Horizon { roll, pitch } => {
            p.rect_filled(rect, CornerRadius::ZERO, t.sky);
            let (_, down) = horizon_axes(roll);
            let at = horizon_point(geo, roll, pitch);
            let corners = [
                rect.left_top(),
                rect.right_top(),
                rect.right_bottom(),
                rect.left_bottom(),
            ];
            let ground = clip_half_plane(&corners, at, down);
            if ground.len() >= 3 {
                fill_polygon(p, ground, t.ground);
            }
        }
    }
}

/// Il poligono convesso `poly` tagliato dal semipiano dei punti `q` con
/// `(q − at) · n ≥ 0` (Sutherland–Hodgman su un lato solo).
fn clip_half_plane(poly: &[Pos2], at: Pos2, n: Vec2) -> Vec<Pos2> {
    let side = |q: Pos2| (q - at).dot(n);
    let mut out = Vec::with_capacity(poly.len() + 1);
    for (i, &a) in poly.iter().enumerate() {
        let b = poly[(i + 1) % poly.len()];
        let (sa, sb) = (side(a), side(b));
        if sa >= 0.0 {
            out.push(a);
        }
        if (sa >= 0.0) != (sb >= 0.0) {
            out.push(a + (b - a) * (sa / (sa - sb)));
        }
    }
    out
}

/// Il tratto della retta per `at` con direzione `dir` dentro `rect`, se c'è.
fn line_in_rect(rect: Rect, at: Pos2, dir: Vec2) -> Option<[Pos2; 2]> {
    let (mut lo, mut hi) = (f32::NEG_INFINITY, f32::INFINITY);
    for (p, d, min, max) in [
        (at.x, dir.x, rect.left(), rect.right()),
        (at.y, dir.y, rect.top(), rect.bottom()),
    ] {
        if d.abs() < 1e-6 {
            if p < min || p > max {
                return None;
            }
        } else {
            let (a, b) = ((min - p) / d, (max - p) / d);
            lo = lo.max(a.min(b));
            hi = hi.min(a.max(b));
        }
    }
    (lo < hi).then(|| [at + dir * lo, at + dir * hi])
}

/// Secondo strato: tutto il resto, solo con i colori di `HudTokens`.
fn paint_symbols(p: &Painter, geo: &Geo, hud: &HudTokens, v: &HudView, back: Backdrop) {
    match back {
        Backdrop::Horizon { roll, pitch } => {
            paint_horizon_line(p, geo, hud, roll, pitch);
            paint_ladder(p, geo, hud, roll, pitch);
            paint_roll(p, geo, hud, roll);
        }
        Backdrop::Blank => paint_no_attitude(p, geo, hud, &v.data.attitude),
    }
    paint_aircraft(p, geo, hud);
    paint_heading(p, geo, hud, v.data);
    paint_tapes(p, geo, hud, v.data);
    paint_corners(p, geo, hud, v);
    paint_home(p, geo, hud, v.data);
    paint_video_tag(p, geo, hud, v.video);
}

/// Una serie di tratti con il loro contorno: prima tutti i contorni, poi le linee,
/// così nessun contorno copre una linea vicina.
fn strokes(p: &Painter, segs: &[[Pos2; 2]], width: f32, color: Color32, hud: &HudTokens) {
    for s in segs {
        p.line_segment(*s, Stroke::new(width + HALO_EXTRA, hud.halo));
    }
    for s in segs {
        p.line_segment(*s, Stroke::new(width, color));
    }
}

/// Una spezzata aperta con il suo contorno.
fn polyline(p: &Painter, points: Vec<Pos2>, width: f32, color: Color32, hud: &HudTokens) {
    p.add(Shape::line(
        points.clone(),
        Stroke::new(width + HALO_EXTRA, hud.halo),
    ));
    p.add(Shape::line(points, Stroke::new(width, color)));
}

/// Un poligono convesso pieno in `color` con il contorno sottile in `halo`.
fn haloed_fill(p: &Painter, points: Vec<Pos2>, color: Color32, hud: &HudTokens) {
    p.add(loop_line(&points, Stroke::new(HALO_EXTRA, hud.halo)));
    fill_polygon(p, points, color);
}

/// Un testo con il contorno: otto copie in `halo` spostate di 1,2 px, poi il testo.
/// Restituisce il rettangolo del testo.
pub fn halo_text(
    p: &Painter,
    pos: Pos2,
    anchor: Align2,
    text: &str,
    font: FontId,
    color: Color32,
    hud: &HudTokens,
) -> Rect {
    for dx in [-HALO_SHIFT, 0.0, HALO_SHIFT] {
        for dy in [-HALO_SHIFT, 0.0, HALO_SHIFT] {
            if dx != 0.0 || dy != 0.0 {
                p.text(pos + vec2(dx, dy), anchor, text, font.clone(), hud.halo);
            }
        }
    }
    p.text(pos, anchor, text, font, color)
}

/// La larghezza di `text` nel carattere `font`.
fn text_width(p: &Painter, text: &str, font: FontId) -> f32 {
    p.layout_no_wrap(text.to_string(), font, Color32::WHITE)
        .size()
        .x
}

fn text_height(p: &Painter, font: FontId) -> f32 {
    p.layout_no_wrap("0".to_string(), font, Color32::WHITE)
        .size()
        .y
}

/// La linea dell'orizzonte, 2 px a tutta larghezza (il ritaglio del pittore è il
/// rettangolo dell'HUD).
fn paint_horizon_line(p: &Painter, geo: &Geo, hud: &HudTokens, roll: f32, pitch: f32) {
    let (along, _) = horizon_axes(roll);
    let at = horizon_point(geo, roll, pitch);
    if let Some(seg) = line_in_rect(p.clip_rect(), at, along) {
        strokes(p, &[seg], HORIZON, hud.ink, hud);
    }
}

/// I pezzi visibili del tratto da `a` a `b`: dove `LadderClip::contains_point` è vero,
/// campionato a 1 px (più i capi dei pieni del tratteggio); con `dashed` solo i pieni
/// del tratteggio 6/5, contati da `a`.
fn ladder_pieces(geo: &Geo, a: Pos2, b: Pos2, dashed: bool) -> Vec<[Pos2; 2]> {
    let len = (b - a).length();
    if len < 1.0 {
        return Vec::new();
    }
    let dir = (b - a) / len;
    let period = DASH.0 + DASH.1;
    let mut samples: Vec<f32> = (0..=len.floor() as usize).map(|i| i as f32).collect();
    samples.push(len);
    if dashed {
        let mut k = 0.0;
        while k * period <= len {
            samples.push(k * period);
            samples.push((k * period + DASH.0).min(len));
            k += 1.0;
        }
    }
    samples.sort_by(f32::total_cmp);
    samples.dedup_by(|x, y| (*x - *y).abs() < 1e-3);
    let inside = |s: f32| {
        let (x, y) = geo.local(a + dir * s);
        let on = !dashed || s % period <= DASH.0 + 1e-3;
        on && geo.l.ladder_clip.contains_point(x, y)
    };
    let mut pieces = Vec::new();
    let mut run: Option<(f32, f32)> = None;
    for s in samples {
        if inside(s) {
            run = Some(run.map_or((s, s), |(s0, _)| (s0, s)));
        } else if let Some((s0, s1)) = run.take() {
            pieces.push((s0, s1));
        }
    }
    pieces.extend(run);
    pieces
        .into_iter()
        .filter(|(s0, s1)| s1 - s0 >= 0.5)
        .map(|(s0, s1)| [a + dir * s0, a + dir * s1])
        .collect()
}

/// La scala di beccheggio di un quadro: i pezzi pieni (sopra l'orizzonte), quelli del
/// tratteggio (sotto) e i numeri con il loro rettangolo, tutti dentro `ladder_clip`.
struct Ladder {
    solid: Vec<[Pos2; 2]>,
    dashed: Vec<[Pos2; 2]>,
    numbers: Vec<(Rect, String)>,
}

/// Le linee di beccheggio da −30° a +30° ogni 5° (non a 0°), piene sopra l'orizzonte e
/// tratteggiate sotto, con i numeri ogni 10° ai due capi: una linea si spezza dove
/// `ladder_clip` non la vuole, un numero si omette se `contains_box` non accetta il
/// suo rettangolo con il contorno. `size` dà la misura di un numero.
fn ladder(geo: &Geo, roll: f32, pitch: f32, size: &dyn Fn(&str) -> Vec2) -> Ladder {
    let (along, down) = horizon_axes(roll);
    let zero = horizon_point(geo, roll, pitch);
    let mut out = Ladder {
        solid: Vec::new(),
        dashed: Vec::new(),
        numbers: Vec::new(),
    };
    for deg in (-30..=30).step_by(5).filter(|d| *d != 0) {
        let major = deg % 10 == 0;
        let half = if major { LADDER_MAJOR } else { LADDER_MINOR };
        let mid = zero - down * deg as f32 * geo.l.px_per_deg;
        let (a, b) = (mid - along * half, mid + along * half);
        let below = deg < 0;
        let pieces = ladder_pieces(geo, a, b, below);
        if below {
            out.dashed.extend(pieces);
        } else {
            out.solid.extend(pieces);
        }
        if major {
            let text = num(Some(f64::from(deg)), 0);
            let s = size(&text);
            for (end, out_dir) in [(a, -along), (b, along)] {
                let center = end + out_dir * (LADDER_NUMBER_GAP + s.x / 2.0);
                let rect = Rect::from_center_size(center, s);
                if geo
                    .l
                    .ladder_clip
                    .contains_box(&geo.local_box(rect.expand(HALO_SHIFT)))
                {
                    out.numbers.push((rect, text.clone()));
                }
            }
        }
    }
    out
}

/// Disegna la scala di beccheggio (`ladder`).
fn paint_ladder(p: &Painter, geo: &Geo, hud: &HudTokens, roll: f32, pitch: f32) {
    let size = |text: &str| {
        p.layout_no_wrap(text.to_string(), number_font(), Color32::WHITE)
            .size()
    };
    let l = ladder(geo, roll, pitch, &size);
    strokes(p, &l.solid, LINE, hud.ink, hud);
    strokes(p, &l.dashed, LINE, hud.ink, hud);
    for (rect, text) in l.numbers {
        halo_text(
            p,
            rect.center(),
            Align2::CENTER_CENTER,
            &text,
            number_font(),
            hud.ink,
            hud,
        );
    }
}

/// Il punto a `deg` gradi dalla verticale (positivi a destra) a distanza `r` dal centro.
fn on_arc(c: Pos2, r: f32, deg: f32) -> Pos2 {
    let a = deg.to_radians();
    c + vec2(a.sin(), -a.cos()) * r
}

/// L'arco di rollio da −60° a +60° con le tacche verso l'esterno e l'indice
/// (`roll_index`). Senza assetto non si disegna: un arco senza indice non dice niente,
/// e lascia il posto all'avviso.
fn paint_roll(p: &Painter, geo: &Geo, hud: &HudTokens, roll: f32) {
    let Some(r) = geo.l.roll_radius else {
        return;
    };
    let c = geo.center();
    let arc: Vec<Pos2> = (-30..=30).map(|k| on_arc(c, r, k as f32 * 2.0)).collect();
    polyline(p, arc, LINE, hud.ink, hud);
    let ticks: Vec<[Pos2; 2]> = [-60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60]
        .into_iter()
        .map(|deg: i32| {
            let len = if deg % 30 == 0 {
                ROLL_TICK
            } else {
                ROLL_TICK_MINOR
            };
            let deg = deg as f32;
            [on_arc(c, r, deg), on_arc(c, r + len, deg)]
        })
        .collect();
    strokes(p, &ticks, LINE, hud.ink, hud);
    haloed_fill(p, roll_index(c, r, roll).to_vec(), hud.ink, hud);
}

/// L'indice del rollio `roll` (gradi) sull'arco di raggio `r` attorno a `c`: la base
/// sull'arco, la punta `ROLL_INDEX` px verso il centro, all'angolo −rollio (l'alto del
/// mondo), fermo a ±60°. Con la base sull'arco anche ai capi i suoi spigoli restano a
/// `LADDER_CLEAR` dal semipiano della scala (`LadderClip`).
fn roll_index(c: Pos2, r: f32, roll: f32) -> [Pos2; 3] {
    let at = (-roll).clamp(-ROLL_LIMIT, ROLL_LIMIT);
    let base = on_arc(c, r, at);
    let tip = on_arc(c, r - ROLL_INDEX, at);
    let side = (base - c).normalized().rot90() * ROLL_INDEX_HALF;
    [tip, base + side, base - side]
}

/// Senza un assetto fresco: niente orizzonte, scala, arco e indice; sopra il simbolo
/// dell'aereo l'icona di avviso e il testo che dice perché (spec §5.1).
fn paint_no_attitude(p: &Painter, geo: &Geo, hud: &HudTokens, att: &Att) {
    let text = match att {
        Att::Stale { age } => format!(
            "Assetto non aggiornato da {} s",
            num(Some(age.as_secs_f64()), 1)
        ),
        Att::Fresh { .. } | Att::Missing => NO_ATTITUDE.to_string(),
    };
    let area = geo.rect(warning_area(&geo.l));
    let w = text_width(p, &text, warning_font());
    let h = text_height(p, warning_font()).max(ICON);
    let left = area.center().x - (ICON + ICON_GAP + w) / 2.0;
    let mid = area.bottom() - h / 2.0;
    let icon = Rect::from_center_size(pos2(left + ICON / 2.0, mid), Vec2::splat(ICON));
    paint_icon(p, icon, Icon::Alert, hud.warn);
    halo_text(
        p,
        pos2(icon.right() + ICON_GAP, mid),
        Align2::LEFT_CENTER,
        &text,
        warning_font(),
        hud.ink,
        hud,
    );
}

/// Il posto dell'avviso senza assetto: fra i nastri, sotto la rotta e sopra il simbolo
/// dell'aereo, a `LADDER_CLEAR` da lui.
pub(crate) fn warning_area(l: &HudLayout) -> Box2 {
    let top = l
        .heading_tape
        .map_or(l.heading_box.bottom(), |t| t.bottom())
        + 4.0;
    let bottom = l.aircraft.y - layout::LADDER_CLEAR;
    Box2 {
        x: l.speed_tape.right() + 8.0,
        y: top,
        w: l.alt_tape.x - l.speed_tape.right() - 16.0,
        h: (bottom - top).max(0.0),
    }
}

/// Il simbolo dell'aereo fisso al centro: due ali piegate in giù e il punto centrale,
/// 3,5 px con il contorno, tutto dentro `HudLayout::aircraft`.
fn paint_aircraft(p: &Painter, geo: &Geo, hud: &HudTokens) {
    let c = geo.center();
    // Il contorno arriva a (3,5 + 2,4) / 2 = 2,95 px dalla linea: le ali e il punto
    // restano a 2,95 px dai bordi del rettangolo del simbolo, contorno compreso.
    let reach = (AIRCRAFT_LINE + HALO_EXTRA) / 2.0;
    let frame = geo.rect(geo.l.aircraft);
    let wing = frame.width() / 2.0 - reach;
    let drop = frame.bottom() - c.y - reach;
    let elbow = 16.0;
    for s in [-1.0, 1.0] {
        polyline(
            p,
            vec![
                c + vec2(s * wing, 0.0),
                c + vec2(s * elbow, 0.0),
                c + vec2(s * elbow, drop),
            ],
            AIRCRAFT_LINE,
            hud.ink,
            hud,
        );
    }
    p.circle_filled(c, AIRCRAFT_LINE / 2.0 + HALO_EXTRA / 2.0, hud.halo);
    p.circle_filled(c, AIRCRAFT_LINE / 2.0, hud.ink);
}

/// Una finestrella dei valori: fondo `readout`, bordo `ink` 1,4 px, angoli 4 px.
fn readout_box(p: &Painter, rect: Rect, hud: &HudTokens) {
    p.rect(
        rect,
        CornerRadius::same(BOX_RADIUS),
        hud.readout,
        Stroke::new(BOX_BORDER, hud.ink),
        StrokeKind::Inside,
    );
}

/// Il valore `text` nella finestrella `rect`, al posto del valore più largo `widest`
/// e allineato a destra; «—» al centro.
fn readout_value(p: &Painter, rect: Rect, text: &str, widest: &str, font: FontId, hud: &HudTokens) {
    if text == MISSING {
        p.text(rect.center(), Align2::CENTER_CENTER, text, font, hud.ink);
        return;
    }
    let slot = text_width(p, widest, font.clone());
    let right = rect.center().x + slot / 2.0;
    p.text(
        pos2(right, rect.center().y),
        Align2::RIGHT_CENTER,
        text,
        font,
        hud.ink,
    );
}

/// La prua a tre cifre, da 0 a 359 («—» se non nota).
fn heading_text(heading: Option<f32>) -> String {
    heading.filter(|h| h.is_finite()).map_or_else(
        || MISSING.to_string(),
        |h| format!("{:03}°", (h.round() as i64).rem_euclid(360)),
    )
}

/// Il nastro di rotta (70°, una tacca ogni 5°, una scritta ogni 30°), la finestrella
/// della prua e l'indice magenta di casa entro ±35° dalla prua.
fn paint_heading(p: &Painter, geo: &Geo, hud: &HudTokens, data: &FlightData) {
    let boxed = geo.rect(geo.l.heading_box);
    let heading = data.heading_deg.filter(|h| h.is_finite());
    let tape = geo.l.heading_tape.map(|b| geo.rect(b));
    if let Some(tape) = tape {
        p.rect_filled(tape, CornerRadius::same(BOX_RADIUS), hud.band);
        if let Some(h) = heading {
            let per_deg = (tape.width() - 2.0 * HEADING_SIDE) / HEADING_SPAN;
            let keep_off = boxed.expand(2.0);
            let mut ticks = Vec::new();
            for (deg, off, major) in heading_marks(f64::from(h)) {
                let x = tape.center().x + off * per_deg;
                if (x - boxed.center().x).abs() <= keep_off.width() / 2.0 {
                    continue;
                }
                let len = if major { 9.0 } else { 5.0 };
                ticks.push([
                    pos2(x, tape.bottom() - 2.0),
                    pos2(x, tape.bottom() - 2.0 - len),
                ]);
                if major {
                    let (text, font) = match cardinal(deg) {
                        Some(c) => (c.to_string(), cardinal_font()),
                        None => (deg.to_string(), number_font()),
                    };
                    let w = text_width(p, &text, font.clone());
                    let h = text_height(p, font.clone());
                    let rect = Rect::from_min_size(pos2(x - w / 2.0, tape.top() + 1.0), vec2(w, h));
                    let fits = tape.contains_rect(rect.expand(HALO_SHIFT));
                    if fits && !rect.expand(HALO_SHIFT).intersects(keep_off) {
                        halo_text(
                            p,
                            rect.center_top(),
                            Align2::CENTER_TOP,
                            &text,
                            font,
                            hud.ink,
                            hud,
                        );
                    }
                }
            }
            strokes(p, &ticks, LINE, hud.ink, hud);
        }
    }
    readout_box(p, boxed, hud);
    readout_value(
        p,
        boxed,
        &heading_text(heading),
        WIDEST_HEADING,
        readout_font(),
        hud,
    );
    if let (Some(tape), Some(h), Some(b)) = (tape, heading, data.home_bearing_deg) {
        let off = wrap180(f64::from(b) - f64::from(h)) as f32;
        if off.abs() <= HEADING_SPAN / 2.0 {
            let per_deg = (tape.width() - 2.0 * HEADING_SIDE) / HEADING_SPAN;
            let x = tape.center().x + off * per_deg;
            let y = tape.bottom();
            haloed_fill(
                p,
                vec![pos2(x, y - 6.0), pos2(x + 5.0, y), pos2(x - 5.0, y)],
                hud.target,
                hud,
            );
        }
    }
}

/// Un nastro verticale: da che parte stanno le tacche e i numeri.
#[derive(Clone, Copy, PartialEq)]
enum Side {
    /// Tacche sul bordo destro (verso il centro), numeri a sinistra: la velocità.
    Right,
    /// Tacche sul bordo sinistro, numeri a destra: la quota.
    Left,
}

/// Il nastro `tape` centrato sul valore `value` (`None`: nessuna tacca), con il
/// pavimento `floor`, senza tacche né numeri sotto le finestrelle `boxes`.
fn paint_tape(
    p: &Painter,
    tape: Rect,
    value: Option<f32>,
    floor: Option<f64>,
    side: Side,
    boxes: &[Rect],
    hud: &HudTokens,
) {
    p.rect_filled(tape, CornerRadius::same(BOX_RADIUS), hud.band);
    let Some(value) = value.filter(|v| v.is_finite()) else {
        return;
    };
    let per_unit = (tape.height() / TAPE_UNITS).max(TAPE_MIN_PX);
    let half_span = f64::from(tape.height() / 2.0 / per_unit);
    let mid = tape.center().y;
    let under = |r: Rect| boxes.iter().any(|b| b.intersects(r));
    let mut ticks = Vec::new();
    let mut numbers = Vec::new();
    for (v, major) in tape_marks(f64::from(value), half_span, floor) {
        let y = mid - (v as f32 - value) * per_unit;
        let len = if major { TAPE_MAJOR } else { TAPE_MINOR };
        let (edge, inward) = match side {
            Side::Right => (tape.right() - 1.0, -1.0),
            Side::Left => (tape.left() + 1.0, 1.0),
        };
        let tick = [pos2(edge, y), pos2(edge + inward * len, y)];
        if under(Rect::from_two_pos(tick[0], tick[1]).expand(1.0)) {
            continue;
        }
        ticks.push(tick);
        if major {
            let text = num(Some(v as f64), 0);
            let w = text_width(p, &text, number_font());
            let h = text_height(p, number_font());
            let x = edge + inward * (TAPE_MAJOR + 3.0);
            let rect = match side {
                Side::Right => Rect::from_min_size(pos2(x - w, y - h / 2.0), vec2(w, h)),
                Side::Left => Rect::from_min_size(pos2(x, y - h / 2.0), vec2(w, h)),
            };
            let halo = rect.expand(HALO_SHIFT);
            if tape.contains_rect(halo) && !under(halo) {
                numbers.push((rect.center(), text));
            }
        }
    }
    strokes(p, &ticks, LINE, hud.ink, hud);
    for (center, text) in numbers {
        halo_text(
            p,
            center,
            Align2::CENTER_CENTER,
            &text,
            number_font(),
            hud.ink,
            hud,
        );
    }
}

/// La velocità verticale con il segno: «+» in salita, «−» in discesa, nessun segno a
/// zero dopo l'arrotondamento.
fn vario_text(climb: Option<f32>) -> String {
    let text = num(climb.map(f64::from), 1);
    match climb {
        Some(c) if c.is_finite() && !text.starts_with('−') && text != "0,0" => format!("+{text}"),
        _ => text,
    }
}

/// I nastri della velocità al suolo e della quota con le loro finestrelle, la
/// finestrella e la barra del variometro, le etichette.
fn paint_tapes(p: &Painter, geo: &Geo, hud: &HudTokens, data: &FlightData) {
    let l = &geo.l;
    let speed_box = geo.rect(l.speed_box);
    let alt_box = geo.rect(l.alt_box);
    let vario_box = geo.rect(l.vario_box);
    paint_tape(
        p,
        geo.rect(l.speed_tape),
        data.ground_speed,
        Some(0.0),
        Side::Right,
        &[speed_box],
        hud,
    );
    paint_tape(
        p,
        geo.rect(l.alt_tape),
        data.rel_alt,
        None,
        Side::Left,
        &[alt_box, vario_box],
        hud,
    );
    readout_box(p, speed_box, hud);
    readout_value(
        p,
        speed_box,
        &num(data.ground_speed.map(f64::from), 1),
        WIDEST_SPEED,
        readout_font(),
        hud,
    );
    readout_box(p, alt_box, hud);
    readout_value(
        p,
        alt_box,
        &num(data.rel_alt.map(f64::from), 1),
        WIDEST_ALT,
        readout_font(),
        hud,
    );
    readout_box(p, vario_box, hud);
    readout_value(
        p,
        vario_box,
        &vario_text(data.climb),
        WIDEST_VARIO,
        small_readout_font(),
        hud,
    );
    let bar = geo.rect(l.vario_bar);
    p.rect_filled(bar, CornerRadius::same(2), hud.band);
    if let Some(c) = data.climb.filter(|c| c.is_finite()) {
        let frac = (c / VARIO_FULL).clamp(-1.0, 1.0);
        let end = bar.center().y - frac * bar.height() / 2.0;
        let fill = Rect::from_x_y_ranges(
            bar.x_range(),
            end.min(bar.center().y)..=end.max(bar.center().y),
        );
        if fill.height() >= 1.0 {
            p.rect_filled(fill, CornerRadius::ZERO, hud.ink);
        }
    }
    strokes(
        p,
        &[[
            pos2(bar.left() - 2.0, bar.center().y),
            pos2(bar.right() + 2.0, bar.center().y),
        ]],
        1.0,
        hud.ink,
        hud,
    );
    let speed_label = geo.rect(l.speed_label);
    halo_text(
        p,
        speed_label.left_center(),
        Align2::LEFT_CENTER,
        SPEED_LABEL,
        label_font(),
        hud.ink,
        hud,
    );
    let alt_label = geo.rect(l.alt_label);
    halo_text(
        p,
        alt_label.right_center(),
        Align2::RIGHT_CENTER,
        ALT_LABEL,
        label_font(),
        hud.ink,
        hud,
    );
}

/// Il tempo da armato in minuti e secondi («m:ss», i minuti senza limite).
pub(super) fn armed_time(secs: u64) -> String {
    format!("{}:{:02}", secs / 60, secs % 60)
}

/// La pastiglia dell'armamento con il bordo sinistro a `left_top`: armato = pieno
/// `bad` con il lucchetto e «ARMATO» in `bad_ink`; disarmato = lucchetto e
/// «DISARMATO» in `ink` su `readout`; non noto = «—».
fn arm_chip(p: &Painter, left_top: Pos2, armed: Option<bool>, hud: &HudTokens) {
    let (fill, ink, glyph, word) = match armed {
        Some(true) => (hud.bad, hud.bad_ink, Icon::Lock, "ARMATO"),
        Some(false) => (hud.readout, hud.ink, Icon::Lock, "DISARMATO"),
        None => (hud.readout, hud.ink, Icon::Dash, MISSING),
    };
    let w = text_width(p, word, chip_font());
    let rect = Rect::from_min_size(
        left_top,
        vec2(CHIP_PAD + CHIP_ICON + CHIP_SPACE + w + CHIP_PAD, CHIP_H),
    );
    let border = if armed == Some(true) {
        Stroke::NONE
    } else {
        Stroke::new(1.0, hud.ink)
    };
    p.rect(
        rect,
        CornerRadius::same(BOX_RADIUS),
        fill,
        border,
        StrokeKind::Inside,
    );
    let icon = Rect::from_center_size(
        pos2(rect.left() + CHIP_PAD + CHIP_ICON / 2.0, rect.center().y),
        Vec2::splat(CHIP_ICON),
    );
    paint_icon(p, icon, glyph, ink);
    p.text(
        pos2(icon.right() + CHIP_SPACE, rect.center().y),
        Align2::LEFT_CENTER,
        word,
        chip_font(),
        ink,
    );
}

/// La riga della batteria: con la tensione sotto `BATT_CRT_VOLT` rossa con la croce e
/// «CRITICA», sotto `BATT_LOW_VOLT` ambra con il triangolo e «BASSA» (spec §11: icona e
/// una parola); senza soglie lette nessun segno.
fn battery_look(
    data: &FlightData,
    params: &FlightParams,
    hud: &HudTokens,
) -> Option<(Color32, Icon, &'static str)> {
    let volt = data.volt.filter(|v| v.is_finite())?;
    let below = |limit: Option<f32>| limit.is_some_and(|l| volt < l);
    if below(params.batt_crt_volt) {
        Some((hud.bad, Icon::Cross, "CRITICA"))
    } else if below(params.batt_low_volt) {
        Some((hud.warn, Icon::Alert, "BASSA"))
    } else {
        None
    }
}

/// Le righe dell'angolo destro: GPS, pacchetti persi, batteria (unità attaccate, per
/// stare nell'angolo con icona e parola).
fn right_rows(data: &FlightData, word: Option<&str>) -> [String; 3] {
    let gps = match data.gps {
        Some((fix, sats)) => format!(
            "GPS {} · {} sat",
            fix_name(fix),
            sats.map_or_else(|| MISSING.to_string(), |n| n.to_string())
        ),
        None => format!("GPS {MISSING}"),
    };
    let loss = match data.loss_percent {
        Some(l) => format!("pacchetti persi {} %", num(Some(f64::from(l)), 1)),
        None => format!("pacchetti persi {MISSING}"),
    };
    let percent = match data.remaining {
        Remaining::Percent(n) => n.to_string(),
        Remaining::CapacityMismatch { .. } | Remaining::Unknown => MISSING.to_string(),
    };
    let mut battery = format!(
        "{}V·{}A·{percent}%",
        num(data.volt.map(f64::from), 2),
        num(data.current_a.map(f64::from), 1),
    );
    if let Some(word) = word {
        battery.push(' ');
        battery.push_str(word);
    }
    [gps, loss, battery]
}

/// Il carattere delle righe dell'angolo destro.
fn corner_font() -> FontId {
    Face::Num.font(11.0)
}

/// Gli angoli (spec §5.4): a sinistra il modo, la pastiglia dell'armamento e il tempo
/// da armato; a destra GPS, pacchetti persi e batteria.
fn paint_corners(p: &Painter, geo: &Geo, hud: &HudTokens, v: &HudView) {
    let Some((left, right)) = geo.l.corners else {
        return;
    };
    let (left, right) = (geo.rect(left), geo.rect(right));
    let data = v.data;
    let mode = v
        .mode
        .map_or_else(|| MISSING.to_string(), str::to_uppercase);
    let start = left.left_top() + Vec2::splat(HALO_SHIFT);
    let mode_rect = halo_text(p, start, Align2::LEFT_TOP, &mode, mode_font(), hud.ink, hud);
    let chip_top = mode_rect.bottom() + ROW_GAP;
    arm_chip(p, pos2(left.left(), chip_top), data.armed, hud);
    let row = chip_top + CHIP_H + ROW_GAP + HALO_SHIFT;
    let row_h = text_height(p, text_font()).max(text_height(p, number_font()));
    let mid = row + row_h / 2.0;
    match (data.armed, data.armed_for) {
        (Some(false), _) => {
            halo_text(
                p,
                pos2(start.x, mid),
                Align2::LEFT_CENTER,
                DISARMED_LINE,
                text_font(),
                hud.ink,
                hud,
            );
        }
        (Some(true), Some(d)) => {
            let slot = text_width(p, WIDEST_TIME, number_font());
            let right_x = start.x + slot;
            halo_text(
                p,
                pos2(right_x, mid),
                Align2::RIGHT_CENTER,
                &armed_time(d.as_secs()),
                number_font(),
                hud.ink,
                hud,
            );
            halo_text(
                p,
                pos2(right_x + 2.0 * HALO_SHIFT + 2.0, mid),
                Align2::LEFT_CENTER,
                "da armato",
                text_font(),
                hud.ink,
                hud,
            );
        }
        (Some(true), None) | (None, _) => {
            halo_text(
                p,
                pos2(start.x, mid),
                Align2::LEFT_CENTER,
                MISSING,
                number_font(),
                hud.ink,
                hud,
            );
        }
    }
    let x = right.right() - HALO_SHIFT;
    let mut y = right.top() + HALO_SHIFT;
    let look = battery_look(data, v.params, hud);
    let rows = right_rows(data, look.map(|(_, _, word)| word));
    for (i, text) in rows.iter().enumerate() {
        let battery = i + 1 == rows.len();
        let color = match look {
            Some((c, ..)) if battery => c,
            _ => hud.ink,
        };
        let r = halo_text(
            p,
            pos2(x, y),
            Align2::RIGHT_TOP,
            text,
            corner_font(),
            color,
            hud,
        );
        if let (true, Some((c, icon, _))) = (battery, look) {
            let at = Rect::from_center_size(
                pos2(r.left() - HALO_SHIFT - 4.0 - SMALL_ICON / 2.0, r.center().y),
                Vec2::splat(SMALL_ICON),
            );
            paint_icon(p, at, icon, c);
        }
        y = r.bottom() + TEXT_ROW_GAP;
    }
}

/// In basso al centro la freccia magenta verso casa, rispetto alla prua, e «Casa N m»:
/// solo con la distanza (posizione dal vivo e casa note); la freccia solo con la prua
/// e la direzione di casa.
fn paint_home(p: &Painter, geo: &Geo, hud: &HudTokens, data: &FlightData) {
    let (Some(area), Some(dist)) = (geo.l.home, data.home_distance_m.filter(|d| d.is_finite()))
    else {
        return;
    };
    let area = geo.rect(area);
    let heading = data.heading_deg.filter(|h| h.is_finite());
    let bearing = data.home_bearing_deg.filter(|b| b.is_finite());
    if let (Some(h), Some(b)) = (heading, bearing) {
        let c = pos2(area.center().x, area.top() + HOME_ARROW / 2.0);
        let a = (b - h).to_radians();
        let (sin, cos) = a.sin_cos();
        let at = |x: f32, y: f32| c + vec2(x * cos - y * sin, x * sin + y * cos);
        let (tip, right, notch, left) = (at(0.0, -9.0), at(6.0, 8.0), at(0.0, 4.0), at(-6.0, 8.0));
        p.add(loop_line(
            &[tip, right, notch, left],
            Stroke::new(HALO_EXTRA, hud.halo),
        ));
        fill_polygon(p, vec![tip, right, notch], hud.target);
        fill_polygon(p, vec![tip, notch, left], hud.target);
    }
    let value = format!("{} m", num(Some(f64::from(dist)), 0));
    let word = "Casa";
    let gap = text_width(p, " ", number_font()) + 2.0 * HALO_SHIFT;
    let total =
        text_width(p, word, number_font()) + gap + text_width(p, WIDEST_DISTANCE, number_font());
    let left = area.center().x - total / 2.0;
    let mid = area.bottom() - HALO_SHIFT - text_height(p, number_font()) / 2.0;
    halo_text(
        p,
        pos2(left, mid),
        Align2::LEFT_CENTER,
        word,
        number_font(),
        hud.ink,
        hud,
    );
    halo_text(
        p,
        pos2(left + total, mid),
        Align2::RIGHT_CENTER,
        &value,
        number_font(),
        hud.ink,
        hud,
    );
}

/// Il testo dell'etichetta del video: che cosa c'è dietro i simboli.
fn video_tag(video: Shown) -> &'static str {
    match video {
        Shown::Live { .. } => VIDEO_LIVE_TAG,
        Shown::Stale => VIDEO_STALE_TAG,
        Shown::Absent => VIDEO_TAG,
    }
}

/// L'etichetta in basso a sinistra: la telecamera e lo stato del video (`video_tag`), su
/// `readout`.
fn paint_video_tag(p: &Painter, geo: &Geo, hud: &HudTokens, video: Shown) {
    let Some(tag) = geo.l.video_tag else {
        return;
    };
    let tag = geo.rect(tag);
    let text = video_tag(video);
    let w = 8.0 + ICON + ICON_GAP + text_width(p, text, text_font()) + 10.0;
    let band = Rect::from_min_size(tag.min, vec2(w.min(tag.width()), tag.height()));
    p.rect_filled(band, CornerRadius::same(BOX_RADIUS), hud.readout);
    let icon = Rect::from_center_size(
        pos2(band.left() + 8.0 + ICON / 2.0, band.center().y),
        Vec2::splat(ICON),
    );
    paint_icon(p, icon, Icon::Video, hud.ink);
    p.text(
        pos2(icon.right() + ICON_GAP, band.center().y),
        Align2::LEFT_CENTER,
        text,
        text_font(),
        hud.ink,
    );
}

/// Le regole di geometria dell'HUD nel rettangolo `hud` di un disegno: ogni testo che
/// lo tocca sta dentro il rettangolo di un suo elemento di `HudLayout` (la finestra
/// della scala per i numeri di beccheggio, `warning_area` per l'avviso senza
/// assetto), con il contorno di 1,2 px. Senza disposizione nessun testo. Le usano le
/// prove qui e `check_hud_part` della pagina.
#[cfg(test)]
pub(crate) fn check_hud(shot: &crate::testkit::Shot, hud: Rect, case: &str) {
    let inside: Vec<_> = shot
        .texts
        .iter()
        .filter(|d| hud.intersects(d.rect))
        .collect();
    let Some(l) = layout::hud(hud.width(), hud.height()) else {
        assert!(inside.is_empty(), "{case}: testi in un HUD che non ci sta");
        return;
    };
    let geo = Geo { o: hud.min, l };
    let mut elements = vec![
        l.heading_box,
        l.speed_tape,
        l.speed_box,
        l.speed_label,
        l.alt_tape,
        l.alt_box,
        l.vario_box,
        l.alt_label,
        l.ladder,
        warning_area(&l),
    ];
    elements.extend(l.heading_tape);
    elements.extend(l.home);
    elements.extend(l.video_tag);
    if let Some((left, right)) = l.corners {
        elements.extend([left, right]);
    }
    for d in inside {
        assert!(
            elements
                .iter()
                .any(|e| geo.rect(*e).expand(HALO_SHIFT + 0.01).contains_rect(d.rect)),
            "{case}: \"{}\" fuori dagli elementi dell'HUD ({:?})",
            d.text,
            d.rect
        );
    }
}

#[cfg(test)]
mod tests {
    use std::time::Duration;

    use eframe::egui::epaint::{ClippedShape, ColorMode};
    use eframe::egui::{self, Context};
    use gc_core::flight::geo::LatLon;
    use gc_core::flight::view::{EkfVerdict, Fix, LinkPhase};
    use gc_core::vehicle::Attitude;

    use super::*;
    use crate::testkit::{self, Shot, SCALES};
    use crate::theme::{tokens, ThemeKind};

    /// Una forma del disegno con il suo colore (riempimento e tratto per percorsi e
    /// rettangoli).
    #[derive(Debug, Clone, PartialEq)]
    enum Prim {
        Seg([Pos2; 2], f32, Color32),
        Path(Vec<Pos2>, Color32, Color32),
        Rect(Rect, Color32, Color32),
        Circle(Pos2, f32, Color32),
        Text(Rect, String, Color32),
    }

    impl Prim {
        fn colors(&self) -> Vec<Color32> {
            match self {
                Prim::Seg(_, _, c) | Prim::Circle(_, _, c) | Prim::Text(_, _, c) => vec![*c],
                Prim::Path(_, a, b) | Prim::Rect(_, a, b) => vec![*a, *b],
            }
        }

        fn bounds(&self) -> Rect {
            match self {
                Prim::Seg(p, ..) => Rect::from_two_pos(p[0], p[1]),
                Prim::Path(points, ..) => Rect::from_points(points),
                Prim::Rect(r, ..) | Prim::Text(r, ..) => *r,
                Prim::Circle(c, r, _) => Rect::from_center_size(*c, Vec2::splat(2.0 * r)),
            }
        }
    }

    struct HudShot {
        shot: Shot,
        prims: Vec<Prim>,
        clips: Vec<Rect>,
    }

    impl HudShot {
        fn has_text(&self, text: &str) -> bool {
            self.shot.texts.iter().any(|d| d.text == text)
        }

        /// I testi veri (non le copie del contorno) dentro `r`.
        fn text_in(&self, r: Rect) -> Vec<String> {
            let halo = hud_tokens().halo;
            self.prims
                .iter()
                .filter_map(|p| match p {
                    Prim::Text(b, t, c)
                        if *c != halo && r.expand(HALO_SHIFT + 0.01).contains_rect(*b) =>
                    {
                        Some(t.clone())
                    }
                    _ => None,
                })
                .collect()
        }

        fn with_color(&self, c: Color32) -> Vec<&Prim> {
            self.prims
                .iter()
                .filter(|p| p.colors().contains(&c))
                .collect()
        }
    }

    fn collect(shape: &Shape, out: &mut Vec<Prim>) {
        match shape {
            Shape::Vec(v) => v.iter().for_each(|s| collect(s, out)),
            Shape::LineSegment { points, stroke } => {
                out.push(Prim::Seg(*points, stroke.width, stroke.color));
            }
            Shape::Path(path) => {
                let stroke = match path.stroke.color {
                    ColorMode::Solid(c) => c,
                    ColorMode::UV(_) => Color32::TRANSPARENT,
                };
                out.push(Prim::Path(path.points.clone(), path.fill, stroke));
            }
            Shape::Rect(r) => out.push(Prim::Rect(r.rect, r.fill, r.stroke.color)),
            Shape::Circle(c) => out.push(Prim::Circle(c.center, c.radius, c.fill)),
            Shape::Text(t) => {
                let color = t
                    .galley
                    .job
                    .sections
                    .first()
                    .map_or(Color32::TRANSPARENT, |s| s.format.color);
                out.push(Prim::Text(
                    t.galley.rect.translate(t.pos.to_vec2()),
                    t.galley.text().to_string(),
                    color,
                ));
            }
            _ => {}
        }
    }

    /// L'HUD disegnato da solo nel rettangolo `rect`, nel contesto `ctx` (tema e scala).
    fn draw(ctx: &Context, kind: ThemeKind, rect: Rect, view: &HudView) -> HudShot {
        let t = tokens(kind);
        let ppp = testkit::ppp(ctx);
        let screen = Rect::from_min_size(Pos2::ZERO, rect.max.to_vec2() + vec2(20.0, 20.0));
        let mut shapes: Vec<ClippedShape> = Vec::new();
        // Il secondo disegno, con i caratteri già pronti.
        for _ in 0..2 {
            let mut input = egui::RawInput {
                screen_rect: Some(screen),
                ..Default::default()
            };
            input
                .viewports
                .entry(egui::ViewportId::ROOT)
                .or_default()
                .native_pixels_per_point = Some(ppp);
            let mut out = ctx.run_ui(input, |ui| draw_hud(ui, rect, &t, view));
            out.textures_delta.clear();
            shapes = out.shapes;
        }
        let found = testkit::shapes(&shapes);
        let mut prims = Vec::new();
        for s in &shapes {
            collect(&s.shape, &mut prims);
        }
        HudShot {
            shot: Shot {
                texts: found.texts,
                frames: found.frames,
                lines: found.lines,
                icons: found.icons,
                open: found.open,
                area: rect,
                height: rect.height(),
            },
            prims,
            clips: shapes.iter().map(|s| s.clip_rect).collect(),
        }
    }

    fn attitude(roll: f32, pitch: f32, yaw: f32) -> Attitude {
        Attitude {
            roll: roll.to_radians(),
            pitch: pitch.to_radians(),
            yaw: yaw.to_radians(),
        }
    }

    fn fresh(roll: f32, pitch: f32) -> Att {
        let a = attitude(roll, pitch, 0.0);
        Att::Fresh {
            newest: a,
            drawn: a,
        }
    }

    fn point(lat: f64, lon: f64) -> LatLon {
        LatLon::new(lat, lon).unwrap_or_else(|| panic!("{lat} {lon}"))
    }

    /// Collegato, disarmato, assetto mancante, nessun altro valore.
    fn data() -> FlightData {
        FlightData {
            link: LinkPhase::Connected,
            copter: Some(true),
            custom_mode: Some(0),
            armed: Some(false),
            system_status: None,
            armed_for: None,
            attitude: Att::Missing,
            heading_deg: None,
            ground_speed: None,
            rel_alt: None,
            climb: None,
            fix: Fix::None,
            home: None,
            home_distance_m: None,
            home_bearing_deg: None,
            gps: None,
            gps_glitch: false,
            loss_percent: None,
            volt: None,
            current_a: None,
            consumed_mah: None,
            remaining: Remaining::Unknown,
            battery_unhealthy: false,
            rc_unhealthy: false,
            servo: None,
            ekf: EkfVerdict::Missing,
        }
    }

    /// In volo, con i valori più larghi che ogni elemento può dover scrivere.
    fn widest() -> FlightData {
        FlightData {
            armed: Some(true),
            armed_for: Some(Duration::from_secs(888 * 60 + 59)),
            attitude: fresh(12.0, 4.0),
            heading_deg: Some(359.0),
            ground_speed: Some(88.8),
            rel_alt: Some(-888.8),
            climb: Some(88.8),
            fix: Fix::Live(point(45.0, 9.0)),
            home: Some(point(45.5, 9.0)),
            home_distance_m: Some(88888.0),
            home_bearing_deg: Some(10.0),
            gps: Some((1, Some(254))),
            loss_percent: Some(100.0),
            volt: Some(88.88),
            current_a: Some(88.8),
            remaining: Remaining::Percent(100),
            ..data()
        }
    }

    /// Le soglie con la batteria critica: la riga più larga ha la croce.
    fn critical() -> FlightParams {
        FlightParams {
            battery_read: true,
            batt_low_volt: Some(100.0),
            batt_crt_volt: Some(99.0),
            ..FlightParams::default()
        }
    }

    const WIDEST_MODE: &str = "modo 4294967295";

    fn view<'a>(d: &'a FlightData, p: &'a FlightParams, mode: Option<&'a str>) -> HudView<'a> {
        HudView {
            data: d,
            params: p,
            mode,
            video: Shown::Absent,
        }
    }

    fn at(w: f32, h: f32) -> Rect {
        Rect::from_min_size(pos2(40.0, 30.0), vec2(w, h))
    }

    /// La disposizione e il suo posto per l'HUD in `rect`.
    fn geo(rect: Rect) -> Geo {
        let l = layout::hud(rect.width(), rect.height())
            .unwrap_or_else(|| panic!("{rect:?}: senza disposizione"));
        Geo { o: rect.min, l }
    }

    fn dark() -> Context {
        testkit::context(ThemeKind::Dark, 1.0)
    }

    /// Le misure di `hud_layout_never_overlaps` (task 7) e quelle vere dell'HUD alle
    /// finestre di riferimento.
    fn sizes() -> Vec<(f32, f32)> {
        let mut s = Vec::new();
        for w in [540.0, 654.0, 760.0, 1204.0] {
            for h in [140.0, 196.0, 212.0, 260.0, 304.0, 400.0, 432.0, 700.0] {
                s.push((w, h));
            }
        }
        s.extend([
            (540.0, 303.75),
            (540.0, 140.0),
            (563.0, 331.0),
            (848.0, 477.0),
        ]);
        s
    }

    fn segment_distance(a: Pos2, b: Pos2, q: Pos2) -> f32 {
        let ab = b - a;
        let t = ((q - a).dot(ab) / ab.length_sq().max(1e-9)).clamp(0.0, 1.0);
        (a + ab * t - q).length()
    }

    /// La distanza di `q` dalla fascia dell'arco di rollio (arco, tacche e posto
    /// dell'indice: fra `r − ROLL_INDEX` e `r + ROLL_TICK`, da −60° a +60°).
    fn band_distance(c: Pos2, r: f32, q: Pos2) -> f32 {
        let d = q - c;
        let rho = d.length();
        let angle = d.x.atan2(-d.y).to_degrees();
        let radial = if angle.abs() <= ROLL_LIMIT {
            (r - ROLL_INDEX - rho).max(rho - r - ROLL_TICK).max(0.0)
        } else {
            f32::INFINITY
        };
        let end = |deg: f32| {
            segment_distance(
                on_arc(c, r - ROLL_INDEX, deg),
                on_arc(c, r + ROLL_TICK, deg),
                q,
            )
        };
        radial.min(end(ROLL_LIMIT)).min(end(-ROLL_LIMIT))
    }

    fn rect_distance(r: Rect, q: Pos2) -> f32 {
        let dx = (r.left() - q.x).max(0.0).max(q.x - r.right());
        let dy = (r.top() - q.y).max(0.0).max(q.y - r.bottom());
        dx.hypot(dy)
    }

    /// Quanto il punto `q` della scala dista da arco, tacche, indice e simbolo.
    fn clearance(geo: &Geo, roll: f32, q: Pos2) -> f32 {
        let aircraft = rect_distance(geo.rect(geo.l.aircraft), q);
        let Some(r) = geo.l.roll_radius else {
            return aircraft;
        };
        let c = geo.center();
        let [a, b, d] = roll_index(c, r, roll);
        let index = segment_distance(a, b, q)
            .min(segment_distance(b, d, q))
            .min(segment_distance(d, a, q));
        aircraft.min(band_distance(c, r, q)).min(index)
    }

    /// I punti del bordo di `r`, ogni quarantesimo di lato.
    fn outline(r: Rect) -> Vec<Pos2> {
        (0..=40)
            .flat_map(|k| {
                let f = k as f32 / 40.0;
                let x = r.left() + f * r.width();
                let y = r.top() + f * r.height();
                [
                    pos2(x, r.top()),
                    pos2(x, r.bottom()),
                    pos2(r.left(), y),
                    pos2(r.right(), y),
                ]
            })
            .collect()
    }

    #[test]
    fn the_pitch_ladder_never_crosses_the_roll_arc_or_the_aircraft() {
        let ctx = dark();
        let mut checked = 0;
        let mut out = ctx.run_ui(egui::RawInput::default(), |ui| {
            let p = ui.painter();
            let size = |text: &str| {
                p.layout_no_wrap(text.to_string(), number_font(), Color32::WHITE)
                    .size()
            };
            for (w, h) in sizes() {
                let geo = geo(at(w, h));
                let window = geo.rect(geo.l.ladder);
                for roll in [0.0, 45.0, -45.0, 70.0, -70.0] {
                    for pitch in -30..=30 {
                        let case = format!("{w} × {h}, rollio {roll}, beccheggio {pitch}");
                        let marks = ladder(&geo, roll, pitch as f32, &size);
                        for [a, b] in marks.solid.iter().chain(&marks.dashed) {
                            for q in [a, b] {
                                let (x, y) = geo.local(*q);
                                assert!(
                                    geo.l.ladder_clip.contains_point(x, y),
                                    "{case}: capo fuori"
                                );
                            }
                            let n = ((*b - *a).length() * 4.0).ceil().max(1.0) as usize;
                            for k in 0..=n {
                                let q = a.lerp(*b, k as f32 / n as f32);
                                assert!(window.expand(0.01).contains(q), "{case}: fuori");
                                let gap = clearance(&geo, roll, q);
                                assert!(
                                    gap >= layout::LADDER_CLEAR - 0.5,
                                    "{case}: linea a {gap} px"
                                );
                            }
                        }
                        for (r, text) in &marks.numbers {
                            let halo = r.expand(HALO_SHIFT);
                            assert!(window.contains_rect(halo), "{case}: «{text}» fuori");
                            for q in outline(halo) {
                                let gap = clearance(&geo, roll, q);
                                assert!(
                                    gap >= layout::LADDER_CLEAR - 0.01,
                                    "{case}: «{text}» a {gap}"
                                );
                            }
                        }
                        checked += marks.solid.len() + marks.dashed.len() + marks.numbers.len();
                    }
                }
            }
        });
        out.textures_delta.clear();
        assert!(checked > 10_000, "{checked}");
    }

    #[test]
    fn a_stale_attitude_draws_no_horizon() {
        let ctx = dark();
        let t = tokens(ThemeKind::Dark);
        let p = FlightParams::default();
        let rect = at(848.0, 477.0);
        let window = geo(rect).rect(geo(rect).l.ladder);
        for (att, text) in [
            (
                Att::Stale {
                    age: Duration::from_millis(1440),
                },
                "Assetto non aggiornato da 1,4 s",
            ),
            (Att::Missing, NO_ATTITUDE),
        ] {
            let d = FlightData {
                attitude: att,
                heading_deg: None,
                ..widest()
            };
            let s = draw(&ctx, ThemeKind::Dark, rect, &view(&d, &p, Some("Loiter")));
            assert!(s.with_color(t.sky).is_empty(), "{text}: cielo");
            assert!(s.with_color(t.ground).is_empty(), "{text}: terra");
            assert!(!s.with_color(t.video).is_empty(), "{text}: fondo");
            assert!(s.has_text(text), "{text}");
            assert!(
                !s.prims
                    .iter()
                    .any(|p| matches!(p, Prim::Seg(..)) && window.contains_rect(p.bounds())),
                "{text}: una linea di beccheggio"
            );
            for n in ["10", "20", "30", "−10", "−20", "−30"] {
                assert!(!s.has_text(n), "{text}: il numero {n}");
            }
        }
    }

    #[test]
    fn the_backdrop_uses_the_drawn_attitude_and_the_numbers_the_newest() {
        let d = FlightData {
            attitude: Att::Fresh {
                newest: attitude(0.0, 0.0, 33.0),
                drawn: attitude(20.0, 0.0, 10.0),
            },
            heading_deg: Some(33.0),
            ..data()
        };
        match backdrop(&d) {
            Backdrop::Horizon { roll, pitch } => {
                assert!(
                    (roll - 20.0).abs() < 1e-3 && pitch.abs() < 1e-3,
                    "{roll} {pitch}"
                );
            }
            Backdrop::Blank => panic!("senza orizzonte"),
        }
        let p = FlightParams::default();
        let s = draw(
            &dark(),
            ThemeKind::Dark,
            at(848.0, 477.0),
            &view(&d, &p, None),
        );
        let hud = hud_tokens();
        // La linea dell'orizzonte è il tratto di 2 px: col rollio a destra di 20° il
        // capo destro sale di tan 20°.
        let [a, b] = s
            .prims
            .iter()
            .find_map(|p| match p {
                Prim::Seg(pts, w, c) if *w == HORIZON && *c == hud.ink => Some(*pts),
                _ => None,
            })
            .unwrap_or_else(|| panic!("senza linea dell'orizzonte"));
        let slope = (b.y - a.y) / (b.x - a.x);
        assert!((slope + 20f32.to_radians().tan()).abs() < 1e-3, "{slope}");
        assert!(s.has_text("033°"));
    }

    /// I tratti di beccheggio di 1,5 px all'altezza `y` (rollio zero).
    fn ladder_at(s: &HudShot, y: f32) -> usize {
        let hud = hud_tokens();
        s.prims
            .iter()
            .filter(|p| match p {
                Prim::Seg([a, b], w, c) => {
                    *w == LINE && *c == hud.ink && (a.y - y).abs() < 0.01 && (b.y - y).abs() < 0.01
                }
                _ => false,
            })
            .count()
    }

    #[test]
    fn lines_below_the_horizon_are_dashed() {
        let d = FlightData {
            attitude: fresh(0.0, 0.0),
            ..data()
        };
        let p = FlightParams::default();
        let rect = at(848.0, 477.0);
        let s = draw(&dark(), ThemeKind::Dark, rect, &view(&d, &p, None));
        let cy = rect.center().y;
        let ppd = 477.0 / 50.0;
        assert_eq!(ladder_at(&s, cy - 5.0 * ppd), 1, "+5° piena");
        for deg in [5.0, 10.0, 15.0] {
            assert!(ladder_at(&s, cy + deg * ppd) > 3, "−{deg}° tratteggiata");
        }
    }

    #[test]
    fn missing_values_are_dashes() {
        let d = FlightData {
            attitude: fresh(0.0, 0.0),
            ..data()
        };
        let p = FlightParams::default();
        let rect = at(848.0, 477.0);
        let s = draw(&dark(), ThemeKind::Dark, rect, &view(&d, &p, None));
        let g = geo(rect);
        for (name, b) in [
            ("velocità", g.l.speed_box),
            ("quota", g.l.alt_box),
            ("variometro", g.l.vario_box),
            ("prua", g.l.heading_box),
        ] {
            assert_eq!(s.text_in(g.rect(b)), vec![MISSING.to_string()], "{name}");
        }
        for tape in [g.l.speed_tape, g.l.alt_tape] {
            let tape = g.rect(tape);
            assert!(
                !s.prims
                    .iter()
                    .any(|p| matches!(p, Prim::Seg(..)) && tape.contains_rect(p.bounds())),
                "tacche senza valore"
            );
        }
    }

    #[test]
    fn there_is_no_alt_target_on_the_tape() {
        let ctx = dark();
        let hud = hud_tokens();
        let p = critical();
        let rect = at(848.0, 477.0);
        let tape = geo(rect).rect(geo(rect).l.alt_tape);
        let blank = FlightData {
            attitude: Att::Missing,
            ..widest()
        };
        for d in [data(), widest(), blank] {
            let s = draw(
                &ctx,
                ThemeKind::Dark,
                rect,
                &view(&d, &p, Some(WIDEST_MODE)),
            );
            assert!(
                !s.with_color(hud.target)
                    .iter()
                    .any(|p| p.bounds().intersects(tape)),
                "un indice magenta sul nastro della quota"
            );
            assert!(!s.shot.texts.iter().any(|t| t.text.contains("obiettivo")));
        }
    }

    #[test]
    fn disarmed_says_no_flight_in_progress() {
        let d = FlightData {
            attitude: fresh(0.0, 0.0),
            ..data()
        };
        let p = FlightParams::default();
        let rect = at(848.0, 477.0);
        let s = draw(
            &dark(),
            ThemeKind::Dark,
            rect,
            &view(&d, &p, Some("Stabilize")),
        );
        let g = geo(rect);
        let (left, _) = g.l.corners.unwrap_or_else(|| panic!("angoli"));
        let texts = s.text_in(g.rect(left));
        assert!(texts.iter().any(|t| t == DISARMED_LINE), "{texts:?}");
        assert!(texts.iter().any(|t| t == "DISARMATO"), "{texts:?}");
        assert!(!texts.iter().any(|t| t.contains("da armato")), "{texts:?}");
        assert!(!texts.iter().any(|t| t == MISSING), "{texts:?}");
    }

    #[test]
    fn the_home_arrow_needs_a_live_fix_and_a_home() {
        let ctx = dark();
        let hud = hud_tokens();
        let p = FlightParams::default();
        let rect = at(848.0, 477.0);
        let g = geo(rect);
        let home = g.rect(g.l.home.unwrap_or_else(|| panic!("casa")));
        let live = FlightData {
            attitude: fresh(0.0, 0.0),
            heading_deg: Some(90.0),
            fix: Fix::Live(point(45.0, 9.0)),
            home: Some(point(45.001, 9.0)),
            home_distance_m: Some(111.0),
            home_bearing_deg: Some(0.0),
            ..data()
        };
        let arrow = |s: &HudShot| {
            s.with_color(hud.target)
                .iter()
                .any(|p| home.contains_rect(p.bounds()))
        };
        let s = draw(&ctx, ThemeKind::Dark, rect, &view(&live, &p, None));
        assert!(arrow(&s), "freccia");
        assert!(s.has_text("Casa") && s.has_text("111 m"));
        // Senza la posizione dal vivo il core non dà distanza né direzione.
        let last = FlightData {
            fix: Fix::None,
            home_distance_m: None,
            home_bearing_deg: None,
            ..live.clone()
        };
        let s = draw(&ctx, ThemeKind::Dark, rect, &view(&last, &p, None));
        assert!(!arrow(&s) && !s.has_text("Casa"));
        // Senza casa, lo stesso.
        let no_home = FlightData { home: None, ..last };
        let s = draw(&ctx, ThemeKind::Dark, rect, &view(&no_home, &p, None));
        assert!(!arrow(&s) && !s.has_text("Casa"));
        // Senza prua la direzione rispetto al muso non si sa: solo la distanza.
        let no_heading = FlightData {
            attitude: Att::Missing,
            heading_deg: None,
            ..live
        };
        let s = draw(&ctx, ThemeKind::Dark, rect, &view(&no_heading, &p, None));
        assert!(!arrow(&s) && s.has_text("111 m"));
    }

    /// I tratti di `prims`, i punti portati all'origine del loro insieme: la forma di
    /// un'icona, senza il posto dove sta.
    fn shape_of(prims: &[&Prim]) -> Vec<Vec<Pos2>> {
        let paths: Vec<&Vec<Pos2>> = prims
            .iter()
            .filter_map(|p| match p {
                Prim::Path(points, ..) => Some(points),
                _ => None,
            })
            .collect();
        let all: Vec<Pos2> = paths.iter().flat_map(|p| p.iter().copied()).collect();
        let min = Rect::from_points(&all).min;
        paths
            .into_iter()
            .map(|p| p.iter().map(|q| *q - min.to_vec2()).collect())
            .collect()
    }

    /// La forma di `icon` come la disegna `paint_icon` nel colore `c`.
    fn icon_outline(icon: Icon, c: Color32) -> Vec<Vec<Pos2>> {
        let ctx = dark();
        let mut prims = Vec::new();
        let mut out = ctx.run_ui(egui::RawInput::default(), |ui| {
            let r = Rect::from_min_size(pos2(10.0, 10.0), Vec2::splat(SMALL_ICON));
            paint_icon(ui.painter(), r, icon, c);
        });
        out.textures_delta.clear();
        for s in &out.shapes {
            collect(&s.shape, &mut prims);
        }
        shape_of(&prims.iter().collect::<Vec<_>>())
    }

    fn same_shape(a: &[Vec<Pos2>], b: &[Vec<Pos2>]) -> bool {
        a.len() == b.len()
            && a.iter().zip(b).all(|(x, y)| {
                x.len() == y.len() && x.iter().zip(y).all(|(p, q)| (*p - *q).length() < 0.01)
            })
    }

    /// Il testo della batteria di colore `c` in `s`, la forma dell'icona accanto e il
    /// suo rettangolo.
    fn battery_row(s: &HudShot, c: Color32) -> Option<(Rect, Vec<Vec<Pos2>>, Rect)> {
        let text = s.prims.iter().find_map(|p| match p {
            Prim::Text(r, t, k) if *k == c && t.contains('V') && t.contains('A') => Some(*r),
            _ => None,
        })?;
        let near: Vec<&Prim> = s
            .prims
            .iter()
            .filter(|p| {
                matches!(p, Prim::Path(_, _, k) if *k == c)
                    && p.bounds().right() <= text.left()
                    && p.bounds().center().y > text.top()
                    && p.bounds().center().y < text.bottom()
            })
            .collect();
        let bounds = near.iter().map(|p| p.bounds()).reduce(|a, b| a.union(b))?;
        Some((text, shape_of(&near), bounds))
    }

    #[test]
    fn battery_colour_comes_with_icon_and_word() {
        let ctx = dark();
        let hud = hud_tokens();
        let rect = at(848.0, 477.0);
        let d = FlightData {
            attitude: fresh(0.0, 0.0),
            volt: Some(10.2),
            ..data()
        };
        let params = |low: Option<f32>, crt: Option<f32>| FlightParams {
            battery_read: true,
            batt_low_volt: low,
            batt_crt_volt: crt,
            ..FlightParams::default()
        };
        let row = "10,20V·—A·—%";
        for (name, p, c, icon, other_icon, word, other) in [
            (
                "bassa",
                params(Some(10.5), Some(9.9)),
                hud.warn,
                Icon::Alert,
                Icon::Cross,
                "BASSA",
                hud.bad,
            ),
            (
                "critica",
                params(Some(10.5), Some(10.3)),
                hud.bad,
                Icon::Cross,
                Icon::Alert,
                "CRITICA",
                hud.warn,
            ),
        ] {
            let s = draw(&ctx, ThemeKind::Dark, rect, &view(&d, &p, None));
            let (_, shape, _) = battery_row(&s, c).unwrap_or_else(|| panic!("{name}: riga"));
            assert!(same_shape(&shape, &icon_outline(icon, c)), "{name}: icona");
            assert!(
                !same_shape(&shape, &icon_outline(other_icon, c)),
                "{name}: le due icone sono uguali"
            );
            assert!(s.has_text(&format!("{row} {word}")), "{name}: la parola");
            assert!(s.with_color(other).is_empty(), "{name}: l'altro colore");
        }
        let none = FlightParams::default();
        let s = draw(&ctx, ThemeKind::Dark, rect, &view(&d, &none, None));
        assert!(s.with_color(hud.warn).is_empty() && s.with_color(hud.bad).is_empty());
        assert!(s.has_text(row));
    }

    #[test]
    fn the_widest_battery_row_fits_the_corner_at_every_size() {
        let hud = hud_tokens();
        let mut checked = 0;
        for kind in [ThemeKind::Dark, ThemeKind::Light] {
            for ppp in crate::testkit::SCALES {
                let ctx = testkit::context(kind, ppp);
                for (w, h) in sizes() {
                    let rect = at(w, h);
                    let g = geo(rect);
                    let Some((_, right)) = g.l.corners else {
                        continue;
                    };
                    let corner = g.rect(right);
                    checked += 1;
                    for (c, low, crt, word) in [
                        (hud.warn, 100.0, 10.0, "BASSA"),
                        (hud.bad, 100.0, 99.0, "CRITICA"),
                    ] {
                        let p = FlightParams {
                            battery_read: true,
                            batt_low_volt: Some(low),
                            batt_crt_volt: Some(crt),
                            ..FlightParams::default()
                        };
                        let d = widest();
                        let s = draw(&ctx, kind, rect, &view(&d, &p, Some(WIDEST_MODE)));
                        let case = format!("{w} × {h} {kind:?} ×{ppp} {word}");
                        let (text, _, icon) =
                            battery_row(&s, c).unwrap_or_else(|| panic!("{case}: riga"));
                        let want = format!("88,88V·88,8A·100% {word}");
                        assert!(s.has_text(&want), "{case}: «{want}»");
                        let room = corner.expand(HALO_SHIFT + 0.01);
                        assert!(room.contains_rect(text), "{case}: testo {text:?}");
                        assert!(room.contains_rect(icon), "{case}: icona {icon:?}");
                        assert!(icon.right() <= text.left(), "{case}: icona sul testo");
                    }
                }
            }
        }
        assert!(checked > 20, "{checked}");
    }

    /// Il poligono convesso `poly` contiene `q`.
    fn inside(poly: &[Pos2], q: Pos2) -> bool {
        let sides: Vec<f32> = (0..poly.len())
            .map(|i| {
                let (a, b) = (poly[i], poly[(i + 1) % poly.len()]);
                (b - a).x * (q - a).y - (b - a).y * (q - a).x
            })
            .collect();
        sides.iter().all(|s| *s >= 0.0) || sides.iter().all(|s| *s <= 0.0)
    }

    /// Il poligono della terra di un disegno nel tema scuro.
    fn ground_of(s: &HudShot) -> Vec<Pos2> {
        let t = tokens(ThemeKind::Dark);
        s.prims
            .iter()
            .find_map(|p| match p {
                Prim::Path(points, fill, _) if *fill == t.ground => Some(points.clone()),
                _ => None,
            })
            .unwrap_or_default()
    }

    /// Il baricentro dell'indice del rollio (poligono pieno `ink` sull'arco).
    fn roll_index_at(s: &HudShot, g: &Geo) -> Option<Pos2> {
        let ink = hud_tokens().ink;
        let r = g.l.roll_radius?;
        let c = g.center();
        s.prims.iter().find_map(|p| match p {
            Prim::Path(pts, fill, _) if *fill == ink && pts.len() >= 3 => {
                let b = Rect::from_points(pts);
                let d = (b.center() - c).length();
                (b.size().max_elem() <= 2.0 * ROLL_INDEX && d < r && d > r - ROLL_INDEX)
                    .then_some(b.center())
            }
            _ => None,
        })
    }

    #[test]
    fn the_horizon_is_not_mirrored() {
        let ctx = dark();
        let p = FlightParams::default();
        let rect = at(848.0, 477.0);
        let g = geo(rect);
        let (c, ppd) = (g.center(), g.l.px_per_deg);
        let shot = |roll: f32, pitch: f32| {
            let d = FlightData {
                attitude: fresh(roll, pitch),
                ..data()
            };
            draw(&ctx, ThemeKind::Dark, rect, &view(&d, &p, None))
        };
        // Muso in su: l'orizzonte scende sotto il centro, la terra sta sotto la linea.
        let ground = ground_of(&shot(0.0, 10.0));
        let top = Rect::from_points(&ground).top();
        assert!((top - (c.y + 10.0 * ppd)).abs() < 0.5, "linea a {top}");
        assert!(inside(&ground, pos2(c.x, c.y + 10.0 * ppd + 20.0)), "sotto");
        assert!(
            !inside(&ground, pos2(c.x, c.y + 10.0 * ppd - 20.0)),
            "sopra"
        );
        assert!(!inside(&ground, c), "il centro è cielo");
        // Rollio a destra: la terra a destra e in basso, l'indice a sinistra.
        let s = shot(20.0, 0.0);
        let ground = ground_of(&s);
        assert!(inside(&ground, c + vec2(200.0, 5.0)) && inside(&ground, c + vec2(200.0, -5.0)));
        assert!(!inside(&ground, c + vec2(-200.0, -5.0)));
        assert!(!inside(&ground, c + vec2(-200.0, 5.0)));
        let index = roll_index_at(&s, &g).unwrap_or_else(|| panic!("senza indice"));
        assert!(index.x < c.x - 10.0, "indice per rollio +20°: {index:?}");
        // Rollio a sinistra: tutto al contrario.
        let s = shot(-20.0, 0.0);
        assert!(inside(&ground_of(&s), c + vec2(-200.0, 5.0)));
        assert!(!inside(&ground_of(&s), c + vec2(200.0, -5.0)));
        let index = roll_index_at(&s, &g).unwrap_or_else(|| panic!("senza indice"));
        assert!(index.x > c.x + 10.0, "indice per rollio −20°: {index:?}");
        // Rovesciato: la terra sopra il centro, anche in picchiata.
        let ground = ground_of(&shot(180.0, 0.0));
        assert!(inside(&ground, c - vec2(0.0, 50.0)));
        assert!(!inside(&ground, c + vec2(0.0, 50.0)));
        let ground = ground_of(&shot(170.0, -60.0));
        assert!(inside(&ground, c - vec2(0.0, 100.0)));
    }

    #[test]
    fn the_armed_chip_has_a_lock_and_a_word() {
        let hud = hud_tokens();
        let p = FlightParams::default();
        let rect = at(848.0, 477.0);
        let d = FlightData {
            armed: Some(true),
            armed_for: Some(Duration::from_secs(62)),
            attitude: fresh(0.0, 0.0),
            ..data()
        };
        let s = draw(
            &dark(),
            ThemeKind::Dark,
            rect,
            &view(&d, &p, Some("Loiter")),
        );
        assert!(s
            .prims
            .iter()
            .any(|p| matches!(p, Prim::Rect(_, f, _) if *f == hud.bad)));
        assert!(s
            .prims
            .iter()
            .any(|p| matches!(p, Prim::Text(_, t, c) if t == "ARMATO" && *c == hud.bad_ink)));
        assert!(s
            .prims
            .iter()
            .any(|p| matches!(p, Prim::Path(_, _, c) if *c == hud.bad_ink)));
        assert!(s.has_text("1:02") && s.has_text("da armato") && s.has_text("LOITER"));
        // Armamento non visto da G-Controller: il tempo non si sa.
        let unseen = FlightData {
            armed_for: None,
            ..d
        };
        let s = draw(&dark(), ThemeKind::Dark, rect, &view(&unseen, &p, None));
        assert!(s.has_text("ARMATO") && !s.has_text("da armato"));
        let (left, _) = geo(rect).l.corners.unwrap_or_else(|| panic!("angoli"));
        let texts = s.text_in(geo(rect).rect(left));
        assert_eq!(
            texts.iter().filter(|t| *t == MISSING).count(),
            2,
            "{texts:?}"
        );
    }

    #[test]
    fn draw_hud_draws_nothing_when_the_hud_does_not_fit() {
        let d = widest();
        let p = critical();
        let s = draw(
            &dark(),
            ThemeKind::Dark,
            at(539.0, 212.0),
            &view(&d, &p, None),
        );
        assert!(s.prims.is_empty(), "{}", s.prims.len());
        assert!(s.shot.texts.is_empty());
    }

    /// Un disegno con le regole dell'HUD: `check_overlay`, ogni testo nel suo
    /// elemento, tutto ritagliato nel rettangolo, ogni testo fuori dalle finestrelle e
    /// dalle pastiglie con le otto copie del contorno (leggibile sopra cielo e terra).
    fn check(s: &HudShot, rect: Rect, case: &str) {
        testkit::check_overlay(&s.shot, case);
        check_hud(&s.shot, rect, case);
        for c in &s.clips {
            assert!(
                rect.expand(0.01).contains_rect(*c),
                "{case}: ritaglio {c:?}"
            );
        }
        let hud = hud_tokens();
        for p in &s.prims {
            let Prim::Text(r, text, color) = p else {
                continue;
            };
            if *color == hud.halo {
                continue;
            }
            let copies = s
                .prims
                .iter()
                .filter(|q| {
                    matches!(q, Prim::Text(o, t, c)
                        if t == text && *c == hud.halo && (o.min - r.min).length() <= 2.0)
                })
                .count();
            let boxed = s.prims.iter().any(|q| {
                matches!(q, Prim::Rect(b, f, _)
                    if (*f == hud.readout || *f == hud.bad) && b.contains_rect(*r))
            });
            assert!(boxed || copies >= 8, "{case}: «{text}» senza contorno");
        }
    }

    fn sweep(kinds: &[ThemeKind], scales: &[f32]) {
        let p = critical();
        let states = [
            ("assetto fresco, valori più larghi", widest()),
            (
                "assetto fermo",
                FlightData {
                    attitude: Att::Stale {
                        age: Duration::from_millis(1440),
                    },
                    heading_deg: None,
                    ..widest()
                },
            ),
            ("assetto mancante, disarmato, nessun valore", data()),
            (
                "non collegato",
                FlightData {
                    link: LinkPhase::Closed,
                    armed: None,
                    custom_mode: None,
                    copter: None,
                    ..data()
                },
            ),
            (
                "rovesciato e in picchiata",
                FlightData {
                    attitude: fresh(170.0, -60.0),
                    ..widest()
                },
            ),
        ];
        for &kind in kinds {
            for &ppp in scales {
                let ctx = testkit::context(kind, ppp);
                let mut rects: Vec<Rect> = sizes().into_iter().map(|(w, h)| at(w, h)).collect();
                // L'origine non diadica della pagina a 1,25.
                rects.push(Rect::from_min_size(pos2(77.6, 60.0), vec2(540.0, 212.0)));
                for rect in rects {
                    for (name, d) in &states {
                        let mode = d.custom_mode.map(|_| WIDEST_MODE);
                        let case = format!("{rect:?} {kind:?} ×{ppp}: {name}");
                        let s = draw(&ctx, kind, rect, &view(d, &p, mode));
                        check(&s, rect, &case);
                    }
                }
            }
        }
    }

    #[test]
    fn hud_texts_never_touch() {
        sweep(&[ThemeKind::Dark, ThemeKind::Light], &[1.0, 2.0]);
    }

    #[test]
    #[ignore = "lenta: la fa girare il coordinatore all'unione"]
    fn hud_texts_never_touch_every_scale() {
        sweep(&[ThemeKind::Dark, ThemeKind::Light], &SCALES);
    }

    #[test]
    fn symbols_ignore_the_theme() {
        let p = critical();
        let rect = at(848.0, 477.0);
        for d in [widest(), data()] {
            let mut drawn = Vec::new();
            for kind in [ThemeKind::Dark, ThemeKind::Light] {
                let t = tokens(kind);
                let ctx = testkit::context(kind, 1.0);
                let s = draw(&ctx, kind, rect, &view(&d, &p, Some(WIDEST_MODE)));
                let back = [t.sky, t.ground, t.video];
                let symbols: Vec<Prim> = s
                    .prims
                    .into_iter()
                    .filter(|p| !p.colors().iter().any(|c| back.contains(c)))
                    .collect();
                assert!(symbols.len() > 20, "{}", symbols.len());
                drawn.push(symbols);
            }
            assert_eq!(drawn[0], drawn[1]);
        }
    }

    /// Il video copre l'HUD senza deformarsi: un HUD più largo del 16:9 taglia sopra e
    /// sotto, uno più stretto taglia ai lati; sempre centrato e dentro la texture.
    #[test]
    fn video_covers_the_hud_without_stretching() {
        let full = Rect::from_min_max(Pos2::ZERO, pos2(1.0, 1.0));
        assert_eq!(cover_uv(vec2(1280.0, 720.0), [1280, 720]), full);
        let wide = cover_uv(vec2(800.0, 300.0), [1280, 720]);
        assert!((wide.width() - 1.0).abs() < 1e-6);
        assert!((wide.height() - (300.0 / 800.0) * (1280.0 / 720.0)).abs() < 1e-6);
        assert!((wide.center().y - 0.5).abs() < 1e-6);
        let tall = cover_uv(vec2(400.0, 400.0), [1280, 720]);
        assert!((tall.height() - 1.0).abs() < 1e-6);
        assert!((tall.width() - 720.0 / 1280.0).abs() < 1e-6);
        assert!((tall.center().x - 0.5).abs() < 1e-6);
        for bad in [(vec2(0.0, 10.0), [1280, 720]), (vec2(10.0, 10.0), [0, 720])] {
            assert_eq!(cover_uv(bad.0, bad.1), full);
        }
    }

    /// L'etichetta dice che cosa c'è dietro i simboli, e ogni testo sta nell'etichetta
    /// dell'HUD più piccolo che la mostra.
    #[test]
    fn the_video_tag_says_what_is_behind() {
        let live = Shown::Live {
            texture: eframe::egui::TextureId::Managed(0),
            size: [1280, 720],
        };
        assert_eq!(video_tag(live), VIDEO_LIVE_TAG);
        assert_eq!(video_tag(Shown::Stale), VIDEO_STALE_TAG);
        assert_eq!(video_tag(Shown::Absent), VIDEO_TAG);
        // Il testo più lungo dei tre è quello di prima: l'etichetta ha già il suo posto.
        for text in [VIDEO_LIVE_TAG, VIDEO_STALE_TAG] {
            assert!(text.chars().count() <= VIDEO_TAG.chars().count(), "{text}");
        }
    }
}
