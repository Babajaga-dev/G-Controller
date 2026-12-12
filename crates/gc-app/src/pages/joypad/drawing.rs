//! Il disegno del joypad della scheda «Pulsanti»: una sagoma sola, a geometria fissa,
//! disegnata con il painter (nessuna immagine), in linea neutra 1,6 px. I pulsanti
//! premuti si riempiono in `*-set`; le corone delle tenute in corso riprendono l'anello
//! di tenuta di DESIGN.md (3 px, `*-set` mentre si riempie).
//!
//! Il disegno non ha scritte: i nomi dei pulsanti stanno nei richiami, sui due lati con
//! le linee fino al pulsante o, nelle finestre strette, in elenco sotto
//! (`callout_layout`).

use eframe::egui::{
    epaint::PathShape, pos2, vec2, Color32, CornerRadius, Painter, Pos2, Rect, Shape, Stroke,
    StrokeKind, Vec2,
};
use gc_core::pilot::{PadButton, PadStyle};

use crate::theme::Tokens;

/// Il nome del pulsante con l'aspetto del joypad: le scritte Xbox, PlayStation o
/// Nintendo. SDL chiama i quattro pulsanti a destra per posizione: quello in basso è A
/// su Xbox e B su Nintendo.
pub fn button_label(b: PadButton, s: PadStyle) -> &'static str {
    use PadButton::*;
    let (xbox, playstation, nintendo) = match b {
        South => ("A", "✕", "B"),
        East => ("B", "○", "A"),
        West => ("X", "□", "Y"),
        North => ("Y", "△", "X"),
        Back => ("Back", "Create", "−"),
        Start => ("Start", "Options", "+"),
        Guide => ("Guide", "PS", "Home"),
        LeftShoulder => ("LB", "L1", "L"),
        RightShoulder => ("RB", "R1", "R"),
        LeftTrigger => ("LT", "L2", "ZL"),
        RightTrigger => ("RT", "R2", "ZR"),
        LeftStick => ("L3", "L3", "L3"),
        RightStick => ("R3", "R3", "R3"),
        DpadUp => ("Croce su", "Croce su", "Croce su"),
        DpadDown => ("Croce giù", "Croce giù", "Croce giù"),
        DpadLeft => ("Croce sinistra", "Croce sinistra", "Croce sinistra"),
        DpadRight => ("Croce destra", "Croce destra", "Croce destra"),
        Touchpad => ("Touchpad", "Touchpad", "Touchpad"),
        Misc1 => ("Share", "Microfono", "Cattura"),
    };
    match s {
        PadStyle::Xbox => xbox,
        PadStyle::PlayStation => playstation,
        PadStyle::Nintendo => nintendo,
    }
}

/// Gli aspetti dei joypad, nell'ordine delle scritte senza un joypad.
pub const STYLES: [PadStyle; 3] = [PadStyle::Xbox, PadStyle::PlayStation, PadStyle::Nintendo];

/// Il nome del pulsante con l'aspetto `s`; senza un joypad (aspetto non noto) le scritte
/// diverse dei tre aspetti, «A / ✕ / B», o una sola se sono uguali.
pub fn label_in(b: PadButton, s: Option<PadStyle>) -> String {
    match s {
        Some(s) => button_label(b, s).to_string(),
        None => {
            let mut names: Vec<&str> = Vec::new();
            for s in STYLES {
                let name = button_label(b, s);
                if !names.contains(&name) {
                    names.push(name);
                }
            }
            names.join(" / ")
        }
    }
}
/// Dove sta il disegno: il centro di ogni pulsante sullo schermo, e la scala.
#[derive(Debug, Clone, PartialEq)]
pub struct PadGeometry {
    pub anchors: Vec<(PadButton, Pos2)>,
    /// I pixel logici per unità della sagoma.
    pub scale: f32,
}

impl PadGeometry {
    /// Il centro del pulsante `b`.
    pub fn anchor(&self, b: PadButton) -> Option<Pos2> {
        self.anchors.iter().find(|(x, _)| *x == b).map(|(_, p)| *p)
    }

    /// La corona di tenuta attorno al pulsante `b`, fuori dal pulsante: i punti del giro
    /// intero dall'alto in senso orario, o i primi `fraction` (0…1).
    pub fn ring(&self, b: PadButton, fraction: f32) -> Vec<Pos2> {
        let Some(center) = self.anchor(b) else {
            return Vec::new();
        };
        let (half, radius) = stadium(form(b));
        let (l, r) = (half * self.scale, radius * self.scale);
        let total = 4.0 * l + 2.0 * std::f32::consts::PI * r;
        let along = total * fraction.clamp(0.0, 1.0);
        let steps = ((fraction.clamp(0.0, 1.0) * 72.0).ceil() as usize).max(1);
        (0..=steps)
            .map(|k| center + stadium_point(l, r, along * k as f32 / steps as f32))
            .collect()
    }
}

/// Come si dispongono i richiami.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CalloutLayout {
    /// Sui due lati del disegno, uniti da linee ai pulsanti.
    Sides,
    /// In elenco sotto il disegno.
    ListBelow,
}

/// Da questa larghezza i richiami stanno sui lati.
pub const SIDES_FROM: f32 = 700.0;

/// La disposizione dei richiami in uno spazio largo `width`.
pub fn callout_layout(width: f32) -> CalloutLayout {
    if width >= SIDES_FROM {
        CalloutLayout::Sides
    } else {
        CalloutLayout::ListBelow
    }
}

/// Il lato dei richiami di un pulsante: quelli a sinistra del centro a sinistra, gli altri
/// (anche la placca, che sta al centro) a destra.
pub fn on_left(b: PadButton) -> bool {
    spot(b).x < UNIT.x / 2.0
}

/// I pulsanti di un lato, dall'alto in giù.
pub fn side_buttons(left: bool) -> Vec<PadButton> {
    let mut out: Vec<PadButton> = PadButton::ALL
        .into_iter()
        .filter(|b| on_left(*b) == left)
        .collect();
    out.sort_by(|a, b| spot(*a).y.total_cmp(&spot(*b).y));
    out
}

/// L'ordine dei richiami di un lato senza linee che si incrociano. `lines` dà, per un
/// ordine, il tratto dritto di ogni richiamo (dal bordo del disegno al pulsante); i tratti
/// orizzontali dai nomi sono paralleli e fuori dal disegno, quindi non si incrociano. Finché
/// due tratti si tagliano, i loro pulsanti si scambiano il posto; con più giri di quante
/// sono le coppie si tiene l'ultimo ordine.
pub fn uncrossed(
    mut order: Vec<PadButton>,
    lines: impl Fn(&[PadButton]) -> Vec<(Pos2, Pos2)>,
) -> Vec<PadButton> {
    for _ in 0..order.len() * order.len() {
        let l = lines(&order);
        let cut = (0..l.len())
            .flat_map(|i| (i + 1..l.len()).map(move |j| (i, j)))
            .find(|&(i, j)| crossing(l[i], l[j]));
        match cut {
            Some((i, j)) => order.swap(i, j),
            None => break,
        }
    }
    order
}
/// Due segmenti si tagliano in un punto interno a entrambi.
fn crossing((a, b): (Pos2, Pos2), (c, d): (Pos2, Pos2)) -> bool {
    let side = |p: Pos2, q: Pos2, r: Pos2| (q - p).x * (r - p).y - (q - p).y * (r - p).x;
    let (d1, d2) = (side(a, b, c), side(a, b, d));
    let (d3, d4) = (side(c, d, a), side(c, d, b));
    d1 * d2 < 0.0 && d3 * d4 < 0.0
}

/// Le misure della sagoma, in unità: il disegno le scala nel suo rettangolo.
pub const UNIT: Vec2 = vec2(320.0, 220.0);
/// Lo spessore della linea del disegno (DESIGN.md: disegni in linea 1,6 px).
const LINE: f32 = 1.6;
/// Lo spessore dell'anello di tenuta (DESIGN.md: 3 px).
const RING: f32 = 3.0;
/// La distanza della corona dal pulsante, in unità.
const RING_GAP: f32 = 4.0;

/// La forma di un pulsante, in unità.
#[derive(Debug, Clone, Copy)]
enum Form {
    Round(f32),
    Pill(Vec2),
    Square(f32),
}

/// La corona attorno a una forma è uno stadio: il mezzo tratto diritto orizzontale e il
/// raggio delle due estremità, in unità, a `RING_GAP` dalla forma.
fn stadium(f: Form) -> (f32, f32) {
    match f {
        Form::Round(r) => (0.0, r + RING_GAP),
        Form::Pill(s) => ((s.x - s.y).max(0.0) / 2.0, s.y.min(s.x) / 2.0 + RING_GAP),
        Form::Square(side) => (0.0, side / 2.0 * std::f32::consts::SQRT_2 + RING_GAP),
    }
}

/// Il punto dello stadio (tratto `l`, raggio `r`, centrato nell'origine) a distanza `d`
/// lungo il bordo, partendo dall'alto al centro in senso orario.
fn stadium_point(l: f32, r: f32, d: f32) -> Vec2 {
    use std::f32::consts::{FRAC_PI_2, PI};
    let arc = PI * r;
    let mut d = d;
    if d <= l {
        return vec2(d, -r);
    }
    d -= l;
    if d <= arc {
        let a = -FRAC_PI_2 + d / r.max(f32::EPSILON);
        return vec2(l + r * a.cos(), r * a.sin());
    }
    d -= arc;
    if d <= 2.0 * l {
        return vec2(l - d, r);
    }
    d -= 2.0 * l;
    if d <= arc {
        let a = FRAC_PI_2 + d / r.max(f32::EPSILON);
        return vec2(-l + r * a.cos(), r * a.sin());
    }
    d -= arc;
    vec2(-l + d.min(l), -r)
}

/// Il centro del pulsante nella sagoma, con la forma dello Switch Pro (la stessa
/// disposizione di un Xbox): levetta sinistra in alto, croce sotto, i quattro pulsanti in
/// alto a destra e la levetta destra sotto; al centro −, + e la placca, sotto Cattura e
/// Home.
fn spot(b: PadButton) -> Pos2 {
    use PadButton::*;
    match b {
        LeftTrigger => pos2(62.0, 11.0),
        RightTrigger => pos2(258.0, 11.0),
        LeftShoulder => pos2(62.0, 24.0),
        RightShoulder => pos2(258.0, 24.0),
        DpadUp => pos2(106.0, 95.0),
        DpadDown => pos2(106.0, 121.0),
        DpadLeft => pos2(93.0, 108.0),
        DpadRight => pos2(119.0, 108.0),
        North => pos2(241.0, 48.0),
        South => pos2(241.0, 82.0),
        West => pos2(224.0, 65.0),
        East => pos2(258.0, 65.0),
        Touchpad => pos2(160.0, 42.0),
        Back => pos2(124.0, 42.0),
        Start => pos2(196.0, 42.0),
        Guide => pos2(184.0, 64.0),
        Misc1 => pos2(136.0, 64.0),
        LeftStick => pos2(58.0, 66.0),
        RightStick => pos2(200.0, 108.0),
    }
}

/// La forma del pulsante.
fn form(b: PadButton) -> Form {
    use PadButton::*;
    match b {
        LeftTrigger | RightTrigger => Form::Pill(vec2(40.0, 10.0)),
        LeftShoulder | RightShoulder => Form::Pill(vec2(52.0, 9.0)),
        DpadUp | DpadDown | DpadLeft | DpadRight => Form::Square(12.0),
        North | South | West | East => Form::Round(8.0),
        Touchpad => Form::Pill(vec2(24.0, 12.0)),
        Back | Start => Form::Round(5.0),
        Misc1 => Form::Square(9.0),
        Guide => Form::Round(6.0),
        LeftStick | RightStick => Form::Round(17.0),
    }
}

/// I punti di controllo del contorno del corpo, in senso orario: la curva li unisce. Il
/// corpo è simmetrico attorno a x = 160, con le due impugnature in basso.
const BODY: [(f32, f32); 20] = [
    (33.0, 24.0),
    (111.0, 28.0),
    (160.0, 26.0),
    (209.0, 28.0),
    (287.0, 24.0),
    (312.0, 45.0),
    (317.0, 85.0),
    (319.0, 145.0),
    (316.0, 190.0),
    (290.0, 206.0),
    (260.0, 190.0),
    (234.0, 148.0),
    (160.0, 140.0),
    (86.0, 148.0),
    (60.0, 190.0),
    (30.0, 206.0),
    (4.0, 190.0),
    (1.0, 145.0),
    (3.0, 85.0),
    (8.0, 45.0),
];
/// Punti della curva fra due punti di controllo.
const BODY_STEPS: usize = 8;

/// Il contorno del corpo, chiuso e liscio (Catmull-Rom sui punti di `BODY`).
fn body_outline() -> Vec<Pos2> {
    let n = BODY.len();
    let at = |i: usize| {
        let (x, y) = BODY[i % n];
        vec2(x, y)
    };
    let mut out = Vec::with_capacity(n * BODY_STEPS);
    for i in 0..n {
        let (p0, p1, p2, p3) = (at(i + n - 1), at(i), at(i + 1), at(i + 2));
        for k in 0..BODY_STEPS {
            let u = k as f32 / BODY_STEPS as f32;
            let (u2, u3) = (u * u, u * u * u);
            let v = (p1 * 2.0
                + (p2 - p0) * u
                + (p0 * 2.0 - p1 * 5.0 + p2 * 4.0 - p3) * u2
                + (p1 * 3.0 - p0 - p2 * 3.0 + p3) * u3)
                * 0.5;
            out.push(v.to_pos2());
        }
    }
    out
}

/// Dove sta la sagoma in `rect`: la scala e il punto in alto a sinistra.
fn placement(rect: Rect) -> (f32, Pos2) {
    let scale = (rect.width() / UNIT.x).min(rect.height() / UNIT.y).max(0.0);
    (scale, rect.center() - UNIT * scale / 2.0)
}

/// Dove sono i pulsanti del disegno in `rect`, senza disegnarlo.
pub fn geometry(rect: Rect) -> PadGeometry {
    let (scale, origin) = placement(rect);
    PadGeometry {
        anchors: PadButton::ALL
            .into_iter()
            .map(|b| (b, origin + spot(b).to_vec2() * scale))
            .collect(),
        scale,
    }
}

/// Il disegno in `rect`: il corpo e i pulsanti in linea neutra; i pulsanti nella maschera
/// `pressed` (i bit di `PadButton::bit`) pieni in `*-set`; `highlight` con il contorno più
/// spesso e un anello in più, perché si veda anche senza colore.
pub fn draw_pad(
    p: &Painter,
    rect: Rect,
    t: &Tokens,
    pressed: u32,
    highlight: Option<PadButton>,
) -> PadGeometry {
    let g = geometry(rect);
    let (scale, origin) = placement(rect);
    let place = |q: Pos2| origin + q.to_vec2() * scale;
    let body: Vec<Pos2> = body_outline().into_iter().map(place).collect();
    p.add(Shape::Path(PathShape::closed_line(
        body,
        Stroke::new(LINE, t.tx2),
    )));
    for (b, center) in &g.anchors {
        let down = pressed & b.bit() != 0;
        let lit = Some(*b) == highlight;
        let fill = if down { t.acc } else { Color32::TRANSPARENT };
        let stroke = if lit {
            Stroke::new(2.5, t.tx)
        } else if down {
            Stroke::new(LINE, t.acc)
        } else {
            Stroke::new(LINE, t.tx2)
        };
        match form(*b) {
            Form::Round(r) => {
                p.circle(*center, r * scale, fill, stroke);
            }
            Form::Pill(s) => {
                let r = Rect::from_center_size(*center, s * scale);
                let round = CornerRadius::same((s.y.min(s.x) * scale / 2.0).round() as u8);
                p.rect(r, round, fill, stroke, StrokeKind::Middle);
            }
            Form::Square(side) => {
                let r = Rect::from_center_size(*center, Vec2::splat(side * scale));
                p.rect(r, CornerRadius::same(2), fill, stroke, StrokeKind::Middle);
            }
        }
        if lit {
            p.add(Shape::line(g.ring(*b, 1.0), Stroke::new(1.0, t.tx)));
        }
    }
    g
}

/// La corona di tenuta attorno al pulsante `b`: la traccia in filetto e l'arco in `*-set`
/// da 3 px, dall'alto in senso orario, per `fraction` (0…1) del giro.
pub fn draw_hold_ring(p: &Painter, g: &PadGeometry, b: PadButton, fraction: f32, t: &Tokens) {
    p.add(Shape::line(g.ring(b, 1.0), Stroke::new(1.0, t.line)));
    if fraction > 0.0 {
        p.add(Shape::line(g.ring(b, fraction), Stroke::new(RING, t.acc)));
    }
}

/// Il contorno di un pulsante giù che il motore dei gesti ignora fino al rilascio: la
/// traccia della corona tratteggiata in `warn`, 2 px. Diversa dalla corona di una tenuta
/// (piena) anche senza il colore; la parola «ignorato» sta nel richiamo.
pub fn draw_ignored_ring(p: &Painter, g: &PadGeometry, b: PadButton, t: &Tokens) {
    p.extend(Shape::dashed_line(
        &g.ring(b, 1.0),
        Stroke::new(2.0, t.warn),
        4.0,
        3.0,
    ));
}

#[cfg(test)]
mod tests {
    use eframe::egui;

    use super::*;
    use crate::theme::{self, Face, ThemeKind};

    #[test]
    fn labels_for_the_three_styles() {
        assert_eq!(button_label(PadButton::South, PadStyle::Xbox), "A");
        assert_eq!(button_label(PadButton::South, PadStyle::PlayStation), "✕");
        assert_eq!(
            button_label(PadButton::Back, PadStyle::PlayStation),
            "Create"
        );
        assert_eq!(
            button_label(PadButton::LeftShoulder, PadStyle::PlayStation),
            "L1"
        );
        assert_eq!(button_label(PadButton::South, PadStyle::Nintendo), "B");
        assert_eq!(button_label(PadButton::East, PadStyle::Nintendo), "A");
        assert_eq!(button_label(PadButton::Back, PadStyle::Nintendo), "−");
        assert_eq!(label_in(PadButton::South, None), "A / ✕ / B");
        assert_eq!(label_in(PadButton::West, None), "X / □ / Y");
        assert_eq!(label_in(PadButton::LeftStick, None), "L3");
    }

    #[test]
    fn callout_layout_threshold() {
        assert_eq!(callout_layout(699.0), CalloutLayout::ListBelow);
        assert_eq!(callout_layout(700.0), CalloutLayout::Sides);
    }

    /// Ogni scritta dei pulsanti, nei due aspetti, ha i suoi caratteri nei caratteri
    /// dell'applicazione (nessuna casella vuota al posto di ✕ ○ □ △), nelle facce dei
    /// richiami.
    #[test]
    fn every_label_glyph_is_in_the_fonts() {
        let ctx = egui::Context::default();
        theme::install_fonts(&ctx);
        let mut out = ctx.run_ui(Default::default(), |_| {});
        out.textures_delta.clear();
        for face in [Face::Body, Face::Semibold] {
            let font = face.font(13.0);
            for b in PadButton::ALL {
                for s in STYLES {
                    let label = button_label(b, s);
                    let ok = ctx.fonts_mut(|f| f.has_glyphs(&font, label));
                    assert!(ok, "«{label}» in {face:?}");
                }
            }
            assert!(ctx.fonts_mut(|f| f.has_glyph(&font, '→')), "→ in {face:?}");
        }
    }

    /// Ogni pulsante sta dentro il rettangolo del disegno, con la sua corona, e due
    /// pulsanti non si toccano: la geometria è fissa e non dipende da niente.
    #[test]
    fn the_geometry_is_fixed_and_inside() {
        let rect = Rect::from_min_size(pos2(10.0, 20.0), vec2(320.0, 220.0));
        let g = geometry(rect);
        assert_eq!(g.anchors.len(), PadButton::ALL.len());
        assert_eq!(g, geometry(rect));
        let boxes: Vec<(PadButton, Rect)> = PadButton::ALL
            .into_iter()
            .map(|b| {
                let half = match form(b) {
                    Form::Round(r) => Vec2::splat(r),
                    Form::Pill(s) => s / 2.0,
                    Form::Square(side) => Vec2::splat(side / 2.0),
                };
                let c = g.anchor(b).unwrap_or(Pos2::ZERO);
                (b, Rect::from_center_size(c, half * 2.0 * g.scale))
            })
            .collect();
        for (i, (a, ra)) in boxes.iter().enumerate() {
            assert!(rect.contains_rect(*ra), "{a:?} fuori");
            for (b, rb) in &boxes[i + 1..] {
                assert!(!ra.intersects(*rb), "{a:?} tocca {b:?}");
            }
        }
        for b in PadButton::ALL {
            let ring = Rect::from_points(&g.ring(b, 1.0)).expand(RING / 2.0);
            assert!(
                rect.expand(0.5).contains_rect(ring),
                "corona di {b:?} fuori"
            );
            let half = g.ring(b, 0.5);
            let last = half.last().copied().unwrap_or(Pos2::ZERO);
            let c = g.anchor(b).unwrap_or(Pos2::ZERO);
            assert!(
                last.y > c.y && (last.x - c.x).abs() < 0.01,
                "metà giro di {b:?}"
            );
        }
    }

    /// I lati dei richiami dividono i pulsanti in due elenchi quasi uguali, ognuno
    /// dall'alto in giù; riordinati, per colonne alte da una volta e mezza a quattro volte
    /// il disegno, nessun tratto ne taglia un altro.
    #[test]
    fn the_sides_split_the_buttons_and_no_lines_cross() {
        let (left, right) = (side_buttons(true), side_buttons(false));
        assert_eq!(left.len() + right.len(), PadButton::ALL.len());
        assert!(left.len().abs_diff(right.len()) <= 1, "{left:?} {right:?}");
        let g = geometry(Rect::from_min_size(Pos2::ZERO, UNIT));
        for (side, edge) in [(&left, 0.0), (&right, UNIT.x)] {
            assert!(side.windows(2).all(|w| spot(w[0]).y <= spot(w[1]).y));
            for span in [1.5, 2.0, 2.5, 3.0, 4.0] {
                let step = UNIT.y * span / side.len() as f32;
                let top = UNIT.y * (1.0 - span) / 2.0;
                let lines = |order: &[PadButton]| -> Vec<(Pos2, Pos2)> {
                    order
                        .iter()
                        .enumerate()
                        .map(|(i, b)| {
                            let knee = pos2(edge, top + step * (i as f32 + 0.5));
                            (knee, g.anchor(*b).unwrap_or(knee))
                        })
                        .collect()
                };
                let order = uncrossed(side.clone(), lines);
                let l = lines(&order);
                for i in 0..l.len() {
                    for j in i + 1..l.len() {
                        assert!(
                            !crossing(l[i], l[j]),
                            "{span}: {:?} e {:?}",
                            order[i],
                            order[j]
                        );
                    }
                }
            }
        }
    }
    /// Due segmenti che si tagliano, che si toccano in un capo o che sono paralleli.
    #[test]
    fn crossing_is_only_an_inner_cut() {
        let s = |a: (f32, f32), b: (f32, f32)| (pos2(a.0, a.1), pos2(b.0, b.1));
        assert!(crossing(
            s((0.0, 0.0), (2.0, 2.0)),
            s((0.0, 2.0), (2.0, 0.0))
        ));
        assert!(!crossing(
            s((0.0, 0.0), (2.0, 2.0)),
            s((2.0, 2.0), (3.0, 0.0))
        ));
        assert!(!crossing(
            s((0.0, 0.0), (2.0, 0.0)),
            s((0.0, 1.0), (2.0, 1.0))
        ));
    }

    /// Lo stesso ingresso dà le stesse forme; un pulsante premuto cambia il disegno, la
    /// geometria no.
    #[test]
    fn pressed_lights_change_only_the_fill() {
        let t = theme::tokens(ThemeKind::Dark);
        let rect = Rect::from_min_size(Pos2::ZERO, vec2(320.0, 220.0));
        let draw = |pressed: u32| {
            let ctx = egui::Context::default();
            let mut shapes = Vec::new();
            let mut out = ctx.run_ui(Default::default(), |ui| {
                let g = draw_pad(ui.painter(), rect, &t, pressed, None);
                shapes.push(g);
            });
            out.textures_delta.clear();
            (shapes, format!("{:?}", out.shapes))
        };
        let (g0, a) = draw(0);
        let (_, b) = draw(0);
        assert_eq!(a, b);
        let (g1, c) = draw(PadButton::South.bit());
        assert_eq!(g0, g1);
        assert_ne!(a, c);
    }
}
