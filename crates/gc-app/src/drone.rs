//! Il drone in linea vettoriale, disegnato col painter: Quad X in prospettiva
//! leggera, nello stesso modo della bozza. Coordinate NED con gli assi del corpo
//! (X avanti, Y a destra, Z in basso). I numeri del corpo stanno in
//! `gc_core::figure`, che legge anche la vista 3D.

use std::cell::RefCell;
use std::f32::consts::TAU;
use std::sync::OnceLock;

use eframe::egui::{Align2, Color32, CornerRadius, Painter, Pos2, Rect, Shape, Stroke, Vec2};
use gc_core::figure::{
    AXIS_TIPS, BATTERY_HALF, BATTERY_Z, MOTORS, PLATE_HALF, PLATE_Z, PROP_RADIUS, PROP_Z,
};

use crate::theme::{Face, Tokens};

/// Azimut ed elevazione della bozza.
const AZIMUTH_DEG: f32 = 225.0;
const ELEVATION_DEG: f32 = 24.0;
/// Distanza del punto di vista in unità del disegno: la prospettiva ingrandisce di
/// `5 / (5 − profondità)`.
const EYE: f32 = 5.0;
/// Quota del piano di terra sotto il drone (NED: Z cresce verso il basso).
const GROUND_Z: f32 = 0.8;
/// Spessore del tratto del drone; gli assi sono più marcati.
const LINE_WIDTH: f32 = 1.6;
const AXIS_WIDTH: f32 = 2.0;
const ARROW_LEN: f32 = 9.0;
/// Il tratteggio della sagoma dell'obiettivo (6/5); lo usa anche la sfera della
/// bussola per la sua faccia posteriore.
pub(crate) const DASH: (f32, f32) = (6.0, 5.0);
/// Lati del poligono che disegna il disco di ogni elica.
const PROP_STEPS: usize = 32;
/// Gli assi del corpo: punta (da `gc_core::figure`) ed etichetta.
pub(crate) const AXES: [(Vec3, &str); 3] = [
    (AXIS_TIPS[0], "X avanti"),
    (AXIS_TIPS[1], "Y"),
    (AXIS_TIPS[2], "Z"),
];
/// Carattere delle etichette degli assi.
pub(crate) const LABEL_SIZE: f32 = 13.0;
/// L'etichetta sta oltre la punta della freccia, spostata di questo tanto.
pub(crate) const LABEL_GAP: f32 = 8.0;
const LABEL_SHIFT: Vec2 = Vec2::new(4.0, 4.0);
/// Un asse che punta più a sinistra di così (coseno dell'angolo) ha l'etichetta a sinistra.
const LABEL_LEFT_BELOW: f32 = -0.3;
/// Margine tra il disegno e il bordo dell'area in cui deve stare.
const FIT_MARGIN: f32 = 6.0;
/// Passo in gradi degli assetti provati per dimensionare il disegno, da −90° a 90°.
const FIT_STEP_DEG: usize = 15;

/// Telecamera sul disegno: angoli in radianti, centro e scala in pixel.
#[derive(Debug, Clone, Copy)]
pub struct Camera {
    pub az: f32,
    pub el: f32,
    pub center: Pos2,
    pub scale: f32,
}

impl Camera {
    /// L'inquadratura di DESIGN.md: 225° di azimut e 24° di elevazione.
    pub fn standard(center: Pos2, scale: f32) -> Camera {
        Camera {
            az: AZIMUTH_DEG.to_radians(),
            el: ELEVATION_DEG.to_radians(),
            center,
            scale,
        }
    }
}

/// Come si disegna il drone: i colori vengono dai token del tema, il disegno non
/// ne inventa.
#[derive(Debug, Clone, Copy)]
pub struct DroneStyle {
    /// Corpo e asse X (`tx`).
    pub color: Color32,
    /// Spessore del tratto del corpo: 1,6 px, 1,3 px nelle miniature.
    pub width: f32,
    /// Tratteggiato, per la sagoma di un obiettivo; senza riempimenti.
    pub dashed: bool,
    /// Gli assi X (avanti), Y e Z del corpo, con l'etichetta.
    pub axes: bool,
    /// La griglia di terra con l'ombra del drone.
    pub ground: bool,
    /// Filetti della griglia di terra (`line`).
    pub grid: Color32,
    /// Assi Y e Z (`tx2`).
    pub minor: Color32,
    /// Riempimento della piastra (`panel`).
    pub plate: Color32,
}

impl DroneStyle {
    /// Il drone dal vivo: pieno, con assi e terra, nei colori neutri del tema.
    pub fn live(t: &Tokens) -> DroneStyle {
        DroneStyle {
            color: t.tx,
            width: LINE_WIDTH,
            dashed: false,
            axes: true,
            ground: true,
            grid: t.line,
            minor: t.tx2,
            plate: t.panel,
        }
    }
}

type Vec3 = [f32; 3];

fn dot(a: Vec3, b: Vec3) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn normalized(a: Vec3) -> Vec3 {
    let len = dot(a, a).sqrt();
    a.map(|x| x / len)
}

/// La telecamera con la sua base: versore verso l'osservatore, destra e alto dello
/// schermo.
struct Projector {
    v: Vec3,
    right: Vec3,
    up: Vec3,
    center: Pos2,
    scale: f32,
}

impl Projector {
    fn new(cam: &Camera) -> Projector {
        let v = [
            cam.el.cos() * cam.az.cos(),
            cam.el.cos() * cam.az.sin(),
            -cam.el.sin(),
        ];
        let right = normalized(cross([0.0, 0.0, -1.0], v));
        Projector {
            v,
            right,
            up: cross(v, right),
            center: cam.center,
            scale: cam.scale,
        }
    }

    /// Posizione sullo schermo e profondità (più grande = più vicino all'osservatore).
    fn at(&self, p: Vec3) -> (Pos2, f32) {
        let depth = dot(p, self.v);
        let s = self.scale * EYE / (EYE - depth);
        let pos = Pos2::new(
            self.center.x + s * dot(p, self.right),
            self.center.y - s * dot(p, self.up),
        );
        (pos, depth)
    }
}

/// La base della telecamera della bozza, in NED: il versore verso
/// l'osservatore, la destra e l'alto dello schermo. La sfera della bussola la usa
/// in proiezione ortografica, senza la prospettiva di `Projector`.
pub(crate) fn view_basis() -> [[f32; 3]; 3] {
    let pr = Projector::new(&Camera::standard(Pos2::ZERO, 1.0));
    [pr.v, pr.right, pr.up]
}

/// Proietta un punto NED sullo schermo, con prospettiva leggera.
pub fn project(p: Vec3, cam: &Camera) -> Pos2 {
    Projector::new(cam).at(p).0
}

/// Un orientamento del corpo nel mondo (NED): la matrice che porta un vettore dal
/// riferimento del corpo a quello del mondo.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Att(pub [[f32; 3]; 3]);

impl Att {
    /// Rollio e beccheggio in radianti, senza rotta: il muso resta rivolto sempre
    /// dallo stesso lato dello schermo.
    pub fn from_roll_pitch(roll: f32, pitch: f32) -> Att {
        let (sr, cr) = roll.sin_cos();
        let (sp, cp) = pitch.sin_cos();
        Att([
            [cp, sp * sr, sp * cr],
            [0.0, cr, -sr],
            [-sp, cp * sr, cp * cr],
        ])
    }

    /// L'assetto completo dagli angoli di ATTITUDE, in radianti: prima il rollio, poi il
    /// beccheggio, infine la rotta (rotazione attorno a «giù», positiva verso est), cioè
    /// `Rz(rotta) · Ry(beccheggio) · Rx(rollio)`. Il muso a rotta 90° guarda a est; il
    /// rollio positivo abbassa l'ala destra; il beccheggio positivo alza il muso.
    pub fn from_euler(roll: f32, pitch: f32, yaw: f32) -> Att {
        let (s, c) = yaw.sin_cos();
        let heading = Att([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]);
        heading.compose(&Att::from_roll_pitch(roll, pitch))
    }

    /// Porta `p` dal corpo al mondo.
    pub fn apply(&self, p: Vec3) -> Vec3 {
        self.0.map(|row| dot(row, p))
    }

    /// Prima `inner` (nel corpo), poi `self`: la matrice `self · inner`.
    pub fn compose(&self, inner: &Att) -> Att {
        Att(std::array::from_fn(|r| {
            std::array::from_fn(|c| (0..3).map(|k| self.0[r][k] * inner.0[k][c]).sum())
        }))
    }

    /// La rotazione che porta la direzione di `from` su quella di `to`, calcolata
    /// in `f64`; `None` se uno dei due vettori è nullo o non finito. Fino a
    /// `BLEND_FROM_DEG` è la più breve (Rodrigues). Vicino agli opposti l'asse della
    /// più breve lo deciderebbe il rumore: da `FIXED_FROM_DEG` in su l'asse è fisso
    /// (`antipode_axis`, l'asse X o Y del corpo più perpendicolare a `to`), e fra le
    /// due soglie si passa dall'una all'altra girando intorno a `to`. In ogni caso
    /// `from` finisce esattamente su `to`.
    ///
    /// Lungo ogni avvicinamento in linea retta agli opposti il risultato è continuo.
    /// Un taglio resta, ed è inevitabile: la più breve fa due giri intorno agli
    /// opposti e un asse fisso nessuno, quindi ogni raccordo ne ha uno. Sta dentro
    /// la fascia, dove la gravità misurata lascia gli opposti proprio lungo l'asse
    /// fisso: lì il disegno può girare di colpo intorno alla gravità attesa, perché
    /// la gravità non dice niente di più. Il movimento normale fra due pose gira
    /// intorno all'asse fisso, e lì la rotazione è la più breve, senza tagli.
    pub fn between(from: [f64; 3], to: [f64; 3]) -> Option<Att> {
        between64(from, to).map(|m| Att(m.map(|row| row.map(|x| x as f32))))
    }

    /// L'angolo della rotazione che porta `self` su `other`, in radianti: con lui
    /// i test misurano quanto il drone dal vivo si scosta dall'obiettivo.
    #[cfg(test)]
    pub fn angle_to(&self, other: &Att) -> f32 {
        // traccia(selfᵀ · other) = 1 + 2 cos θ
        let trace: f32 = (0..3)
            .map(|c| (0..3).map(|r| self.0[r][c] * other.0[r][c]).sum::<f32>())
            .sum();
        ((trace - 1.0) / 2.0).clamp(-1.0, 1.0).acos()
    }
}

/// Una matrice 3×3 in `f64`.
pub(crate) type M64 = [[f64; 3]; 3];
type V64 = [f64; 3];

/// Da quest'angolo fra le due direzioni la rotazione comincia a passare all'asse
/// fisso, e da questo in su l'asse è fisso (gradi): entro 3° dagli opposti.
const BLEND_FROM_DEG: f64 = 170.0;
const FIXED_FROM_DEG: f64 = 177.0;

const IDENTITY: M64 = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

fn dot64(a: V64, b: V64) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross64(a: V64, b: V64) -> V64 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn unit64(v: V64) -> Option<V64> {
    let len = dot64(v, v).sqrt();
    (len.is_finite() && len > 1e-9).then(|| v.map(|x| x / len))
}

fn mul64(a: &M64, b: &M64) -> M64 {
    std::array::from_fn(|r| std::array::from_fn(|c| (0..3).map(|k| a[r][k] * b[k][c]).sum()))
}

fn apply64(m: &M64, v: V64) -> V64 {
    m.map(|row| dot64(row, v))
}

fn transpose64(m: &M64) -> M64 {
    std::array::from_fn(|r| std::array::from_fn(|c| m[c][r]))
}

/// La rotazione di `angle` radianti intorno all'asse unitario `k`.
fn rot64(k: V64, angle: f64) -> M64 {
    let (s, c) = angle.sin_cos();
    let skew = [[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]];
    std::array::from_fn(|r| {
        std::array::from_fn(|col| {
            let sq: f64 = (0..3).map(|m| skew[r][m] * skew[m][col]).sum();
            IDENTITY[r][col] + s * skew[r][col] + (1.0 - c) * sq
        })
    })
}

/// La rotazione più breve fra due direzioni unitarie lontane dagli opposti.
fn shortest64(a: V64, b: V64) -> M64 {
    let v = cross64(a, b);
    let s = dot64(v, v).sqrt();
    if s < 1e-15 {
        return IDENTITY;
    }
    rot64(v.map(|x| x / s), s.atan2(dot64(a, b)))
}

/// L'asse fisso vicino agli opposti: fra X e Y del corpo quello più perpendicolare
/// a `b` (a pari merito X), reso esattamente perpendicolare a `b`.
fn antipode_axis(b: V64) -> V64 {
    let (x, y) = ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0]);
    let k = if dot64(x, b).abs() <= dot64(y, b).abs() {
        x
    } else {
        y
    };
    let d = dot64(k, b);
    // `b` non è mai parallelo a tutti e due: il proiettato non è nullo.
    unit64([k[0] - d * b[0], k[1] - d * b[1], k[2] - d * b[2]]).unwrap_or(k)
}

/// Vedi `Att::between`.
pub(crate) fn between64(from: V64, to: V64) -> Option<M64> {
    let (a, b) = (unit64(from)?, unit64(to)?);
    let theta = dot64(a, b).clamp(-1.0, 1.0).acos().to_degrees();
    if theta <= BLEND_FROM_DEG {
        return Some(shortest64(a, b));
    }
    // Mezzo giro intorno all'asse fisso porta gli opposti di `b` su `b`; poi la
    // piccola rotazione che resta.
    let flip = rot64(antipode_axis(b), std::f64::consts::PI);
    let fixed = mul64(&shortest64(apply64(&flip, a), b), &flip);
    if theta >= FIXED_FROM_DEG {
        return Some(fixed);
    }
    // Fra le due soglie: tutte e due portano `a` su `b`, quindi differiscono di una
    // rotazione intorno a `b`; se ne fa la parte `w`, che sale senza scatti.
    let natural = shortest64(a, b);
    let diff = mul64(&fixed, &transpose64(&natural));
    let u = antipode_axis(b);
    let du = apply64(&diff, u);
    let psi = dot64(cross64(u, du), b).atan2(dot64(u, du));
    let t = (theta - BLEND_FROM_DEG) / (FIXED_FROM_DEG - BLEND_FROM_DEG);
    let w = t * t * (3.0 - 2.0 * t);
    Some(mul64(&rot64(b, w * psi), &natural))
}

/// Ruota un punto dal corpo al mondo.
fn rotate(att: Att, p: Vec3) -> Vec3 {
    att.apply(p)
}

/// Sotto questo spessore sullo schermo, in pixel fisici, un riempimento non si
/// disegna: è una forma vista quasi di taglio, e il suo bordo (disegnato sempre)
/// la copre già. Da qui in su il riempimento c'è sempre.
const MIN_FILL_PX: f32 = 2.0;

/// Uno spigolo del riempimento più aguzzo di così si smussa (vedi `corner_cos`):
/// 0,5 è una svolta di 120°, cioè un angolo interno sotto i 60°.
const SHARP_CORNER: f32 = 0.5;

/// Quanto si taglia uno spigolo aguzzo del riempimento lungo i suoi due lati, in
/// pixel fisici.
const CORNER_CUT_PX: f32 = 1.0;

/// Due punti consecutivi di un riempimento più vicini di così, in punti di egui,
/// sono lo stesso punto.
const SAME_POINT: f32 = 0.01;

/// I punti di un riempimento senza i doppioni: un punto attaccato al precedente
/// (o l'ultimo attaccato al primo) non fa un lato, e la sua normale avrebbe una
/// direzione a caso.
fn distinct_points(points: &[Pos2]) -> Vec<Pos2> {
    let mut out: Vec<Pos2> = Vec::with_capacity(points.len());
    for p in points {
        if out.last().is_none_or(|q| (*p - *q).length() > SAME_POINT) {
            out.push(*p);
        }
    }
    while out.len() > 1
        && out
            .last()
            .zip(out.first())
            .is_some_and(|(a, b)| (*a - *b).length() <= SAME_POINT)
    {
        out.pop();
    }
    out
}

/// Lo spessore del poligono convesso `points` sullo schermo, in punti: la sua
/// larghezza minima, cioè la più piccola fra le distanze massime dei vertici
/// dalla retta di un lato. Zero con meno di tre punti.
fn thickness(points: &[Pos2]) -> f32 {
    let n = points.len();
    if n < 3 {
        return 0.0;
    }
    (0..n)
        .filter_map(|i| {
            let (a, b) = (points[i], points[(i + 1) % n]);
            let dir = (b - a).normalized();
            (dir != Vec2::ZERO).then(|| {
                let normal = dir.rot90();
                points
                    .iter()
                    .map(|p| (*p - a).dot(normal).abs())
                    .fold(0.0, f32::max)
            })
        })
        .fold(f32::INFINITY, f32::min)
}

/// Quanto è smussato lo spigolo fra i lati `a → b` e `b → c`: la lunghezza della
/// media delle normali dei due lati (1 dritto, 0 mezzo giro), come la calcola
/// egui. Nei riempimenti egui sposta il bordo dell'antialias di uno spigolo di
/// 1/questo, senza tagliarlo: uno spigolo aguzzo metterebbe una punta lunga
/// centinaia di pixel.
fn corner_cos(a: Pos2, b: Pos2, c: Pos2) -> f32 {
    let n0 = (b - a).normalized().rot90();
    let n1 = (c - b).normalized().rot90();
    ((n0 + n1) * 0.5).length()
}

/// Il contorno del riempimento con gli spigoli aguzzi (`SHARP_CORNER`) tagliati:
/// al posto del vertice, due punti a `cut` punti da lui lungo i due lati (al più
/// a due quinti del lato). I due spigoli nuovi hanno un angolo interno di almeno
/// 90°: egui li disegna senza punte, e del riempimento si perde solo la punta,
/// larga meno di `2 · cut`.
fn blunted(points: &[Pos2], cut: f32) -> Vec<Pos2> {
    let n = points.len();
    let mut out = Vec::with_capacity(2 * n);
    for i in 0..n {
        let (a, b, c) = (points[(i + n - 1) % n], points[i], points[(i + 1) % n]);
        if corner_cos(a, b, c) >= SHARP_CORNER {
            out.push(b);
            continue;
        }
        let back = (a - b).length();
        let ahead = (c - b).length();
        out.push(b + (a - b).normalized() * cut.min(0.4 * back));
        out.push(b + (c - b).normalized() * cut.min(0.4 * ahead));
    }
    out
}

/// Un poligono convesso pieno, senza bordo, se è spesso almeno `MIN_FILL_PX`
/// sullo schermo (alla scala del pittore): sempre, per quanto aguzzi siano i suoi
/// spigoli, che si tagliano (`blunted`). Così il riempimento non sparisce e
/// torna con l'assetto, e niente di quello che egui dipinge esce dalla scena.
pub(crate) fn fill_polygon(painter: &Painter, points: Vec<Pos2>, fill: Color32) {
    let ppp = painter.ctx().pixels_per_point();
    let points = distinct_points(&points);
    if thickness(&points) * ppp >= MIN_FILL_PX {
        let points = blunted(&points, CORNER_CUT_PX / ppp);
        painter.add(Shape::convex_polygon(points, fill, Stroke::NONE));
    }
}

/// Il bordo di un contorno chiuso, come spezzata aperta che parte e finisce a
/// metà del lato più lungo: egui taglia gli spigoli aguzzi solo nelle spezzate
/// aperte, e il punto di partenza sta su un lato dritto, senza giunzione visibile.
pub(crate) fn loop_line(points: &[Pos2], stroke: Stroke) -> Shape {
    let n = points.len();
    if n < 3 {
        return Shape::line(points.to_vec(), stroke);
    }
    let start = (0..n)
        .max_by(|a, b| {
            let len = |i: usize| (points[(i + 1) % n] - points[i]).length();
            len(*a).total_cmp(&len(*b))
        })
        .unwrap_or(0);
    let mid = points[start].lerp(points[(start + 1) % n], 0.5);
    let mut line = Vec::with_capacity(n + 2);
    line.push(mid);
    line.extend((1..=n).map(|k| points[(start + k) % n]));
    line.push(mid);
    Shape::line(line, stroke)
}

/// Una spezzata, piena o tratteggiata; chiusa se `closed`.
fn path(painter: &Painter, mut points: Vec<Pos2>, closed: bool, stroke: Stroke, dashed: bool) {
    if dashed {
        if closed {
            points.push(points[0]);
        }
        painter.extend(Shape::dashed_line(&points, stroke, DASH.0, DASH.1));
    } else if closed {
        painter.add(loop_line(&points, stroke));
    } else {
        painter.add(Shape::line(points, stroke));
    }
}

/// I quattro vertici di un rettangolo centrato nell'asse del drone, a quota `z`.
fn rectangle(half: [f32; 2], z: f32) -> [Vec3; 4] {
    [[1.0, 1.0], [1.0, -1.0], [-1.0, -1.0], [-1.0, 1.0]]
        .map(|s| [s[0] * half[0], s[1] * half[1], z])
}

/// Il contorno chiuso dell'elica di un motore, senza il punto iniziale ripetuto
/// in fondo: per i poligoni e le spezzate chiuse. Con il punto ripetuto (che in
/// `f32` non torna identico) il lato di chiusura sarebbe lungo una frazione di
/// pixel con una direzione a caso, e lo spigolo su quel lato metterebbe una punta
/// attraverso tutta la scena.
fn prop_outline(m: [f32; 2]) -> Vec<Vec3> {
    let mut ring = prop_ring(m, PROP_STEPS);
    ring.pop();
    ring
}

/// Il cerchio dell'elica di un motore, in coordinate del corpo, chiuso ripetendo
/// il primo punto.
fn prop_ring(m: [f32; 2], steps: usize) -> Vec<Vec3> {
    (0..=steps)
        .map(|i| {
            let a = TAU * i as f32 / steps as f32;
            [
                m[0] + PROP_RADIUS * a.cos(),
                m[1] + PROP_RADIUS * a.sin(),
                PROP_Z,
            ]
        })
        .collect()
}

/// Disegna il drone all'assetto `att`.
pub fn draw_drone(painter: &Painter, att: Att, cam: &Camera, style: DroneStyle) {
    let pr = Projector::new(cam);
    draw_body(painter, att, cam, style);
    if style.axes {
        let sizes = label_sizes(painter);
        let rects = std::array::from_fn(|i| axis_layout(&pr, att, i, &sizes).3);
        axes(painter, att, &pr, &style, &rects);
    }
}

/// Il corpo del drone (eliche, bracci, piastra, batteria) e, con `style.ground`, la
/// terra; senza gli assi.
fn draw_body(painter: &Painter, att: Att, cam: &Camera, style: DroneStyle) {
    draw_body_with(painter, att, cam, style, None);
}

/// `draw_body` con, se ci sono, i segni della posa (`figure::Marks`): il pavimento
/// sotto il punto più basso, le facce della piastra (sopra e sotto in colori
/// diversi), il muso con le due eliche davanti, l'albero sul dorso. Con
/// `style.dashed` i segni sono solo contorni tratteggiati, senza riempimenti.
fn draw_body_with(
    painter: &Painter,
    att: Att,
    cam: &Camera,
    style: DroneStyle,
    marks: Option<&figure::Marks>,
) {
    let pr = Projector::new(cam);
    let body = |p: Vec3| pr.at(rotate(att, p)).0;
    let stroke = Stroke::new(style.width, style.color);
    if style.ground {
        ground(painter, att, cam, &style);
    }
    if let Some(floor) = marks.and_then(|m| m.floor) {
        let points = figure::floor_points(att).map(|p| pr.at(p).0).to_vec();
        fill_polygon(painter, points, floor);
    }
    // Il dorso è dalla parte dell'osservatore: l'albero sta davanti alla piastra.
    let top_seen = dot(rotate(att, [0.0, 0.0, -1.0]), pr.v) > 0.0;

    // Le due eliche più lontane stanno dietro il resto, le altre davanti.
    let mut props: Vec<(f32, [f32; 2], Vec<Pos2>)> = MOTORS
        .iter()
        .map(|m| {
            let ring = prop_outline(*m).into_iter().map(body).collect();
            (pr.at(rotate(att, [m[0], m[1], PROP_Z])).1, *m, ring)
        })
        .collect();
    props.sort_by(|a, b| a.0.total_cmp(&b.0));
    let (far, near) = props.split_at(2);
    let prop = |m: &[f32; 2], ring: &Vec<Pos2>| {
        if !style.dashed {
            let fill = match marks {
                Some(k) if m[0] > 0.0 => k.nose.gamma_multiply(figure::NOSE_PROP_ALPHA),
                _ => style.color.gamma_multiply(0.06),
            };
            fill_polygon(painter, ring.clone(), fill);
        }
        let thin = Stroke::new(style.width * 0.8, style.color);
        path(painter, ring.clone(), true, thin, style.dashed);
    };
    far.iter().for_each(|(_, m, ring)| prop(m, ring));

    // Bracci dall'angolo della piastra al motore, con il perno dell'elica.
    let corner = PLATE_HALF / MOTORS[0][0];
    for m in MOTORS {
        let from = body([m[0] * corner, m[1] * corner, 0.0]);
        let motor = body([m[0], m[1], 0.0]);
        path(painter, vec![from, motor], false, stroke, style.dashed);
        let pin = vec![motor, body([m[0], m[1], PROP_Z])];
        path(painter, pin, false, stroke, style.dashed);
    }
    if let Some(k) = marks.filter(|_| !top_seen) {
        figure::draw_mast(painter, &pr, att, style, k);
    }
    let plate = rectangle([PLATE_HALF; 2], PLATE_Z).map(body).to_vec();
    if !style.dashed {
        let fill = match marks {
            Some(k) if top_seen => k.top,
            Some(k) => k.belly,
            None => style.plate,
        };
        fill_polygon(painter, plate.clone(), fill);
    }
    path(painter, plate, true, stroke, style.dashed);
    if let Some(k) = marks {
        figure::draw_nose(painter, &pr, att, style, k);
    }
    let battery = rectangle(BATTERY_HALF, BATTERY_Z).map(body).to_vec();
    path(painter, battery, true, stroke, style.dashed);
    if let Some(k) = marks.filter(|_| top_seen) {
        figure::draw_mast(painter, &pr, att, style, k);
    }
    near.iter().for_each(|(_, m, ring)| prop(m, ring));
}

/// Le spezzate che `draw_body` disegna, sullo schermo: cerchi delle eliche, bracci
/// con il perno, piastra e batteria (chiuse ripetendo il primo punto).
fn body_lines(pr: &Projector, att: Att) -> Vec<Vec<Pos2>> {
    let body = |p: Vec3| pr.at(rotate(att, p)).0;
    let mut lines: Vec<Vec<Pos2>> = MOTORS
        .iter()
        .map(|m| prop_ring(*m, PROP_STEPS).into_iter().map(body).collect())
        .collect();
    let corner = PLATE_HALF / MOTORS[0][0];
    for m in MOTORS {
        lines.push(vec![
            body([m[0] * corner, m[1] * corner, 0.0]),
            body([m[0], m[1], 0.0]),
            body([m[0], m[1], PROP_Z]),
        ]);
    }
    for (half, z) in [([PLATE_HALF; 2], PLATE_Z), (BATTERY_HALF, BATTERY_Z)] {
        let mut ring: Vec<Pos2> = rectangle(half, z).map(body).to_vec();
        ring.push(ring[0]);
        lines.push(ring);
    }
    lines
}

/// La griglia sul piano di terra e l'ombra del drone.
fn ground(painter: &Painter, att: Att, cam: &Camera, style: &DroneStyle) {
    let line = Stroke::new(1.0, style.grid);
    for step in -4..=4 {
        let i = step as f32 / 2.0;
        for (a, b) in [
            ([i, -2.0, GROUND_Z], [i, 2.0, GROUND_Z]),
            ([-2.0, i, GROUND_Z], [2.0, i, GROUND_Z]),
        ] {
            painter.line_segment([project(a, cam), project(b, cam)], line);
        }
    }
    let fill = style.color.gamma_multiply(0.07);
    fill_polygon(painter, shadow_points(att, cam), fill);
}

/// L'ombra del drone sul piano di terra, sullo schermo.
fn shadow_points(att: Att, cam: &Camera) -> Vec<Pos2> {
    [[0.75, 0.75], [0.75, -0.75], [-0.75, -0.75], [-0.75, 0.75]]
        .iter()
        .map(|m| {
            let q = rotate(att, [m[0], m[1], 0.0]);
            project([q[0], q[1], GROUND_Z], cam)
        })
        .collect()
}

/// L'ingombro in pixel delle tre etichette degli assi, misurato col carattere con
/// cui si disegnano.
pub type LabelSizes = [Vec2; 3];

/// Misura le etichette degli assi con il carattere vero.
pub fn label_sizes(painter: &Painter) -> LabelSizes {
    AXES.map(|(_, label)| text_size(painter, label))
}

/// L'ingombro in pixel di un'etichetta, nel carattere delle etichette del disegno.
pub(crate) fn text_size(painter: &Painter, text: &str) -> Vec2 {
    painter
        .layout_no_wrap(
            text.to_string(),
            Face::Chip.font(LABEL_SIZE),
            Color32::WHITE,
        )
        .size()
}

/// Origine, punta, direzione sullo schermo e ingombro dell'etichetta di un asse.
fn axis_layout(
    pr: &Projector,
    att: Att,
    axis: usize,
    sizes: &LabelSizes,
) -> (Pos2, Pos2, f32, Rect) {
    let tip = AXES[axis].0;
    let (from, to) = (pr.at(rotate(att, [0.0; 3])).0, pr.at(rotate(att, tip)).0);
    let angle = (to.y - from.y).atan2(to.x - from.x);
    (from, to, angle, label_rect(to, angle, sizes[axis]))
}

/// L'ingombro dell'etichetta di un asse con la punta in `to`, sulla sua direzione.
/// Sta oltre la punta, dal lato verso cui l'asse punta: le frecce che vanno a
/// sinistra hanno l'etichetta a sinistra, così non finisce sopra il drone.
fn label_rect(to: Pos2, angle: f32, size: Vec2) -> Rect {
    let anchor = to + LABEL_GAP * Vec2::angled(angle);
    let top = anchor.y + LABEL_SHIFT.y - size.y;
    if angle.cos() < LABEL_LEFT_BELOW {
        let right = anchor.x - LABEL_SHIFT.x;
        Rect::from_min_max(
            Pos2::new(right - size.x, top),
            Pos2::new(right, top + size.y),
        )
    } else {
        let left = anchor.x + LABEL_SHIFT.x;
        Rect::from_min_max(Pos2::new(left, top), Pos2::new(left + size.x, top + size.y))
    }
}

/// Il colore di un asse: X in colore pieno, Y e Z più tenui.
fn axis_ink(style: &DroneStyle, axis: usize) -> Color32 {
    if axis == 0 {
        style.color
    } else {
        style.minor
    }
}

/// Le frecce degli assi del corpo, senza etichette.
fn axis_arrows(painter: &Painter, att: Att, pr: &Projector, style: &DroneStyle) {
    let from = pr.at(rotate(att, [0.0; 3])).0;
    for (i, to, angle) in axis_tips(pr, att) {
        axis_arrow(painter, from, (to, angle), axis_ink(style, i));
    }
}

/// La freccia di un asse dal centro `from` alla punta `to`, diretta come `angle`.
fn axis_arrow(painter: &Painter, from: Pos2, (to, angle): (Pos2, f32), ink: Color32) {
    painter.line_segment([from, to], Stroke::new(AXIS_WIDTH, ink));
    let wing = |da: f32| to - ARROW_LEN * Vec2::angled(angle + da);
    painter.add(Shape::convex_polygon(
        vec![to, wing(-0.4), wing(0.4)],
        ink,
        Stroke::NONE,
    ));
}

/// Gli assi del corpo, neutri: X in colore pieno con "avanti", Y e Z più tenui, con
/// le etichette nei rettangoli `rects`.
fn axes(painter: &Painter, att: Att, pr: &Projector, style: &DroneStyle, rects: &[Rect; 3]) {
    axis_arrows(painter, att, pr, style);
    for (i, (_, label)) in AXES.iter().enumerate() {
        painter.text(
            rects[i].left_top(),
            Align2::LEFT_TOP,
            label,
            Face::Chip.font(LABEL_SIZE),
            axis_ink(style, i),
        );
    }
}

/// Il corpo del drone e, se `with_axes`, le frecce degli assi: eliche, piastra,
/// batteria, punte e alette delle frecce. Le etichette si aggiungono a parte, perché
/// la loro misura viene dal carattere.
fn body_points(pr: &Projector, att: Att, with_axes: bool) -> Vec<Pos2> {
    let body = |p: Vec3| pr.at(rotate(att, p)).0;
    let mut points: Vec<Pos2> = MOTORS
        .iter()
        .flat_map(|m| prop_ring(*m, 12))
        .map(body)
        .collect();
    for (half, z) in [([PLATE_HALF; 2], PLATE_Z), (BATTERY_HALF, BATTERY_Z)] {
        points.extend(rectangle(half, z).map(body));
    }
    if with_axes {
        for (_, to, angle) in axis_tips(pr, att) {
            points.push(to);
            points.push(to - ARROW_LEN * Vec2::angled(angle - 0.4));
            points.push(to - ARROW_LEN * Vec2::angled(angle + 0.4));
        }
    }
    points
}

/// Per ogni asse: indice, punta sullo schermo e direzione della freccia.
fn axis_tips(pr: &Projector, att: Att) -> [(usize, Pos2, f32); 3] {
    let from = pr.at(rotate(att, [0.0; 3])).0;
    std::array::from_fn(|i| {
        let to = pr.at(rotate(att, AXES[i].0)).0;
        (i, to, (to.y - from.y).atan2(to.x - from.x))
    })
}

/// Tutto quello che il drone disegna di non trascurabile, etichette comprese.
#[cfg(test)]
fn extent_points(pr: &Projector, att: Att, sizes: &LabelSizes) -> Vec<Pos2> {
    let mut points = body_points(pr, att, true);
    for axis in 0..AXES.len() {
        let rect = axis_layout(pr, att, axis, sizes).3;
        points.extend([rect.left_top(), rect.right_bottom()]);
    }
    points
}

/// Gli estremi del disegno per ogni assetto provato.
struct FitTerms {
    /// Punti del corpo e delle frecce, in due parti: quella che cresce con la scala
    /// (la proiezione) e quella in pixel fissi. Con scala `s` e centro nell'origine
    /// un punto sta in `s * a + b`; le due parti si ricavano da due scale, perché la
    /// direzione degli assi non dipende dalla scala.
    body: Vec<(Vec2, Vec2)>,
    /// Indice, punta (a scala 1) e direzione di ogni asse: le etichette si posano su
    /// queste con la misura del momento. Vuoto se il disegno non ha gli assi.
    tips: Vec<(usize, Vec2, f32)>,
}

/// Gli estremi per i rollii da −`roll_max` a `roll_max` gradi e i beccheggi da −90°
/// a 90°, con o senza le frecce degli assi, più i punti `extra` (in coordinate del
/// mondo) che il disegno ha a quell'assetto: il supporto della scena delle pose.
fn build_terms(roll_max: i32, axes: bool, extra: &dyn Fn(Att) -> Vec<Vec3>) -> FitTerms {
    let atts: Vec<Att> = fit_angles(roll_max)
        .flat_map(|roll| fit_angles(90).map(move |pitch| Att::from_roll_pitch(roll, pitch)))
        .collect();
    terms_of(&atts, axes, extra)
}

/// Gli angoli provati da −`max` a `max` gradi, con il passo `FIT_STEP_DEG`, in radianti.
fn fit_angles(max: i32) -> impl Iterator<Item = f32> + Clone {
    (-max..=max)
        .step_by(FIT_STEP_DEG)
        .map(|d| (d as f32).to_radians())
}

/// Gli estremi del disegno agli assetti `atts`, con o senza le frecce degli assi,
/// più i punti `extra` (in coordinate del mondo) che il disegno ha a quell'assetto.
fn terms_of(atts: &[Att], axes: bool, extra: &dyn Fn(Att) -> Vec<Vec3>) -> FitTerms {
    let pr_at = |scale: f32| Projector::new(&Camera::standard(Pos2::ZERO, scale));
    let (one, two) = (pr_at(1.0), pr_at(2.0));
    let mut terms = FitTerms {
        body: Vec::new(),
        tips: Vec::new(),
    };
    for att in atts.iter().copied() {
        let (p1, p2) = (body_points(&one, att, axes), body_points(&two, att, axes));
        terms.body.extend(p1.iter().zip(&p2).map(|(p1, p2)| {
            let (p1, p2) = (p1.to_vec2(), p2.to_vec2());
            (p2 - p1, 2.0 * p1 - p2)
        }));
        for p in extra(att) {
            let (p1, p2) = (one.at(p).0.to_vec2(), two.at(p).0.to_vec2());
            terms.body.push((p2 - p1, 2.0 * p1 - p2));
        }
        if axes {
            terms.tips.extend(
                axis_tips(&one, att)
                    .into_iter()
                    .map(|(i, to, angle)| (i, to.to_vec2(), angle)),
            );
        }
    }
    terms
}

/// Rollio e beccheggio fino a ±90°, a ogni rotta, con gli assi: il drone dal vivo della
/// Panoramica, che gira con la bussola, e quello del telaio.
fn fit_terms() -> &'static FitTerms {
    static TERMS: OnceLock<FitTerms> = OnceLock::new();
    TERMS.get_or_init(|| {
        let atts: Vec<Att> = fit_angles(180)
            .flat_map(|yaw| {
                fit_angles(90).flat_map(move |roll| {
                    fit_angles(90).map(move |pitch| Att::from_euler(roll, pitch, yaw))
                })
            })
            .collect();
        terms_of(&atts, true, &|_| Vec::new())
    })
}

/// L'ingombro del disegno a scala `s` con l'origine in (0, 0), con le etichette degli
/// assi della misura `sizes`.
fn fit_extent(terms: &FitTerms, sizes: &LabelSizes, s: f32) -> Rect {
    let mut r = Rect::NOTHING;
    for (a, b) in &terms.body {
        r.extend_with((*a * s + *b).to_pos2());
    }
    for (axis, tip, angle) in &terms.tips {
        let label = label_rect(Pos2::ZERO, *angle, sizes[*axis]);
        for corner in [label.left_top(), label.right_bottom()] {
            r.extend_with((*tip * s + corner.to_vec2()).to_pos2());
        }
    }
    r
}

/// L'inquadratura più grande con cui il drone sta tutto dentro `area`, a qualunque
/// rollio e beccheggio da −90° a 90°, a ogni rotta e con le etichette degli assi, della misura `sizes`. La
/// scala non cambia con l'assetto: il disegno non "respira" mentre si muove.
pub fn fit_camera(area: Rect, sizes: &LabelSizes) -> Camera {
    let room = area.size() - Vec2::splat(2.0 * FIT_MARGIN);
    let (lo, extent) = fit(fit_terms(), sizes, (room, Fit::Room), |s| {
        let e = fit_extent(fit_terms(), sizes, s);
        e.width() <= room.x && e.height() <= room.y
    });
    Camera::standard(area.center() - extent.center().to_vec2(), lo)
}

/// Che cosa deve stare nello spazio di una ricerca della scala.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Fit {
    /// L'ingombro del disegno dentro lo spazio.
    Room,
    /// L'ingombro e l'anello di tenuta dentro la scena delle pose.
    Stage,
}

/// Una ricerca della scala: gli estremi del disegno, la misura delle etichette, lo
/// spazio (solo la grandezza: spostato, il disegno si sposta con lui) e la regola.
#[derive(Clone, Copy, Debug, PartialEq)]
struct FitKey {
    terms: usize,
    sizes: [u32; 6],
    room: [u32; 2],
    what: Fit,
}

impl FitKey {
    fn new(terms: &'static FitTerms, sizes: &LabelSizes, room: Vec2, what: Fit) -> FitKey {
        FitKey {
            terms: std::ptr::from_ref(terms) as usize,
            sizes: [
                sizes[0].x.to_bits(),
                sizes[0].y.to_bits(),
                sizes[1].x.to_bits(),
                sizes[1].y.to_bits(),
                sizes[2].x.to_bits(),
                sizes[2].y.to_bits(),
            ],
            room: [room.x.to_bits(), room.y.to_bits()],
            what,
        }
    }
}

/// Quante ricerche della scala si ricordano: le inquadrature di una schermata (il
/// drone, la scena delle pose, le miniature) a un paio di misure della finestra.
const FITS_KEPT: usize = 32;

thread_local! {
    /// Le scale già trovate, con l'ingombro del disegno a quella scala. Ogni ricerca
    /// passa decine di migliaia di punti a ognuno dei suoi 30 passi, e a ogni giro
    /// (anche a ogni movimento del mouse) le inquadrature tornano con la stessa
    /// misura: rifarla ogni volta rallentava ogni giro della pagina degli
    /// accelerometri e della Panoramica. L'interfaccia disegna da un filo solo.
    static FITS: RefCell<Vec<(FitKey, (f32, Rect))>> = const { RefCell::new(Vec::new()) };
}

/// La scala più grande per cui `fits` è vera e l'ingombro a quella scala del disegno
/// `terms` con le etichette `sizes`: ricordata per la grandezza dello spazio e la
/// regola `what`, cercata con `largest_scale` la prima volta.
fn fit(
    terms: &'static FitTerms,
    sizes: &LabelSizes,
    (room, what): (Vec2, Fit),
    fits: impl Fn(f32) -> bool,
) -> (f32, Rect) {
    let key = FitKey::new(terms, sizes, room, what);
    let known = FITS.with(|f| f.borrow().iter().find(|(k, _)| *k == key).map(|(_, v)| *v));
    if let Some(found) = known {
        return found;
    }
    let scale = largest_scale(fits);
    let found = (scale, fit_extent(terms, sizes, scale));
    FITS.with(|f| {
        let mut f = f.borrow_mut();
        if f.len() >= FITS_KEPT {
            f.clear();
        }
        f.push((key, found));
    });
    found
}

#[cfg(test)]
thread_local! {
    /// Le ricerche della scala fatte davvero su questo filo, per le prove.
    static SEARCHES: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

/// La scala più grande per cui `fits` è vera, per bisezione (`fits` cala con la scala).
fn largest_scale(fits: impl Fn(f32) -> bool) -> f32 {
    #[cfg(test)]
    SEARCHES.with(|n| n.set(n.get() + 1));
    let (mut lo, mut hi) = (1.0_f32, 4000.0_f32);
    for _ in 0..30 {
        let mid = (lo + hi) / 2.0;
        if fits(mid) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    lo
}

pub mod figure;

/// La scena delle pose della calibrazione degli accelerometri: il drone dal vivo
/// pieno con gli assi, la sagoma dell'obiettivo tratteggiata, le frecce dei vettori e
/// l'anello di tenuta. Il drone dal vivo non ha la griglia di terra di `DroneStyle`:
/// al suo posto c'è il supporto, che passa sotto il suo punto più basso. Nessuna
/// etichetta tocca una linea del disegno: si cercano i posti liberi fra tutti i
/// tratti disegnati e, se vicino alla punta non ce ne sono, l'etichetta va fuori
/// dall'anello con una linea guida.
pub mod pose_scene {
    use super::*;

    /// Rapporto tra il raggio dell'anello di tenuta e la scala del drone.
    pub(super) const RING_FACTOR: f32 = 1.58;
    pub(super) const RING_WIDTH: f32 = 3.0;
    const RING_STEPS: usize = 96;
    /// Spessore delle frecce dei vettori, punta e tratteggio della freccia dell'IMU 2.
    pub const VECTOR_WIDTH: f32 = 2.0;
    /// Spessore della freccia della gravità attesa: sporge da sotto quelle delle IMU.
    pub const EXPECTED_WIDTH: f32 = 5.0;
    const VECTOR_HEAD: f32 = 10.0;
    const VECTOR_DASH: (f32, f32) = (7.0, 5.0);
    /// Lunghezza di una freccia in unità del disegno per 1 g: sotto la punta dell'asse Z
    /// (0,95), perché a drone in piano la gravità non arrivi sull'etichetta "Z".
    const VECTOR_PER_G: f32 = 0.9;
    /// Spessore del drone nelle miniature. Non 1,3: è la punta dell'asse X di
    /// `gc_core::figure`, e la prova dei numeri del corpo rifiuta ogni copia di un
    /// suo valore scritta qui (`the_figurine_numbers_have_one_home`).
    pub(super) const THUMB_WIDTH: f32 = 1.25;
    /// Margine tra la miniatura e il bordo del suo riquadro.
    const THUMB_MARGIN: f32 = 2.0;
    /// Margine tra il disegno della scena e il bordo dell'area.
    const STAGE_MARGIN: f32 = 4.0;
    /// Distanze dalla punta a cui si provano le etichette e numero di direzioni
    /// provate per ogni distanza; direzioni e distanze provate intorno all'anello.
    const LABEL_RADII: [f32; 4] = [
        LABEL_GAP,
        LABEL_GAP + 10.0,
        LABEL_GAP + 22.0,
        LABEL_GAP + 34.0,
    ];
    const LABEL_DIRECTIONS: i32 = 16;
    const RING_DIRECTIONS: i32 = 36;
    const RING_REACH: [f32; 3] = [LABEL_GAP, LABEL_GAP + 16.0, LABEL_GAP + 36.0];
    /// Un'etichetta più lontana di così dalla punta della sua freccia si dice
    /// "lontana": ha una linea guida fino alla punta. Intorno alla punta si provano
    /// le distanze di `LABEL_RADII` (fino a `LABEL_GAP + 34`): le prime due stanno
    /// sotto questa soglia e non hanno linea guida, dalla terza (`LABEL_GAP + 22`)
    /// in poi sì, perché a più di 12 px in più dalla punta l'etichetta non si
    /// legge più come sua. Per le posizioni fuori dall'anello (`RING_REACH`,
    /// distanze dall'anello e non dalla punta) decide la distanza vera dalla
    /// punta, come per ogni etichetta posata.
    pub(crate) const LEADER_FROM: f32 = LABEL_GAP + 12.0;
    /// Respiro tra un'etichetta e le linee o le altre etichette.
    pub(crate) const LABEL_PAD: f32 = 3.0;
    /// Il supporto: mezza larghezza del piano e della scatola, altezza della scatola e
    /// del muro.
    const SUPPORT_HALF: f32 = 1.2;
    const BOX_HALF: f32 = 0.9;
    const BOX_HEIGHT: f32 = 0.55;
    const WALL_HEIGHT: f32 = 1.4;
    const WALL_HALF: f32 = 1.2;

    /// Su che cosa si appoggia il drone nella posa: il piano, una scatola o un muro
    /// accanto. Nelle pose di fianco e di muso il veicolo si appoggia e non si tiene in
    /// mano.
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    pub enum Support {
        Floor,
        Box,
        Wall,
    }

    /// Un vettore nel riferimento del corpo del drone dal vivo, lungo 1 per 1 g, disegnato
    /// ruotato con il suo orientamento.
    #[derive(Debug, Clone, Copy)]
    pub struct SceneVector {
        pub body: [f32; 3],
        pub color: Color32,
        pub dashed: bool,
        /// Spessore del tratto: la freccia della gravità attesa è più larga e si
        /// disegna per prima, così resta visibile sotto quelle delle IMU anche
        /// quando coincidono.
        pub width: f32,
        pub label: &'static str,
    }

    /// L'anello di tenuta: `fraction` (da 0 a 1) di giro riempito; `ready` quando la posa
    /// è tenuta abbastanza.
    #[derive(Debug, Clone, Copy)]
    pub struct HoldRing {
        pub fraction: f32,
        pub ready: bool,
    }

    /// Tutto quello che la scena disegna.
    #[derive(Debug, Clone)]
    pub struct PoseScene {
        /// L'orientamento da raggiungere, tratteggiato.
        pub target: Option<Att>,
        /// L'orientamento del drone dal vivo, pieno.
        pub live: Option<Att>,
        pub support: Support,
        pub vectors: Vec<SceneVector>,
        pub hold: Option<HoldRing>,
    }

    /// Dove cade ogni cosa nell'area: inquadratura, etichette (degli assi e delle
    /// frecce, con la linea guida) e anello. Il disegno legge da qui.
    pub(super) struct SceneLayout {
        pub(super) cam: Camera,
        /// Le etichette degli assi del corpo, se c'è il drone dal vivo.
        pub(super) axes: Option<[Placed; 3]>,
        pub(super) vectors: Vec<Placed>,
        /// L'ingombro dell'anello di tenuta, con lo spessore del tratto.
        pub(super) ring: Rect,
    }

    /// Un'etichetta posata: la punta della sua freccia, il rettangolo e, se è lontana
    /// dalla punta (oltre `LEADER_FROM`), la linea guida.
    pub(super) struct Placed {
        pub(super) to: Pos2,
        pub(super) label: Rect,
        pub(super) leader: Option<Vec<Pos2>>,
        /// `false` se nessun posto provato era libero: l'etichetta ha allora un fondo
        /// pieno che la tiene leggibile sopra le linee (i test vogliono che non
        /// succeda mai nelle scene della pagina).
        pub(super) clean: bool,
    }

    /// Gli estremi della scena a ogni assetto, capovolto compreso (rollio fino a
    /// ±180°): il corpo, gli assi e il supporto `support`.
    fn pose_terms(support: Support) -> &'static FitTerms {
        static TERMS: [OnceLock<FitTerms>; 3] = [OnceLock::new(), OnceLock::new(), OnceLock::new()];
        let slot = match support {
            Support::Floor => 0,
            Support::Box => 1,
            Support::Wall => 2,
        };
        TERMS[slot].get_or_init(|| {
            build_terms(180, true, &|att| {
                support_shapes(att, support)
                    .into_iter()
                    .flat_map(|(points, _)| points)
                    .collect()
            })
        })
    }

    /// L'inquadratura della scena: la più grande con cui il drone a ogni assetto, gli
    /// assi con le etichette, il supporto e l'anello di tenuta stanno nell'area, così
    /// che il ritaglio dell'area non taglia mai niente. L'anello è centrato sul drone,
    /// che per questo non sempre sta al centro dell'area.
    pub(super) fn stage_camera(area: Rect, sizes: &LabelSizes, support: Support) -> Camera {
        let terms = pose_terms(support);
        let stage = area.shrink(STAGE_MARGIN);
        let ring = |s: f32| RING_FACTOR * s + RING_WIDTH / 2.0;
        let centre_range = |s: f32| {
            let e = fit_extent(terms, sizes, s);
            let r = ring(s);
            let x = (
                (stage.min.x - e.min.x).max(stage.min.x + r),
                (stage.max.x - e.max.x).min(stage.max.x - r),
            );
            let y = (
                (stage.min.y - e.min.y).max(stage.min.y + r),
                (stage.max.y - e.max.y).min(stage.max.y - r),
            );
            (e, x, y)
        };
        // Spostata la scena, gli estremi del centro si spostano con lei: la scala
        // dipende solo dalla grandezza.
        let (scale, _) = fit(terms, sizes, (stage.size(), Fit::Stage), |s| {
            let (_, x, y) = centre_range(s);
            x.0 <= x.1 && y.0 <= y.1
        });
        let (e, x, y) = centre_range(scale);
        let want = area.center() - e.center().to_vec2();
        let centre = Pos2::new(centre_within(want.x, x), centre_within(want.y, y));
        Camera::standard(centre, scale)
    }

    /// `want` portato dentro `(lo, hi)`. La scala di `stage_camera` può venire dalla
    /// memoria di una scena della stessa grandezza ma a un'altra posizione: gli
    /// estremi, calcolati sulle coordinate vere, possono allora incrociarsi di un
    /// arrotondamento (`lo` appena sopra `hi`). In quel caso l'intervallo è un punto
    /// e il centro è `lo`, invece del panico di `f32::clamp`.
    pub(super) fn centre_within(want: f32, (lo, hi): (f32, f32)) -> f32 {
        want.clamp(lo, lo.max(hi))
    }

    /// L'area che l'etichetta `rect` toglie a `other`, in pixel quadrati.
    fn overlap_area(rect: Rect, other: Rect) -> f32 {
        let both = rect.intersect(other);
        if both.width() > 0.0 && both.height() > 0.0 {
            both.area()
        } else {
            0.0
        }
    }

    /// Sposta `rect` il minimo che serve perché stia dentro `stage`.
    fn clamp_into(rect: Rect, stage: Rect) -> Rect {
        let dx = (stage.min.x - rect.min.x).max(0.0) + (stage.max.x - rect.max.x).min(0.0);
        let dy = (stage.min.y - rect.min.y).max(0.0) + (stage.max.y - rect.max.y).min(0.0);
        rect.translate(Vec2::new(dx, dy))
    }

    /// Un tratto disegnato, da un punto all'altro.
    pub(crate) type Seg = (Pos2, Pos2);

    /// I tratti di una spezzata.
    fn segments(points: &[Pos2], out: &mut Vec<Seg>) {
        out.extend(points.windows(2).map(|w| (w[0], w[1])));
    }

    /// `seg_hits` per i test della sfera della bussola, che controllano le
    /// scritte contro i tratti disegnati; il codice di produzione della sfera
    /// non ne ha bisogno.
    #[cfg(test)]
    pub(crate) fn seg_hits_for_tests(r: Rect, s: Seg) -> bool {
        seg_hits(r, s)
    }

    /// Vero se il segmento `a`-`b` tocca il rettangolo `r`.
    pub(super) fn seg_hits(r: Rect, (a, b): Seg) -> bool {
        // Tutti e due gli estremi dallo stesso lato, fuori: non lo tocca.
        if (a.x < r.min.x && b.x < r.min.x)
            || (a.x > r.max.x && b.x > r.max.x)
            || (a.y < r.min.y && b.y < r.min.y)
            || (a.y > r.max.y && b.y > r.max.y)
        {
            return false;
        }
        if r.contains(a) || r.contains(b) {
            return true;
        }
        let cross =
            |p: Pos2, q: Pos2, s: Pos2| (q.x - p.x) * (s.y - p.y) - (q.y - p.y) * (s.x - p.x);
        let crosses = |c: Pos2, d: Pos2| {
            let (d1, d2) = (cross(a, b, c), cross(a, b, d));
            let (d3, d4) = (cross(c, d, a), cross(c, d, b));
            d1 * d2 <= 0.0 && d3 * d4 <= 0.0 && !(d1 == 0.0 && d2 == 0.0)
        };
        let corners = [
            r.left_top(),
            r.right_top(),
            r.right_bottom(),
            r.left_bottom(),
        ];
        (0..4).any(|i| crosses(corners[i], corners[(i + 1) % 4]))
    }

    /// Una freccia da `from` a `to`: l'asta e i due lati della punta.
    fn arrow_segments(from: Pos2, to: Pos2, head: f32, out: &mut Vec<Seg>) {
        let angle = (to.y - from.y).atan2(to.x - from.x);
        let wing = |da: f32| to - head * Vec2::angled(angle + da);
        out.extend([
            (from, to),
            (to, wing(-0.4)),
            (to, wing(0.4)),
            (wing(-0.4), wing(0.4)),
        ]);
    }

    /// I punti dell'anello di tenuta, chiuso.
    fn ring_points(centre: Pos2, radius: f32) -> Vec<Pos2> {
        (0..=RING_STEPS)
            .map(|i| centre + radius * Vec2::angled(TAU * i as f32 / RING_STEPS as f32))
            .collect()
    }

    /// Tutti i tratti che la scena disegna, etichette e linee guida escluse: supporto,
    /// sagoma dell'obiettivo, drone dal vivo, frecce degli assi e dei vettori, anello.
    pub(super) fn drawn_segments(cam: &Camera, scene: &PoseScene) -> Vec<Seg> {
        let pr = Projector::new(cam);
        let mut out = Vec::new();
        if let Some(att) = scene.live.or(scene.target) {
            for (points, closed) in support_shapes(att, scene.support) {
                let mut pts: Vec<Pos2> = points.iter().map(|p| pr.at(*p).0).collect();
                if closed {
                    pts.push(pts[0]);
                }
                segments(&pts, &mut out);
            }
        }
        for att in [scene.target, scene.live].into_iter().flatten() {
            for line in body_lines(&pr, att) {
                segments(&line, &mut out);
            }
        }
        segments(&ring_points(cam.center, RING_FACTOR * cam.scale), &mut out);
        if let Some(att) = scene.live {
            let from = pr.at(rotate(att, [0.0; 3])).0;
            for (_, to, _) in axis_tips(&pr, att) {
                arrow_segments(from, to, ARROW_LEN, &mut out);
            }
            for v in &scene.vectors {
                let to = pr.at(rotate(att, v.body.map(|c| c * VECTOR_PER_G))).0;
                arrow_segments(cam.center, to, VECTOR_HEAD, &mut out);
            }
        }
        out
    }

    /// Le superfici piene del drone dal vivo: i cerchi delle eliche e la piastra.
    pub(super) fn drawn_fills(cam: &Camera, scene: &PoseScene) -> Vec<Vec<Pos2>> {
        let Some(att) = scene.live else {
            return Vec::new();
        };
        let pr = Projector::new(cam);
        let body = |p: Vec3| pr.at(rotate(att, p)).0;
        let mut fills: Vec<Vec<Pos2>> = MOTORS
            .iter()
            .map(|m| prop_outline(*m).into_iter().map(body).collect())
            .collect();
        fills.push(rectangle([PLATE_HALF; 2], PLATE_Z).map(body).to_vec());
        fills
    }

    /// Vero se `p` sta dentro il poligono `poly` (regola pari e dispari).
    pub(super) fn inside(poly: &[Pos2], p: Pos2) -> bool {
        let mut odd = false;
        let n = poly.len();
        for i in 0..n {
            let (a, b) = (poly[i], poly[(i + n - 1) % n]);
            if (a.y > p.y) != (b.y > p.y) && p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x {
                odd = !odd;
            }
        }
        odd
    }

    /// La distanza dal punto di `rect` più vicino a `p`.
    pub(crate) fn distance_to(rect: Rect, p: Pos2) -> f32 {
        let dx = (rect.min.x - p.x).max(0.0).max(p.x - rect.max.x);
        let dy = (rect.min.y - p.y).max(0.0).max(p.y - rect.max.y);
        dx.hypot(dy)
    }

    /// Quello che un'etichetta non deve toccare: i tratti disegnati (linee guida delle
    /// etichette già posate comprese) e le etichette già posate.
    pub(crate) struct Clutter<'a> {
        pub(crate) segments: &'a [Seg],
        /// Le superfici piene: un'etichetta non ci sta dentro.
        pub(crate) fills: &'a [Vec<Pos2>],
        pub(crate) taken: &'a [Rect],
        /// Centro e raggio esterno dell'anello, per i posti intorno.
        pub(crate) ring: (Pos2, f32),
    }

    /// Il punto del bordo di `rect` più vicino a `p`.
    fn anchor(rect: Rect, p: Pos2) -> Pos2 {
        Pos2::new(
            p.x.clamp(rect.min.x, rect.max.x),
            p.y.clamp(rect.min.y, rect.max.y),
        )
    }

    /// Dove finisce la linea guida da `p` a `rect`: `LABEL_PAD` prima del bordo, così
    /// non tocca la sua etichetta.
    pub(crate) fn leader_end(rect: Rect, p: Pos2) -> Pos2 {
        let a = anchor(rect, p);
        let d = a - p;
        let len = d.length();
        if len <= LABEL_PAD {
            p
        } else {
            a - d / len * LABEL_PAD
        }
    }

    /// L'etichetta di una freccia con la punta in `tip` (punto e direzione). Si provano
    /// il posto oltre la punta, quelli intorno alla punta via via più lontano, quelli
    /// intorno all'anello e i bordi dell'area. Vince il meno costoso: prima nessun tratto
    /// toccato, nessuna etichetta coperta e, per un'etichetta lontana dalla punta,
    /// nessuna etichetta attraversata dalla sua linea guida; poi il più vicino alla
    /// punta.
    pub(crate) fn place_label(
        tip: (Pos2, f32),
        size: Vec2,
        stage: Rect,
        clutter: &Clutter,
    ) -> (Rect, bool) {
        let (to, angle) = tip;
        let (centre, outer) = clutter.ring;
        // Costo: un milione per ogni tratto toccato o etichetta attraversata dalla
        // guida, diecimila per pixel quadrato di etichetta coperta, più la distanza
        // dalla punta. Il conto si ferma appena supera il migliore trovato.
        let mut best = (f32::MAX, Rect::NOTHING);
        let mut consider = |rect: Rect| {
            let rect = clamp_into(rect, stage);
            let distance = distance_to(rect, to);
            let mut cost = distance;
            if cost >= best.0 {
                return;
            }
            let padded = rect.expand(LABEL_PAD);
            cost += 1.0e4
                * clutter
                    .taken
                    .iter()
                    .map(|t| overlap_area(padded, *t))
                    .sum::<f32>();
            if distance > LEADER_FROM {
                let leader = (to, leader_end(rect, to));
                cost += 1.0e6
                    * clutter
                        .taken
                        .iter()
                        .filter(|t| seg_hits(**t, leader))
                        .count() as f32;
            }
            cost += 1.0e6
                * clutter
                    .fills
                    .iter()
                    .filter(|f| inside(f, rect.center()))
                    .count() as f32;
            for s in clutter.segments {
                if cost >= best.0 {
                    return;
                }
                if seg_hits(padded, *s) {
                    cost += 1.0e6;
                }
            }
            if cost < best.0 {
                best = (cost, rect);
            }
        };
        let half_along = |u: Vec2| (u.x.abs() * size.x + u.y.abs() * size.y) / 2.0;
        consider(label_rect(to, angle, size));
        for radius in LABEL_RADII {
            for k in 0..LABEL_DIRECTIONS {
                let u = Vec2::angled(angle + TAU * k as f32 / LABEL_DIRECTIONS as f32);
                // Il centro dista dalla punta quanto serve perché il bordo tocchi `radius`.
                let reach = radius + half_along(u);
                consider(Rect::from_center_size(to + reach * u, size));
            }
        }
        for extra in RING_REACH {
            for k in 0..RING_DIRECTIONS {
                let u = Vec2::angled(angle + TAU * k as f32 / RING_DIRECTIONS as f32);
                let reach = outer + extra + half_along(u);
                consider(Rect::from_center_size(centre + reach * u, size));
            }
        }
        // I bordi dell'area: `clamp_into` porta il rettangolo contro il bordo.
        for i in 0..=8 {
            let f = i as f32 / 8.0;
            for p in [
                Pos2::new(stage.left() + f * stage.width(), stage.top()),
                Pos2::new(stage.left() + f * stage.width(), stage.bottom()),
                Pos2::new(stage.left(), stage.top() + f * stage.height()),
                Pos2::new(stage.right(), stage.top() + f * stage.height()),
            ] {
                consider(Rect::from_center_size(p, size));
            }
        }
        // Libero: nessun tratto toccato, nessuna etichetta coperta o attraversata.
        (best.1, best.0 < 1.0e4)
    }

    /// Calcola dove sta ogni cosa della scena nell'area `rect`: prima le etichette
    /// degli assi, poi quelle delle frecce, ognuna lontana da ogni tratto disegnato,
    /// dalle etichette già posate e dalle loro linee guida. Un'etichetta lontana dalla
    /// punta ha la linea guida dritta, dalla punta al punto più vicino del suo bordo.
    pub(super) fn scene_layout(
        rect: Rect,
        axis_sizes: &LabelSizes,
        vector_sizes: &[Vec2],
        scene: &PoseScene,
    ) -> SceneLayout {
        let cam = stage_camera(rect, axis_sizes, scene.support);
        let pr = Projector::new(&cam);
        let ring_radius = RING_FACTOR * cam.scale;
        let ring = Rect::from_center_size(cam.center, Vec2::splat(2.0 * ring_radius + RING_WIDTH));
        let Some(att) = scene.live else {
            return SceneLayout {
                cam,
                axes: None,
                vectors: Vec::new(),
                ring,
            };
        };
        let stage = rect.shrink(1.0);
        let outer = ring_radius + RING_WIDTH / 2.0 + LABEL_PAD;
        let mut segments = drawn_segments(&cam, scene);
        let fills = drawn_fills(&cam, scene);
        let mut taken: Vec<Rect> = Vec::new();
        let mut place = |to: Pos2, size: Vec2| {
            let angle = (to.y - cam.center.y).atan2(to.x - cam.center.x);
            let clutter = Clutter {
                segments: &segments,
                fills: &fills,
                taken: &taken,
                ring: (cam.center, outer),
            };
            let (label, clean) = place_label((to, angle), size, stage, &clutter);
            taken.push(label.expand(LABEL_PAD));
            let leader =
                (distance_to(label, to) > LEADER_FROM).then(|| vec![to, leader_end(label, to)]);
            if let Some(path) = &leader {
                segments.push((path[0], path[1]));
            }
            Placed {
                to,
                label,
                leader,
                clean,
            }
        };
        let tips = axis_tips(&pr, att);
        let axes: [Placed; 3] = std::array::from_fn(|i| place(tips[i].1, axis_sizes[i]));
        let vectors: Vec<Placed> = scene
            .vectors
            .iter()
            .zip(vector_sizes)
            .map(|(v, size)| {
                let to = pr.at(rotate(att, v.body.map(|c| c * VECTOR_PER_G))).0;
                place(to, *size)
            })
            .collect();
        SceneLayout {
            cam,
            axes: Some(axes),
            vectors,
            ring,
        }
    }

    /// Il punto più basso del drone a quell'orientamento (NED: la quota più grande).
    pub(super) fn lowest_point(att: Att) -> f32 {
        let rings = MOTORS.iter().flat_map(|m| prop_ring(*m, PROP_STEPS));
        let plate = rectangle([PLATE_HALF; 2], PLATE_Z);
        let battery = rectangle(BATTERY_HALF, BATTERY_Z);
        rings
            .chain(plate)
            .chain(battery)
            .map(|p| rotate(att, p)[2])
            .fold(f32::MIN, f32::max)
    }

    /// Le spezzate del supporto sotto, o accanto, al drone a quell'orientamento, in
    /// coordinate del mondo; `true` se la spezzata è chiusa.
    pub(super) fn support_shapes(att: Att, support: Support) -> Vec<(Vec<Vec3>, bool)> {
        let z = lowest_point(att);
        let mut shapes = Vec::new();
        match support {
            Support::Floor => {
                for step in -2..=2 {
                    let i = SUPPORT_HALF * step as f32 / 2.0;
                    shapes.push((vec![[i, -SUPPORT_HALF, z], [i, SUPPORT_HALF, z]], false));
                    shapes.push((vec![[-SUPPORT_HALF, i, z], [SUPPORT_HALF, i, z]], false));
                }
            }
            Support::Box => {
                let top = rectangle([BOX_HALF; 2], z);
                let base = rectangle([BOX_HALF; 2], z + BOX_HEIGHT);
                shapes.push((top.to_vec(), true));
                shapes.push((base.to_vec(), true));
                shapes.extend(top.iter().zip(&base).map(|(a, b)| (vec![*a, *b], false)));
            }
            Support::Wall => {
                // Il muro tocca il drone dal lato verso cui pende la sua parte di sotto;
                // a drone dritto sta dietro, sul lato opposto all'osservatore.
                let down = rotate(att, [0.0, 0.0, 1.0]);
                let flat = down[0].hypot(down[1]).max(f32::EPSILON);
                let dir = if flat > 0.2 {
                    [down[0] / flat, down[1] / flat]
                } else {
                    [0.0, 1.0]
                };
                let reach = MOTORS
                    .iter()
                    .flat_map(|m| prop_ring(*m, PROP_STEPS))
                    .map(|p| {
                        let q = rotate(att, p);
                        q[0] * dir[0] + q[1] * dir[1]
                    })
                    .fold(f32::MIN, f32::max);
                let side = [-dir[1], dir[0]];
                let at = |along: f32, up: f32| {
                    [
                        dir[0] * reach + side[0] * along,
                        dir[1] * reach + side[1] * along,
                        z - up,
                    ]
                };
                shapes.push((
                    vec![
                        at(-WALL_HALF, 0.0),
                        at(WALL_HALF, 0.0),
                        at(WALL_HALF, WALL_HEIGHT),
                        at(-WALL_HALF, WALL_HEIGHT),
                    ],
                    true,
                ));
                for step in 1..=3 {
                    let up = WALL_HEIGHT * step as f32 / 4.0;
                    shapes.push((vec![at(-WALL_HALF, up), at(WALL_HALF, up)], false));
                }
            }
        }
        shapes
    }

    /// Il disegno del supporto: in filetto `line2`.
    fn draw_support(painter: &Painter, att: Att, support: Support, cam: &Camera, t: &Tokens) {
        let stroke = Stroke::new(1.0, t.line2);
        let pr = Projector::new(cam);
        for (points, closed) in support_shapes(att, support) {
            let pts: Vec<Pos2> = points.iter().map(|p| pr.at(*p).0).collect();
            painter.add(if closed {
                loop_line(&pts, stroke)
            } else {
                Shape::line(pts, stroke)
            });
        }
    }

    /// Una freccia da `from` a `to`: asta e punta piena, tratteggiata se `dashed`.
    fn vector_arrow(painter: &Painter, from: Pos2, to: Pos2, v: &SceneVector) {
        let (color, dashed) = (v.color, v.dashed);
        let stroke = Stroke::new(v.width, color);
        if dashed {
            painter.extend(Shape::dashed_line(
                &[from, to],
                stroke,
                VECTOR_DASH.0,
                VECTOR_DASH.1,
            ));
        } else {
            painter.line_segment([from, to], stroke);
        }
        let angle = (to.y - from.y).atan2(to.x - from.x);
        let wing = |da: f32| to - VECTOR_HEAD * Vec2::angled(angle + da);
        painter.add(Shape::convex_polygon(
            vec![to, wing(-0.4), wing(0.4)],
            color,
            Stroke::NONE,
        ));
    }

    /// L'anello di tenuta nel suo ingombro `ring`: il binario intero, e sopra l'arco
    /// riempito in `acc`, in `ok` quando la posa è tenuta.
    fn draw_ring(painter: &Painter, ring: Rect, hold: HoldRing, t: &Tokens) {
        let (centre, radius) = (ring.center(), (ring.width() - RING_WIDTH) / 2.0);
        painter.circle_stroke(centre, radius, Stroke::new(RING_WIDTH, t.line));
        let fraction = hold.fraction.clamp(0.0, 1.0);
        if fraction <= 0.0 {
            return;
        }
        let steps = ((RING_STEPS as f32 * fraction).ceil() as usize).max(1);
        let points = (0..=steps)
            .map(|i| {
                let a = -TAU / 4.0 + TAU * fraction * i as f32 / steps as f32;
                centre + radius * Vec2::angled(a)
            })
            .collect();
        let color = if hold.ready { t.ok } else { t.acc };
        painter.add(Shape::line(points, Stroke::new(RING_WIDTH, color)));
    }

    /// Un'etichetta posata e la sua linea guida.
    fn draw_label(painter: &Painter, placed: &Placed, text: &str, color: Color32, t: &Tokens) {
        if let Some(path) = &placed.leader {
            painter.add(Shape::line(path.clone(), Stroke::new(1.0, t.tx3)));
        }
        if !placed.clean {
            // Nessun posto libero: un fondo pieno tiene il testo leggibile.
            painter.rect_filled(placed.label.expand(2.0), CornerRadius::same(3), t.inset);
        }
        painter.text(
            placed.label.left_top(),
            Align2::LEFT_TOP,
            text,
            Face::Chip.font(LABEL_SIZE),
            color,
        );
    }

    /// Disegna la scena di una posa nell'area `rect`: il supporto, l'obiettivo
    /// tratteggiato in `tgt`, il drone dal vivo pieno in `acc` con assi, le frecce dei
    /// vettori e l'anello di tenuta, con le etichette dove `scene_layout` le ha posate.
    pub fn draw_pose_scene(painter: &Painter, rect: Rect, scene: &PoseScene, t: &Tokens) {
        let painter = painter.with_clip_rect(rect);
        let axis_sizes = label_sizes(&painter);
        let vector_sizes: Vec<Vec2> = scene
            .vectors
            .iter()
            .map(|v| text_size(&painter, v.label))
            .collect();
        let layout = scene_layout(rect, &axis_sizes, &vector_sizes, scene);
        let cam = layout.cam;
        let base = DroneStyle::live(t);
        if let Some(att) = scene.live.or(scene.target) {
            draw_support(&painter, att, scene.support, &cam, t);
        }
        if let Some(att) = scene.target {
            let style = DroneStyle {
                color: t.tgt,
                dashed: true,
                axes: false,
                ground: false,
                ..base
            };
            draw_body(&painter, att, &cam, style);
        }
        if let Some(hold) = scene.hold {
            draw_ring(&painter, layout.ring, hold, t);
        }
        let Some(att) = scene.live else { return };
        let style = DroneStyle {
            color: t.acc,
            ground: false,
            ..base
        };
        draw_body(&painter, att, &cam, style);
        let pr = Projector::new(&cam);
        axis_arrows(&painter, att, &pr, &style);
        for (v, place) in scene.vectors.iter().zip(&layout.vectors) {
            vector_arrow(&painter, cam.center, place.to, v);
        }
        if let Some(axes) = &layout.axes {
            for (i, placed) in axes.iter().enumerate() {
                draw_label(&painter, placed, AXES[i].1, axis_ink(&style, i), t);
            }
        }
        for (v, placed) in scene.vectors.iter().zip(&layout.vectors) {
            draw_label(&painter, placed, v.label, v.color, t);
        }
    }

    /// L'inquadratura delle miniature: la più grande con cui le sei pose, con i segni
    /// e il pavimento (`figure::figure_terms`), stanno nel riquadro, senza assi. La
    /// stessa per le sei: la differenza fra le miniature è solo la posa.
    pub(super) fn thumbnail_camera(rect: Rect) -> Camera {
        let room = rect.size() - Vec2::splat(2.0 * THUMB_MARGIN);
        let none: LabelSizes = [Vec2::ZERO; 3];
        let terms = figure::figure_terms();
        let (scale, e) = fit(terms, &none, (room, Fit::Room), |s| {
            let e = fit_extent(terms, &none, s);
            e.width() <= room.x && e.height() <= room.y
        });
        Camera::standard(rect.center() - e.center().to_vec2(), scale)
    }

    /// La miniatura di una posa, `att` in `rect`: il drone a 1,3 px nel colore
    /// `color`, con i segni della posa (facce, muso, albero, pavimento) nei colori del
    /// tema.
    pub fn draw_thumbnail(painter: &Painter, rect: Rect, att: Att, color: Color32, t: &Tokens) {
        let style = DroneStyle {
            color,
            width: THUMB_WIDTH,
            dashed: false,
            axes: false,
            ground: false,
            grid: Color32::TRANSPARENT,
            minor: color,
            plate: Color32::TRANSPARENT,
        };
        draw_body_with(
            &painter.with_clip_rect(rect),
            att,
            &thumbnail_camera(rect),
            style,
            Some(&figure::Marks::solid(t)),
        );
    }
}

/// Il figurino della guida dei movimenti della bussola (task 21b): il drone dal
/// vivo a ogni assetto, capovolto compreso, con la terra, i segni della posa
/// delle miniature degli accelerometri (dorso e pancia, muso, albero:
/// `figure::Marks`, senza il pavimento, perché c'è già la terra), la freccia
/// del muso (l'asse X, senza etichetta) e la freccia del movimento da fare. Il drone non
/// ha la rotta, come nella Panoramica: il muso resta dallo stesso lato dello
/// schermo e il giro su se stessi lo dice la freccia.
pub mod guide_figure {
    use super::*;

    /// Il raggio dell'arco della freccia, in unità del disegno: fuori dalle
    /// eliche (motore a 1, elica di 0,36).
    pub(super) const ARC_RADIUS: f32 = 1.5;
    /// Punti dell'arco per giro intero.
    const ARC_POINTS_PER_TURN: f32 = 96.0;
    /// Spessore dell'arco, lunghezza e apertura della punta.
    const ARC_WIDTH: f32 = 3.0;
    pub(super) const HEAD: f32 = 12.0;
    const HEAD_SPREAD: f32 = 0.45;
    /// Le direzioni della sfera dell'arco provate per l'inquadratura (gradi).
    const SPHERE_STEP_DEG: usize = 15;

    /// La freccia del movimento, nel mondo senza rotta (NED): un arco di
    /// raggio `ARC_RADIUS` intorno ad `axis` (versore, regola della mano
    /// destra) per `angle_deg`, che parte dalla direzione `from` (versore
    /// perpendicolare ad `axis`).
    #[derive(Debug, Clone, Copy, PartialEq)]
    pub struct GuideArrow {
        pub axis: Vec3,
        pub from: Vec3,
        pub angle_deg: f32,
    }

    /// I punti dell'arco nel mondo, dal primo all'ultimo.
    pub(super) fn arc_points(a: &GuideArrow) -> Vec<Vec3> {
        let side = cross(a.axis, a.from);
        let span = a.angle_deg.to_radians();
        let steps = ((a.angle_deg / 360.0 * ARC_POINTS_PER_TURN).ceil() as usize).max(2);
        (0..=steps)
            .map(|i| {
                let (s, c) = (span * i as f32 / steps as f32).sin_cos();
                std::array::from_fn(|k| ARC_RADIUS * (c * a.from[k] + s * side[k]))
            })
            .collect()
    }

    /// Le direzioni della sfera dell'arco, per l'inquadratura.
    fn arc_sphere() -> Vec<Vec3> {
        let step = SPHERE_STEP_DEG;
        let mut out = Vec::new();
        for el in (0..=180).step_by(step) {
            for az in (0..360).step_by(step) {
                let (se, ce) = (el as f32).to_radians().sin_cos();
                let (sa, ca) = (az as f32).to_radians().sin_cos();
                out.push([ARC_RADIUS * se * ca, ARC_RADIUS * se * sa, ARC_RADIUS * ce]);
            }
        }
        out
    }

    /// Il corpo a ogni assetto con i segni, la punta del muso e la sfera
    /// dell'arco.
    fn guide_terms() -> &'static FitTerms {
        static TERMS: OnceLock<FitTerms> = OnceLock::new();
        TERMS.get_or_init(|| {
            let sphere = arc_sphere();
            build_terms(180, false, &|att| {
                let mut extra = sphere.clone();
                extra.extend(figure::mark_points(att));
                extra.push(rotate(att, AXES[0].0));
                extra
            })
        })
    }

    /// I segni della posa nel figurino: quelli pieni delle miniature, senza il
    /// pavimento.
    pub(super) fn guide_marks(t: &Tokens) -> figure::Marks {
        figure::Marks {
            floor: None,
            ..figure::Marks::solid(t)
        }
    }

    /// L'inquadratura del figurino in `rect`: la stessa a ogni assetto, con il
    /// posto per la punta della freccia.
    pub(super) fn guide_camera(rect: Rect) -> Camera {
        let room = rect.size() - Vec2::splat(2.0 * (FIT_MARGIN + HEAD));
        let none: LabelSizes = [Vec2::ZERO; 3];
        let (scale, e) = fit(guide_terms(), &none, (room, Fit::Room), |s| {
            let e = fit_extent(guide_terms(), &none, s);
            e.width() <= room.x && e.height() <= room.y
        });
        Camera::standard(rect.center() - e.center().to_vec2(), scale)
    }

    /// Disegna il figurino in `rect` con rollio e beccheggio `att` (radianti)
    /// e, se c'è, la freccia del movimento nel colore d'accento.
    pub fn draw_guide_figure(
        painter: &Painter,
        rect: Rect,
        att: (f32, f32),
        arrow: Option<GuideArrow>,
        t: &Tokens,
    ) {
        let painter = painter.with_clip_rect(rect);
        let cam = guide_camera(rect);
        let style = DroneStyle {
            axes: false,
            ..DroneStyle::live(t)
        };
        let att = Att::from_roll_pitch(att.0, att.1);
        draw_body_with(&painter, att, &cam, style, Some(&guide_marks(t)));
        let pr = Projector::new(&cam);
        let from = pr.at(rotate(att, [0.0; 3])).0;
        let [(_, to, angle), ..] = axis_tips(&pr, att);
        axis_arrow(&painter, from, (to, angle), axis_ink(&style, 0));
        if let Some(a) = arrow {
            let points: Vec<Pos2> = arc_points(&a).into_iter().map(|p| pr.at(p).0).collect();
            if let [.., before, end] = points[..] {
                let dir = (end - before).angle();
                let wing = |da: f32| end - HEAD * Vec2::angled(dir + da);
                // L'arco si ferma alla base della punta, che finisce sull'arco.
                let base = end - HEAD * 0.8 * Vec2::angled(dir);
                let mut line = points;
                if let Some(last) = line.last_mut() {
                    *last = base;
                }
                painter.add(Shape::line(line, Stroke::new(ARC_WIDTH, t.acc)));
                fill_polygon(
                    &painter,
                    vec![end, wing(-HEAD_SPREAD), wing(HEAD_SPREAD)],
                    t.acc,
                );
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::pose_scene::*;
    use super::*;

    /// `Att::from_euler` è `Rz(rotta) · Ry(beccheggio) · Rx(rollio)` con i segni NED: a
    /// rotta 90° il muso va a est, col beccheggio positivo si alza (il suo `d` scende), col
    /// rollio positivo l'ala destra scende; e l'ordine conta (la rotta gira anche il
    /// beccheggio): a 90° di rotta con 30° di beccheggio il muso sta a est e in alto.
    #[test]
    fn from_euler_has_the_ned_signs_and_the_order() {
        let close = |a: Vec3, b: Vec3| a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-5);
        let quarter = std::f32::consts::FRAC_PI_2;
        let nose = [1.0, 0.0, 0.0];
        let right = [0.0, 1.0, 0.0];
        assert!(close(Att::from_euler(0.0, 0.0, 0.0).apply(nose), nose));
        assert!(close(
            Att::from_euler(0.0, 0.0, quarter).apply(nose),
            [0.0, 1.0, 0.0]
        ));
        let up = Att::from_euler(0.0, quarter / 3.0, 0.0).apply(nose);
        assert!(up[2] < -0.4, "muso in su: d negativo ({up:?})");
        let down = Att::from_euler(quarter / 3.0, 0.0, 0.0).apply(right);
        assert!(down[2] > 0.4, "ala destra in giù: d positivo ({down:?})");
        let both = Att::from_euler(0.0, quarter / 3.0, quarter).apply(nose);
        assert!(
            both[1] > 0.8 && both[0].abs() < 1e-5 && both[2] < -0.4,
            "{both:?}"
        );
    }

    /// Ogni numero decimale scritto nel codice di questo file (le prove escluse) che
    /// sia anche un numero del corpo di `gc_core::figure`, qualunque sia la sua
    /// forma (`1.30`, `1.3_f32`, `.707`), con la riga.
    fn body_numbers_written_here(source: &str) -> Vec<(usize, f32)> {
        use gc_core::figure::*;
        let mut body: Vec<f32> = MOTORS.iter().flatten().map(|v| v.abs()).collect();
        body.extend([PROP_RADIUS, PROP_Z, PLATE_HALF, PLATE_Z, BATTERY_Z].map(f32::abs));
        body.extend(BATTERY_HALF);
        body.extend(AXIS_TIPS.iter().flatten().map(|v| v.abs()));
        body.retain(|v| *v != 0.0);
        let production = source
            .find("\nmod tests {")
            .map_or(source, |end| &source[..end]);
        let mut found = Vec::new();
        for (index, line) in production.lines().enumerate() {
            let code = line.split("//").next().unwrap_or_default();
            // `-0.3` di questa costante è l'etichetta dell'asse, non la batteria.
            if code.contains("const LABEL_LEFT_BELOW") {
                continue;
            }
            let bytes = code.as_bytes();
            let mut at = 0;
            while at < bytes.len() {
                let is_digit = bytes[at].is_ascii_digit();
                let after_name = at > 0
                    && (bytes[at - 1].is_ascii_alphanumeric()
                        || matches!(bytes[at - 1], b'_' | b'.' | b')' | b']'));
                if !(is_digit || bytes[at] == b'.') || after_name {
                    at += 1;
                    continue;
                }
                let end = bytes[at..]
                    .iter()
                    .position(|c| !(c.is_ascii_digit() || matches!(c, b'.' | b'_')))
                    .map_or(bytes.len(), |n| at + n);
                let text: String = code[at..end].chars().filter(|c| *c != '_').collect();
                if let Ok(value) = text.parse::<f32>() {
                    if text.contains('.') && body.contains(&value) {
                        found.push((index + 1, value));
                    }
                }
                at = end.max(at + 1);
            }
        }
        found
    }

    #[test]
    fn the_figurine_numbers_have_one_home() {
        // Nessun numero del corpo resta qui: vengono tutti da `gc_core::figure`, che
        // legge anche la vista 3D. Il controllo non guarda i nomi: rifiuta ogni
        // numero scritto qui che sia uno dei valori di `figure`, quindi vale anche
        // per una costante nuova o per un numero scritto in un'altra forma.
        let source = include_str!("drone.rs");
        let copies = body_numbers_written_here(source);
        assert!(
            copies.is_empty(),
            "numeri del corpo scritti qui: {copies:?}"
        );
        assert!(source.contains("use gc_core::figure::"));
        // La prova vede davvero: scritti in altre forme, i numeri si trovano.
        let planted = "const BODY: f32 = 0.36;\nlet tip = [1.30, .0, 0.0_f32];\nlet m = 0.707_f32;";
        let found: Vec<usize> = body_numbers_written_here(planted)
            .iter()
            .map(|f| f.0)
            .collect();
        assert_eq!(found, [1, 2, 3]);
    }

    #[test]
    fn crossed_centre_range_is_a_point_not_a_panic() {
        // I valori visti far panico a una finestra e una scala della prova lenta.
        let range = (321.670_14_f32, 321.670_04_f32);
        assert_eq!(centre_within(0.0, range), range.0);
        assert_eq!(centre_within(500.0, range), range.0);
        assert_eq!(centre_within(321.670_1, range), range.0);
        // Un intervallo ordinato resta com'era.
        assert_eq!(centre_within(5.0, (1.0, 3.0)), 3.0);
        assert_eq!(centre_within(2.0, (1.0, 3.0)), 2.0);
        assert_eq!(centre_within(-5.0, (1.0, 3.0)), 1.0);
    }

    fn camera() -> Camera {
        Camera {
            az: 225f32.to_radians(),
            el: 24f32.to_radians(),
            center: Pos2::ZERO,
            scale: 100.0,
        }
    }

    #[test]
    fn projection_matches_mockup() {
        let cam = camera();
        let origin = project([0.0, 0.0, 0.0], &cam);
        assert!(origin.x.abs() < 1e-4 && origin.y.abs() < 1e-4, "{origin:?}");
        // Avanti (X): a sinistra del centro e sopra (sullo schermo y cresce verso il basso).
        let forward = project([1.0, 0.0, 0.0], &cam);
        assert!(forward.x < -50.0 && forward.y < -20.0, "{forward:?}");
        // Giù (Z): sotto il centro.
        let down = project([0.0, 0.0, 1.0], &cam);
        assert!(down.y > 50.0 && down.x.abs() < 1e-3, "{down:?}");
    }

    /// L'inquadratura si cerca una volta per grandezza dello spazio: a ogni giro (a
    /// ogni movimento del mouse) torna la stessa misura, e la ricerca passa decine di
    /// migliaia di punti per ognuno dei suoi 30 passi. Spostato lo spazio, il drone si
    /// sposta con lui alla stessa scala; la scena delle pose e le miniature lo stesso.
    #[test]
    fn the_camera_fit_is_searched_once_per_size() {
        let sizes = [Vec2::new(11.0, 13.0); 3];
        let area = Rect::from_min_size(Pos2::new(10.0, 20.0), Vec2::new(321.0, 243.0));
        let shift = Vec2::new(40.0, 7.0);
        let searches = || SEARCHES.with(std::cell::Cell::get);
        let start = searches();
        let a = fit_camera(area, &sizes);
        let b = fit_camera(area.translate(shift), &sizes);
        assert_eq!(searches() - start, 1, "una ricerca sola");
        assert_eq!(a.scale, b.scale);
        assert!(
            (b.center - (a.center + shift)).length() < 1e-3,
            "{a:?} {b:?}"
        );
        // La stessa scala di una ricerca fatta da capo.
        let room = area.size() - Vec2::splat(2.0 * FIT_MARGIN);
        let fresh = largest_scale(|s| {
            let e = fit_extent(fit_terms(), &sizes, s);
            e.width() <= room.x && e.height() <= room.y
        });
        assert_eq!(a.scale, fresh);
        let start = searches();
        let (t1, t2) = (
            thumbnail_camera(area),
            thumbnail_camera(area.translate(shift)),
        );
        let (s1, s2) = (
            stage_camera(area, &sizes, Support::Floor),
            stage_camera(area.translate(shift), &sizes, Support::Floor),
        );
        assert_eq!(
            searches() - start,
            2,
            "una per le miniature, una per la scena"
        );
        assert!(
            (t2.center - (t1.center + shift)).length() < 1e-3,
            "{t1:?} {t2:?}"
        );
        assert!(
            (s2.center - (s1.center + shift)).length() < 1e-3,
            "{s1:?} {s2:?}"
        );
    }

    #[test]
    fn standard_camera_is_the_mockup_one() {
        let cam = Camera::standard(Pos2::ZERO, 100.0);
        let (a, b) = (
            project([1.0, 0.5, -0.3], &cam),
            project([1.0, 0.5, -0.3], &camera()),
        );
        assert!((a - b).length() < 1e-3, "{a:?} {b:?}");
    }

    #[test]
    fn perspective_enlarges_what_is_near() {
        let cam = camera();
        let pr = Projector::new(&cam);
        let beside = |depth: f32| {
            let p = [0, 1, 2].map(|i| pr.right[i] + depth * pr.v[i]);
            project(p, &cam).x
        };
        // Fattore 5 / (5 − profondità): 125 px da vicino, 83,3 px da lontano.
        assert!((beside(1.0) - 125.0).abs() < 1e-2, "{}", beside(1.0));
        assert!(
            (beside(-1.0) - 500.0 / 6.0).abs() < 1e-2,
            "{}",
            beside(-1.0)
        );
    }

    #[test]
    fn roll_right_wing_down_and_pitch_nose_up() {
        let roll = rotate(
            Att::from_roll_pitch(90f32.to_radians(), 0.0),
            [0.0, 1.0, 0.0],
        );
        assert!(roll[2] > 0.999 && roll[1].abs() < 1e-5, "{roll:?}");
        let pitch = rotate(
            Att::from_roll_pitch(0.0, 90f32.to_radians()),
            [1.0, 0.0, 0.0],
        );
        assert!(pitch[2] < -0.999 && pitch[0].abs() < 1e-5, "{pitch:?}");
    }

    /// Le sei gravità attese delle pose nel corpo, in g.
    const GRAVITIES: [[f64; 3]; 6] = [
        [0.0, 0.0, 1.0],
        [0.0, -1.0, 0.0],
        [0.0, 1.0, 0.0],
        [1.0, 0.0, 0.0],
        [-1.0, 0.0, 0.0],
        [0.0, 0.0, -1.0],
    ];

    /// Due direzioni unitarie perpendicolari a `b` (un asse del corpo) e fra loro.
    fn perpendiculars(b: [f64; 3]) -> [[f64; 3]; 2] {
        let i = (0..3).find(|i| b[*i] != 0.0).unwrap_or(0);
        let mut p = [[0.0; 3]; 2];
        p[0][(i + 1) % 3] = 1.0;
        p[1][(i + 2) % 3] = 1.0;
        p
    }

    /// `b` inclinato di `deg` gradi verso `p`.
    fn toward(b: [f64; 3], p: [f64; 3], deg: f64) -> [f64; 3] {
        let (s, c) = deg.to_radians().sin_cos();
        [0, 1, 2].map(|k| b[k] * c + p[k] * s)
    }

    /// L'angolo fra due rotazioni, in gradi.
    fn apart_deg(a: &M64, b: &M64) -> f64 {
        let trace: f64 = (0..3)
            .map(|c| (0..3).map(|r| a[r][c] * b[r][c]).sum::<f64>())
            .sum();
        ((trace - 1.0) / 2.0).clamp(-1.0, 1.0).acos().to_degrees()
    }

    #[test]
    fn the_rotation_is_exact_and_orthonormal_up_to_the_opposite() {
        let angles = [
            0.0, 1.0, 30.0, 90.0, 150.0, 169.9, 170.0, 175.0, 176.9, 177.0, 177.1, 179.0, 179.9,
            179.99, 180.0,
        ];
        for b in GRAVITIES {
            for p in perpendiculars(b) {
                for deg in angles {
                    let a = toward(b, p, deg);
                    let m = between64(a, b).expect("rotazione");
                    let what = format!("{b:?} {p:?} {deg}°");
                    assert!(m.iter().flatten().all(|x| x.is_finite()), "{what}: {m:?}");
                    // Ortonormale, senza taglio, e una rotazione vera (det 1).
                    let id = mul64(&transpose64(&m), &m);
                    for r in 0..3 {
                        for c in 0..3 {
                            let e = if r == c { 1.0 } else { 0.0 };
                            assert!((id[r][c] - e).abs() < 1e-6, "{what}: {id:?}");
                        }
                    }
                    let det = dot64(m[0], cross64(m[1], m[2]));
                    assert!((det - 1.0).abs() < 1e-6, "{what}: det {det}");
                    // La gravità misurata finisce esattamente su quella attesa.
                    let moved = apply64(&m, a);
                    for k in 0..3 {
                        assert!((moved[k] - b[k]).abs() < 1e-9, "{what}: {moved:?}");
                    }
                    // Lontano dagli opposti è la più breve: ruota di quell'angolo.
                    if deg <= BLEND_FROM_DEG {
                        assert!((apart_deg(&IDENTITY, &m) - deg).abs() < 1e-6, "{what}");
                    }
                }
            }
        }
        assert_eq!(Att::between([0.0; 3], [1.0, 0.0, 0.0]), None);
        assert_eq!(Att::between([1.0, 0.0, 0.0], [f64::NAN, 0.0, 0.0]), None);
    }

    /// Avvicinamenti radiali agli opposti, lungo gli assi del corpo perpendicolari
    /// alla gravità attesa, da 160° a 180° a passi di 0,01°: nessun salto, né
    /// all'ingresso della fascia né al passaggio all'asse fisso. Il taglio che
    /// resta nella fascia lo prova `the_cut_inside_the_band_is_off_the_nominal_path`.
    #[test]
    fn radial_approaches_have_no_jump() {
        for b in GRAVITIES {
            for p in perpendiculars(b) {
                let mut last: Option<M64> = None;
                for step in 0..=2000 {
                    let deg = 160.0 + f64::from(step) * 0.01;
                    let m = between64(toward(b, p, deg), b).expect("rotazione");
                    if let Some(prev) = last {
                        let d = apart_deg(&prev, &m);
                        assert!(d < 0.5, "{b:?} {p:?} {deg}°: salto di {d}°");
                    }
                    last = Some(m);
                }
            }
        }
    }

    /// La direzione in cui la gravità misurata lascia gli opposti di `b`: `phi` è
    /// l'angolo da `antipode_axis(b)` intorno a `b`.
    fn leaving(b: [f64; 3], phi: f64) -> [f64; 3] {
        let u = antipode_axis(b);
        let w = cross64(b, u);
        let (s, c) = phi.to_radians().sin_cos();
        [0, 1, 2].map(|k| u[k] * c + w[k] * s)
    }

    /// Il taglio accettato. Dentro la fascia, girando intorno agli opposti a
    /// distanza fissa, il risultato resta finito, ortonormale e porta sempre la
    /// gravità misurata su quella attesa; il disegno può girare di colpo solo dove
    /// la gravità lascia gli opposti vicino all'asse fisso (qui: entro 30°), dove la
    /// gravità non dice niente di più. Sul percorso normale (intorno all'asse
    /// fisso, la gravità che lascia gli opposti perpendicolare a lui) la rotazione è
    /// esattamente la più breve, in tutte e sei le pose e a ogni angolo della fascia:
    /// lì il taglio non arriva.
    #[test]
    fn the_cut_inside_the_band_is_off_the_nominal_path() {
        let steps = 1440;
        for b in GRAVITIES {
            for deg in [170.5, 172.0, 173.5, 175.0, 176.5, 177.0, 178.0, 179.5] {
                let mut last: Option<(f64, M64)> = None;
                for step in 0..=steps {
                    let phi = 360.0 * f64::from(step) / f64::from(steps);
                    let a = toward(b, leaving(b, phi), deg);
                    let m = between64(a, b).expect("rotazione");
                    let what = format!("{b:?} {deg}° phi {phi}°");
                    assert!(m.iter().flatten().all(|x| x.is_finite()), "{what}");
                    let id = mul64(&transpose64(&m), &m);
                    for r in 0..3 {
                        for c in 0..3 {
                            let e = if r == c { 1.0 } else { 0.0 };
                            assert!((id[r][c] - e).abs() < 1e-6, "{what}: {id:?}");
                        }
                    }
                    let moved = apply64(&m, a);
                    assert!((0..3).all(|k| (moved[k] - b[k]).abs() < 1e-9), "{what}");
                    // Lontano dall'asse fisso il disegno segue la gravità senza
                    // scatti: a ogni quarto di grado di giro, meno di 3°.
                    let near_axis = |p: f64| {
                        let d = p.rem_euclid(180.0);
                        d.min(180.0 - d) <= 30.0
                    };
                    if let Some((prev_phi, prev)) = last {
                        if !near_axis(phi) && !near_axis(prev_phi) {
                            let d = apart_deg(&prev, &m);
                            assert!(d < 3.0, "{what}: salto di {d}°");
                        }
                    }
                    last = Some((phi, m));
                }
                // Il percorso normale: la più breve, senza giri intorno a `b`.
                for phi in [90.0, 270.0] {
                    let a = toward(b, leaving(b, phi), deg);
                    let m = between64(a, b).expect("rotazione");
                    let d = apart_deg(&m, &shortest64(unit64(a).expect("a"), b));
                    // L'arcocoseno vicino a 1 amplifica gli arrotondamenti: 1e-4°.
                    assert!(d < 1e-4, "{b:?} {deg}° phi {phi}°: {d}° dalla più breve");
                }
            }
        }
    }

    /// Vicino agli opposti la rotta del disegno non segue il rumore: spostare la
    /// gravità misurata di 0,05° di lato non gira il drone.
    #[test]
    fn the_heading_does_not_follow_noise_at_the_opposite() {
        for b in GRAVITIES {
            let [p, q] = perpendiculars(b);
            for deg in [179.9, 179.99] {
                let base = between64(toward(b, p, deg), b).expect("rotazione");
                for side in [-0.05, 0.05] {
                    let a = toward(toward(b, p, deg), q, side);
                    let m = between64(a, b).expect("rotazione");
                    let d = apart_deg(&base, &m);
                    assert!(d < 0.2, "{b:?} {deg}° {side}: {d}°");
                }
            }
        }
    }
    /// Le etichette misurate con i caratteri veri dell'app, dopo averli caricati.
    fn measured_sizes() -> LabelSizes {
        let ctx = eframe::egui::Context::default();
        crate::theme::install_fonts(&ctx);
        let mut sizes = None;
        // Il primo passo applica i caratteri, il secondo misura.
        for _ in 0..2 {
            let mut output = ctx.run_ui(Default::default(), |ui| {
                sizes = Some(label_sizes(ui.painter()));
            });
            // Nessuno disegna: le texture dei caratteri si scartano.
            output.textures_delta.clear();
        }
        sizes.expect("misura")
    }

    #[test]
    fn labels_are_measured_from_the_font() {
        let [x, y, z] = measured_sizes();
        // "X avanti" è molto più larga di una lettera sola, e tutte hanno un'altezza.
        assert!(
            x.x > 3.0 * y.x && y.y > 8.0 && z.y > 8.0,
            "{x:?} {y:?} {z:?}"
        );
    }

    /// Le etichette degli assi e il disegno restano dentro l'area, a qualunque
    /// assetto fino a ±90° di rollio e beccheggio, nelle aree della Panoramica
    /// (colonna a destra, finestra stretta) e in una piccola; con le misure vere e
    /// con etichette molto più grandi.
    #[test]
    fn labels_and_drone_stay_inside_the_box() {
        let measured = measured_sizes();
        let larger = measured.map(|s| s + Vec2::new(30.0, 10.0));
        let areas = [
            (420.0, 244.0),
            (700.0, 244.0),
            (1000.0, 290.0),
            (200.0, 150.0),
        ];
        let angles = [-90.0_f32, -60.0, -45.0, -10.0, 0.0, 10.0, 40.0, 70.0, 90.0];
        for sizes in [measured, larger] {
            for (w, h) in areas {
                let area = Rect::from_min_size(Pos2::new(30.0, 50.0), Vec2::new(w, h));
                let cam = fit_camera(area, &sizes);
                let pr = Projector::new(&cam);
                for roll in angles {
                    for pitch in angles {
                        let att = Att::from_roll_pitch(roll.to_radians(), pitch.to_radians());
                        for p in extent_points(&pr, att, &sizes) {
                            assert!(
                                area.expand(0.5).contains(p),
                                "{w}x{h} roll {roll} pitch {pitch}: {p:?} fuori da {area:?}"
                            );
                        }
                        for axis in 0..AXES.len() {
                            let label = axis_layout(&pr, att, axis, &sizes).3;
                            assert!(
                                area.expand(0.5).contains_rect(label),
                                "{w}x{h} roll {roll} pitch {pitch}: etichetta {axis} {label:?}"
                            );
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn the_propeller_outline_does_not_repeat_its_first_point() {
        // Tanti punti quanti passi: il primo non torna in fondo.
        let outline = prop_outline([0.0, 0.0]);
        assert_eq!(outline.len(), PROP_STEPS);
        assert!(outline.windows(2).all(|w| w[0] != w[1]));
    }

    /// Gli assetti di taglio: il disco delle eliche (il piano X-Y del corpo) visto
    /// esattamente di taglio dalla telecamera, e inclinato di poco intorno a quella
    /// posizione. Con rollio e beccheggio (il disegno dal vivo non ha la rotta)
    /// l'asse Z del corpo è [sin b · cos r, −sin r, cos b · cos r]: è
    /// perpendicolare alla vista quando tan r = (sin b · v₀ + cos b · v₂) / v₁, due
    /// rolli per ogni beccheggio. 24 beccheggi, 2 rolli, 6 inclinazioni: 288.
    fn live_edge_on_attitudes() -> Vec<(f32, f32)> {
        let pr = Projector::new(&Camera::standard(Pos2::ZERO, 1.0));
        let v = pr.v;
        let mut out = Vec::new();
        for i in 0..24 {
            let pitch = (-90.0 + i as f32 * 7.5).to_radians();
            let (sp, cp) = pitch.sin_cos();
            let roll = (sp * v[0] + cp * v[2]).atan2(v[1]);
            for base in [roll, roll + std::f32::consts::PI] {
                for tilt in [0.0_f32, 0.2, -0.2, 0.5, 1.0, -1.0] {
                    out.push((base + tilt.to_radians(), pitch));
                }
            }
        }
        out
    }

    #[test]
    fn live_edge_on_attitudes_are_edge_on() {
        let pr = Projector::new(&Camera::standard(Pos2::ZERO, 1.0));
        let all = live_edge_on_attitudes();
        assert_eq!(all.len(), 288);
        for (roll, pitch) in all.into_iter().step_by(6) {
            let z = rotate(Att::from_roll_pitch(roll, pitch), [0.0, 0.0, 1.0]);
            assert!(dot(z, pr.v).abs() < 1e-5, "{roll} {pitch}");
        }
    }

    /// Quello che egui dipinge del drone dal vivo (le maglie dopo la tassellazione,
    /// con gli spigoli e i riempimenti) non esce dall'area per più dello spessore
    /// del tratto più largo, a ogni assetto: le eliche di taglio, una griglia di
    /// rollio e beccheggio a passi di 10°, pieno e tratteggiato. Una punta come
    /// quella vista sulla Panoramica uscirebbe di decine di pixel.
    #[test]
    fn the_painted_live_drone_stays_in_its_box() {
        use eframe::egui::epaint::Primitive;
        let t = crate::theme::tokens(crate::theme::ThemeKind::Dark);
        let ctx = eframe::egui::Context::default();
        crate::theme::install_fonts(&ctx);
        let area = Rect::from_min_size(Pos2::new(30.0, 50.0), Vec2::new(420.0, 244.0));
        let bound = area.expand(EXPECTED_WIDTH);
        let cam = fit_camera(area, &measured_sizes());
        let mut angles = live_edge_on_attitudes();
        for r in (-180..180).step_by(10) {
            for p in (-90..=90).step_by(10) {
                angles.push(((r as f32).to_radians(), (p as f32).to_radians()));
            }
        }
        let mut attitudes: Vec<Att> = angles
            .into_iter()
            .map(|(r, p)| Att::from_roll_pitch(r, p))
            .collect();
        // Con la rotta della bussola: il drone dal vivo della Panoramica gira.
        let deg = |d: i32| (d as f32).to_radians();
        for y in (-180..180).step_by(15) {
            for r in (-90..=90).step_by(45) {
                for p in (-90..=90).step_by(45) {
                    attitudes.push(Att::from_euler(deg(r), deg(p), deg(y)));
                }
            }
        }
        let mut frames = 0;
        for dashed in [false, true] {
            for (n, att) in attitudes.iter().enumerate() {
                let rounds = if frames == 0 { 2 } else { 1 };
                for _ in 0..rounds {
                    let mut output = ctx.run_ui(Default::default(), |ui| {
                        let style = DroneStyle {
                            dashed,
                            ..DroneStyle::live(&t)
                        };
                        draw_drone(ui.painter(), *att, &cam, style);
                    });
                    output.textures_delta.clear();
                    let ppp = output.pixels_per_point;
                    // Forma per forma, per dire quale esce. La griglia di terra va
                    // apposta oltre l'area, che la pagina ritaglia (`with_clip_rect`):
                    // non conta.
                    let grid = DroneStyle::live(&t).grid;
                    for shape in output.shapes {
                        if matches!(&shape.shape, Shape::LineSegment { stroke, .. } if stroke.color == grid)
                        {
                            continue;
                        }
                        let kind = format!("{:?}", shape.shape);
                        for prim in ctx.tessellate(vec![shape], ppp) {
                            if let Primitive::Mesh(mesh) = prim.primitive {
                                for v in &mesh.vertices {
                                    assert!(
                                        v.pos.x.is_finite()
                                            && v.pos.y.is_finite()
                                            && bound.contains(v.pos),
                                        "assetto {n} {att:?}, tratteggio {dashed}: vertice \
                                         {:?} fuori da {area:?} in {kind:.600}",
                                        v.pos
                                    );
                                }
                            }
                        }
                    }
                }
                frames += 1;
            }
        }
    }
    #[test]
    fn fit_uses_the_room_it_has() {
        let sizes = measured_sizes();
        let small = Rect::from_min_size(Pos2::ZERO, Vec2::new(300.0, 200.0));
        let large = Rect::from_min_size(Pos2::ZERO, Vec2::new(600.0, 400.0));
        let (small, large) = (fit_camera(small, &sizes), fit_camera(large, &sizes));
        assert!(large.scale > small.scale * 1.5, "{small:?} {large:?}");
    }

    /// I sei assetti delle pose: in piano, lato sinistro giù, lato destro giù, muso
    /// giù, muso su, capovolto.
    fn pose_attitudes() -> [(f32, f32); 6] {
        [
            (0.0, 0.0),
            (-90.0, 0.0),
            (90.0, 0.0),
            (0.0, -90.0),
            (0.0, 90.0),
            (180.0, 0.0),
        ]
        .map(|(r, p): (f32, f32)| (r.to_radians(), p.to_radians()))
    }

    fn measure_texts(texts: &[&str]) -> Vec<Vec2> {
        let ctx = eframe::egui::Context::default();
        crate::theme::install_fonts(&ctx);
        let mut sizes = Vec::new();
        for _ in 0..2 {
            let mut output = ctx.run_ui(Default::default(), |ui| {
                sizes = texts.iter().map(|t| text_size(ui.painter(), t)).collect();
            });
            output.textures_delta.clear();
        }
        sizes
    }
    /// Le aree della scena nella pagina: colonna principale da 480 e 636 px e colonna
    /// unica da 724 px (meno i margini del pannello), con l'altezza piena e quella
    /// limitata dalla finestra minima.
    const PAGE_AREAS: [(f32, f32); 6] = [
        (448.0, 198.0),
        (692.0, 198.0),
        (448.0, 220.0),
        (604.0, 360.0),
        (692.0, 250.0),
        (692.0, 400.0),
    ];

    /// Il supporto della pagina per la posa `i` (0-5).
    fn page_support(i: usize) -> Support {
        match i {
            1 | 2 => Support::Box,
            3 | 4 => Support::Wall,
            _ => Support::Floor,
        }
    }

    /// La scena della pagina: l'obiettivo, il drone dal vivo e le tre frecce
    /// (gravità attesa, IMU 1 piena, IMU 2 tratteggiata) nel riferimento del corpo
    /// dal vivo, con un po' di rumore sulle IMU.
    fn scene_at(target: Att, live: Att, support: Support) -> PoseScene {
        let t = crate::theme::tokens(crate::theme::ThemeKind::Dark);
        // Il giù del mondo nel corpo: la riga 2 della matrice.
        let down_in = |a: Att| [a.0[2][0], a.0[2][1], a.0[2][2]];
        // Come nella pagina: la gravità attesa nel corpo dell'obiettivo, quella
        // misurata nel corpo dal vivo.
        let expected = down_in(target);
        let measured = down_in(live);
        let noisy = |d: [f32; 3], e: f32| [d[0] + e, d[1] - e, d[2] + 0.5 * e];
        PoseScene {
            target: Some(target),
            live: Some(live),
            support,
            vectors: vec![
                SceneVector {
                    body: expected,
                    color: t.tgt,
                    dashed: false,
                    label: "gravità attesa",
                    width: EXPECTED_WIDTH,
                },
                SceneVector {
                    body: noisy(measured, 0.02),
                    color: t.tx,
                    dashed: false,
                    label: "IMU 1",
                    width: VECTOR_WIDTH,
                },
                SceneVector {
                    body: noisy(measured, -0.03),
                    color: t.tx,
                    dashed: true,
                    label: "IMU 2",
                    width: VECTOR_WIDTH,
                },
            ],
            hold: Some(HoldRing {
                fraction: 0.6,
                ready: false,
            }),
        }
    }

    /// L'obiettivo inclinato di `deg` gradi intorno all'asse del corpo `axis`.
    fn tilted(target: Att, axis: [f32; 3], deg: f32) -> Att {
        let (s, c) = deg.to_radians().sin_cos();
        let k = normalized(axis);
        let skew = [[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]];
        let q = Att(std::array::from_fn(|r| {
            std::array::from_fn(|col| {
                let id = if r == col { 1.0 } else { 0.0 };
                let sq: f32 = (0..3).map(|m| skew[r][m] * skew[m][col]).sum();
                id + s * skew[r][col] + (1.0 - c) * sq
            })
        }));
        target.compose(&q)
    }

    /// Gli assetti dal vivo provati per la posa `i`: la posa stessa, inclinata di 8°,
    /// 20° e 35° intorno a tre assi del corpo, e il drone ancora in ciascuna delle
    /// altre cinque pose (a 90° o 180° dall'obiettivo: l'inizio di ogni posa), con
    /// l'orientamento che la pagina gli dà (obiettivo composto con la rotazione
    /// dalla gravità misurata a quella attesa).
    fn tilts(i: usize, target: Att) -> Vec<Att> {
        let mut out = vec![target];
        for axis in [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.6, -0.8, 0.0]] {
            for deg in [8.0, -20.0, 35.0] {
                out.push(tilted(target, axis, deg));
            }
        }
        for (k, measured) in GRAVITIES.iter().enumerate() {
            if k != i {
                if let Some(q) = Att::between(*measured, GRAVITIES[i]) {
                    out.push(target.compose(&q));
                }
            }
        }
        out
    }

    /// Nessuna etichetta della scena tocca un tratto disegnato (supporto, obiettivo,
    /// drone dal vivo, frecce, anello, linee guida delle altre) o un'altra etichetta,
    /// e tutte stanno nell'area: sei pose, ognuna inclinata in più modi, nelle aree
    /// della pagina.
    #[test]
    fn scene_labels_touch_no_line() {
        let axis_sizes = measured_sizes();
        let vector_sizes = measure_texts(&["gravità attesa", "IMU 1", "IMU 2"]);
        for (w, h) in PAGE_AREAS {
            let area = Rect::from_min_size(Pos2::new(30.0, 50.0), Vec2::new(w, h));
            for (i, (roll, pitch)) in pose_attitudes().into_iter().enumerate() {
                let target = Att::from_roll_pitch(roll, pitch);
                for (n, live) in tilts(i, target).into_iter().enumerate() {
                    let what = format!("{w}x{h} posa {i} inclinazione {n}");
                    let scene = scene_at(target, live, page_support(i));
                    let layout = scene_layout(area, &axis_sizes, &vector_sizes, &scene);
                    let placed: Vec<&Placed> = layout
                        .axes
                        .iter()
                        .flatten()
                        .chain(layout.vectors.iter())
                        .collect();
                    assert_eq!(placed.len(), 6, "{what}");
                    let drawn = drawn_segments(&layout.cam, &scene);
                    let fills = drawn_fills(&layout.cam, &scene);
                    for (a, p) in placed.iter().enumerate() {
                        assert!(area.contains_rect(p.label), "{what}: etichetta {a} fuori");
                        assert!(p.clean, "{what}: etichetta {a} senza un posto libero");
                        let probe = p.label.expand(1.0);
                        if let Some(s) = drawn.iter().find(|s| seg_hits(probe, **s)) {
                            panic!("{what}: etichetta {a} {:?} sul tratto {s:?}", p.label);
                        }
                        assert!(
                            !fills.iter().any(|f| inside(f, p.label.center())),
                            "{what}: etichetta {a} dentro un'elica o la piastra"
                        );
                        for (b, q) in placed.iter().enumerate() {
                            if a == b {
                                continue;
                            }
                            assert!(!p.label.intersects(q.label), "{what}: etichette {a} e {b}");
                            if let Some(path) = &q.leader {
                                for s in path.windows(2) {
                                    assert!(
                                        !seg_hits(p.label, (s[0], s[1])),
                                        "{what}: la linea guida {b} attraversa l'etichetta {a}"
                                    );
                                }
                            }
                        }
                        // Lontana dalla punta: la linea guida, dalla punta all'etichetta.
                        let d = {
                            let r = p.label;
                            let dx = (r.min.x - p.to.x).max(0.0).max(p.to.x - r.max.x);
                            let dy = (r.min.y - p.to.y).max(0.0).max(p.to.y - r.max.y);
                            dx.hypot(dy)
                        };
                        match &p.leader {
                            None => assert!(d <= LEADER_FROM, "{what}: {a} a {d} px senza guida"),
                            Some(path) => {
                                assert_eq!(path.first(), Some(&p.to));
                                // Arriva a `LABEL_PAD` dall'etichetta, senza toccarla.
                                let end = *path.last().unwrap();
                                let gap = {
                                    let r = p.label;
                                    let dx = (r.min.x - end.x).max(0.0).max(end.x - r.max.x);
                                    let dy = (r.min.y - end.y).max(0.0).max(end.y - r.max.y);
                                    dx.hypot(dy)
                                };
                                assert!(
                                    (gap - LABEL_PAD).abs() < 0.01,
                                    "{what}: la guida {a} finisce a {gap} px dall'etichetta"
                                );
                            }
                        }
                    }
                    // Supporto e anello stanno nell'area: il ritaglio non li taglia.
                    let pr = Projector::new(&layout.cam);
                    for (points, _) in support_shapes(live, page_support(i)) {
                        for p in points {
                            assert!(area.contains(pr.at(p).0), "{what}: supporto fuori");
                        }
                    }
                    assert!(area.contains_rect(layout.ring), "{what}: anello fuori");
                }
            }
        }
    }

    /// I punti dei tratti dei due droni (dal vivo e obiettivo) stanno dentro l'area,
    /// finiti, a ogni assetto provato. Quello che egui dipinge davvero, spigoli
    /// compresi, lo prova `the_painted_mesh_stays_in_the_stage`.
    #[test]
    fn both_drones_stay_inside_the_stage() {
        let axis_sizes = measured_sizes();
        let vector_sizes = measure_texts(&["gravità attesa", "IMU 1", "IMU 2"]);
        for (w, h) in PAGE_AREAS {
            let area = Rect::from_min_size(Pos2::new(30.0, 50.0), Vec2::new(w, h));
            for (i, (roll, pitch)) in pose_attitudes().into_iter().enumerate() {
                let target = Att::from_roll_pitch(roll, pitch);
                for (n, live) in tilts(i, target).into_iter().enumerate() {
                    let scene = scene_at(target, live, page_support(i));
                    let layout = scene_layout(area, &axis_sizes, &vector_sizes, &scene);
                    let pr = Projector::new(&layout.cam);
                    for att in [target, live] {
                        for line in body_lines(&pr, att) {
                            for p in line {
                                assert!(
                                    p.x.is_finite() && p.y.is_finite() && area.contains(p),
                                    "{w}x{h} posa {i} assetto {n}: {p:?} fuori da {area:?}"
                                );
                            }
                        }
                    }
                }
            }
        }
    }
    /// Nessuna forma chiusa dipinta dalla scena ha un lato di chiusura quasi nullo:
    /// lo spigolo su quel lato metterebbe una punta attraverso il disegno (visto a
    /// schermo con il drone a 180° dall'obiettivo).
    #[test]
    fn closed_shapes_have_no_degenerate_edge() {
        use eframe::egui::epaint::Shape as S;
        let t = crate::theme::tokens(crate::theme::ThemeKind::Dark);
        let ctx = eframe::egui::Context::default();
        crate::theme::install_fonts(&ctx);
        for (i, (roll, pitch)) in pose_attitudes().into_iter().enumerate() {
            let target = Att::from_roll_pitch(roll, pitch);
            for (n, live) in tilts(i, target).into_iter().enumerate() {
                let scene = scene_at(target, live, page_support(i));
                let area = Rect::from_min_size(Pos2::new(30.0, 50.0), Vec2::new(692.0, 250.0));
                let mut shapes = Vec::new();
                for _ in 0..2 {
                    let mut output = ctx.run_ui(Default::default(), |ui| {
                        draw_pose_scene(ui.painter(), area, &scene, &t);
                    });
                    output.textures_delta.clear();
                    shapes = output.shapes;
                }
                fn walk(s: &S, out: &mut Vec<Vec<Pos2>>) {
                    match s {
                        S::Vec(v) => v.iter().for_each(|s| walk(s, out)),
                        S::Path(p) if p.closed => out.push(p.points.clone()),
                        _ => {}
                    }
                }
                let mut closed = Vec::new();
                for s in &shapes {
                    walk(&s.shape, &mut closed);
                }
                assert!(
                    !closed.is_empty(),
                    "posa {i} assetto {n}: nessuna forma chiusa"
                );
                for points in closed {
                    let k = points.len();
                    for j in 0..k {
                        let d = (points[j] - points[(j + 1) % k]).length();
                        assert!(d > 0.01, "posa {i} assetto {n}: lato di {d} px");
                    }
                }
            }
        }
    }
    /// Gli assetti di taglio: il disco delle eliche (il piano X-Y del corpo) visto
    /// esattamente di taglio dalla telecamera, e inclinato di poco intorno a
    /// quella posizione, con la rotta del corpo in quattro direzioni.
    fn edge_on_attitudes() -> Vec<Att> {
        let pr = Projector::new(&Camera::standard(Pos2::ZERO, 1.0));
        let v = pr.v;
        let mut out = Vec::new();
        for i in 0..24 {
            // L'asse Z del corpo perpendicolare alla vista.
            let a = (i as f32 * 15.0).to_radians();
            let z0 = normalized([
                pr.right[0] * a.cos() + pr.up[0] * a.sin(),
                pr.right[1] * a.cos() + pr.up[1] * a.sin(),
                pr.right[2] * a.cos() + pr.up[2] * a.sin(),
            ]);
            for tilt in [0.0_f32, 0.2, 1.0] {
                let (s, c) = tilt.to_radians().sin_cos();
                let z = normalized([0, 1, 2].map(|k| z0[k] * c + v[k] * s));
                for j in 0..4 {
                    let b = (j as f32 * 45.0).to_radians();
                    // Una X perpendicolare a Z, girata di `b` intorno a Z.
                    let p = normalized(cross(z, v));
                    let q = cross(z, p);
                    let x = [0, 1, 2].map(|k| p[k] * b.cos() + q[k] * b.sin());
                    let y = cross(z, x);
                    // Le colonne della matrice sono gli assi del corpo nel mondo.
                    out.push(Att(std::array::from_fn(|r| [x[r], y[r], z[r]])));
                }
            }
        }
        out
    }

    /// Quello che egui dipinge della scena (le maglie dopo la tassellazione, con
    /// gli spigoli e i riempimenti) non esce dall'area per più dello spessore del
    /// tratto più largo, né dall'ingombro della sua forma per più di 3 px, a ogni
    /// assetto: le eliche di taglio, una griglia di rollio
    /// e beccheggio a passi di 10° e le inclinazioni della pagina. Una punta come
    /// quella vista a 180° dall'obiettivo uscirebbe di decine di pixel.
    #[test]
    fn the_painted_mesh_stays_in_the_stage() {
        use eframe::egui::epaint::Primitive;
        let t = crate::theme::tokens(crate::theme::ThemeKind::Dark);
        let ctx = eframe::egui::Context::default();
        crate::theme::install_fonts(&ctx);
        let area = Rect::from_min_size(Pos2::new(30.0, 50.0), Vec2::new(692.0, 250.0));
        let bound = area.expand(EXPECTED_WIDTH);
        // Oltre l'ingombro di una forma: il bordo sfumato (1 px), il taglio degli
        // spigoli aguzzi delle spezzate aperte (fino a 0,4 volte il mezzo tratto
        // più largo) e lo spostamento del bordo di un riempimento.
        const SPIKE_ROOM: f32 = 3.0;
        let mut grid = Vec::new();
        for r in (-180..180).step_by(10) {
            for p in (-90..=90).step_by(10) {
                grid.push(Att::from_roll_pitch(
                    (r as f32).to_radians(),
                    (p as f32).to_radians(),
                ));
            }
        }
        let edge = edge_on_attitudes();
        let mut frames = 0;
        for (i, (roll, pitch)) in pose_attitudes().into_iter().enumerate() {
            let target = Att::from_roll_pitch(roll, pitch);
            // La griglia e gli assetti di taglio si dividono fra le sei pose: conta
            // il drone dal vivo, l'obiettivo cambia poco.
            let mine = |all: &[Att]| all.iter().skip(i).step_by(6).copied().collect::<Vec<_>>();
            let lives: Vec<Att> = tilts(i, target)
                .into_iter()
                .chain(mine(&edge))
                .chain(mine(&grid))
                .collect();
            for (n, live) in lives.into_iter().enumerate() {
                let scene = scene_at(target, live, page_support(i));
                let rounds = if frames == 0 { 2 } else { 1 };
                for _ in 0..rounds {
                    let mut output = ctx.run_ui(Default::default(), |ui| {
                        draw_pose_scene(ui.painter(), area, &scene, &t);
                    });
                    output.textures_delta.clear();
                    let ppp = output.pixels_per_point;
                    // Forma per forma: ogni vertice sta nell'area e vicino ai punti
                    // della sua forma (il loro ingombro con il tratto, più il bordo
                    // sfumato e il taglio degli spigoli), così anche una punta che
                    // resta dentro la scena si vede.
                    for shape in output.shapes {
                        let own = shape.shape.visual_bounding_rect().expand(SPIKE_ROOM);
                        let kind = format!("{:?}", shape.shape);
                        for prim in ctx.tessellate(vec![shape], ppp) {
                            if let Primitive::Mesh(mesh) = prim.primitive {
                                for v in &mesh.vertices {
                                    assert!(
                                        v.pos.x.is_finite()
                                            && v.pos.y.is_finite()
                                            && bound.contains(v.pos)
                                            && own.contains(v.pos),
                                        "posa {i} assetto {n}: vertice {:?} fuori da {own:?} \
                                         (area {area:?}) in {kind:.600}",
                                        v.pos
                                    );
                                }
                            }
                        }
                    }
                }
                frames += 1;
            }
        }
    }

    /// I riempimenti che il disegno del drone dal vivo a `att` dipinge, per colore:
    /// eliche, piastra, ombra.
    struct Fills {
        props: usize,
        plate: usize,
        shadow: usize,
    }

    /// Quanto quello che egui dipinge di un riempimento può uscire dal suo
    /// poligono: il bordo dell'antialias, con gli spigoli tagliati.
    const FILL_BLEED: f32 = 2.0;

    /// La scena delle prove dei riempimenti: l'area della Panoramica.
    fn fill_scene() -> (eframe::egui::Context, Camera, crate::theme::Tokens) {
        let ctx = eframe::egui::Context::default();
        crate::theme::install_fonts(&ctx);
        let area = Rect::from_min_size(Pos2::new(30.0, 50.0), Vec2::new(420.0, 244.0));
        let cam = fit_camera(area, &measured_sizes());
        (
            ctx,
            cam,
            crate::theme::tokens(crate::theme::ThemeKind::Dark),
        )
    }

    /// I colori dei riempimenti dipinti in `shapes`; ogni riempimento resta a
    /// ridosso del suo poligono (`FILL_BLEED`): uno spigolo aguzzo non tagliato
    /// metterebbe una punta, anche dentro la scena.
    fn fill_colors(
        ctx: &eframe::egui::Context,
        shapes: Vec<eframe::egui::epaint::ClippedShape>,
        ppp: f32,
        what: &str,
    ) -> Vec<Color32> {
        use eframe::egui::epaint::Shape as S;
        fn walk(s: &S, out: &mut Vec<Color32>) {
            match s {
                S::Vec(v) => v.iter().for_each(|s| walk(s, out)),
                S::Path(p) if p.closed && p.fill.a() > 0 => out.push(p.fill),
                _ => {}
            }
        }
        let mut colors = Vec::new();
        for s in &shapes {
            walk(&s.shape, &mut colors);
        }
        for s in shapes {
            let S::Path(p) = &s.shape else {
                continue;
            };
            if !p.closed || p.fill.a() == 0 {
                continue;
            }
            let near = Rect::from_points(&p.points).expand(FILL_BLEED);
            for prim in ctx.tessellate(vec![s.clone()], ppp) {
                if let eframe::egui::epaint::Primitive::Mesh(mesh) = prim.primitive {
                    for v in &mesh.vertices {
                        assert!(
                            near.contains(v.pos),
                            "{what}: vertice {:?} fuori dal riempimento {near:?}",
                            v.pos
                        );
                    }
                }
            }
        }
        colors
    }

    /// Disegna il drone dal vivo a `att` e conta i riempimenti dipinti.
    fn painted_fills(
        ctx: &eframe::egui::Context,
        cam: &Camera,
        t: &crate::theme::Tokens,
        att: (f32, f32),
    ) -> Fills {
        let style = DroneStyle::live(t);
        let mut output = ctx.run_ui(Default::default(), |ui| {
            draw_drone(ui.painter(), Att::from_roll_pitch(att.0, att.1), cam, style);
        });
        output.textures_delta.clear();
        let colors = fill_colors(
            ctx,
            output.shapes,
            output.pixels_per_point,
            &format!("{att:?}"),
        );
        let mut fills = Fills {
            props: 0,
            plate: 0,
            shadow: 0,
        };
        for color in colors {
            if color == style.color.gamma_multiply(0.06) {
                fills.props += 1;
            } else if color == style.plate {
                fills.plate += 1;
            } else if color == style.color.gamma_multiply(0.07) {
                fills.shadow += 1;
            }
        }
        fills
    }

    /// Quanti riempimenti di eliche e piastra la regola vuole per il drone `att`
    /// visto da `cam` (spessore sullo schermo di almeno `MIN_FILL_PX`, a scala
    /// 1), calcolati dalla proiezione, non dal disegno.
    fn wanted_body_fills(cam: &Camera, att: Att) -> (usize, usize) {
        let pr = Projector::new(cam);
        let body = |p: Vec3| pr.at(rotate(att, p)).0;
        let thick = |points: Vec<Pos2>| thickness(&distinct_points(&points)) >= MIN_FILL_PX;
        (
            MOTORS
                .iter()
                .filter(|m| thick(prop_outline(**m).into_iter().map(body).collect()))
                .count(),
            usize::from(thick(
                rectangle([PLATE_HALF; 2], PLATE_Z).map(body).to_vec(),
            )),
        )
    }

    /// Quanti riempimenti la regola vuole a `att` (eliche, piastra, ombra).
    fn wanted_fills(cam: &Camera, att: (f32, f32)) -> Fills {
        let a = Att::from_roll_pitch(att.0, att.1);
        let (props, plate) = wanted_body_fills(cam, a);
        let shadow = thickness(&distinct_points(&shadow_points(a, cam))) >= MIN_FILL_PX;
        Fills {
            props,
            plate,
            shadow: usize::from(shadow),
        }
    }

    /// Spessore di almeno 2 px ⇒ il riempimento è dipinto (e sotto no), per eliche,
    /// piastra e ombra (la batteria ha solo il bordo): sulla griglia di rollio e
    /// beccheggio a passi di 10° e, fine, nella fascia di rollio da 16° a 47° dove
    /// la regola di prima toglieva il riempimento della piastra.
    #[test]
    fn a_fill_is_painted_whenever_its_shape_is_thick() {
        let (ctx, cam, t) = fill_scene();
        let mut attitudes = Vec::new();
        for r in (-180..180).step_by(10) {
            for p in (-90..=90).step_by(10) {
                attitudes.push((r as f32, p as f32));
            }
        }
        for k in 0..=124 {
            let roll = 16.0 + 0.25 * k as f32;
            for pitch in [-20.0, 0.0, 10.0, 30.0] {
                attitudes.push((roll, pitch));
            }
        }
        let mut plate_band = 0;
        for (n, (roll, pitch)) in attitudes.into_iter().enumerate() {
            let att = (roll.to_radians(), pitch.to_radians());
            let rounds = if n == 0 { 2 } else { 1 };
            let mut got = painted_fills(&ctx, &cam, &t, att);
            for _ in 1..rounds {
                got = painted_fills(&ctx, &cam, &t, att);
            }
            let want = wanted_fills(&cam, att);
            let case = format!("rollio {roll}°, beccheggio {pitch}°");
            assert_eq!(got.props, want.props, "{case}: eliche");
            assert_eq!(got.plate, want.plate, "{case}: piastra");
            assert_eq!(got.shadow, want.shadow, "{case}: ombra");
            // Nella fascia di prima (spigoli della piastra più aguzzi di 23°, che
            // la regola vecchia non riempiva) la piastra spessa è riempita.
            let pr = Projector::new(&cam);
            let a = Att::from_roll_pitch(att.0, att.1);
            let plate: Vec<Pos2> = rectangle([PLATE_HALF; 2], PLATE_Z)
                .map(|p| pr.at(rotate(a, p)).0)
                .to_vec();
            let sharpest = (0..4)
                .map(|i| corner_cos(plate[(i + 3) % 4], plate[i], plate[(i + 1) % 4]))
                .fold(1.0, f32::min);
            if sharpest < 0.2 && want.plate == 1 {
                assert_eq!(got.plate, 1, "{case}: piastra spessa senza riempimento");
                plate_band += 1;
            }
        }
        // La fascia è stata davvero attraversata, con la piastra spessa.
        assert!(plate_band > 50, "{plate_band}");
    }

    /// Quale riempimento si conta.
    type Pick = fn(&Fills) -> usize;

    /// Il rollio, fra 0° e 90° a beccheggio 0, in cui una forma è più sottile
    /// sullo schermo: dove si vede di taglio.
    fn edge_roll(shape: &dyn Fn((f32, f32)) -> Vec<Pos2>) -> f32 {
        (0..=1800)
            .map(|k| (k as f32 * 0.05).to_radians())
            .min_by(|a, b| {
                let th = |r: f32| thickness(&distinct_points(&shape((r, 0.0))));
                th(*a).total_cmp(&th(*b))
            })
            .unwrap_or(0.0)
    }

    /// Lungo un'inclinazione che va sempre nello stesso verso, da piatto a di
    /// taglio, un riempimento sparisce al più una volta e non torna: niente
    /// sfarfallio. La piastra fino al rollio in cui si vede di taglio, le eliche
    /// fino a quello della prima che si vede di taglio (per la prospettiva non sono
    /// tutte nello stesso), l'ombra fino al suo (il drone sul fianco).
    #[test]
    fn a_fill_does_not_flicker_along_a_steady_tilt() {
        let (ctx, cam, t) = fill_scene();
        let pr = Projector::new(&cam);
        let body =
            move |att: (f32, f32), p: Vec3| pr.at(rotate(Att::from_roll_pitch(att.0, att.1), p)).0;
        let plate = |att| -> Vec<Pos2> {
            rectangle([PLATE_HALF; 2], PLATE_Z)
                .map(|p| body(att, p))
                .to_vec()
        };
        let prop_edges = MOTORS
            .map(|m| edge_roll(&|att| prop_outline(m).into_iter().map(|p| body(att, p)).collect()));
        let first_prop = prop_edges.into_iter().fold(f32::INFINITY, f32::min);
        let shadow = |att: (f32, f32)| shadow_points(Att::from_roll_pitch(att.0, att.1), &cam);
        let cases: [(&str, f32, Pick); 3] = [
            ("piastra", edge_roll(&plate), |f| f.plate),
            ("eliche", first_prop, |f| f.props),
            ("ombra", edge_roll(&shadow), |f| f.shadow),
        ];
        for (what, to, pick) in cases {
            let steps = 400;
            let seen: Vec<usize> = (0..=steps)
                .map(|k| {
                    let roll = to * k as f32 / steps as f32;
                    pick(&painted_fills(&ctx, &cam, &t, (roll, 0.0)))
                })
                .collect();
            assert!(seen[0] > 0, "{what}: da piatto senza riempimento");
            // Il numero non risale mai: un riempimento sparito non torna.
            assert!(
                seen.windows(2).all(|w| w[1] <= w[0]),
                "{what}: risale lungo l'inclinazione {seen:?}"
            );
            // E di taglio scende davvero.
            assert!(seen[steps] < seen[0], "{what}: di taglio {seen:?}");
            let toggles = seen.windows(2).filter(|w| w[0] != w[1]).count();
            if what != "eliche" {
                assert!(toggles <= 1, "{what}: {toggles} cambi {seen:?}");
            }
        }
    }

    /// La stessa regola nella scena della posa: il drone dal vivo (in `acc`, senza
    /// ombra) ha i riempimenti di eliche e piastra se e solo se sono spessi almeno
    /// 2 px con la telecamera della scena, e restano a ridosso dei loro poligoni;
    /// la sagoma dell'obiettivo è tratteggiata e non ne ha. Le sei pose, con le
    /// inclinazioni della pagina, gli assetti di taglio e una griglia a 15°.
    #[test]
    fn the_live_drone_of_the_pose_scene_fills_whenever_thick() {
        let t = crate::theme::tokens(crate::theme::ThemeKind::Dark);
        let ctx = eframe::egui::Context::default();
        crate::theme::install_fonts(&ctx);
        let axis_sizes = measured_sizes();
        let vector_sizes = measure_texts(&["gravità attesa", "IMU 1", "IMU 2"]);
        let area = Rect::from_min_size(Pos2::new(30.0, 50.0), Vec2::new(692.0, 250.0));
        let live_style = DroneStyle {
            color: t.acc,
            ..DroneStyle::live(&t)
        };
        let mut grid = Vec::new();
        for r in (-180..180).step_by(15) {
            for p in (-90..=90).step_by(15) {
                grid.push(Att::from_roll_pitch(
                    (r as f32).to_radians(),
                    (p as f32).to_radians(),
                ));
            }
        }
        let edge = edge_on_attitudes();
        let mut frames = 0;
        for (i, (roll, pitch)) in pose_attitudes().into_iter().enumerate() {
            let target = Att::from_roll_pitch(roll, pitch);
            let mine = |all: &[Att]| all.iter().skip(i).step_by(6).copied().collect::<Vec<_>>();
            let lives: Vec<Att> = tilts(i, target)
                .into_iter()
                .chain(mine(&edge))
                .chain(mine(&grid))
                .collect();
            for (n, live) in lives.into_iter().enumerate() {
                let scene = scene_at(target, live, page_support(i));
                let layout = scene_layout(area, &axis_sizes, &vector_sizes, &scene);
                let rounds = if frames == 0 { 2 } else { 1 };
                let mut colors = Vec::new();
                for _ in 0..rounds {
                    let mut output = ctx.run_ui(Default::default(), |ui| {
                        draw_pose_scene(ui.painter(), area, &scene, &t);
                    });
                    output.textures_delta.clear();
                    colors = fill_colors(
                        &ctx,
                        output.shapes,
                        output.pixels_per_point,
                        &format!("posa {i} assetto {n}"),
                    );
                }
                frames += 1;
                let props = colors
                    .iter()
                    .filter(|c| **c == live_style.color.gamma_multiply(0.06))
                    .count();
                let plate = colors.iter().filter(|c| **c == live_style.plate).count();
                let want = wanted_body_fills(&layout.cam, live);
                assert_eq!(
                    (props, plate),
                    want,
                    "posa {i} assetto {n}: eliche e piastra"
                );
                assert!(
                    !colors.contains(&t.tgt.gamma_multiply(0.06)),
                    "posa {i}: obiettivo riempito"
                );
            }
        }
    }

    /// La miniatura sta nel suo riquadro a ogni assetto, spessore del tratto compreso.
    #[test]
    fn thumbnail_stays_inside() {
        let rect = Rect::from_min_size(Pos2::new(10.0, 20.0), Vec2::new(46.0, 38.0));
        let cam = thumbnail_camera(rect);
        let pr = Projector::new(&cam);
        for (roll, pitch) in pose_attitudes() {
            for p in body_points(&pr, Att::from_roll_pitch(roll, pitch), false) {
                assert!(
                    rect.shrink(THUMB_WIDTH / 2.0).contains(p),
                    "{roll} {pitch}: {p:?} fuori da {rect:?}"
                );
            }
        }
    }

    // ---- Il figurino della guida della bussola ----

    use super::guide_figure::*;

    /// Le frecce provate: il giro su se stessi e i movimenti fra le pose.
    fn guide_arrows() -> Vec<GuideArrow> {
        let mut out = vec![GuideArrow {
            axis: [0.0, 0.0, 1.0],
            from: [1.0, 0.0, 0.0],
            angle_deg: 300.0,
        }];
        for (axis, from) in [
            ([0.0, -1.0, 0.0], [1.0, 0.0, 0.0]),
            ([0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]),
            ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0]),
            ([1.0, 0.0, 0.0], [0.0, 0.0, -1.0]),
            ([-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]),
        ] {
            out.push(GuideArrow {
                axis,
                from,
                angle_deg: 180.0,
            });
        }
        out
    }

    /// L'arco parte da `from` e finisce dove la rotazione porta `from`: dal
    /// muso, girando di 90° intorno a −Y, finisce in basso.
    #[test]
    fn the_guide_arc_goes_from_the_axis_to_where_the_turn_takes_it() {
        let arc = arc_points(&GuideArrow {
            axis: [0.0, -1.0, 0.0],
            from: [1.0, 0.0, 0.0],
            angle_deg: 90.0,
        });
        assert!(arc.len() >= 8, "{}", arc.len());
        let near = |a: Vec3, b: Vec3| (0..3).all(|i| (a[i] - b[i]).abs() < 1e-4);
        assert!(near(arc[0], [ARC_RADIUS, 0.0, 0.0]), "{:?}", arc[0]);
        let last = arc[arc.len() - 1];
        assert!(near(last, [0.0, 0.0, ARC_RADIUS]), "{last:?}");
        for p in &arc {
            assert!((dot(*p, *p).sqrt() - ARC_RADIUS).abs() < 1e-4);
        }
    }

    /// Il figurino e la freccia stanno nel riquadro a ogni assetto (capovolto
    /// compreso) e con ogni freccia, spessore e punta compresi; la griglia di
    /// terra va oltre apposta e si ritaglia.
    #[test]
    fn the_guide_figure_stays_in_its_box() {
        use eframe::egui::epaint::Primitive;
        let t = crate::theme::tokens(crate::theme::ThemeKind::Light);
        let ctx = eframe::egui::Context::default();
        crate::theme::install_fonts(&ctx);
        let rect = Rect::from_min_size(Pos2::new(20.0, 40.0), Vec2::new(264.0, 200.0));
        let grid = DroneStyle::live(&t).grid;
        let mut arrows: Vec<Option<GuideArrow>> = vec![None];
        arrows.extend(guide_arrows().into_iter().map(Some));
        let mut drawn = 0;
        for r in (-180..180).step_by(30) {
            for p in (-90..=90).step_by(30) {
                let att = ((r as f32).to_radians(), (p as f32).to_radians());
                for arrow in &arrows {
                    let mut output = ctx.run_ui(Default::default(), |ui| {
                        draw_guide_figure(ui.painter(), rect, att, *arrow, &t);
                    });
                    output.textures_delta.clear();
                    let ppp = output.pixels_per_point;
                    for shape in output.shapes {
                        if matches!(&shape.shape, Shape::LineSegment { stroke, .. } if stroke.color == grid)
                        {
                            continue;
                        }
                        drawn += 1;
                        for prim in ctx.tessellate(vec![shape], ppp) {
                            if let Primitive::Mesh(mesh) = prim.primitive {
                                for v in &mesh.vertices {
                                    assert!(
                                        rect.expand(0.5).contains(v.pos),
                                        "{att:?} {arrow:?}: {:?} fuori da {rect:?}",
                                        v.pos
                                    );
                                }
                            }
                        }
                    }
                }
            }
        }
        assert!(drawn > 0);
    }

    /// La forma è disegnata nel colore `c`: il tratto di una linea o di un
    /// percorso, o il riempimento di un poligono o di una maglia.
    fn in_colour(shape: &Shape, c: Color32) -> bool {
        use eframe::egui::epaint::ColorMode;
        match shape {
            Shape::LineSegment { stroke, .. } => stroke.color == c,
            Shape::Path(p) => p.fill == c || p.stroke.color == ColorMode::Solid(c),
            Shape::Mesh(m) => !m.vertices.is_empty() && m.vertices.iter().all(|v| v.color == c),
            Shape::Vec(shapes) => shapes.iter().any(|s| in_colour(s, c)),
            _ => false,
        }
    }

    /// Con la freccia il disegno ha in più l'arco e la punta, nel colore
    /// d'accento; senza, nessuna forma d'accento.
    #[test]
    fn the_guide_arrow_is_drawn_in_the_accent() {
        let t = crate::theme::tokens(crate::theme::ThemeKind::Dark);
        let ctx = eframe::egui::Context::default();
        let rect = Rect::from_min_size(Pos2::new(0.0, 0.0), Vec2::new(264.0, 200.0));
        let accent = |arrow: Option<GuideArrow>| {
            let mut output = ctx.run_ui(Default::default(), |ui| {
                draw_guide_figure(ui.painter(), rect, (0.2, -0.3), arrow, &t);
            });
            output.textures_delta.clear();
            output
                .shapes
                .iter()
                .filter(|s| in_colour(&s.shape, t.acc))
                .count()
        };
        assert_eq!(accent(None), 0);
        assert!(accent(guide_arrows().first().copied()) >= 2);
    }

    /// Il figurino della guida ha i segni delle miniature degli accelerometri:
    /// il muso in `warn`, in piano il dorso in `sky` e mai la pancia, a pancia
    /// in su la pancia in `ground`. Vista fallire con il figurino senza segni.
    #[test]
    fn the_guide_figure_carries_the_pose_marks() {
        let t = crate::theme::tokens(crate::theme::ThemeKind::Light);
        let ctx = eframe::egui::Context::default();
        let rect = Rect::from_min_size(Pos2::new(0.0, 0.0), Vec2::new(264.0, 200.0));
        let count = |att: (f32, f32), c: Color32| {
            let mut output = ctx.run_ui(Default::default(), |ui| {
                draw_guide_figure(ui.painter(), rect, att, None, &t);
            });
            output.textures_delta.clear();
            output
                .shapes
                .iter()
                .filter(|s| in_colour(&s.shape, c))
                .count()
        };
        let level = (0.0, 0.0);
        let belly_up = (std::f32::consts::PI, 0.0);
        assert!(count(level, guide_marks(&t).nose) >= 1);
        assert!(count(level, guide_marks(&t).top) >= 1);
        assert_eq!(count(level, guide_marks(&t).belly), 0);
        assert!(count(belly_up, guide_marks(&t).belly) >= 1);
        assert!(guide_marks(&t).floor.is_none());
    }
}
