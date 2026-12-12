//! La sfera della bussola: proiezione ortografica ruotata con l'assetto, settori
//! coperti e consigliati, freccia lungo l'arco minimo e cursore "sei qui".
//!
//! La sfera è quella dei settori della calibrazione di bordo (gli 80 della
//! griglia geodetica di `gc_core::calc::geodesic`), negli assi del corpo: si
//! porta nel mondo con rollio, beccheggio e imbardata veri e si guarda con la
//! camera della bozza (225° di azimut, 24° di elevazione), senza prospettiva.
//! Il campo terrestre resta fermo nel mondo e i settori gli passano sotto
//! mentre il drone gira. Il disegno mostra solo dati veri: un settore è
//! coperto solo se il suo bit della maschera è acceso, il cursore c'è solo con
//! la direzione del campo, e senza maschera la sfera dice a parole che aspetta
//! `MAG_CAL_PROGRESS`.
//!
//! La faccia posteriore si distingue anche senza il colore: fil di ferro,
//! raggio del cursore e freccia sono tratteggiati, i punti sono più piccoli, e
//! la legenda lo dice a parole.
//!
//! Le sole forme piene con spigoli sono le punte della freccia, disegnate con
//! `drone::fill_polygon` (spessore minimo e spigoli aguzzi tagliati); i punti
//! sono cerchi e le linee spezzate aperte.

use std::sync::Arc;

use eframe::egui::{
    Align2, Color32, CornerRadius, Galley, Painter, Pos2, Rect, Shape, Stroke, Vec2,
};
use gc_core::calc::geodesic::{covered, section_center, SECTIONS};
use gc_core::calc::{angle_deg, cross, dot, unit, V3};

use crate::drone::{self, pose_scene};
use crate::theme::{Face, Tokens};

/// Diametro dei punti dei settori davanti e dietro, in px.
const FRONT_DOT: f32 = 5.0;
const BACK_DOT: f32 = 3.5;
/// Opacità di quello che sta dietro: punti, cursore e freccia; e del fil di
/// ferro posteriore.
const BACK_ALPHA: f32 = 0.35;
const BACK_LINE_ALPHA: f32 = 0.6;
/// Spessore del fil di ferro e del contorno dei settori mancanti.
const WIRE_WIDTH: f32 = 1.0;
/// Un settore da coprire dietro: anello da 4 px con il tratto da 0,75 px, così
/// il foro (3,25 px) resta più largo di un punto pieno dietro e i due si
/// distinguono dalla forma.
const BACK_RING: f32 = 4.0;
const BACK_RING_WIDTH: f32 = 0.75;
/// Il cursore "sei qui": diametro del punto e spessore del raggio.
const CURSOR_DOT: f32 = 6.5;
const CURSOR_WIDTH: f32 = 1.5;
/// Spazio fra la punta della freccia e il punto del cursore.
const CURSOR_GAP: f32 = 1.5;
/// L'anello del settore consigliato: diametro e spessore.
const TARGET_RING: f32 = 12.0;
const TARGET_RING_WIDTH: f32 = 1.5;
/// La freccia verso il settore consigliato: spessore, punta e apertura delle
/// alette (come le frecce del drone).
const ARROW_WIDTH: f32 = 2.0;
const ARROW_HEAD: f32 = 10.0;
const HEAD_SPREAD: f32 = 0.4;
/// Sotto questo angolo, o sopra il suo supplementare, il cerchio massimo fra
/// cursore e settore non è unico e la freccia non si disegna (gradi).
const MIN_ARC_DEG: f64 = 1.0;
const MAX_ARC_DEG: f64 = 179.0;
/// Punti dell'arco della freccia, estremi compresi.
const ARC_POINTS: usize = 33;
/// Il fil di ferro: lati di ogni cerchio, meridiani (ogni 30°) e paralleli.
const WIRE_STEPS: usize = 48;
const MERIDIANS: usize = 6;
const PARALLELS_DEG: [f64; 5] = [-60.0, -30.0, 0.0, 30.0, 60.0];
const CIRCLES: usize = MERIDIANS + PARALLELS_DEG.len();
/// Le punte degli assi del corpo, in raggi della sfera, e il loro tratto.
const AXIS_TIP: f32 = 1.12;
const AXIS_WIDTH: f32 = 1.5;
/// Le etichette alle punte degli assi del corpo X, Y, Z: il semiasse positivo
/// e il negativo, con le parole di `geodesic::body_direction_words`.
const AXIS_NAMES: [[&str; 2]; 3] = [
    ["Muso (+X)", "Coda (−X)"],
    ["Destra (+Y)", "Sinistra (−Y)"],
    ["Pancia (+Z)", "Dorso (−Z)"],
];
/// Le scritte dello stato dei dati: la prima riga dice quello che manca fra
/// maschera e campo, la seconda, a sé, se manca l'assetto.
const WAITING_PROGRESS: &str = "In attesa di MAG_CAL_PROGRESS";
const WAITING_FIELD: &str = "In attesa della lettura del campo magnetico";
const NO_ATTITUDE: &str = "Assetto non ricevuto: la sfera non gira con il drone";
const STATUS_SIZE: f32 = 13.0;
/// La legenda: carattere, posto del simbolo, spazi.
const LEGEND_SIZE: f32 = 12.0;
const LEGEND_BACK: &str = "a tratti e più piccolo: dietro la sfera";
/// Che cosa si muove sullo schermo quando si gira il drone come dice il
/// suggerimento: con l'assetto la vista è ferma nel mondo e si muove il
/// settore; senza, la vista è nel corpo e si muove il cursore.
const LEGEND_ARROW_WORLD: &str = "girando il drone il consigliato va verso «sei qui»";
const LEGEND_ARROW_BODY: &str = "girando il drone «sei qui» va verso il consigliato";
const GLYPH: f32 = 12.0;
const GLYPH_GAP: f32 = 4.0;
const ITEM_GAP: f32 = 14.0;
const ROW_GAP: f32 = 2.0;
/// Margine dentro l'area e spazio fra le fasce (stato, sfera, legenda).
const PAD: f32 = 4.0;
const BAND_GAP: f32 = 6.0;
/// Sotto questo raggio la sfera non si disegna: restano stato e legenda.
const MIN_RADIUS: f32 = 12.0;

/// Quello che la sfera mostra, tutto da dati veri.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SphereScene {
    /// `completion_mask` di `MAG_CAL_PROGRESS` della bussola 0; `None` finché
    /// non arriva.
    pub mask: Option<[u8; 10]>,
    /// Rollio, beccheggio e imbardata in radianti (`ATTITUDE`); senza, il
    /// corpo coincide con il mondo.
    pub attitude: Option<(f32, f32, f32)>,
    /// Il campo misurato negli assi del corpo (bussola 0), qualsiasi norma.
    pub field_body: Option<[f64; 3]>,
    /// Il settore consigliato, da 0 a 79: nella rotazione guidata lo scoperto
    /// della zona scelta dalla guida dei movimenti (`mag_guide::next_section`).
    pub next: Option<usize>,
}

/// La rotazione dal corpo al mondo (NED) di rollio, beccheggio e imbardata:
/// Rz(imbardata) · Ry(beccheggio) · Rx(rollio), come `drone::Att` senza rotta.
fn body_to_world((roll, pitch, yaw): (f32, f32, f32)) -> [[f64; 3]; 3] {
    let (sr, cr) = f64::from(roll).sin_cos();
    let (sp, cp) = f64::from(pitch).sin_cos();
    let (sy, cy) = f64::from(yaw).sin_cos();
    [
        [cp * cy, sr * sp * cy - cr * sy, cr * sp * cy + sr * sy],
        [cp * sy, sr * sp * sy + cr * cy, cr * sp * sy - sr * cy],
        [-sp, sr * cp, cr * cp],
    ]
}

/// La vista della sfera: per un vettore del corpo, la sua componente verso
/// l'osservatore, a destra e in alto sullo schermo.
#[derive(Debug, Clone, Copy)]
struct View {
    toward: V3,
    right: V3,
    up: V3,
    center: Pos2,
    radius: f32,
}

impl View {
    /// Senza assetto il corpo coincide con il mondo.
    fn new(attitude: Option<(f32, f32, f32)>, center: Pos2, radius: f32) -> View {
        let identity = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        let m = attitude.map_or(identity, body_to_world);
        // w · (M b) = (Mᵀ w) · b: la base della camera portata nel corpo.
        let to_body = |w: [f32; 3]| -> V3 {
            std::array::from_fn(|j| (0..3).map(|i| m[i][j] * f64::from(w[i])).sum())
        };
        let [toward, right, up] = drone::view_basis();
        View {
            toward: to_body(toward),
            right: to_body(right),
            up: to_body(up),
            center,
            radius,
        }
    }

    /// Posizione sullo schermo e profondità (positiva davanti).
    fn at(&self, v: V3) -> (Pos2, f32) {
        let pos = Pos2::new(
            self.center.x + self.radius * dot(self.right, v) as f32,
            self.center.y - self.radius * dot(self.up, v) as f32,
        );
        (pos, dot(self.toward, v) as f32)
    }
}

/// La direzione di `v`: `None` se è nullo o non finito.
fn direction(v: V3) -> Option<V3> {
    unit(v).filter(|u| u.iter().all(|x| x.is_finite()))
}

/// L'arco di cerchio massimo da `from` a `to`, in `ARC_POINTS` versori a passi
/// uguali. `None` se uno dei due è nullo o non finito, o se sono coincidenti o
/// opposti (sotto `MIN_ARC_DEG` o sopra `MAX_ARC_DEG`): lì il cerchio massimo
/// non è unico.
fn great_arc(from: V3, to: V3) -> Option<[V3; ARC_POINTS]> {
    let (a, b) = (direction(from)?, direction(to)?);
    let angle = angle_deg(a, b)?;
    if !(MIN_ARC_DEG..=MAX_ARC_DEG).contains(&angle) {
        return None;
    }
    let k = unit(cross(a, b))?;
    let side = cross(k, a);
    let theta = angle.to_radians();
    Some(std::array::from_fn(|i| {
        let (s, c) = (theta * i as f64 / (ARC_POINTS - 1) as f64).sin_cos();
        std::array::from_fn(|j| a[j] * c + side[j] * s)
    }))
}

/// Il versore del corpo su un cerchio del fil di ferro: i meridiani passano
/// per gli assi ±Z del corpo, i paralleli sono perpendicolari a Z.
fn wire_point(circle: usize, step: usize) -> V3 {
    let a = std::f64::consts::TAU * step as f64 / WIRE_STEPS as f64;
    let (s, c) = a.sin_cos();
    if circle < MERIDIANS {
        let lon = std::f64::consts::PI * circle as f64 / MERIDIANS as f64;
        let (sl, cl) = lon.sin_cos();
        [c * cl, c * sl, s]
    } else {
        let lat = PARALLELS_DEG[circle - MERIDIANS].to_radians();
        let (sz, cz) = lat.sin_cos();
        [cz * c, cz * s, sz]
    }
}

/// Lo stato di un settore nel disegno.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Dot {
    Covered,
    Missing,
    Target,
}

/// Il simbolo di una voce della legenda.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Glyph {
    Dot(Dot),
    Cursor,
    Arrow,
    Back,
}

/// Le voci della legenda, nell'ordine; la freccia dice che cosa si muove, con
/// l'assetto (`world`) o senza.
fn legend(world: bool) -> [(Glyph, &'static str); 6] {
    [
        (Glyph::Dot(Dot::Covered), "coperto"),
        (Glyph::Dot(Dot::Missing), "da coprire"),
        (Glyph::Dot(Dot::Target), "consigliato"),
        (Glyph::Cursor, "sei qui"),
        (
            Glyph::Arrow,
            if world {
                LEGEND_ARROW_WORLD
            } else {
                LEGEND_ARROW_BODY
            },
        ),
        (Glyph::Back, LEGEND_BACK),
    ]
}

/// Un'etichetta di un asse posata: il nome del semiasse, il rettangolo, la
/// linea guida se lontana dalla punta, e `clean` se non tocca niente.
#[derive(Debug, Clone)]
struct AxisLabel {
    name: &'static str,
    rect: Rect,
    leader: Option<[Pos2; 2]>,
    clean: bool,
}

/// Un asse del corpo dalla parte dell'osservatore: il semiasse (0 positivo,
/// 1 negativo), il punto sulla sfera e la punta, con le profondità.
#[derive(Debug, Clone, Copy)]
struct Axis {
    half: usize,
    surface: (Pos2, f32),
    tip: (Pos2, f32),
}

/// L'arco della freccia sullo schermo, già nel verso del moto, e se finisce
/// sul cursore (con l'assetto) o sul settore (senza).
#[derive(Debug, Clone, Copy)]
struct Arrow {
    points: [(Pos2, f32); ARC_POINTS],
    to_cursor: bool,
}

/// Una voce della legenda posata: centro del simbolo, testo e sua posizione.
struct LegendItem {
    glyph: Glyph,
    at: Pos2,
    text_at: Pos2,
    galley: Arc<Galley>,
}

/// Tutto quello che la sfera disegna, già proiettato, con le scritte posate.
struct SphereLayout {
    center: Pos2,
    radius: f32,
    /// Se `false` la sfera non ci sta e restano stato e legenda.
    sphere: bool,
    /// Ogni settore: posizione, profondità e stato.
    dots: Vec<(Pos2, f32, Dot)>,
    /// Il fil di ferro, cerchio per cerchio, punto per punto.
    wires: [[(Pos2, f32); WIRE_STEPS + 1]; CIRCLES],
    /// La punta del cursore sulla sfera, con la profondità.
    cursor: Option<(Pos2, f32)>,
    /// La freccia, sulla sfera.
    arc: Option<Arrow>,
    /// I tre assi del corpo, ognuno dalla parte dell'osservatore.
    axes: [Axis; 3],
    labels: [Option<AxisLabel>; 3],
    /// Le due righe dello stato: maschera o campo, e assetto.
    status: [Option<(Pos2, Arc<Galley>)>; 2],
    legend: Vec<LegendItem>,
}

/// La prima riga dello stato: quello che manca fra maschera e campo.
fn status_text(scene: &SphereScene, field: Option<V3>) -> Option<&'static str> {
    if scene.mask.is_none() {
        Some(WAITING_PROGRESS)
    } else if field.is_none() {
        Some(WAITING_FIELD)
    } else {
        None
    }
}

/// Le voci della legenda posate in righe centrate in fondo a `inner`, e
/// l'altezza che la fascia tiene: la più alta fra le due legende (con
/// l'assetto e senza), così la sfera non cambia misura quando l'assetto va e
/// viene. Le scritte sono nel colore segnaposto: il colore del tema lo dà
/// `draw_sphere`.
fn legend_layout(painter: &Painter, inner: Rect, world: bool) -> (Vec<LegendItem>, f32) {
    let (items, height) = legend_rows(painter, inner, world);
    let other = legend_rows(painter, inner, !world).1;
    (items, height.max(other))
}

/// Le voci di una legenda posate in fondo a `inner`, e la sua altezza.
fn legend_rows(painter: &Painter, inner: Rect, world: bool) -> (Vec<LegendItem>, f32) {
    let entries = legend(world);
    let font = Face::Body.font(LEGEND_SIZE);
    let wrap = (inner.width() - GLYPH - GLYPH_GAP).max(1.0);
    let galleys: Vec<Arc<Galley>> = entries
        .iter()
        .map(|(_, text)| painter.layout(text.to_string(), font.clone(), Color32::PLACEHOLDER, wrap))
        .collect();
    let width = |g: &Arc<Galley>| GLYPH + GLYPH_GAP + g.size().x;
    // Le righe: indici delle voci, larghezza e altezza.
    let mut rows: Vec<(Vec<usize>, f32, f32)> = Vec::new();
    for (i, g) in galleys.iter().enumerate() {
        let w = width(g);
        let h = g.size().y.max(GLYPH);
        match rows.last_mut() {
            Some((items, rw, rh)) if *rw + ITEM_GAP + w <= inner.width() => {
                items.push(i);
                *rw += ITEM_GAP + w;
                *rh = rh.max(h);
            }
            _ => rows.push((vec![i], w, h)),
        }
    }
    let height: f32 =
        rows.iter().map(|r| r.2).sum::<f32>() + ROW_GAP * rows.len().saturating_sub(1) as f32;
    let mut y = inner.bottom() - height;
    let mut items = Vec::with_capacity(entries.len());
    for (indices, rw, rh) in rows {
        let mut x = inner.center().x - rw / 2.0;
        for i in indices {
            let g = galleys[i].clone();
            let at = Pos2::new(x + GLYPH / 2.0, y + rh / 2.0);
            let text_at = Pos2::new(x + GLYPH + GLYPH_GAP, y + (rh - g.size().y) / 2.0);
            x += width(&g) + ITEM_GAP;
            items.push(LegendItem {
                glyph: entries[i].0,
                at,
                text_at,
                galley: g,
            });
        }
        y += rh + ROW_GAP;
    }
    (items, height)
}

/// I tratti di una spezzata, per la posa delle etichette.
fn push_segments(points: impl Iterator<Item = Pos2>, out: &mut Vec<pose_scene::Seg>) {
    let mut last: Option<Pos2> = None;
    for p in points {
        if let Some(q) = last {
            out.push((q, p));
        }
        last = Some(p);
    }
}

/// I quattro lati del quadrato intorno a un punto di diametro `size`.
fn push_box(center: Pos2, size: f32, out: &mut Vec<pose_scene::Seg>) {
    let r = Rect::from_center_size(center, Vec2::splat(size));
    let c = [
        r.left_top(),
        r.right_top(),
        r.right_bottom(),
        r.left_bottom(),
    ];
    out.extend((0..4).map(|i| (c[i], c[(i + 1) % 4])));
}

/// Il diametro di un punto dato il suo diametro davanti.
fn dot_size(front: f32, depth: f32) -> f32 {
    if depth > 0.0 {
        front
    } else {
        front * BACK_DOT / FRONT_DOT
    }
}

/// L'ingombro di un punto di settore disegnato, tratto compreso, in px.
fn dot_extent(state: Dot, depth: f32) -> f32 {
    match state {
        Dot::Target => dot_size(TARGET_RING + TARGET_RING_WIDTH, depth),
        Dot::Missing if depth <= 0.0 => BACK_RING + BACK_RING_WIDTH,
        _ => dot_size(FRONT_DOT + WIRE_WIDTH, depth),
    }
}

/// Dove la freccia finisce: il punto della spezzata a `dist` px dalla fine,
/// misurati lungo di essa, e quanti punti la precedono. `None` se è più corta.
fn back_along(points: &[(Pos2, f32)], dist: f32) -> Option<(usize, (Pos2, f32))> {
    let mut left = dist;
    for i in (1..points.len()).rev() {
        let (a, b) = (points[i - 1], points[i]);
        let len = (b.0 - a.0).length();
        if len >= left && len > 0.0 {
            let f = left / len;
            return Some((i, (b.0 + (a.0 - b.0) * f, b.1 + (a.1 - b.1) * f)));
        }
        left -= len;
    }
    None
}

/// Calcola dove sta ogni cosa: fasce dello stato e della legenda, sfera,
/// proiezioni, etichette degli assi.
fn sphere_layout(painter: &Painter, rect: Rect, scene: &SphereScene) -> SphereLayout {
    let inner = rect.shrink(PAD);
    let attitude = scene
        .attitude
        .filter(|(r, p, y)| r.is_finite() && p.is_finite() && y.is_finite());
    let field = scene.field_body.and_then(direction);
    let status_font = Face::Body.font(STATUS_SIZE);
    let wrap = inner.width().max(1.0);
    let status_galley = |s: &str| {
        painter.layout(
            s.to_string(),
            status_font.clone(),
            Color32::PLACEHOLDER,
            wrap,
        )
    };
    // La fascia dello stato ha posto per le sue due righe (maschera o campo,
    // poi assetto), alte quanto le loro scritte più alte, anche quando sono
    // vuote: così la sfera non cambia misura quando cambiano i dati.
    let first_h = [WAITING_PROGRESS, WAITING_FIELD]
        .iter()
        .map(|s| status_galley(s).size().y)
        .fold(0.0, f32::max);
    let attitude_top = inner.top() + first_h + ROW_GAP;
    let status_h = first_h + ROW_GAP + status_galley(NO_ATTITUDE).size().y;
    let centered =
        |g: Arc<Galley>, top: f32| (Pos2::new(inner.center().x - g.size().x / 2.0, top), g);
    let status = [
        status_text(scene, field).map(|s| centered(status_galley(s), inner.top())),
        attitude
            .is_none()
            .then(|| centered(status_galley(NO_ATTITUDE), attitude_top)),
    ];
    let (legend, legend_h) = legend_layout(painter, inner, attitude.is_some());
    let stage = Rect::from_min_max(
        Pos2::new(inner.left(), inner.top() + status_h + BAND_GAP),
        Pos2::new(inner.right(), inner.bottom() - legend_h - BAND_GAP),
    );

    // Le etichette degli assi devono stare fra le punte e il bordo: sopra e
    // sotto la sfera o, se l'area è larga, ai suoi fianchi. La misura è quella
    // dei sei nomi, così il raggio non cambia quando un asse passa dall'altra
    // parte.
    let sizes = AXIS_NAMES.map(|names| names.map(|name| drone::text_size(painter, name)));
    let label = sizes
        .iter()
        .flatten()
        .fold(Vec2::ZERO, |m, s| Vec2::new(m.x.max(s.x), m.y.max(s.y)));
    let (half_w, half_h, gap) = (stage.width() / 2.0, stage.height() / 2.0, drone::LABEL_GAP);
    let above = (half_h - label.y - gap).min(half_w - label.x / 2.0 - gap);
    let beside = (half_h - gap).min(half_w - label.x - 2.0 * gap);
    let radius = (above.max(beside) / AXIS_TIP).max(0.0);
    let center = stage.center();
    let sphere = radius >= MIN_RADIUS && stage.is_positive();
    let view = View::new(attitude, center, radius);

    let mask = scene.mask;
    let target = mask.and_then(|m| {
        scene
            .next
            .filter(|&i| !covered(&m, i))
            .and_then(|i| Some((i, section_center(i)?)))
    });
    let dots: Vec<(Pos2, f32, Dot)> = (0..SECTIONS)
        .filter_map(|i| {
            let (at, depth) = view.at(section_center(i)?);
            let state = match (mask, target) {
                (_, Some((n, _))) if n == i => Dot::Target,
                (Some(m), _) if covered(&m, i) => Dot::Covered,
                _ => Dot::Missing,
            };
            Some((at, depth, state))
        })
        .collect();
    let wires = std::array::from_fn(|c| std::array::from_fn(|s| view.at(wire_point(c, s))));
    // Senza maschera, né cursore né freccia.
    let cursor = mask.and(field).map(|f| view.at(f));
    // La freccia mostra quello che si muove sullo schermo quando il drone gira
    // come dice il suggerimento. Con l'assetto la vista è ferma nel mondo: il
    // cursore sta fermo e il settore gli va incontro, la freccia va dal
    // settore al cursore. Senza, la vista è nel corpo: si muove il cursore, e
    // la freccia va dal cursore al settore.
    let to_cursor = attitude.is_some();
    let arc = mask
        .and(field)
        .zip(target)
        .and_then(|(f, (_, c))| {
            if to_cursor {
                great_arc(c, f)
            } else {
                great_arc(f, c)
            }
        })
        .map(|arc| Arrow {
            points: arc.map(|p| view.at(p)),
            to_cursor,
        });
    // Per ogni asse, il semiasse dalla parte dell'osservatore (profondità
    // ≥ 0): c'è sempre un riferimento, anche senza assetto.
    let axes = std::array::from_fn(|i| {
        let mut e = [0.0; 3];
        e[i] = 1.0;
        let half = usize::from(view.at(e).1 < 0.0);
        if half == 1 {
            e[i] = -1.0;
        }
        let tip = e.map(|x| x * f64::from(AXIS_TIP));
        Axis {
            half,
            surface: view.at(e),
            tip: view.at(tip),
        }
    });
    let sizes: [Vec2; 3] = std::array::from_fn(|i| sizes[i][axes[i].half]);

    let mut layout = SphereLayout {
        center,
        radius,
        sphere,
        dots,
        wires,
        cursor,
        arc,
        axes,
        labels: [None, None, None],
        status,
        legend,
    };
    if sphere {
        layout.labels = place_axis_labels(&layout, stage, &sizes);
    }
    layout
}

/// I tratti del disegno della sfera che un'etichetta non deve toccare.
fn drawn_segments(l: &SphereLayout) -> Vec<pose_scene::Seg> {
    let mut out = Vec::with_capacity(CIRCLES * WIRE_STEPS + WIRE_STEPS + 4 * SECTIONS + 64);
    for wire in &l.wires {
        push_segments(wire.iter().map(|p| p.0), &mut out);
    }
    push_segments(
        (0..=WIRE_STEPS).map(|s| {
            l.center + l.radius * Vec2::angled(std::f32::consts::TAU * s as f32 / WIRE_STEPS as f32)
        }),
        &mut out,
    );
    for (at, depth, state) in &l.dots {
        push_box(*at, dot_extent(*state, *depth), &mut out);
    }
    if let Some((at, depth)) = l.cursor {
        out.push((l.center, at));
        push_box(at, dot_size(CURSOR_DOT, depth), &mut out);
    }
    if let Some(arrow) = &l.arc {
        push_segments(arrow.points.iter().map(|p| p.0), &mut out);
        if let Some((tip, wings)) = arrow_head(arrow) {
            out.extend([(tip.0, wings[0]), (tip.0, wings[1]), (wings[0], wings[1])]);
        }
    }
    for axis in l.axes {
        out.push((axis.surface.0, axis.tip.0));
    }
    out
}

/// Le etichette dei tre semiassi dalla parte dell'osservatore, ognuna lontana
/// da ogni tratto, dalle altre e dalle loro linee guida
/// (`pose_scene::place_label`).
fn place_axis_labels(l: &SphereLayout, stage: Rect, sizes: &[Vec2; 3]) -> [Option<AxisLabel>; 3] {
    let mut segments = drawn_segments(l);
    let fills: [Vec<Pos2>; 0] = [];
    let mut taken: Vec<Rect> = Vec::with_capacity(3);
    let outer = l.radius + pose_scene::LABEL_PAD;
    let mut labels: [Option<AxisLabel>; 3] = [None, None, None];
    for (i, axis) in l.axes.iter().enumerate() {
        let tip = &axis.tip.0;
        let angle = (tip.y - l.center.y).atan2(tip.x - l.center.x);
        let clutter = pose_scene::Clutter {
            segments: &segments,
            fills: &fills,
            taken: &taken,
            ring: (l.center, outer),
        };
        let (rect, clean) = pose_scene::place_label((*tip, angle), sizes[i], stage, &clutter);
        let leader = (pose_scene::distance_to(rect, *tip) > pose_scene::LEADER_FROM)
            .then(|| [*tip, pose_scene::leader_end(rect, *tip)]);
        if let Some([a, b]) = leader {
            segments.push((a, b));
        }
        taken.push(rect.expand(pose_scene::LABEL_PAD));
        labels[i] = Some(AxisLabel {
            name: AXIS_NAMES[i][axis.half],
            rect,
            leader,
            clean,
        });
    }
    labels
}

/// Quanto la punta della freccia sta lontana dal centro di quello che ha alla
/// fine: fuori dall'anello del settore, o poco fuori dal punto del cursore.
fn end_reach(arrow: &Arrow) -> f32 {
    let depth = arrow.points[ARC_POINTS - 1].1;
    if arrow.to_cursor {
        dot_size(CURSOR_DOT, depth) / 2.0 + CURSOR_GAP
    } else {
        dot_size(TARGET_RING + TARGET_RING_WIDTH, depth) / 2.0
    }
}

/// La punta della freccia alla fine dell'arco: punta (fuori da quello che ha
/// alla fine, con la sua profondità) e alette, nella direzione dell'arco
/// nell'ultimo tratto lungo quanto la punta. `None` se sullo schermo l'arco è
/// troppo corto per starci: i due punti quasi si toccano.
fn arrow_head(arrow: &Arrow) -> Option<((Pos2, f32), [Pos2; 2])> {
    let (i, tip) = back_along(&arrow.points, end_reach(arrow))?;
    let mut head = arrow.points;
    head[i] = tip;
    let (_, base) = back_along(&head[..=i], ARROW_HEAD)?;
    let angle = (tip.0 - base.0).angle();
    let wing = |da: f32| tip.0 - ARROW_HEAD * Vec2::angled(angle + da);
    Some((tip, [wing(-HEAD_SPREAD), wing(HEAD_SPREAD)]))
}

/// Le parti di un cerchio del fil di ferro (`wire`, con il primo punto
/// ripetuto in fondo) davanti (`front`) o dietro. Se il cerchio passa il bordo
/// si comincia da un punto dell'altra faccia, così ogni parte è una sola
/// spezzata, senza giunzione nel punto 0 e senza tratteggio che riparte;
/// altrimenti il cerchio intero, con `emit(.., true)`.
fn wire_runs(
    wire: &[(Pos2, f32); WIRE_STEPS + 1],
    front: bool,
    scratch: &mut Vec<Pos2>,
    mut emit: impl FnMut(&[Pos2], bool),
) {
    let ring = &wire[..WIRE_STEPS];
    match ring.iter().position(|p| (p.1 > 0.0) != front) {
        Some(start) => runs(
            (0..=WIRE_STEPS).map(|k| ring[(start + k) % WIRE_STEPS]),
            front,
            scratch,
            emit,
        ),
        None => {
            scratch.clear();
            scratch.extend(wire.iter().map(|p| p.0));
            emit(scratch, true);
        }
    }
}

/// Le parti di una spezzata che stanno davanti (`front`) o dietro, ognuna con
/// il punto di passaggio sul bordo; il secondo argomento di `emit` è vero se
/// la spezzata è tutta da quel lato.
fn runs(
    points: impl IntoIterator<Item = (Pos2, f32)>,
    front: bool,
    scratch: &mut Vec<Pos2>,
    mut emit: impl FnMut(&[Pos2], bool),
) {
    let side = |d: f32| (d > 0.0) == front;
    scratch.clear();
    let mut crossed = false;
    let mut previous: Option<(Pos2, f32)> = None;
    for (p, d) in points {
        if let Some((q, e)) = previous.replace((p, d)) {
            if side(d) != side(e) {
                crossed = true;
                let f = e / (e - d);
                let cut = q + (p - q) * f;
                if side(d) {
                    scratch.clear();
                    scratch.push(cut);
                } else {
                    scratch.push(cut);
                    if scratch.len() >= 2 {
                        emit(scratch, false);
                    }
                    scratch.clear();
                }
            }
        }
        if side(d) {
            scratch.push(p);
        }
    }
    if scratch.len() >= 2 {
        emit(scratch, !crossed);
    }
}

/// Una parte di linea: davanti piena, dietro tratteggiata.
fn stroke_run(painter: &Painter, run: &[Pos2], stroke: Stroke, front: bool) {
    if front {
        painter.add(Shape::line(run.to_vec(), stroke));
    } else {
        painter.extend(Shape::dashed_line(
            run,
            stroke,
            drone::DASH.0,
            drone::DASH.1,
        ));
    }
}

/// Un punto di settore: pieno se coperto, contornato se manca, pieno con
/// l'anello se è il consigliato; dietro più piccolo e al 35 %, e il settore da
/// coprire dietro un anello sottile con il foro più largo di un punto pieno.
fn draw_dot(painter: &Painter, at: Pos2, depth: f32, state: Dot, t: &Tokens) {
    let fade = |c: Color32| {
        if depth > 0.0 {
            c
        } else {
            c.gamma_multiply(BACK_ALPHA)
        }
    };
    let r = dot_size(FRONT_DOT, depth) / 2.0;
    match state {
        Dot::Covered => {
            painter.circle_filled(at, r, fade(t.acc));
        }
        Dot::Missing if depth > 0.0 => {
            painter.circle_stroke(at, r, Stroke::new(WIRE_WIDTH, t.tx3));
        }
        Dot::Missing => {
            let stroke = Stroke::new(BACK_RING_WIDTH, fade(t.tx3));
            painter.circle_stroke(at, BACK_RING / 2.0, stroke);
        }
        Dot::Target => {
            painter.circle_filled(at, r, fade(t.tgt));
            let ring = dot_size(TARGET_RING, depth) / 2.0;
            painter.circle_stroke(at, ring, Stroke::new(TARGET_RING_WIDTH, fade(t.tgt)));
        }
    }
}

/// Il simbolo di una voce della legenda, centrato in `at`.
fn draw_glyph(painter: &Painter, glyph: Glyph, at: Pos2, t: &Tokens) {
    match glyph {
        Glyph::Dot(state) => draw_dot(painter, at, 1.0, state, t),
        Glyph::Cursor => {
            painter.circle_filled(at, CURSOR_DOT / 2.0, t.tx);
        }
        Glyph::Arrow => {
            let half = GLYPH / 2.0;
            let tip = at + Vec2::new(half, 0.0);
            let base = tip - Vec2::new(GLYPH / 2.0, 0.0);
            painter.line_segment(
                [at - Vec2::new(half, 0.0), base + Vec2::new(1.0, 0.0)],
                Stroke::new(ARROW_WIDTH, t.tgt),
            );
            let wing = Vec2::new(0.0, GLYPH / 4.0);
            drone::fill_polygon(painter, vec![tip, base - wing, base + wing], t.tgt);
        }
        Glyph::Back => {
            let stroke = Stroke::new(WIRE_WIDTH, t.tx3);
            let half = GLYPH / 2.0;
            painter.line_segment(
                [at - Vec2::new(half, 0.0), at - Vec2::new(1.5, 0.0)],
                stroke,
            );
            painter.line_segment(
                [at + Vec2::new(1.5, 0.0), at + Vec2::new(half, 0.0)],
                stroke,
            );
        }
    }
}

/// Disegna la sfera della bussola nell'area `rect`: lo stato dei dati in alto,
/// la sfera con i settori, il cursore e la freccia, le etichette degli assi, e
/// la legenda in fondo.
///
/// L'area minima è 300×300 (la pagina della bussola la garantisce): lì ogni
/// scritta sta intera e non tocca niente. Sotto, le scritte possono non
/// starci; se il raggio della sfera scende sotto 12 px restano solo lo stato e
/// la legenda.
pub fn draw_sphere(painter: &Painter, rect: Rect, scene: &SphereScene, t: &Tokens) {
    let painter = painter.with_clip_rect(rect);
    let l = sphere_layout(&painter, rect, scene);
    for (at, galley) in l.status.iter().flatten() {
        painter.galley(*at, galley.clone(), t.tx);
    }
    for item in &l.legend {
        draw_glyph(&painter, item.glyph, item.at, t);
        painter.galley(item.text_at, item.galley.clone(), t.tx2);
    }
    if !l.sphere {
        return;
    }
    let mut scratch = Vec::with_capacity(WIRE_STEPS + 2);
    let wire_back = Stroke::new(WIRE_WIDTH, t.line.gamma_multiply(BACK_LINE_ALPHA));
    let wire_front = Stroke::new(WIRE_WIDTH, t.line2);
    let tx_back = t.tx.gamma_multiply(BACK_ALPHA);
    let tgt_back = t.tgt.gamma_multiply(BACK_ALPHA);

    // Dietro: fil di ferro, punti, cursore e freccia.
    for wire in &l.wires {
        wire_runs(wire, false, &mut scratch, |run, _| {
            stroke_run(&painter, run, wire_back, false)
        });
    }
    for &(at, depth, state) in l.dots.iter().filter(|d| d.1 <= 0.0) {
        draw_dot(&painter, at, depth, state, t);
    }
    draw_cursor(&painter, &l, false, tx_back);
    draw_arrow(&painter, &l, false, tgt_back, &mut scratch);

    // Il bordo e la faccia davanti.
    painter.circle_stroke(l.center, l.radius, wire_front);
    for wire in &l.wires {
        wire_runs(wire, true, &mut scratch, |run, full| {
            if full {
                // Il cerchio intero: spezzata aperta che parte a metà di un lato.
                painter.add(drone::loop_line(&run[..run.len() - 1], wire_front));
            } else {
                stroke_run(&painter, run, wire_front, true);
            }
        });
    }
    for &(at, depth, state) in l.dots.iter().filter(|d| d.1 > 0.0) {
        draw_dot(&painter, at, depth, state, t);
    }
    draw_cursor(&painter, &l, true, t.tx);
    draw_arrow(&painter, &l, true, t.tgt, &mut scratch);

    // I tre assi dalla parte dell'osservatore, con le etichette: X in testo
    // pieno, Y e Z in testo 2.
    for (i, axis) in l.axes.iter().enumerate() {
        let Some(label) = &l.labels[i] else { continue };
        let ink = if i == 0 { t.tx } else { t.tx2 };
        painter.line_segment([axis.surface.0, axis.tip.0], Stroke::new(AXIS_WIDTH, ink));
        if let Some(leader) = label.leader {
            painter.line_segment(leader, Stroke::new(1.0, t.tx3));
        }
        if !label.clean {
            // Nessun posto libero: un fondo pieno tiene il testo leggibile.
            painter.rect_filled(label.rect.expand(2.0), CornerRadius::same(3), t.inset);
        }
        painter.text(
            label.rect.left_top(),
            Align2::LEFT_TOP,
            label.name,
            Face::Chip.font(drone::LABEL_SIZE),
            ink,
        );
    }
}

/// Il cursore "sei qui" se sta dalla parte `front`: raggio dal centro e punto.
/// Il centro sta sul confine fra le due facce, quindi il raggio è tutto dalla
/// parte del punto.
fn draw_cursor(painter: &Painter, l: &SphereLayout, front: bool, color: Color32) {
    let Some((at, depth)) = l.cursor else { return };
    if (depth > 0.0) != front {
        return;
    }
    stroke_run(
        painter,
        &[l.center, at],
        Stroke::new(CURSOR_WIDTH, color),
        front,
    );
    painter.circle_filled(at, dot_size(CURSOR_DOT, depth) / 2.0, color);
}

/// La freccia fra cursore e settore consigliato, nel verso di quello che si
/// muove, nelle sue parti dalla parte `front`: asta lungo l'arco e punta.
fn draw_arrow(
    painter: &Painter,
    l: &SphereLayout,
    front: bool,
    color: Color32,
    scratch: &mut Vec<Pos2>,
) {
    let Some(arrow) = &l.arc else { return };
    let Some((tip, wings)) = arrow_head(arrow) else {
        return;
    };
    // L'asta si ferma a metà della punta, che la copre: la sua estremità
    // larga 2 px non spunta dalla punta stretta.
    let base = wings[0].lerp(wings[1], 0.5);
    let cut = end_reach(arrow) + (base - tip.0).length() / 2.0;
    if let Some((k, end)) = back_along(&arrow.points, cut) {
        let mut shaft = arrow.points;
        shaft[k] = end;
        runs(shaft[..=k].iter().copied(), front, scratch, |run, _| {
            stroke_run(painter, run, Stroke::new(ARROW_WIDTH, color), front)
        });
    }
    if (tip.1 > 0.0) == front {
        drone::fill_polygon(painter, vec![tip.0, wings[0], wings[1]], color);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::theme::{self, ThemeKind};
    use eframe::egui::epaint::{ColorMode, Primitive, Shape as S};
    use eframe::egui::{self, RawInput};
    use gc_core::calc::{angle_deg, cross, dot, norm, unit};

    /// Dove cade sullo schermo il vettore del corpo `v` (sulla sfera se è un
    /// versore) con l'assetto `attitude` (rollio, beccheggio, imbardata in
    /// radianti), per una sfera di centro `center` e raggio `radius`: posizione e
    /// profondità, positiva davanti (verso l'osservatore), in unità di `v`.
    fn project_body(
        v: [f64; 3],
        attitude: (f32, f32, f32),
        center: Pos2,
        radius: f32,
    ) -> (Pos2, f32) {
        View::new(Some(attitude), center, radius).at(v)
    }

    const C: Pos2 = Pos2::new(200.0, 150.0);
    const R: f32 = 100.0;
    const LEVEL: (f32, f32, f32) = (0.0, 0.0, 0.0);

    /// Il versore del corpo che, ad assetto nullo, guarda la telecamera.
    fn toward_viewer() -> V3 {
        drone::view_basis()[0].map(f64::from)
    }

    fn close(a: Pos2, b: Pos2) -> bool {
        (a - b).length() < 1e-3
    }

    #[test]
    fn front_points_have_positive_depth() {
        let v = toward_viewer();
        let (at, depth) = project_body(v, LEVEL, C, R);
        assert!(depth > 0.0, "{depth}");
        assert!(close(at, C), "{at:?}");
        let (_, behind) = project_body(v.map(|x| -x), LEVEL, C, R);
        assert!(behind < 0.0, "{behind}");
        // Un punto sul bordo ha profondità nulla e sta a un raggio dal centro.
        let side = unit(cross(v, [0.0, 0.0, 1.0])).unwrap();
        let (edge, d) = project_body(side, LEVEL, C, R);
        assert!(d.abs() < 1e-5, "{d}");
        assert!(((edge - C).length() - R).abs() < 1e-3, "{edge:?}");
    }

    #[test]
    fn attitude_rotates_the_sphere() {
        let yawed = (0.0, 0.0, std::f32::consts::FRAC_PI_2);
        let (nose, d1) = project_body([1.0, 0.0, 0.0], yawed, C, R);
        let (right, d2) = project_body([0.0, 1.0, 0.0], LEVEL, C, R);
        assert!(close(nose, right), "{nose:?} {right:?}");
        assert!((d1 - d2).abs() < 1e-5);
        // Rollio e beccheggio come `Att::from_roll_pitch` del drone.
        let (roll, pitch) = (0.4_f32, -0.7_f32);
        let att = drone::Att::from_roll_pitch(roll, pitch);
        let basis = drone::view_basis();
        for body in [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.3, -0.5, 0.8]] {
            let w = att.apply(body.map(|x: f64| x as f32));
            let d = |k: usize| (0..3).map(|i| basis[k][i] * w[i]).sum::<f32>();
            let want = Pos2::new(C.x + R * d(1), C.y - R * d(2));
            let (got, depth) = project_body(body, (roll, pitch, 0.0), C, R);
            assert!(close(got, want), "{body:?}: {got:?} {want:?}");
            assert!((depth - d(0)).abs() < 1e-5);
        }
    }

    #[test]
    fn arc_points_lie_on_the_great_circle() {
        let pairs: [(V3, V3); 3] = [
            ([1.0, 0.0, 0.0], [0.0, 0.0, 1.0]),
            ([0.2, -0.9, 0.3], [-0.8, 0.1, -0.5]),
            ([0.0, 0.0, 480.0], [0.31, 0.17, 0.94]),
        ];
        for (a, b) in pairs {
            let arc = great_arc(a, b).unwrap();
            let k = unit(cross(a, b)).unwrap();
            for p in arc {
                assert!((norm(p) - 1.0).abs() < 1e-6, "{p:?}");
                assert!(dot(p, k).abs() < 1e-6, "{p:?} fuori dal piano");
            }
            assert!(angle_deg(arc[0], a).unwrap() < 1e-5);
            assert!(angle_deg(arc[arc.len() - 1], b).unwrap() < 1e-5);
            // Ogni passo gira nello stesso verso, di un angolo uguale.
            let step = angle_deg(a, b).unwrap() / (arc.len() - 1) as f64;
            for w in arc.windows(2) {
                assert!((angle_deg(w[0], w[1]).unwrap() - step).abs() < 1e-6);
            }
        }
        // Coincidenti o opposti: il cerchio massimo non è unico.
        let a = [0.0, 0.0, 1.0];
        let tilt = |deg: f64| {
            let r = deg.to_radians();
            [r.sin(), 0.0, r.cos()]
        };
        for b in [a, a.map(|x| -x), tilt(0.5), tilt(179.5), a.map(|x| x * 3.0)] {
            assert!(great_arc(a, b).is_none(), "{b:?}");
        }
        assert!(great_arc(a, tilt(1.5)).is_some());
        assert!(great_arc(a, tilt(178.5)).is_some());
        assert!(great_arc([0.0; 3], a).is_none());

        // E la freccia non si disegna, ma il settore consigliato sì.
        let t = theme::tokens(ThemeKind::Dark);
        let ctx = context(ThemeKind::Dark, 1.0);
        let next = 53;
        let c = section_center(next).unwrap();
        for field in [c.map(|x| x * 300.0), c.map(|x| -x * 300.0)] {
            let scene = SphereScene {
                mask: Some(mask_without(&[next, (next + 40) % SECTIONS])),
                attitude: Some(LEVEL),
                field_body: Some(field),
                next: Some(next),
            };
            let drawn = render(&ctx, area(400.0, 400.0), &scene, &t);
            assert!(drawn.arrow_parts(&t).is_empty(), "{field:?}");
            assert_eq!(drawn.target_dots(&t), 1, "{field:?}");
        }
        // Con un angolo vero la freccia c'è.
        let scene = SphereScene {
            mask: Some(mask_without(&[next])),
            attitude: Some(LEVEL),
            field_body: Some([0.0, 0.0, 1.0]),
            next: Some(next),
        };
        let drawn = render(&ctx, area(400.0, 400.0), &scene, &t);
        assert!(!drawn.arrow_parts(&t).is_empty());
    }

    /// Gli assetti della spazzata: rollio, beccheggio e imbardata a passi di
    /// `step` gradi.
    fn attitudes(step: usize) -> Vec<(f32, f32, f32)> {
        let mut out = Vec::new();
        for r in (-180..180).step_by(step) {
            for p in (-90..=90).step_by(step) {
                for y in (0..360).step_by(2 * step) {
                    out.push((
                        (r as f32).to_radians(),
                        (p as f32).to_radians(),
                        (y as f32).to_radians(),
                    ));
                }
            }
        }
        out
    }

    fn full_scene(attitude: (f32, f32, f32)) -> SphereScene {
        SphereScene {
            mask: Some(mask_without(&[3, 12, 47, 53, 60, 71])),
            attitude: Some(attitude),
            field_body: Some([120.0, -40.0, 430.0]),
            next: Some(53),
        }
    }

    #[test]
    fn labels_stay_inside() {
        let ctx = context(ThemeKind::Dark, 1.0);
        let mut seen = [0usize; 3];
        for size in [300.0, 520.0] {
            let rect = area(size, size);
            for att in attitudes(30) {
                let labels = layout_of(&ctx, rect, &full_scene(att)).labels;
                for (i, l) in labels.iter().enumerate() {
                    let Some(l) = l else { continue };
                    seen[i] += 1;
                    assert!(
                        rect.contains_rect(l.rect),
                        "{size} {att:?}: {} fuori",
                        l.name
                    );
                    assert!(l.clean, "{size} {att:?}: {} senza posto libero", l.name);
                }
                let placed: Vec<Rect> = labels.iter().flatten().map(|l| l.rect).collect();
                for (i, a) in placed.iter().enumerate() {
                    for b in &placed[i + 1..] {
                        assert!(!a.intersects(*b), "{size} {att:?}: etichette sovrapposte");
                    }
                }
            }
        }
        assert!(seen.iter().all(|&n| n > 0), "{seen:?}");
    }

    /// Ogni carattere dei sei nomi (anche il segno meno U+2212) ha il suo
    /// glifo nel carattere delle etichette: niente quadratini.
    #[test]
    fn axis_names_have_their_glyphs() {
        let ctx = context(ThemeKind::Dark, 1.0);
        // Il primo giro carica i caratteri.
        let mut output = ctx.run_ui(RawInput::default(), |_| {});
        output.textures_delta.clear();
        let font = Face::Chip.font(drone::LABEL_SIZE);
        for name in AXIS_NAMES.iter().flatten() {
            assert!(ctx.fonts_mut(|f| f.has_glyphs(&font, name)), "{name}");
        }
    }

    /// I nomi delle etichette che la sfera mostra, asse per asse.
    fn label_names(labels: &[Option<AxisLabel>; 3]) -> [Option<&'static str>; 3] {
        std::array::from_fn(|i| labels[i].as_ref().map(|l| l.name))
    }

    #[test]
    fn one_label_per_axis_always_in_front() {
        let ctx = context(ThemeKind::Dark, 1.0);
        let rect = area(400.0, 400.0);
        for att in attitudes(30) {
            let labels = layout_of(&ctx, rect, &full_scene(att)).labels;
            for (i, name) in label_names(&labels).into_iter().enumerate() {
                let mut axis = [0.0; 3];
                axis[i] = 1.0;
                let depth = project_body(axis, att, C, R).1;
                let want = AXIS_NAMES[i][usize::from(depth < 0.0)];
                assert_eq!(name, Some(want), "{att:?} asse {i} ({depth})");
            }
        }
        // Ad assetto nullo, e senza assetto (il corpo coincide con il mondo), i
        // tre semiassi positivi guardano lontano dalla camera.
        let back = [Some("Coda (−X)"), Some("Sinistra (−Y)"), Some("Dorso (−Z)")];
        for attitude in [Some(LEVEL), None] {
            let scene = SphereScene {
                attitude,
                ..full_scene(LEVEL)
            };
            let labels = layout_of(&ctx, rect, &scene).labels;
            assert_eq!(label_names(&labels), back, "{attitude:?}");
        }
    }

    /// Dove `sphere_layout` mette ogni cosa, con i caratteri veri.
    fn layout_of(ctx: &egui::Context, rect: Rect, scene: &SphereScene) -> SphereLayout {
        let mut layout = None;
        let mut output = ctx.run_ui(RawInput::default(), |ui| {
            layout = Some(sphere_layout(ui.painter(), rect, scene));
        });
        output.textures_delta.clear();
        layout.unwrap()
    }

    // ---- Disegno ----

    /// Una maschera con tutti i settori coperti tranne `missing`.
    fn mask_without(missing: &[usize]) -> [u8; 10] {
        let mut m = [0xFF; 10];
        for &i in missing {
            m[i / 8] &= !(1 << (i % 8));
        }
        m
    }

    fn area(w: f32, h: f32) -> Rect {
        Rect::from_min_size(Pos2::new(20.0, 30.0), Vec2::new(w, h))
    }

    fn context(kind: ThemeKind, scale: f32) -> egui::Context {
        let ctx = egui::Context::default();
        ctx.set_pixels_per_point(scale);
        theme::install_fonts(&ctx);
        theme::apply(&ctx, kind);
        ctx
    }

    /// Quello che un giro di disegno ha messo, forma per forma.
    struct Drawn {
        shapes: Vec<S>,
        texts: Vec<(String, Rect, bool)>,
        layout: SphereLayout,
    }

    impl Drawn {
        fn flat(&self) -> Vec<&S> {
            fn walk<'a>(s: &'a S, out: &mut Vec<&'a S>) {
                match s {
                    S::Vec(v) => v.iter().for_each(|s| walk(s, out)),
                    other => out.push(other),
                }
            }
            let mut out = Vec::new();
            self.shapes.iter().for_each(|s| walk(s, &mut out));
            out
        }

        /// Vero se `p` sta sulla sfera (non nella legenda).
        fn on_sphere(&self, p: Pos2) -> bool {
            (p - self.layout.center).length() <= self.layout.radius + 1.0
        }

        /// I punti pieni sulla sfera di colore `c` (davanti) o `c` al 35 %
        /// (dietro).
        fn dots(&self, c: Color32) -> usize {
            let back = c.gamma_multiply(BACK_ALPHA);
            self.flat()
                .into_iter()
                .filter(|s| matches!(s, S::Circle(k) if (k.fill == c || k.fill == back) && self.on_sphere(k.center)))
                .count()
        }

        fn target_dots(&self, t: &Tokens) -> usize {
            self.dots(t.tgt)
        }

        /// Asta e punta della freccia: le spezzate e i poligoni magenta sulla
        /// sfera (non il simbolo della legenda).
        fn arrow_parts(&self, t: &Tokens) -> Vec<&S> {
            let tgt = [t.tgt, t.tgt.gamma_multiply(BACK_ALPHA)];
            self.flat()
                .into_iter()
                .filter(|s| match s {
                    S::Path(p) => {
                        p.points.first().is_some_and(|q| self.on_sphere(*q))
                            && (tgt.contains(&p.fill)
                                || matches!(p.stroke.color, ColorMode::Solid(c) if tgt.contains(&c)))
                    }
                    S::LineSegment { points, stroke } => {
                        self.on_sphere(points[0]) && tgt.contains(&stroke.color)
                    }
                    _ => false,
                })
                .collect()
        }

        /// Il baricentro della punta della freccia sulla sfera, davanti.
        fn arrow_head_at(&self, t: &Tokens) -> Option<Pos2> {
            self.flat().into_iter().find_map(|s| match s {
                S::Path(p) if p.closed && p.fill == t.tgt && self.on_sphere(p.points[0]) => {
                    let sum = p.points.iter().fold(Vec2::ZERO, |a, q| a + q.to_vec2());
                    Some((sum / p.points.len() as f32).to_pos2())
                }
                _ => None,
            })
        }
    }

    fn render(ctx: &egui::Context, rect: Rect, scene: &SphereScene, t: &Tokens) -> Drawn {
        let mut drawn = None;
        // Il primo giro carica i caratteri.
        for _ in 0..2 {
            let input = RawInput {
                screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(1600.0, 1200.0))),
                ..Default::default()
            };
            let mut layout = None;
            let mut output = ctx.run_ui(input, |ui| {
                draw_sphere(ui.painter(), rect, scene, t);
                layout = Some(sphere_layout(ui.painter(), rect, scene));
            });
            output.textures_delta.clear();
            let shapes: Vec<S> = output.shapes.into_iter().map(|c| c.shape).collect();
            let mut texts = Vec::new();
            fn walk(s: &S, out: &mut Vec<(String, Rect, bool)>) {
                match s {
                    S::Vec(v) => v.iter().for_each(|s| walk(s, out)),
                    S::Text(text) => out.push((
                        text.galley.text().to_string(),
                        text.visual_bounding_rect(),
                        text.galley.elided,
                    )),
                    _ => {}
                }
            }
            shapes.iter().for_each(|s| walk(s, &mut texts));
            drawn = layout.map(|layout| Drawn {
                shapes,
                texts,
                layout,
            });
        }
        drawn.unwrap()
    }

    #[test]
    fn covered_dots_come_only_from_the_mask() {
        let t = theme::tokens(ThemeKind::Light);
        let ctx = context(ThemeKind::Light, 1.0);
        let missing = [0, 5, 17, 40, 41, 79];
        for att in [LEVEL, (0.5, -0.3, 2.0), (3.0, 1.2, -1.0)] {
            let scene = SphereScene {
                mask: Some(mask_without(&missing)),
                attitude: Some(att),
                field_body: Some([0.0, 0.0, 1.0]),
                next: None,
            };
            let drawn = render(&ctx, area(400.0, 400.0), &scene, &t);
            assert_eq!(drawn.dots(t.acc), SECTIONS - missing.len(), "{att:?}");
            assert_eq!(drawn.target_dots(&t), 0);
            assert!(drawn.arrow_parts(&t).is_empty());
        }
        // Un consigliato già coperto non si disegna: vale la maschera.
        let scene = SphereScene {
            mask: Some(mask_without(&missing)),
            attitude: None,
            field_body: Some([0.0, 0.0, 1.0]),
            next: Some(3),
        };
        let drawn = render(&ctx, area(400.0, 400.0), &scene, &t);
        assert_eq!(drawn.target_dots(&t), 0);
        assert!(drawn.arrow_parts(&t).is_empty());
        // Un indice fuori dalla griglia nemmeno.
        let scene = SphereScene {
            next: Some(SECTIONS),
            ..scene
        };
        let drawn = render(&ctx, area(400.0, 400.0), &scene, &t);
        assert_eq!(drawn.target_dots(&t), 0);
    }

    #[test]
    fn without_mask_only_wireframe_outlines_and_words() {
        let t = theme::tokens(ThemeKind::Dark);
        let ctx = context(ThemeKind::Dark, 1.0);
        // Su una spazzata: nessun settore doppio o saltato a nessun assetto.
        for att in attitudes(45) {
            let scene = SphereScene {
                mask: None,
                attitude: Some(att),
                field_body: Some([0.0, 0.0, 1.0]),
                next: Some(53),
            };
            let drawn = render(&ctx, area(400.0, 400.0), &scene, &t);
            assert_eq!(drawn.dots(t.acc), 0, "{att:?}");
            assert_eq!(drawn.target_dots(&t), 0, "{att:?}");
            assert_eq!(drawn.dots(t.tx), 0, "{att:?}: nessun cursore");
            assert!(drawn.arrow_parts(&t).is_empty(), "{att:?}");
            assert!(drawn.texts.iter().any(|(s, _, _)| s == WAITING_PROGRESS));
            // Gli 80 settori, contornati.
            let rings = drawn
                .flat()
                .into_iter()
                .filter(|s| matches!(s, S::Circle(k) if k.fill == Color32::TRANSPARENT && drawn.on_sphere(k.center) && k.radius < 3.0))
                .count();
            assert_eq!(rings, SECTIONS, "{att:?}");
        }
    }

    /// Un bit acceso è un punto pieno, uno solo, proprio nel posto del suo
    /// settore, della misura della sua faccia; un punto dietro si disegna prima
    /// del fil di ferro davanti.
    #[test]
    fn one_bit_one_dot_in_its_place() {
        let t = theme::tokens(ThemeKind::Dark);
        let ctx = context(ThemeKind::Dark, 1.0);
        let mut behind = 0;
        for k in [0, 7, 8, 39, 40, 47, 79] {
            let mut mask = [0u8; 10];
            mask[k / 8] = 1 << (k % 8);
            for attitude in [Some(LEVEL), Some((0.5, -0.3, 2.0)), None] {
                let scene = SphereScene {
                    mask: Some(mask),
                    attitude,
                    field_body: None,
                    next: None,
                };
                let drawn = render(&ctx, area(400.0, 400.0), &scene, &t);
                let (center, radius) = (drawn.layout.center, drawn.layout.radius);
                let (want, depth) = project_body(
                    section_center(k).unwrap(),
                    attitude.unwrap_or(LEVEL),
                    center,
                    radius,
                );
                let back = t.acc.gamma_multiply(BACK_ALPHA);
                let shapes = drawn.flat();
                let found: Vec<(usize, Pos2, f32)> = shapes
                    .iter()
                    .enumerate()
                    .filter_map(|(n, s)| match s {
                        S::Circle(c)
                            if (c.fill == t.acc || c.fill == back) && drawn.on_sphere(c.center) =>
                        {
                            Some((n, c.center, c.radius))
                        }
                        _ => None,
                    })
                    .collect();
                let what = format!("bit {k} {attitude:?}");
                assert_eq!(found.len(), 1, "{what}");
                let (n, at, r) = found[0];
                assert!(
                    (at - want).length() < 0.01,
                    "{what}: {at:?} invece di {want:?}"
                );
                let size = if depth > 0.0 { FRONT_DOT } else { BACK_DOT };
                assert!((r - size / 2.0).abs() < 1e-6, "{what}: raggio {r}");
                if depth <= 0.0 {
                    behind += 1;
                    let first_front = shapes.iter().position(|s| match s {
                        S::Path(p) => p.stroke.color == ColorMode::Solid(t.line2),
                        S::Circle(c) => c.stroke.color == t.line2,
                        _ => false,
                    });
                    assert!(
                        first_front.is_some_and(|f| n < f),
                        "{what}: dietro dopo il davanti"
                    );
                }
            }
        }
        assert!(behind > 0, "nessun caso dietro");
    }

    /// Una scena con un solo settore da coprire, davanti, a 30-60° dal campo
    /// che guarda la camera: cursore e settore si vedono tutti e due.
    fn arrow_scene(attitude: Option<(f32, f32, f32)>) -> (SphereScene, V3, V3) {
        let field = toward_viewer();
        let next = (0..SECTIONS)
            .find(|&i| {
                let a = angle_deg(field, section_center(i).unwrap()).unwrap();
                (30.0..60.0).contains(&a)
            })
            .unwrap();
        let scene = SphereScene {
            mask: Some(mask_without(&[next])),
            attitude,
            field_body: Some(field.map(|x| x * 300.0)),
            next: Some(next),
        };
        (scene, field, section_center(next).unwrap())
    }

    /// La freccia mostra quello che si muove: con l'assetto il settore va
    /// verso il cursore fermo, e la punta sta dalla parte del cursore; senza
    /// assetto si muove il cursore, e la punta sta dalla parte del settore. La
    /// legenda lo dice.
    #[test]
    fn arrow_shows_what_moves() {
        let t = theme::tokens(ThemeKind::Dark);
        let ctx = context(ThemeKind::Dark, 1.0);
        for (attitude, to_cursor, words) in [
            (Some(LEVEL), true, LEGEND_ARROW_WORLD),
            (None, false, LEGEND_ARROW_BODY),
        ] {
            let (scene, field, target) = arrow_scene(attitude);
            let drawn = render(&ctx, area(400.0, 400.0), &scene, &t);
            let (c, r) = (drawn.layout.center, drawn.layout.radius);
            let cursor = project_body(field, LEVEL, c, r).0;
            let sector = project_body(target, LEVEL, c, r).0;
            let head = drawn.arrow_head_at(&t).unwrap();
            let (to_c, to_s) = ((head - cursor).length(), (head - sector).length());
            if to_cursor {
                assert!(
                    to_c < to_s,
                    "{attitude:?}: punta {head:?}, cursore {cursor:?}"
                );
                // La punta finisce fuori dal punto del cursore.
                assert!(to_c > CURSOR_DOT / 2.0, "{to_c}");
            } else {
                assert!(
                    to_s < to_c,
                    "{attitude:?}: punta {head:?}, settore {sector:?}"
                );
                assert!(to_s > TARGET_RING / 2.0, "{to_s}");
            }
            assert!(
                drawn.texts.iter().any(|(s, _, _)| s == words),
                "{attitude:?}"
            );
        }
    }

    /// Un cerchio del fil di ferro che passa dietro il bordo è una sola linea
    /// per faccia: niente giunzione nel suo punto 0, niente tratteggio che
    /// riparte.
    #[test]
    fn a_circle_crossing_the_limb_is_one_line_per_face() {
        let ctx = context(ThemeKind::Dark, 1.0);
        // Imbardata 225°: il muso (punto 0 dell'equatore) guarda la camera.
        let att = (0.0, 0.0, 225f32.to_radians());
        assert!(project_body([1.0, 0.0, 0.0], att, C, R).1 > 0.0);
        let layout = layout_of(&ctx, area(400.0, 400.0), &full_scene(att));
        let equator = &layout.wires[MERIDIANS + 2];
        let mut scratch = Vec::new();
        for front in [true, false] {
            let mut parts = Vec::new();
            wire_runs(equator, front, &mut scratch, |run, full| {
                parts.push((run.len(), full))
            });
            assert_eq!(parts.len(), 1, "faccia {front}: {parts:?}");
            assert!(!parts[0].1, "faccia {front}: non è tutto da una parte");
        }
    }

    #[test]
    fn cursor_only_with_a_field() {
        let t = theme::tokens(ThemeKind::Dark);
        let ctx = context(ThemeKind::Dark, 1.0);
        let base = SphereScene {
            mask: Some(mask_without(&[53])),
            attitude: Some(LEVEL),
            field_body: None,
            next: Some(53),
        };
        let drawn = render(&ctx, area(400.0, 400.0), &base, &t);
        assert_eq!(drawn.dots(t.tx), 0);
        assert!(drawn.arrow_parts(&t).is_empty());
        assert_eq!(drawn.target_dots(&t), 1);
        assert!(drawn.texts.iter().any(|(s, _, _)| s == WAITING_FIELD));
        // Un campo nullo o non finito non è una direzione.
        for field in [[0.0; 3], [f64::NAN, 0.0, 1.0]] {
            let scene = SphereScene {
                field_body: Some(field),
                ..base
            };
            let drawn = render(&ctx, area(400.0, 400.0), &scene, &t);
            assert_eq!(drawn.dots(t.tx), 0, "{field:?}");
        }
        // Con il campo: un punto, nella direzione del campo.
        let field = toward_viewer();
        let scene = SphereScene {
            field_body: Some(field.map(|x| x * 250.0)),
            ..base
        };
        let drawn = render(&ctx, area(400.0, 400.0), &scene, &t);
        assert_eq!(drawn.dots(t.tx), 1);
        let want = drawn.layout.center;
        let dot_at = drawn
            .flat()
            .into_iter()
            .find_map(|s| match s {
                S::Circle(k) if k.fill == t.tx && drawn.on_sphere(k.center) => Some(k.center),
                _ => None,
            })
            .unwrap();
        assert!((dot_at - want).length() < 0.01, "{dot_at:?}");
    }

    #[test]
    fn back_is_told_by_shape_not_only_by_colour() {
        let t = theme::tokens(ThemeKind::Dark);
        let ctx = context(ThemeKind::Dark, 1.0);
        let drawn = render(&ctx, area(400.0, 400.0), &full_scene(LEVEL), &t);
        let mut front = Vec::new();
        let mut back = Vec::new();
        for s in drawn.flat() {
            if let S::Circle(k) = s {
                if drawn.on_sphere(k.center) && k.fill == t.acc {
                    front.push(k.radius);
                } else if drawn.on_sphere(k.center) && k.fill == t.acc.gamma_multiply(BACK_ALPHA) {
                    back.push(k.radius);
                }
            }
        }
        assert!(!front.is_empty() && !back.is_empty());
        assert!(front.iter().all(|r| (r - FRONT_DOT / 2.0).abs() < 1e-6));
        assert!(back.iter().all(|r| (r - BACK_DOT / 2.0).abs() < 1e-6));
        // Un settore da coprire dietro è un anello vero, con il foro più largo
        // di un punto pieno dietro: si distingue dalla forma.
        let rings: Vec<(f32, f32)> = drawn
            .flat()
            .into_iter()
            .filter_map(|s| match s {
                S::Circle(k)
                    if drawn.on_sphere(k.center)
                        && k.stroke.color == t.tx3.gamma_multiply(BACK_ALPHA) =>
                {
                    Some((k.radius, k.stroke.width))
                }
                _ => None,
            })
            .collect();
        assert!(!rings.is_empty());
        for (r, w) in rings {
            assert!((r - BACK_RING / 2.0).abs() < 1e-6 && (w - BACK_RING_WIDTH).abs() < 1e-6);
            assert!(2.0 * r - w > BACK_DOT * 0.9, "foro di {} px", 2.0 * r - w);
        }
        // La faccia posteriore del fil di ferro è tratteggiata: tanti tratti
        // corti in `line` al 60 %.
        let dashes = drawn
            .flat()
            .into_iter()
            .filter(|s| matches!(s, S::LineSegment { stroke, .. } if stroke.color == t.line.gamma_multiply(BACK_LINE_ALPHA)))
            .count();
        assert!(dashes > 20, "{dashes}");
        // La legenda lo dice a parole.
        assert!(drawn.texts.iter().any(|(s, _, _)| s == LEGEND_BACK));
    }

    // ---- Scritte e maglie ----

    /// Le aree della prova. 300×300 è il minimo che la pagina della bussola
    /// garantisce (piano, task 21: a 1000×640 la sfera resta almeno 300×300) ed
    /// è la misura vincolante; 520×520 è l'altra del piano. 602×360 e 690×198
    /// non sono misure della pagina: sono prove in più, un'area larga e una
    /// larga e bassa (sotto il minimo in altezza), prese a occhio
    /// dall'impaginazione degli accelerometri.
    const AREAS: [(f32, f32); 4] = [
        (300.0, 300.0),
        (520.0, 520.0),
        (602.0, 360.0),
        (690.0, 198.0),
    ];

    /// Gli stati dei dati: tutto, senza campo, senza maschera, senza assetto,
    /// e senza assetto insieme a senza maschera o senza campo.
    fn scenes(att: (f32, f32, f32)) -> [SphereScene; 6] {
        let full = full_scene(att);
        let no_field = SphereScene {
            field_body: None,
            ..full
        };
        let no_mask = SphereScene { mask: None, ..full };
        let blind = |s: SphereScene| SphereScene {
            attitude: None,
            ..s
        };
        [
            full,
            no_field,
            no_mask,
            blind(full),
            blind(no_mask),
            blind(no_field),
        ]
    }

    /// Nessuna scritta esce dall'area, è accorciata, ne tocca un'altra o tocca
    /// un tratto, un punto o la freccia.
    fn assert_texts_clean(drawn: &Drawn, rect: Rect, what: &str) {
        let mut segs: Vec<(Pos2, Pos2, f32)> = Vec::new();
        let mut boxes: Vec<Rect> = Vec::new();
        let mut rings: Vec<(Pos2, f32, f32)> = Vec::new();
        for s in drawn.flat() {
            match s {
                S::LineSegment { points, stroke } => {
                    segs.push((points[0], points[1], stroke.width))
                }
                S::Path(p) => {
                    let n = p.points.len();
                    for i in 0..n.saturating_sub(1) {
                        segs.push((p.points[i], p.points[i + 1], p.stroke.width));
                    }
                    if p.closed && n > 2 {
                        segs.push((p.points[n - 1], p.points[0], p.stroke.width));
                        boxes.push(Rect::from_points(&p.points));
                    }
                }
                // Un cerchio vuoto è un anello (il bordo della sfera, i settori
                // mancanti): conta il tratto, non il suo interno.
                S::Circle(k) if k.fill == Color32::TRANSPARENT => {
                    rings.push((k.center, k.radius, k.stroke.width))
                }
                S::Circle(k) => boxes.push(k.visual_bounding_rect()),
                S::Text(_) => {}
                other => boxes.push(other.visual_bounding_rect()),
            }
        }
        assert!(!drawn.texts.is_empty(), "{what}: nessuna scritta");
        for (i, (text, r, elided)) in drawn.texts.iter().enumerate() {
            assert!(!elided, "{what}: \"{text}\" accorciata");
            assert!(
                rect.expand(0.5).contains_rect(*r),
                "{what}: \"{text}\" esce ({r:?})"
            );
            let r = r.shrink(0.5);
            for (a, b, w) in &segs {
                assert!(
                    !pose_scene::seg_hits_for_tests(r.expand(w / 2.0), (*a, *b)),
                    "{what}: \"{text}\" ({r:?}) tocca un tratto"
                );
            }
            for b in &boxes {
                assert!(
                    !b.intersects(r),
                    "{what}: \"{text}\" ({r:?}) tocca un punto ({b:?})"
                );
            }
            for &(c, radius, w) in &rings {
                let near = {
                    let dx = (r.min.x - c.x).max(0.0).max(c.x - r.max.x);
                    let dy = (r.min.y - c.y).max(0.0).max(c.y - r.max.y);
                    dx.hypot(dy)
                };
                let far = [
                    r.left_top(),
                    r.right_top(),
                    r.left_bottom(),
                    r.right_bottom(),
                ]
                .iter()
                .map(|p| (*p - c).length())
                .fold(0.0, f32::max);
                assert!(
                    !(near <= radius + w / 2.0 && far >= radius - w / 2.0),
                    "{what}: \"{text}\" ({r:?}) tocca un anello"
                );
            }
            for (other, q, _) in &drawn.texts[i + 1..] {
                assert!(
                    !r.intersects(q.shrink(0.5)),
                    "{what}: \"{text}\" e \"{other}\" sovrapposte"
                );
            }
        }
    }

    fn check_texts(step: usize) {
        for kind in [ThemeKind::Dark, ThemeKind::Light] {
            let t = theme::tokens(kind);
            for scale in [1.0, 2.0] {
                let ctx = context(kind, scale);
                for (w, h) in AREAS {
                    let rect = area(w, h);
                    for att in attitudes(step) {
                        for (k, scene) in scenes(att).iter().enumerate() {
                            let drawn = render(&ctx, rect, scene, &t);
                            let what = format!("{kind:?} ×{scale} {w}×{h} {att:?} scena {k}");
                            assert_texts_clean(&drawn, rect, &what);
                            // Senza assetto la sua riga c'è sempre, insieme
                            // alle altre; con l'assetto mai.
                            let says = drawn.texts.iter().any(|(s, _, _)| s == NO_ATTITUDE);
                            assert_eq!(says, scene.attitude.is_none(), "{what}");
                            if scene.mask.is_none() {
                                assert!(drawn.texts.iter().any(|(s, _, _)| s == WAITING_PROGRESS));
                            }
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn texts_are_clean() {
        check_texts(90);
    }

    #[test]
    #[ignore = "spazzata completa: la lancia il coordinatore all'unione"]
    fn texts_are_clean_sweep() {
        check_texts(30);
    }

    /// Quello che egui dipinge (le maglie dopo la tassellazione) non esce
    /// dall'area per più dello spessore del tratto più largo, la freccia.
    fn check_mesh(step: usize) {
        let t = theme::tokens(ThemeKind::Dark);
        for scale in [1.0, 2.0] {
            let ctx = context(ThemeKind::Dark, scale);
            for (w, h) in AREAS {
                let rect = area(w, h);
                let bound = rect.expand(ARROW_WIDTH);
                for att in attitudes(step) {
                    for scene in scenes(att) {
                        let input = RawInput {
                            screen_rect: Some(Rect::from_min_size(
                                Pos2::ZERO,
                                Vec2::new(1600.0, 1200.0),
                            )),
                            ..Default::default()
                        };
                        let mut output =
                            ctx.run_ui(input, |ui| draw_sphere(ui.painter(), rect, &scene, &t));
                        output.textures_delta.clear();
                        for prim in ctx.tessellate(output.shapes, output.pixels_per_point) {
                            if let Primitive::Mesh(mesh) = prim.primitive {
                                for v in &mesh.vertices {
                                    assert!(
                                        v.pos.x.is_finite()
                                            && v.pos.y.is_finite()
                                            && bound.contains(v.pos),
                                        "×{scale} {w}×{h} {att:?}: vertice {:?} fuori da {bound:?}",
                                        v.pos
                                    );
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn the_painted_mesh_stays_in_the_rect() {
        check_mesh(60);
    }

    #[test]
    #[ignore = "spazzata completa: la lancia il coordinatore all'unione"]
    fn the_painted_mesh_stays_in_the_rect_sweep() {
        check_mesh(20);
    }

    /// Il tetto delle forme di un giro a 520×520.
    const MAX_SHAPES: usize = 1000;

    /// Un giro disegna un numero di forme limitato, che non cresce con i dati:
    /// gli 80 punti, i tratti del fil di ferro e poco altro.
    #[test]
    fn a_frame_has_a_bounded_number_of_shapes() {
        let t = theme::tokens(ThemeKind::Dark);
        let ctx = context(ThemeKind::Dark, 1.0);
        let mut most = 0;
        for att in attitudes(45) {
            let drawn = render(&ctx, area(520.0, 520.0), &full_scene(att), &t);
            most = most.max(drawn.flat().len());
        }
        assert!(most < MAX_SHAPES, "{most}");
    }

    /// Il tempo di un giro (disegno e posa delle etichette, senza
    /// tassellazione), stampato: lo riporta il rapporto.
    #[test]
    #[ignore = "misura dei tempi, da lanciare a mano"]
    fn frame_time() {
        let t = theme::tokens(ThemeKind::Dark);
        let ctx = context(ThemeKind::Dark, 1.0);
        let all = attitudes(30);
        let rect = area(602.0, 360.0);
        let _ = render(&ctx, rect, &full_scene(LEVEL), &t);
        let start = std::time::Instant::now();
        for att in &all {
            let scene = full_scene(*att);
            let _ = ctx.run_ui(RawInput::default(), |ui| {
                draw_sphere(ui.painter(), rect, &scene, &t)
            });
        }
        let per = start.elapsed() / all.len() as u32;
        println!("{} giri, {per:?} per giro", all.len());
    }
}
