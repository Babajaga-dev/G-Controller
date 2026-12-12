//! I segni che fanno riconoscere una posa al primo sguardo, sullo stesso drone
//! di `draw_body`: il dorso e la pancia della piastra in due colori del tema
//! (`sky` sopra, `ground` sotto), il muso con la punta e le due eliche davanti
//! in `warn`, l'albero sul dorso con il suo disco, il pavimento sotto il punto
//! più basso. E la vista della guida della posa: la posa da raggiungere piena,
//! il fantasma dell'assetto vero tratteggiato intorno allo stesso centro e
//! l'arco della rotazione più breve dall'uno all'altra.

use super::pose_scene::lowest_point;
use super::*;

/// Opacità del muso sulle due eliche davanti.
pub(super) const NOSE_PROP_ALPHA: f32 = 0.45;
/// La punta del muso davanti alla piastra e la mezza base del triangolo, sul
/// bordo davanti della piastra (unità del disegno, X avanti).
const NOSE_TIP: f32 = 0.62;
const NOSE_HALF: f32 = 0.13;
/// La cima dell'albero sul dorso (NED: −Z è il dorso) e il raggio del disco.
const MAST_TOP: f32 = -0.48;
const MAST_DISC: f32 = 0.13;
/// Mezzo lato del pavimento sotto il drone.
const FLOOR_HALF: f32 = 0.95;
/// Lo spessore del tratto della vista della guida.
const GUIDE_WIDTH: f32 = 1.6;
/// Spessore dell'arco della rotazione e lunghezza della sua punta.
const TURN_WIDTH: f32 = 2.0;
const TURN_HEAD: f32 = 9.0;
const TURN_STEPS: usize = 32;
/// Margine fra la vista della guida e il bordo del suo riquadro.
const GUIDE_MARGIN: f32 = 6.0;

/// I colori dei segni della posa: vengono dai token del tema.
#[derive(Debug, Clone, Copy)]
pub struct Marks {
    /// Il dorso della piastra e il disco dell'albero (`sky`).
    pub top: Color32,
    /// La pancia della piastra (`ground`).
    pub belly: Color32,
    /// Il muso e le due eliche davanti (`warn`).
    pub nose: Color32,
    /// Il pavimento sotto il drone (`line`); `None` senza pavimento.
    pub floor: Option<Color32>,
}

impl Marks {
    /// I segni pieni, con il pavimento: le miniature e la posa da raggiungere.
    pub fn solid(t: &Tokens) -> Marks {
        Marks {
            top: t.sky,
            belly: t.ground,
            nose: t.warn,
            floor: Some(t.line),
        }
    }

    /// I segni del fantasma: con un tratto tratteggiato si disegnano solo i
    /// contorni, e il pavimento è della posa da raggiungere.
    pub fn ghost(t: &Tokens) -> Marks {
        Marks {
            floor: None,
            ..Marks::solid(t)
        }
    }
}

/// Il triangolo del muso, nel corpo.
fn nose_points() -> [Vec3; 3] {
    [
        [PLATE_HALF, NOSE_HALF, PLATE_Z],
        [NOSE_TIP, 0.0, PLATE_Z],
        [PLATE_HALF, -NOSE_HALF, PLATE_Z],
    ]
}

/// La cima dell'albero e il bordo del suo disco, nel corpo.
fn mast_points() -> Vec<Vec3> {
    let mut out = vec![[0.0, 0.0, MAST_TOP]];
    for (x, y) in [(1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0)] {
        out.push([x * MAST_DISC, y * MAST_DISC, MAST_TOP]);
    }
    out
}

/// I punti dei segni (muso e albero) a quell'assetto, nel mondo.
pub(super) fn mark_points(att: Att) -> Vec<Vec3> {
    nose_points()
        .into_iter()
        .chain(mast_points())
        .map(|p| rotate(att, p))
        .collect()
}

/// La quota del punto più basso del drone con i segni (NED: la più grande).
fn figure_lowest(att: Att) -> f32 {
    mark_points(att)
        .into_iter()
        .map(|p| p[2])
        .fold(lowest_point(att), f32::max)
}

/// I quattro angoli del pavimento sotto il drone a quell'assetto, nel mondo.
pub(super) fn floor_points(att: Att) -> [Vec3; 4] {
    rectangle([FLOOR_HALF; 2], figure_lowest(att))
}

/// Il triangolo del muso: pieno in `nose`, con il bordo del corpo.
pub(super) fn draw_nose(painter: &Painter, pr: &Projector, att: Att, style: DroneStyle, k: &Marks) {
    let points: Vec<Pos2> = nose_points()
        .iter()
        .map(|p| pr.at(rotate(att, *p)).0)
        .collect();
    if !style.dashed {
        fill_polygon(painter, points.clone(), k.nose);
    }
    let stroke = Stroke::new(style.width, style.color);
    path(painter, points, true, stroke, style.dashed);
}

/// L'albero sul dorso con il suo disco, pieno in `top`.
pub(super) fn draw_mast(painter: &Painter, pr: &Projector, att: Att, style: DroneStyle, k: &Marks) {
    let at = |p: Vec3| pr.at(rotate(att, p));
    let stroke = Stroke::new(style.width, style.color);
    let (base, (top, depth)) = (at([0.0, 0.0, PLATE_Z]).0, at([0.0, 0.0, MAST_TOP]));
    path(painter, vec![base, top], false, stroke, style.dashed);
    let radius = pr.scale * EYE / (EYE - depth) * MAST_DISC;
    if style.dashed {
        let ring: Vec<Pos2> = (0..24)
            .map(|i| top + radius * Vec2::angled(TAU * i as f32 / 24.0))
            .collect();
        path(painter, ring, true, stroke, true);
    } else {
        painter.circle(
            top,
            radius,
            k.top,
            Stroke::new(style.width * 0.8, style.color),
        );
    }
}

/// Gli estremi delle sei pose con i segni e il pavimento: le miniature.
pub(super) fn figure_terms() -> &'static FitTerms {
    static TERMS: OnceLock<FitTerms> = OnceLock::new();
    TERMS.get_or_init(|| {
        terms_of(&six_poses(), false, &|att| {
            let mut points = mark_points(att);
            points.extend(floor_points(att));
            points
        })
    })
}

/// Gli orientamenti delle sei pose, nell'ordine della procedura.
fn six_poses() -> Vec<Att> {
    gc_core::calc::pose::AccelPose::ALL
        .iter()
        .map(|p| {
            let (roll, pitch) = p.attitude_rad();
            Att::from_roll_pitch(roll, pitch)
        })
        .collect()
}

/// La distanza dal centro del punto più lontano del drone (il bordo di un'elica):
/// a qualunque assetto il drone sta nella sfera di questo raggio.
fn reach() -> f32 {
    (MOTORS[0][0].hypot(MOTORS[0][1]) + PROP_RADIUS).hypot(PROP_Z)
}

/// Gli estremi della vista della guida: la sfera che contiene il drone a ogni
/// assetto (il fantasma può essere a qualunque assetto) e le sei pose con il
/// pavimento. L'inquadratura non cambia con l'assetto.
fn guide_terms() -> &'static FitTerms {
    static TERMS: OnceLock<FitTerms> = OnceLock::new();
    TERMS.get_or_init(|| {
        let r = reach();
        let sphere: Vec<Vec3> = (-9..=9)
            .flat_map(|lat| (0..36).map(move |lon| (lat, lon)))
            .map(|(lat, lon)| {
                let (la, lo) = (
                    (lat as f32 * 10.0).to_radians(),
                    (lon as f32 * 10.0).to_radians(),
                );
                [
                    r * la.cos() * lo.cos(),
                    r * la.cos() * lo.sin(),
                    r * la.sin(),
                ]
            })
            .collect();
        terms_of(&six_poses(), false, &|att| {
            let mut points = sphere.clone();
            points.extend(floor_points(att));
            points
        })
    })
}

/// L'inquadratura della vista della guida in `rect`: dipende solo dalla misura
/// del riquadro, mai dall'assetto.
pub fn guide_camera(rect: Rect) -> Camera {
    let room = rect.size() - Vec2::splat(2.0 * GUIDE_MARGIN);
    let none: LabelSizes = [Vec2::ZERO; 3];
    let terms = guide_terms();
    let (scale, e) = fit(terms, &none, (room, Fit::Room), |s| {
        let e = fit_extent(terms, &none, s);
        e.width() <= room.x && e.height() <= room.y
    });
    Camera::standard(rect.center() - e.center().to_vec2(), scale)
}

/// La rotazione che manca, dal fantasma alla posa: asse nel riferimento del corpo
/// (quello della guida del core, `calc::pose_guide::PoseGuide::axis`) e angolo in
/// radianti. Il fantasma è la posa ruotata di `angle` intorno ad `axis`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Turn {
    pub axis: [f64; 3],
    pub angle: f64,
}

/// Che cosa disegna la vista della guida.
#[derive(Debug, Clone, Copy)]
pub struct GuideScene {
    /// La posa da raggiungere, piena.
    pub target: Att,
    /// L'assetto vero del drone, tratteggiato; `None` se non arriva.
    pub ghost: Option<Att>,
    /// L'arco della rotazione dal fantasma alla posa; `None` in posizione, senza
    /// fantasma o quando la più breve non è definita.
    pub turn: Option<Turn>,
}

/// La posa `target` ruotata di `angle` intorno all'asse del corpo `axis`.
fn turned(target: Att, axis: [f64; 3], angle: f64) -> Att {
    let t: M64 = target.0.map(|row| row.map(f64::from));
    let m = mul64(&t, &rot64(axis, angle));
    Att(m.map(|row| row.map(|x| x as f32)))
}

/// Il fantasma della rotazione `turn` dalla posa `target`: le prove lo
/// confrontano con l'orientamento che la pagina dà al drone dal vivo, da cui il
/// fantasma si disegna.
#[cfg(test)]
fn ghost_of(target: Att, turn: Turn) -> Att {
    turned(target, turn.axis, turn.angle)
}

/// L'arco sullo schermo: il punto del drone che si sposta di più (la punta del
/// muso o la cima dell'albero, quella più lontana dall'asse) dal fantasma alla
/// posa.
pub fn turn_path(target: Att, turn: Turn, cam: &Camera) -> Vec<Pos2> {
    let tip = if turn.axis[0].abs() <= turn.axis[2].abs() {
        [NOSE_TIP, 0.0, PLATE_Z]
    } else {
        [0.0, 0.0, MAST_TOP]
    };
    let pr = Projector::new(cam);
    (0..=TURN_STEPS)
        .map(|i| {
            let s = i as f64 / TURN_STEPS as f64;
            let att = turned(target, turn.axis, (1.0 - s) * turn.angle);
            pr.at(rotate(att, tip)).0
        })
        .collect()
}

/// Lo stile del drone nella vista della guida, nel colore `color`.
fn guide_style(color: Color32, dashed: bool, t: &Tokens) -> DroneStyle {
    DroneStyle {
        color,
        width: GUIDE_WIDTH,
        dashed,
        axes: false,
        ground: false,
        grid: t.line,
        minor: color,
        plate: t.panel,
    }
}

/// La vista della guida in `rect`: la posa da raggiungere piena in `tgt` con i
/// segni e il pavimento, sopra il fantasma tratteggiato in `acc`, e l'arco della
/// rotazione in `acc` con la punta sulla posa.
pub fn draw_guide(painter: &Painter, rect: Rect, scene: &GuideScene, t: &Tokens) {
    let painter = painter.with_clip_rect(rect);
    let cam = guide_camera(rect);
    let solid = guide_style(t.tgt, false, t);
    draw_body_with(&painter, scene.target, &cam, solid, Some(&Marks::solid(t)));
    if let Some(ghost) = scene.ghost {
        let style = guide_style(t.acc, true, t);
        draw_body_with(&painter, ghost, &cam, style, Some(&Marks::ghost(t)));
    }
    let Some(turn) = scene.turn else { return };
    let points = turn_path(scene.target, turn, &cam);
    let stroke = Stroke::new(TURN_WIDTH, t.acc);
    let (Some(&to), Some(&from)) = (points.last(), points.get(points.len().saturating_sub(3)))
    else {
        return;
    };
    painter.add(Shape::line(points, stroke));
    if (to - from).length() > 0.5 {
        let angle = (to.y - from.y).atan2(to.x - from.x);
        let wing = |da: f32| to - TURN_HEAD * Vec2::angled(angle + da);
        painter.add(Shape::convex_polygon(
            vec![to, wing(-0.45), wing(0.45)],
            t.acc,
            Stroke::NONE,
        ));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::theme::{tokens, ThemeKind};
    use eframe::egui::epaint::Primitive;
    use gc_core::calc::pose::AccelPose;

    /// Lato della griglia su cui si confrontano le miniature.
    const GRID: usize = 64;

    /// I colori della miniatura di `pose` su una griglia di `GRID` × `GRID` punti
    /// (il colore dell'ultima forma che copre il punto; trasparente dove non c'è
    /// niente), disegnata in un riquadro di 64 × 56 come una tessera larga.
    fn raster(ctx: &eframe::egui::Context, draw: &dyn Fn(&Painter, Rect)) -> Vec<Color32> {
        let rect = Rect::from_min_size(Pos2::new(0.0, 0.0), Vec2::new(64.0, 56.0));
        ctx.tessellation_options_mut(|o| o.feathering = false);
        let mut out = ctx.run_ui(Default::default(), |ui| draw(ui.painter(), rect));
        out.textures_delta.clear();
        let mut grid = vec![Color32::TRANSPARENT; GRID * GRID];
        for prim in ctx.tessellate(out.shapes, out.pixels_per_point) {
            let Primitive::Mesh(mesh) = prim.primitive else {
                continue;
            };
            for tri in mesh.indices.chunks(3) {
                let v = tri
                    .iter()
                    .map(|i| mesh.vertices[*i as usize])
                    .collect::<Vec<_>>();
                let (a, b, c) = (v[0].pos, v[1].pos, v[2].pos);
                let area = (b - a).x * (c - a).y - (b - a).y * (c - a).x;
                if area.abs() < 1e-6 {
                    continue;
                }
                for gy in 0..GRID {
                    for gx in 0..GRID {
                        let p = Pos2::new(
                            rect.left() + (gx as f32 + 0.5) * rect.width() / GRID as f32,
                            rect.top() + (gy as f32 + 0.5) * rect.height() / GRID as f32,
                        );
                        let w0 = ((b - p).x * (c - p).y - (b - p).y * (c - p).x) / area;
                        let w1 = ((c - p).x * (a - p).y - (c - p).y * (a - p).x) / area;
                        let w2 = 1.0 - w0 - w1;
                        if w0 >= 0.0 && w1 >= 0.0 && w2 >= 0.0 {
                            grid[gy * GRID + gx] = v[0].color;
                        }
                    }
                }
            }
        }
        grid
    }

    fn thumbnail(ctx: &eframe::egui::Context, pose: AccelPose, t: &Tokens) -> Vec<Color32> {
        let (roll, pitch) = pose.attitude_rad();
        raster(ctx, &|painter, rect| {
            pose_scene::draw_thumbnail(painter, rect, Att::from_roll_pitch(roll, pitch), t.tx, t)
        })
    }

    /// Lato in punti della griglia di una macchia: la miniatura vista «a colpo
    /// d'occhio», 16 × 16 macchie.
    const BLOB: usize = 4;

    /// Il colore di ogni macchia: quello che copre più punti della macchia
    /// (trasparente se nessuno). Un filo sottile conta poco, una faccia piena
    /// molto: si confronta quello che si vede, non dove passano le linee.
    fn blobs(grid: &[Color32]) -> Vec<Color32> {
        let side = GRID / BLOB;
        (0..side * side)
            .map(|cell| {
                let (cx, cy) = (cell % side, cell / side);
                let mut counts: Vec<(Color32, usize)> = Vec::new();
                for y in cy * BLOB..(cy + 1) * BLOB {
                    for x in cx * BLOB..(cx + 1) * BLOB {
                        let c = grid[y * GRID + x];
                        match counts.iter_mut().find(|(k, _)| *k == c) {
                            Some((_, n)) => *n += 1,
                            None => counts.push((c, 1)),
                        }
                    }
                }
                counts
                    .into_iter()
                    .max_by_key(|(_, n)| *n)
                    .map_or(Color32::TRANSPARENT, |(c, _)| c)
            })
            .collect()
    }

    /// La parte delle macchie disegnate in almeno una delle due miniature dove le
    /// due hanno un colore diverso.
    fn difference(a: &[Color32], b: &[Color32]) -> f32 {
        let (a, b) = (blobs(a), blobs(b));
        let inked = a
            .iter()
            .zip(&b)
            .filter(|(x, y)| x.a() > 0 || y.a() > 0)
            .count();
        let differ = a.iter().zip(&b).filter(|(x, y)| x != y).count();
        differ as f32 / inked.max(1) as f32
    }

    /// Il baricentro dei punti del colore `color`; `None` se non ce n'è.
    fn centroid(grid: &[Color32], color: Color32) -> Option<Pos2> {
        let points: Vec<Pos2> = (0..grid.len())
            .filter(|i| grid[*i] == color)
            .map(|i| Pos2::new((i % GRID) as f32, (i / GRID) as f32))
            .collect();
        (!points.is_empty()).then(|| {
            let n = points.len() as f32;
            Pos2::new(
                points.iter().map(|p| p.x).sum::<f32>() / n,
                points.iter().map(|p| p.y).sum::<f32>() / n,
            )
        })
    }

    /// Le sei miniature sono diverse a due a due: almeno il 30 % delle macchie
    /// disegnate cambia colore fra due pose qualunque, anche fra «In piano» e «A
    /// pancia in su» e fra «Muso giù» e «Muso su». Nei due temi. (Anche le
    /// vecchie miniature a fil di ferro erano diverse così: non si leggevano
    /// perché muso e dorso non erano segnati, e lo prova
    /// `nose_and_top_are_marked`, che con loro fallisce.)
    #[test]
    fn the_six_thumbnails_differ_pairwise() {
        for kind in [ThemeKind::Dark, ThemeKind::Light] {
            let t = tokens(kind);
            let ctx = eframe::egui::Context::default();
            let grids: Vec<_> = AccelPose::ALL
                .iter()
                .map(|p| thumbnail(&ctx, *p, &t))
                .collect();
            for i in 0..grids.len() {
                for j in i + 1..grids.len() {
                    let d = difference(&grids[i], &grids[j]);
                    assert!(
                        d >= 0.3,
                        "{kind:?} {:?} e {:?}: solo {:.0} % diverso",
                        AccelPose::ALL[i],
                        AccelPose::ALL[j],
                        d * 100.0
                    );
                }
            }
        }
    }

    /// Il muso e il dorso si leggono: a muso giù la punta del muso sta sotto il
    /// centro del drone, a muso su sopra; in piano si vede il dorso (`sky`) e mai
    /// la pancia, a pancia in su la pancia (`ground`); il disco dell'albero sta
    /// sopra il drone in piano e sotto a pancia in su, a sinistra con il fianco
    /// sinistro giù e a destra con il destro giù.
    #[test]
    fn nose_and_top_are_marked() {
        let t = tokens(ThemeKind::Dark);
        let ctx = eframe::egui::Context::default();
        let body = |grid: &[Color32]| centroid(grid, t.tx).unwrap_or(Pos2::ZERO);
        let nose = |grid: &[Color32]| centroid(grid, t.warn).unwrap_or(Pos2::ZERO);
        let down = thumbnail(&ctx, AccelPose::NoseDown, &t);
        let up = thumbnail(&ctx, AccelPose::NoseUp, &t);
        assert!(nose(&down).y > body(&down).y + 4.0, "muso giù");
        assert!(nose(&up).y < body(&up).y - 4.0, "muso su");
        let level = thumbnail(&ctx, AccelPose::Level, &t);
        let back = thumbnail(&ctx, AccelPose::Back, &t);
        assert!(
            level.contains(&t.sky) && !level.contains(&t.ground),
            "in piano"
        );
        assert!(back.contains(&t.ground), "a pancia in su");
        let disc = |grid: &[Color32]| centroid(grid, t.sky).unwrap_or(Pos2::ZERO);
        assert!(disc(&back).y > body(&back).y, "albero sotto a pancia in su");
        // Sinistra e destra: con il fianco sinistro giù si vede il dorso (`sky`)
        // e il disco dell'albero sta a sinistra del corpo, con il destro giù si
        // vede la pancia (`ground`) e il disco sta a destra.
        let left = thumbnail(&ctx, AccelPose::LeftDown, &t);
        let right = thumbnail(&ctx, AccelPose::RightDown, &t);
        assert!(
            left.contains(&t.sky) && !left.contains(&t.ground),
            "sinistro"
        );
        assert!(right.contains(&t.ground), "destro");
        assert!(disc(&left).x < body(&left).x - 2.0, "albero a sinistra");
        assert!(disc(&right).x > body(&right).x + 2.0, "albero a destra");
        for pose in AccelPose::ALL {
            let grid = thumbnail(&ctx, pose, &t);
            assert!(grid.contains(&t.line), "{pose:?}: pavimento");
            let tint = t.warn.gamma_multiply(NOSE_PROP_ALPHA);
            assert!(
                grid.contains(&t.warn) || grid.contains(&tint),
                "{pose:?}: muso"
            );
        }
    }

    /// I segni si leggono nella miniatura più piccola (tessera di 44 px, 100 %):
    /// il disco dell'albero e il muso, in ogni posa, misurano almeno 3 px.
    #[test]
    fn the_marks_are_at_least_three_pixels_in_the_smallest_thumbnail() {
        let rect = Rect::from_min_size(Pos2::ZERO, Vec2::splat(44.0));
        let cam = pose_scene::thumbnail_camera(rect);
        let pr = Projector::new(&cam);
        assert!(2.0 * MAST_DISC * cam.scale >= 3.0, "disco {}", cam.scale);
        for pose in AccelPose::ALL {
            let (roll, pitch) = pose.attitude_rad();
            let att = Att::from_roll_pitch(roll, pitch);
            let pts: Vec<Pos2> = nose_points()
                .iter()
                .map(|p| pr.at(rotate(att, *p)).0)
                .collect();
            let bounds = Rect::from_points(&pts);
            assert!(
                bounds.width().max(bounds.height()) >= 3.0,
                "{pose:?}: muso {bounds:?}"
            );
        }
    }

    /// Ogni punto del drone, con i segni, sta nella sfera di `reach`: la vista
    /// della guida, fatta su quella sfera, contiene il fantasma a ogni assetto.
    #[test]
    fn the_drone_stays_in_its_sphere() {
        let r = reach();
        let rings = MOTORS.iter().flat_map(|m| prop_ring(*m, 360));
        let boxes = rectangle([PLATE_HALF; 2], PLATE_Z)
            .into_iter()
            .chain(rectangle(BATTERY_HALF, BATTERY_Z));
        let marks = nose_points().into_iter().chain(mast_points());
        for p in rings.chain(boxes).chain(marks) {
            assert!(dot(p, p).sqrt() <= r + 1e-4, "{p:?} fuori da {r}");
        }
    }

    /// L'inquadratura della guida non cambia con l'assetto, e il drone a ogni
    /// assetto (anche non di una posa, girato in rotta) sta nel riquadro.
    #[test]
    fn the_guide_view_holds_every_attitude() {
        let rect = Rect::from_min_size(Pos2::new(17.0, 40.0), Vec2::new(398.0, 210.0));
        let cam = guide_camera(rect);
        let pr = Projector::new(&cam);
        for roll in (-180..=180).step_by(20) {
            for pitch in (-90..=90).step_by(20) {
                for yaw in (0..360).step_by(45) {
                    let base = Att::from_roll_pitch(
                        (roll as f32).to_radians(),
                        (pitch as f32).to_radians(),
                    );
                    let att = turned(base, [0.0, 0.0, 1.0], f64::from(yaw).to_radians());
                    let marks = mark_points(att).into_iter().map(|p| pr.at(p).0);
                    for p in body_points(&pr, att, false).into_iter().chain(marks) {
                        assert!(rect.contains(p), "{roll} {pitch} {yaw}: {p:?}");
                    }
                }
            }
        }
        let again = guide_camera(rect);
        assert_eq!((cam.center, cam.scale), (again.center, again.scale));
    }

    /// Il fantasma è la posa ruotata dalla guida del core: coincide con
    /// l'assetto che la pagina dà al drone dal vivo (la posa composta con la più
    /// breve dalla gravità misurata a quella attesa), e l'arco parte dal fantasma
    /// e arriva sulla posa.
    #[test]
    fn the_ghost_and_the_arc_follow_the_core_guide() {
        use gc_core::calc::pose::PROCEDURE;
        use gc_core::calc::pose_guide::pose_guide;
        let cam = Camera::standard(Pos2::new(200.0, 120.0), 80.0);
        for pose in AccelPose::ALL {
            let (roll, pitch) = pose.attitude_rad();
            let target = Att::from_roll_pitch(roll, pitch);
            for other in AccelPose::ALL {
                for (k, deg) in [(0.0, 20.0), (0.6, 40.0), (1.0, 90.0)] {
                    // Una misura fra la posa e un'altra, che non sia l'opposta.
                    let e = pose.expected_mg();
                    let o = other.expected_mg();
                    if gc_core::calc::dot(e, o) < -1.0 {
                        continue;
                    }
                    let acc = std::array::from_fn(|i| e[i] * (1.0 - k) + o[i] * k + deg);
                    let g = pose_guide(Some(acc), pose, &PROCEDURE);
                    let (Some(axis), Some(angle)) = (g.axis, g.angle_deg) else {
                        continue;
                    };
                    let turn = Turn {
                        axis,
                        angle: angle.to_radians(),
                    };
                    let ghost = ghost_of(target, turn);
                    let gravity = |a: [f64; 3]| a.map(|c| -c / 1000.0);
                    let live = Att::between(gravity(acc), gravity(e)).map(|q| target.compose(&q));
                    let live = live.unwrap_or(target);
                    assert!(ghost.angle_to(&live) < 1e-3, "{pose:?} {other:?} {deg}");
                    let path = turn_path(target, turn, &cam);
                    let pr = Projector::new(&cam);
                    let tip = |att: Att| {
                        [
                            pr.at(rotate(att, [NOSE_TIP, 0.0, PLATE_Z])).0,
                            pr.at(rotate(att, [0.0, 0.0, MAST_TOP])).0,
                        ]
                    };
                    let (first, last) = (path[0], path[path.len() - 1]);
                    assert!(tip(ghost).iter().any(|p| (*p - first).length() < 1e-2));
                    assert!(tip(target).iter().any(|p| (*p - last).length() < 1e-2));
                }
            }
        }
    }
}
