//! Le maglie della scena di addestramento: il drone dal figurino, i solidi del mondo e
//! la terra, come triangoli in metri NED (la terra a `d = 0`, la quota è `-d`).
//!
//! Ogni vertice porta posizione, normale e colore. Le facce non si scartano (il
//! disegnatore non ha `cull_mode`): la normale è esplicita, quindi l'ordine dei vertici
//! di un triangolo non conta. Una normale nulla vuol dire «pezzo piatto a terra»: lo
//! shader lo illumina e lo mette in ombra come la terra, con la finitura in pianta (i
//! segni a terra, i sentieri, la strada, l'ombra del drone, i dischi delle eliche).
//!
//! La scena si compone in quattro strati, nell'ordine in cui si disegnano: la terra
//! (la griglia la fa lo shader), i solidi opachi (mondo, drone, linea a piombo),
//! l'ombra del drone (un'impronta piatta proiettata in verticale sulla terra; il drone
//! non entra nella mappa d'ombra del sole) e lo strato trasparente: i dischi delle eliche e le chiome degli alberi
//! spogli del Giardino (al 40 %). La posa del drone si applica qui, sulla CPU: la scheda
//! video riceve vertici già nel mondo e non ha matrici per oggetto.
//!
//! **Lo strato trasparente non è ordinato per profondità** (costerebbe un ordinamento a
//! ogni fotogramma): i pezzi si mescolano nell'ordine degli indici. Perché non si veda,
//! ogni pezzo ha un solo colore e nessuna luce (normale nulla): le due facce di una
//! chioma, che un raggio attraversa una dietro l'altra, danno lo stesso risultato in
//! qualunque ordine, e così la tinta non cambia col punto di vista. Il limite noto e
//! accettato: dove due pezzi di colori diversi si sovrappongono (una chioma e un disco
//! di elica, o due chiome) il colore dipende dall'ordine degli indici; nella pianta del
//! Giardino le chiome non si sovrappongono.
//!
//! **L'origine del drone è l'appoggio.** La posa del drone (`DronePose::pos`) è il
//! punto in cui i piedini toccano la terra: la maglia del drone ha l'origine nel
//! fondo della batteria (`FOOT_Z`, il punto più basso del corpo), ruota attorno a lui
//! e lì si traslata. Con `d = 0` il drone poggia sulla terra e nessun pezzo del corpo
//! finisce sotto; in volo il corpo sta pochi centimetri sopra il punto riportato
//! (`FOOT_Z * UNIT_M`, 4,7 cm). Il disegnatore non ha quote sue: è la stessa
//! semplificazione del mondo (`gc_core::training::world`, la terra tocca il
//! riferimento a `d = 0`). Solo l'asse Z del corpo, un segno e non un pezzo, esce dal
//! fondo e a terra entra nella terra, che lo nasconde.
//!
//! L'ambiente («Giardino», `gc_core::training::environment`) si disegna con gli stessi
//! pezzi: cilindri e coni dei tronchi, ellissoidi delle chiome, dei cespugli e dei globi
//! dei lampioni (6 fasce di 12 lati: 120 triangoli), blocchi dei palazzi, delle auto,
//! della panchina e della recinzione, e superfici piatte a terra per i vialetti e la
//! strada (`Solid::Prop`). Il colore di un pezzo è il suo materiale (`SceneStyle::material`),
//! e il materiale dà anche la finitura (`Finish`: grana, lastre, asfalto, mattoni con le
//! finestre) che lo shader stende sopra. Alcuni pezzi del Giardino sono vestiti da un
//! modello 3D (`gc_core::training::Dressing`, file in `models`): le auto, il cedro, la
//! conifera piccola. Al loro posto si disegna il modello, stirato nel
//! parallelepipedo dei pezzi che veste (`add_dressed`); gli urti restano quelli dei pezzi.
//!
//! Numeri del disegno che non vengono dal figurino né dal mondo («Scelta del
//! programma», solo aspetto): spessori dei bracci e degli assi, lati dei poligoni,
//! altezze dei segni a terra sopra la terra.

use std::ops::Range;

use eframe::egui::Color32;
use gc_core::figure::{
    AXIS_TIPS, BATTERY_HALF, BATTERY_Z, MOTORS, PLATE_HALF, PLATE_Z, PROP_RADIUS, PROP_Z, UNIT_M,
};
use gc_core::training::{Dressing, Material, Route, Shape, Solid, World, P3};
use glam::{Mat3, Vec3};

use super::models::{self, Baked};
use super::{DronePose, Scene, SceneStyle};
use crate::drone::Att;

/// I byte di un vertice nel buffer: posizione e normale (tre `f32` ciascuna), il
/// colore (quattro `f32`, non premoltiplicato) e la finitura (un `u32`).
pub(super) const VERTEX_BYTES: usize = 44;

/// Metà del lato della terra, in metri: oltre l'orizzonte di un occhio a pochi metri
/// d'altezza, dove la terra e il cielo si toccano sul bordo del campo visivo.
pub(super) const GROUND_HALF_M: f32 = 3000.0;
/// Un solido con una coordinata o una misura oltre questa (in metri) non si disegna:
/// i vertici resterebbero finiti ma enormi. Il mondo vero sta in 60 × 60 m (i palazzi
/// del Giardino arrivano a 59 m).
const MAX_EXTENT_M: f32 = 1.0e4;

/// Lati dei poligoni dei cilindri, dei coni e dei dischi dei solidi.
const SIDES: usize = 16;
/// Fasce (dal polo in alto a quello in basso) e lati degli ellissoidi dell'ambiente.
const ELLIPSOID_STACKS: usize = 6;
const ELLIPSOID_SIDES: usize = 12;
/// Lati degli anelli e dei dischi delle eliche.
const PROP_SIDES: usize = 32;
/// Il 40 % di opacità delle chiome degli alberi spogli (strato trasparente, come i dischi
/// delle eliche): la chioma si legge come una massa rada e si vede attraverso. Solo
/// aspetto: l'urto della chioma resta pieno (`collide::hit_ellipsoid`).
const CROWN_ALPHA: f32 = 0.4;
/// La recinzione si disegna a correnti e montanti, non come il blocco pieno che urta:
/// la quota dei due correnti in frazioni dell'altezza (0,55 m e 1,4 m su 1,5 m), la
/// mezza sezione dei correnti e dei montanti e la distanza fra i montanti, in metri.
const FENCE_RAILS: [f32; 2] = [0.37, 0.93];
const FENCE_RAIL_HALF_M: f32 = 0.03;
const FENCE_POST_HALF_M: f32 = 0.04;
const FENCE_POST_GAP_M: f32 = 2.0;
/// Lati dei perni e delle punte delle frecce.
const SMALL_SIDES: usize = 8;

/// Le quote dei segni a terra sopra la terra, in metri, in questo ordine dal basso:
/// superfici piatte dell'ambiente (2 mm), piazzola e confine (3 mm), percorso (5 mm),
/// «H» (6 mm), anello della prossima meta (7 mm), ombra (9 mm). Ognuno sta a quota
/// assoluta sulla terra, mai sopra un altro segno, e a 1 mm dal vicino: la profondità invertita di `draw` (`Depth32Float`,
/// infinito lontano) li distingue fino a decine di metri (prova WARP a 45 m).
const FLAT_LIFT_M: f32 = 0.002;
const BOUND_LIFT_M: f32 = 0.003;
const PAD_LIFT_M: f32 = 0.003;
const PATH_LIFT_M: f32 = 0.005;
const MARK_LIFT_M: f32 = 0.006;
const NEXT_LIFT_M: f32 = 0.007;
const SHADOW_LIFT_M: f32 = 0.009;
/// Larghezza della linea del percorso e dell'anello della prossima meta, in metri
/// (l'anello è più sottile di metà del suo raggio quando il raggio è piccolo).
const PATH_WIDTH_M: f32 = 0.12;
const NEXT_WIDTH_M: f32 = 0.15;
/// Larghezza della linea del confine, in metri.
const BOUND_WIDTH_M: f32 = 0.3;
/// Mezza larghezza della «H» della piazzola, mezza altezza e spessore dei tratti, in
/// frazioni del raggio.
const MARK_HALF_WIDTH: f32 = 0.35;
const MARK_HALF_HEIGHT: f32 = 0.5;
const MARK_BAR: f32 = 0.08;

/// Spessori del figurino, in unità del figurino (il braccio vale 1): metà larghezza e
/// metà altezza dei bracci, metà spessore della piastra e della batteria, raggio dei
/// perni, larghezza dell'anello dell'elica, metà spessore degli assi, lunghezza e
/// raggio della punta delle frecce.
const ARM_HALF_W: f32 = 0.06;
const ARM_HALF_H: f32 = 0.04;
const PLATE_HALF_THICK: f32 = 0.03;
const BATTERY_HALF_THICK: f32 = 0.05;
/// L'appoggio, in unità del figurino sotto il centro: il fondo della batteria, il
/// punto più basso del corpo (i piedini non hanno una misura loro nel figurino).
const FOOT_Z: f32 = BATTERY_Z + BATTERY_HALF_THICK;
const PIN_RADIUS: f32 = 0.03;
const RING_WIDTH: f32 = 0.04;
const AXIS_HALF: f32 = 0.025;
const HEAD_LENGTH: f32 = 0.18;
const HEAD_RADIUS: f32 = 0.07;
/// Il riempimento dei dischi delle eliche: il 6 % da ferme (come il figurino in linea
/// vettoriale), un disco più pieno in rotazione (le pale sfocate).
const STILL_FILL: f32 = 0.06;
const SPINNING_FILL: f32 = 0.3;

/// Metà lato delle tacche della linea a piombo e metà spessore della linea, in metri.
const TICK_HALF_M: f32 = 0.12;
const PLUMB_HALF_M: f32 = 0.012;
/// Le tacche della linea a piombo sono al più queste (una ogni metro): oltre, la
/// scena resterebbe sotto i 10 000 triangoli ma le tacche non si distinguerebbero.
const MAX_TICKS: usize = 60;

/// Un colore di egui come lo vuole il vertice: byte del tema così come sono, non
/// premoltiplicati.
pub(super) fn rgba(c: Color32) -> [f32; 4] {
    c.to_srgba_unmultiplied().map(|b| f32::from(b) / 255.0)
}

/// La finitura di una superficie illuminata: il disegno che lo shader le stende sopra
/// il colore (`shader.wgsl`, `finished`), dalle coordinate del mondo. Solo aspetto; un
/// pezzo piatto (normale nulla) la prende in pianta.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub(super) enum Finish {
    /// Il colore com'è: il drone, i solidi degli esercizi, le auto.
    #[default]
    Plain,
    /// Una grana leggera: legno, fogliame, vernice, recinzione, piante, foglie secche,
    /// terra rossa.
    Grain,
    /// Pietra a opus incertum: lastre irregolari con le fughe chiare.
    Stone,
    /// Asfalto, a grana fitta.
    Asphalt,
    /// Mattoni con le finestre dei piani sulle pareti, incorniciate di bianco.
    Brick,
    /// Intonaco con le finestre dei piani sulle pareti, incorniciate di bianco.
    Plaster,
}

impl Finish {
    /// La finitura di un materiale dell'ambiente.
    pub(super) fn of(m: Material) -> Finish {
        match m {
            Material::Stone => Finish::Stone,
            Material::Asphalt => Finish::Asphalt,
            Material::Brick => Finish::Brick,
            Material::Plaster => Finish::Plaster,
            Material::Glow => Finish::Plain,
            Material::Wood
            | Material::Leaf
            | Material::Bare
            | Material::Conifer
            | Material::Gold
            | Material::Purple
            | Material::Fence
            | Material::Rail
            | Material::Litter
            | Material::Clay
            | Material::Paint => Finish::Grain,
        }
    }

    /// Il numero che lo shader legge (`FINISH_*` in `shader.wgsl`).
    fn code(self) -> u32 {
        match self {
            Finish::Plain => 0,
            Finish::Grain => 1,
            Finish::Stone => 2,
            Finish::Asphalt => 3,
            Finish::Brick => 4,
            Finish::Plaster => 5,
        }
    }
}

/// Un vertice: posizione, normale (nulla = pezzo piatto a terra), colore e finitura.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct Vertex {
    pub pos: Vec3,
    pub normal: Vec3,
    pub color: [f32; 4],
    pub finish: Finish,
}

impl Vertex {
    /// I `VERTEX_BYTES` byte del vertice, in little endian.
    pub(super) fn write(&self, out: &mut Vec<u8>) {
        let (pos, normal) = (self.pos.to_array(), self.normal.to_array());
        for f in pos.iter().chain(&normal).chain(&self.color) {
            out.extend_from_slice(&f.to_le_bytes());
        }
        out.extend_from_slice(&self.finish.code().to_le_bytes());
    }
}

/// Una maglia: vertici e triangoli (tre indici ciascuno).
#[derive(Debug, Clone, Default, PartialEq)]
pub(super) struct Mesh {
    pub vertices: Vec<Vertex>,
    pub indices: Vec<u32>,
}

impl Mesh {
    /// Quanti triangoli.
    #[cfg(test)]
    pub(super) fn triangles(&self) -> usize {
        self.indices.len() / 3
    }

    /// Il parallelepipedo che contiene i vertici, `None` se la maglia è vuota.
    pub(super) fn bounds(&self) -> Option<(Vec3, Vec3)> {
        let first = self.vertices.first()?.pos;
        Some(
            self.vertices
                .iter()
                .fold((first, first), |(lo, hi), v| (lo.min(v.pos), hi.max(v.pos))),
        )
    }

    /// Accoda `other`.
    pub(super) fn append(&mut self, other: &Mesh) {
        let base = self.vertices.len() as u32;
        self.vertices.extend_from_slice(&other.vertices);
        self.indices.extend(other.indices.iter().map(|i| base + i));
    }

    /// Ogni posizione passa per `f` (le normali restano: serve solo a trasformazioni
    /// che non le cambiano, o a un'ombra, che non ne ha).
    fn map_positions(&mut self, f: impl Fn(Vec3) -> Vec3) {
        for v in &mut self.vertices {
            v.pos = f(v.pos);
        }
    }

    /// La maglia portata dal riferimento del corpo al mondo (`Body`); le normali
    /// ruotano.
    fn placed(&self, body: &Body) -> Mesh {
        let mut out = self.clone();
        for v in &mut out.vertices {
            v.pos = body.point(v.pos);
            v.normal = body.rotation * v.normal;
        }
        out
    }

    fn vertex(&mut self, pos: Vec3, normal: Vec3, color: [f32; 4]) -> u32 {
        self.vertices.push(Vertex {
            pos,
            normal,
            color,
            finish: Finish::Plain,
        });
        (self.vertices.len() - 1) as u32
    }

    fn triangle(&mut self, a: u32, b: u32, c: u32) {
        self.indices.extend([a, b, c]);
    }

    /// Un quadrilatero piatto (i quattro angoli in giro).
    fn quad(&mut self, corners: [Vec3; 4], normal: Vec3, color: [f32; 4]) {
        let [a, b, c, d] = corners.map(|p| self.vertex(p, normal, color));
        self.triangle(a, b, c);
        self.triangle(a, c, d);
    }

    /// Un parallelepipedo: il centro e i tre semiassi (vettori).
    fn cuboid(&mut self, center: Vec3, half: [Vec3; 3], color: [f32; 4]) {
        for axis in 0..3 {
            let n = half[axis].normalize_or_zero();
            let (u, v) = (half[(axis + 1) % 3], half[(axis + 2) % 3]);
            for sign in [1.0, -1.0] {
                let c = center + half[axis] * sign;
                self.quad(
                    [c - u - v, c + u - v, c + u + v, c - u + v],
                    n * sign,
                    color,
                );
            }
        }
    }

    /// Una trave fra due punti, di sezione `2 * half_w` per `2 * half_h`, con il lato
    /// largo perpendicolare a `up` (il riferimento dell'alto).
    fn beam(&mut self, a: Vec3, b: Vec3, half_w: f32, half_h: f32, up: Vec3, color: [f32; 4]) {
        let along = (b - a) / 2.0;
        let side = along.cross(up).normalize_or_zero() * half_w;
        let side = if side == Vec3::ZERO {
            along.any_orthonormal_vector() * half_w
        } else {
            side
        };
        let high = side.cross(along).normalize_or_zero() * half_h;
        self.cuboid((a + b) / 2.0, [along, side, high], color);
    }

    /// Una superficie di rivoluzione fra due cerchi: `base` e `top` sono i centri,
    /// `r0` e `r1` i raggi; le normali sono quelle del fianco (radiali, con la pendenza).
    fn frustum(&mut self, base: Vec3, top: Vec3, r0: f32, r1: f32, sides: usize, color: [f32; 4]) {
        let axis = top - base;
        let dir = axis.normalize_or_zero();
        if dir == Vec3::ZERO {
            return;
        }
        let (u, v) = dir.any_orthonormal_pair();
        let slope = (r0 - r1) / axis.length();
        let first = self.vertices.len() as u32;
        for i in 0..sides {
            let a = std::f32::consts::TAU * i as f32 / sides as f32;
            let radial = u * a.cos() + v * a.sin();
            let normal = (radial + dir * slope).normalize_or_zero();
            self.vertex(base + radial * r0, normal, color);
            self.vertex(top + radial * r1, normal, color);
        }
        for i in 0..sides as u32 {
            let j = (i + 1) % sides as u32;
            let (b0, t0, b1, t1) = (
                first + 2 * i,
                first + 2 * i + 1,
                first + 2 * j,
                first + 2 * j + 1,
            );
            self.triangle(b0, t0, t1);
            self.triangle(b0, t1, b1);
        }
    }

    /// Un disco: il centro, l'asse (la normale se `lit`, altrimenti il disco non si
    /// illumina) e il raggio.
    fn disc(
        &mut self,
        center: Vec3,
        axis: Vec3,
        lit: bool,
        radius: f32,
        sides: usize,
        color: [f32; 4],
    ) {
        let axis = axis.normalize_or_zero();
        let normal = if lit { axis } else { Vec3::ZERO };
        let (u, v) = axis.any_orthonormal_pair();
        let c = self.vertex(center, normal, color);
        let first = self.vertices.len() as u32;
        for i in 0..sides {
            let a = std::f32::consts::TAU * i as f32 / sides as f32;
            self.vertex(center + (u * a.cos() + v * a.sin()) * radius, normal, color);
        }
        for i in 0..sides as u32 {
            self.triangle(c, first + i, first + (i + 1) % sides as u32);
        }
    }

    /// Un anello piatto fra due raggi, come `disc` per l'asse e la luce.
    #[allow(
        clippy::too_many_arguments,
        reason = "centro, asse, luce, due raggi, lati e colore: sono tutti numeri di un anello e una struct d'appoggio ne ripeterebbe i nomi"
    )]
    fn ring(
        &mut self,
        center: Vec3,
        axis: Vec3,
        lit: bool,
        inner: f32,
        outer: f32,
        sides: usize,
        color: [f32; 4],
    ) {
        let axis = axis.normalize_or_zero();
        let normal = if lit { axis } else { Vec3::ZERO };
        let (u, v) = axis.any_orthonormal_pair();
        let first = self.vertices.len() as u32;
        for i in 0..sides {
            let a = std::f32::consts::TAU * i as f32 / sides as f32;
            let radial = u * a.cos() + v * a.sin();
            self.vertex(center + radial * inner, normal, color);
            self.vertex(center + radial * outer, normal, color);
        }
        for i in 0..sides as u32 {
            let j = (i + 1) % sides as u32;
            let (i0, o0, i1, o1) = (
                first + 2 * i,
                first + 2 * i + 1,
                first + 2 * j,
                first + 2 * j + 1,
            );
            self.triangle(i0, o0, o1);
            self.triangle(i0, o1, i1);
        }
    }

    /// Un ellissoide: il centro e i tre semiassi (in questo riferimento: nord, est e
    /// giù), a fasce dal polo in alto (verso -Z) a quello in basso, con i poli di un
    /// solo vertice. La normale è il gradiente (`punto / semiasse²`): liscia come in una
    /// sfera. Quello che starebbe sotto la terra (`z > 0`) si appiattisce sulla terra:
    /// un cespuglio con il centro a terra è una cupola e la metà sotto non si vede.
    fn ellipsoid(&mut self, center: Vec3, radii: Vec3, color: [f32; 4]) {
        let (stacks, sides) = (ELLIPSOID_STACKS, ELLIPSOID_SIDES);
        let vertex = |m: &mut Mesh, theta: f32, phi: f32| {
            let (st, ct) = theta.sin_cos();
            let (sp, cp) = phi.sin_cos();
            let unit = Vec3::new(st * cp, st * sp, -ct);
            let pos = center + unit * radii;
            m.vertex(
                Vec3::new(pos.x, pos.y, pos.z.min(0.0)),
                (unit / radii).normalize_or_zero(),
                color,
            )
        };
        let top = vertex(self, 0.0, 0.0);
        let first = self.vertices.len() as u32;
        for i in 1..stacks {
            let theta = std::f32::consts::PI * i as f32 / stacks as f32;
            for j in 0..sides {
                let phi = std::f32::consts::TAU * j as f32 / sides as f32;
                vertex(self, theta, phi);
            }
        }
        let bottom = vertex(self, std::f32::consts::PI, 0.0);
        let sides32 = sides as u32;
        let ring = |i: usize, j: u32| first + (i * sides) as u32 + j % sides32;
        for j in 0..sides32 {
            self.triangle(top, ring(0, j), ring(0, j + 1));
            self.triangle(bottom, ring(stacks - 2, j + 1), ring(stacks - 2, j));
        }
        for i in 0..stacks - 2 {
            for j in 0..sides32 {
                let (a, b, c, d) = (
                    ring(i, j),
                    ring(i, j + 1),
                    ring(i + 1, j + 1),
                    ring(i + 1, j),
                );
                self.triangle(a, b, c);
                self.triangle(a, c, d);
            }
        }
    }

    /// Un cilindro pieno con il tappo in cima.
    fn cylinder(&mut self, base: Vec3, top: Vec3, radius: f32, sides: usize, color: [f32; 4]) {
        self.frustum(base, top, radius, radius, sides, color);
        self.disc(top, top - base, true, radius, sides, color);
    }

    /// Un cono con il tappo alla base.
    fn cone(&mut self, base: Vec3, apex: Vec3, radius: f32, sides: usize, color: [f32; 4]) {
        self.frustum(base, apex, radius, 0.0, sides, color);
        self.disc(base, base - apex, true, radius, sides, color);
    }
}

/// Il drone del figurino, in metri nel riferimento del corpo (NED: X avanti, Y a
/// destra, Z in basso), a pezzi: i numeri sono quelli di `gc_core::figure` per
/// `UNIT_M`, i ruoli di colore quelli di `DroneStyle::live` (corpo e asse X nel
/// colore del testo, piastra nel pannello, assi minori nel testo 2).
#[derive(Debug, Clone, PartialEq)]
pub(super) struct Figurine {
    pub plate: Mesh,
    pub battery: Mesh,
    pub arms: Mesh,
    /// I perni dal braccio all'elica.
    pub pins: Mesh,
    /// Gli anelli delle eliche.
    pub rings: Mesh,
    /// Gli assi del corpo con la punta a freccia; X è il muso.
    pub axes: Mesh,
    /// I dischi trasparenti delle eliche.
    pub glass: Mesh,
    /// L'impronta piatta per l'ombra: piastra, batteria, bracci e anelli, senza
    /// sovrapposizioni.
    pub footprint: Mesh,
}

impl Figurine {
    /// Il figurino nei colori di `style`, con le eliche in rotazione o ferme.
    pub(super) fn new(style: &SceneStyle, props_spinning: bool) -> Figurine {
        let b = |x: f32, y: f32, z: f32| Vec3::new(x, y, z) * UNIT_M;
        let body = rgba(style.body);
        let minor = rgba(style.minor);
        let plate_color = rgba(style.plate);
        let shadow = rgba(style.shadow);
        let up = Vec3::NEG_Z;
        let mut f = Figurine {
            plate: Mesh::default(),
            battery: Mesh::default(),
            arms: Mesh::default(),
            pins: Mesh::default(),
            rings: Mesh::default(),
            axes: Mesh::default(),
            glass: Mesh::default(),
            footprint: Mesh::default(),
        };
        f.plate.cuboid(
            b(0.0, 0.0, PLATE_Z),
            [
                b(PLATE_HALF, 0.0, 0.0),
                b(0.0, PLATE_HALF, 0.0),
                b(0.0, 0.0, PLATE_HALF_THICK),
            ],
            plate_color,
        );
        f.battery.cuboid(
            b(0.0, 0.0, BATTERY_Z),
            [
                b(BATTERY_HALF[0], 0.0, 0.0),
                b(0.0, BATTERY_HALF[1], 0.0),
                b(0.0, 0.0, BATTERY_HALF_THICK),
            ],
            body,
        );
        let corner = PLATE_HALF / MOTORS[0][0];
        let fill = if props_spinning {
            SPINNING_FILL
        } else {
            STILL_FILL
        };
        let mut glass = body;
        glass[3] = fill;
        for m in MOTORS {
            let from = b(m[0] * corner, m[1] * corner, 0.0);
            let motor = b(m[0], m[1], 0.0);
            f.arms.beam(
                from,
                motor,
                ARM_HALF_W * UNIT_M,
                ARM_HALF_H * UNIT_M,
                up,
                body,
            );
            f.pins.cylinder(
                motor,
                b(m[0], m[1], PROP_Z),
                PIN_RADIUS * UNIT_M,
                SMALL_SIDES,
                body,
            );
            let hub = b(m[0], m[1], PROP_Z);
            f.rings.ring(
                hub,
                up,
                true,
                (PROP_RADIUS - RING_WIDTH) * UNIT_M,
                PROP_RADIUS * UNIT_M,
                PROP_SIDES,
                body,
            );
            f.glass.disc(
                hub,
                up,
                false,
                (PROP_RADIUS - RING_WIDTH) * UNIT_M,
                PROP_SIDES,
                glass,
            );
            // L'impronta: la stessa figura vista dall'alto, piatta; il braccio si ferma
            // al bordo interno dell'anello, per non scurire due volte lo stesso punto.
            let dir = (motor - from).normalize_or_zero();
            let side = dir.cross(Vec3::Z) * ARM_HALF_W * UNIT_M;
            let end = motor - dir * (PROP_RADIUS - RING_WIDTH) * UNIT_M;
            f.footprint.quad(
                [from - side, from + side, end + side, end - side],
                Vec3::ZERO,
                shadow,
            );
            f.footprint.ring(
                motor,
                Vec3::Z,
                false,
                (PROP_RADIUS - RING_WIDTH) * UNIT_M,
                PROP_RADIUS * UNIT_M,
                PROP_SIDES,
                shadow,
            );
        }
        let flat = |half: [f32; 2], z: f32| {
            [
                b(-half[0], -half[1], z),
                b(half[0], -half[1], z),
                b(half[0], half[1], z),
                b(-half[0], half[1], z),
            ]
        };
        f.footprint
            .quad(flat([PLATE_HALF; 2], 0.0), Vec3::ZERO, shadow);
        // La batteria è più lunga della piastra: ne escono due teste, davanti e dietro.
        for sign in [-1.0, 1.0] {
            let (x0, x1) = (sign * PLATE_HALF, sign * BATTERY_HALF[0]);
            f.footprint.quad(
                [
                    b(x0, -BATTERY_HALF[1], 0.0),
                    b(x1, -BATTERY_HALF[1], 0.0),
                    b(x1, BATTERY_HALF[1], 0.0),
                    b(x0, BATTERY_HALF[1], 0.0),
                ],
                Vec3::ZERO,
                shadow,
            );
        }
        for (tip, color) in [
            (AXIS_TIPS[0], body),
            (AXIS_TIPS[1], minor),
            (AXIS_TIPS[2], minor),
        ] {
            let tip = b(tip[0], tip[1], tip[2]);
            let dir = tip.normalize_or_zero();
            let neck = tip - dir * HEAD_LENGTH * UNIT_M;
            let reference = if dir.abs().dot(Vec3::Z) > 0.9 {
                Vec3::X
            } else {
                Vec3::Z
            };
            f.axes.beam(
                Vec3::ZERO,
                neck,
                AXIS_HALF * UNIT_M,
                AXIS_HALF * UNIT_M,
                reference,
                color,
            );
            f.axes
                .cone(neck, tip, HEAD_RADIUS * UNIT_M, SMALL_SIDES, color);
        }
        f
    }

    /// I pezzi opachi, tutti insieme.
    fn solid(&self) -> Mesh {
        let mut m = Mesh::default();
        for part in [
            &self.plate,
            &self.battery,
            &self.arms,
            &self.pins,
            &self.rings,
            &self.axes,
        ] {
            m.append(part);
        }
        m
    }
}

/// I quattro strati della scena, nell'ordine in cui si disegnano.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Layer {
    /// La terra: la griglia la fa lo shader.
    Ground,
    /// I solidi del mondo, il drone e la linea a piombo.
    Opaque,
    /// L'ombra del drone sulla terra.
    Shadow,
    /// I dischi trasparenti delle eliche e le chiome degli alberi (unlit, un solo colore
    /// per pezzo: l'ordine di sovrapposizione non conta, vedi il doc del modulo).
    Glass,
}

/// Le maglie di una scena, per strato.
#[derive(Debug, Clone, Default, PartialEq)]
pub(super) struct SceneMeshes {
    pub ground: Mesh,
    pub opaque: Mesh,
    pub shadow: Mesh,
    /// Lo strato trasparente: i dischi delle eliche e le chiome degli alberi spogli.
    pub glass: Mesh,
    /// Quante tacche ha la linea a piombo (una ogni metro di quota): solo le prove
    /// la leggono.
    #[cfg(test)]
    pub plumb_ticks: usize,
}

impl SceneMeshes {
    /// I triangoli di tutta la scena.
    #[cfg(test)]
    pub(super) fn triangles(&self) -> usize {
        self.draws().iter().map(|(_, m)| m.triangles()).sum()
    }

    /// Gli strati da disegnare, in ordine: quelli vuoti non ci sono.
    pub(super) fn draws(&self) -> Vec<(Layer, &Mesh)> {
        [
            (Layer::Ground, &self.ground),
            (Layer::Opaque, &self.opaque),
            (Layer::Shadow, &self.shadow),
            (Layer::Glass, &self.glass),
        ]
        .into_iter()
        .filter(|(_, m)| !m.indices.is_empty())
        .collect()
    }

    /// Le maglie di tutti i vertici in un solo elenco con gli indici dei quattro
    /// strati: `(vertici, indici, intervalli per strato)`; gli indici di ogni strato
    /// puntano ai vertici dell'elenco intero.
    pub(super) fn packed(&self) -> (Mesh, Vec<(Layer, Range<u32>)>) {
        let mut all = Mesh::default();
        let mut ranges = Vec::new();
        for (layer, mesh) in self.draws() {
            let start = all.indices.len() as u32;
            all.append(mesh);
            ranges.push((layer, start..all.indices.len() as u32));
        }
        (all, ranges)
    }
}

/// Le maglie di `scene`. Mai un panico: un solido non valido o enorme, una posa non
/// finita, un confine non valido non si disegnano.
pub(super) fn build(scene: &Scene) -> SceneMeshes {
    let style = &scene.style;
    let mut out = SceneMeshes::default();
    out.ground.quad(
        [
            Vec3::new(-GROUND_HALF_M, -GROUND_HALF_M, 0.0),
            Vec3::new(GROUND_HALF_M, -GROUND_HALF_M, 0.0),
            Vec3::new(GROUND_HALF_M, GROUND_HALF_M, 0.0),
            Vec3::new(-GROUND_HALF_M, GROUND_HALF_M, 0.0),
        ],
        Vec3::ZERO,
        rgba(style.ground),
    );
    // I modelli che vestono i pezzi del mondo (il Giardino): un vestito vale se tutti
    // i suoi pezzi sono nel mondo e il modello si legge; i pezzi vestiti non si
    // disegnano.
    let dressed: Vec<(&Dressing, &Baked)> = models::garden()
        .iter()
        .filter(|d| d.covers.iter().all(|c| scene.world.solids.contains(c)))
        .filter_map(|d| models::baked(d.model).map(|b| (d, b)))
        .collect();
    for solid in &scene.world.solids {
        if dressed.iter().any(|(d, _)| d.covers.contains(solid)) {
            continue;
        }
        // Le chiome vanno nello strato trasparente, tutto il resto in quello opaco.
        let layer = if solid.is_crown() {
            &mut out.glass
        } else {
            &mut out.opaque
        };
        add_solid(layer, solid, style);
    }
    for (dressing, baked) in dressed {
        add_dressed(&mut out.opaque, dressing, baked, style);
    }
    add_bound(&mut out.opaque, scene.world, style);
    if let Some(route) = scene.route {
        add_route(&mut out.opaque, route, style);
    }
    if let Some(pose) = scene.drone.as_ref().filter(|p| pose_is_drawable(p)) {
        add_drone(&mut out, pose, style);
    }
    out
}

/// Il modello di `dressing` nel parallelepipedo dei pezzi che veste, cioè quello dei
/// pezzi come si disegnerebbero; nulla se nessun pezzo si può disegnare.
fn add_dressed(mesh: &mut Mesh, dressing: &Dressing, baked: &Baked, style: &SceneStyle) {
    let mut covers = Mesh::default();
    for c in &dressing.covers {
        add_solid(&mut covers, c, style);
    }
    if let Some((lo, hi)) = covers.bounds() {
        mesh.append(&baked.fit(lo, hi, style));
    }
}

/// Un punto del mondo come vettore.
fn at(p: P3) -> Vec3 {
    Vec3::new(p.n, p.e, p.d)
}

/// Vero se il solido si può disegnare: valido e dentro i limiti di `MAX_EXTENT_M`.
fn solid_is_drawable(solid: &Solid) -> bool {
    let small = |v: &[f32]| v.iter().all(|x| x.abs() <= MAX_EXTENT_M);
    solid.is_valid()
        && match *solid {
            Solid::Pad { at, radius } => small(&[at.n, at.e, at.d, radius]),
            Solid::Cone { at, radius, height } | Solid::Pole { at, radius, height } => {
                small(&[at.n, at.e, at.d, radius, height])
            }
            Solid::Gate {
                at,
                width,
                height,
                bar,
                ..
            } => small(&[at.n, at.e, at.d, width, height, bar]),
            Solid::Prop { shape, .. } => match shape {
                Shape::Cylinder { at, radius, height } | Shape::Cone { at, radius, height } => {
                    small(&[at.n, at.e, at.d, radius, height])
                }
                Shape::Ellipsoid { at, radii } => {
                    small(&[at.n, at.e, at.d, radii[0], radii[1], radii[2]])
                }
                Shape::Block {
                    at, half, height, ..
                } => small(&[at.n, at.e, at.d, half[0], half[1], height]),
                Shape::Flat { at, half, .. } => small(&[at.n, at.e, at.d, half[0], half[1]]),
                Shape::Patch { at, radius } => small(&[at.n, at.e, at.d, radius]),
            },
        }
}

fn add_solid(mesh: &mut Mesh, solid: &Solid, style: &SceneStyle) {
    if !solid_is_drawable(solid) {
        return;
    }
    match *solid {
        Solid::Pad { at: c, radius } => {
            let base = at(c) + Vec3::new(0.0, 0.0, -PAD_LIFT_M);
            mesh.disc(
                base,
                Vec3::NEG_Z,
                false,
                radius,
                PROP_SIDES,
                rgba(style.pad),
            );
            // La «H», con il lato lungo a nord.
            let mark = rgba(style.pad_mark);
            // La «H» sta a quota assoluta sopra la terra (6 mm), non sopra la piazzola.
            let on_mark = at(c) + Vec3::new(0.0, 0.0, -MARK_LIFT_M);
            let (hw, hh, bar) = (
                MARK_HALF_WIDTH * radius,
                MARK_HALF_HEIGHT * radius,
                MARK_BAR * radius,
            );
            let rect = |n0: f32, n1: f32, e0: f32, e1: f32| {
                [
                    on_mark + Vec3::new(n0, e0, 0.0),
                    on_mark + Vec3::new(n1, e0, 0.0),
                    on_mark + Vec3::new(n1, e1, 0.0),
                    on_mark + Vec3::new(n0, e1, 0.0),
                ]
            };
            mesh.quad(rect(-hh, hh, -hw, -hw + bar), Vec3::ZERO, mark);
            mesh.quad(rect(-hh, hh, hw - bar, hw), Vec3::ZERO, mark);
            mesh.quad(rect(-bar / 2.0, bar / 2.0, -hw, hw), Vec3::ZERO, mark);
        }
        Solid::Cone {
            at: c,
            radius,
            height,
        } => {
            let base = at(c);
            mesh.cone(
                base,
                base + Vec3::new(0.0, 0.0, -height),
                radius,
                SIDES,
                rgba(style.cone),
            );
        }
        Solid::Pole {
            at: c,
            radius,
            height,
        } => {
            let base = at(c);
            mesh.cylinder(
                base,
                base + Vec3::new(0.0, 0.0, -height),
                radius,
                SIDES,
                rgba(style.pole),
            );
        }
        Solid::Gate {
            at: c,
            yaw,
            width,
            height,
            bar,
        } => {
            // Il riferimento della porta di `collide::hit_gate`: `u` laterale, `w`
            // lungo l'attraversamento, `z` in alto; le travi stanno fuori
            // dall'apertura.
            let (s, co) = yaw.sin_cos();
            let across = Vec3::new(-s, co, 0.0);
            let along = Vec3::new(co, s, 0.0);
            let (w2, h2, b) = (width / 2.0, height / 2.0, bar);
            let beam = |u: [f32; 2], z: [f32; 2]| {
                let (cu, cz) = ((u[0] + u[1]) / 2.0, (z[0] + z[1]) / 2.0);
                let center = at(c) + across * cu + Vec3::new(0.0, 0.0, -cz);
                let half = [
                    across * ((u[1] - u[0]) / 2.0),
                    along * (b / 2.0),
                    Vec3::new(0.0, 0.0, (z[1] - z[0]) / 2.0),
                ];
                (center, half)
            };
            for (u, z) in [
                ([-w2 - b, -w2], [-h2 - b, h2 + b]),
                ([w2, w2 + b], [-h2 - b, h2 + b]),
                ([-w2 - b, w2 + b], [h2, h2 + b]),
                ([-w2 - b, w2 + b], [-h2 - b, -h2]),
            ] {
                let (center, half) = beam(u, z);
                mesh.cuboid(center, half, rgba(style.gate));
            }
        }
        Solid::Prop { shape, material } => {
            let mut color = rgba(style.material(material));
            let first = mesh.vertices.len();
            if solid.is_crown() {
                color[3] = CROWN_ALPHA;
            }
            add_prop(mesh, shape, material, color);
            for v in &mut mesh.vertices[first..] {
                v.finish = Finish::of(material);
            }
            if solid.is_crown() {
                // Senza luce: le due facce della chioma hanno lo stesso colore e l'ordine
                // con cui si mescolano non si vede (doc del modulo).
                for v in &mut mesh.vertices[first..] {
                    v.normal = Vec3::ZERO;
                }
            }
        }
    }
}

/// Un pezzo dell'ambiente nel colore del suo materiale.
fn add_prop(mesh: &mut Mesh, shape: Shape, material: Material, color: [f32; 4]) {
    // Il riferimento di un blocco e di una superficie (come `collide::hit_block`): il
    // lato «lungo» nella direzione `yaw`, quello «di traverso» le sta a destra.
    let axes = |yaw: f32| {
        let (s, c) = yaw.sin_cos();
        (Vec3::new(c, s, 0.0), Vec3::new(-s, c, 0.0))
    };
    match shape {
        Shape::Cylinder {
            at: c,
            radius,
            height,
        } => {
            let base = at(c);
            mesh.cylinder(
                base,
                base + Vec3::new(0.0, 0.0, -height),
                radius,
                SIDES,
                color,
            );
        }
        Shape::Cone {
            at: c,
            radius,
            height,
        } => {
            let base = at(c);
            mesh.cone(
                base,
                base + Vec3::new(0.0, 0.0, -height),
                radius,
                SIDES,
                color,
            );
        }
        Shape::Ellipsoid { at: c, radii } => mesh.ellipsoid(at(c), Vec3::from(radii), color),
        Shape::Block {
            at: c,
            yaw,
            half,
            height,
        } => {
            let (along, across) = axes(yaw);
            if matches!(material, Material::Fence | Material::Rail) {
                add_fence(mesh, at(c), (along, across), (half[0], height), color);
                return;
            }
            mesh.cuboid(
                at(c) + Vec3::new(0.0, 0.0, -height / 2.0),
                [
                    along * half[0],
                    across * half[1],
                    Vec3::new(0.0, 0.0, -height / 2.0),
                ],
                color,
            );
        }
        Shape::Patch { at: c, radius } => mesh.disc(
            at(c) + Vec3::new(0.0, 0.0, -FLAT_LIFT_M),
            Vec3::NEG_Z,
            false,
            radius,
            SIDES,
            color,
        ),
        Shape::Flat { at: c, yaw, half } => {
            let (along, across) = axes(yaw);
            let centre = at(c) + Vec3::new(0.0, 0.0, -FLAT_LIFT_M);
            let (a, b) = (along * half[0], across * half[1]);
            mesh.quad(
                [
                    centre - a - b,
                    centre + a - b,
                    centre + a + b,
                    centre - a + b,
                ],
                Vec3::ZERO,
                color,
            );
        }
    }
}

/// Una recinzione o una ringhiera: due correnti lunghi quanto il tratto e un montante ogni
/// `FENCE_POST_GAP_M` circa (in celle uguali, il montante al centro di ogni cella), al
/// posto del blocco pieno dell'urto. `base` è il centro della base, `(along, across)` il
/// riferimento del blocco, `half_len` la mezza lunghezza e `height` l'altezza.
fn add_fence(
    mesh: &mut Mesh,
    base: Vec3,
    (along, across): (Vec3, Vec3),
    (half_len, height): (f32, f32),
    color: [f32; 4],
) {
    let up = Vec3::new(0.0, 0.0, -1.0);
    for frac in FENCE_RAILS {
        mesh.cuboid(
            base + up * (height * frac),
            [
                along * half_len,
                across * FENCE_RAIL_HALF_M,
                up * FENCE_RAIL_HALF_M,
            ],
            color,
        );
    }
    let posts = ((2.0 * half_len / FENCE_POST_GAP_M).round() as usize).max(1);
    let cell = 2.0 * half_len / posts as f32;
    for k in 0..posts {
        let x = -half_len + cell * (k as f32 + 0.5);
        mesh.cuboid(
            base + along * x + up * (height / 2.0),
            [
                along * FENCE_POST_HALF_M,
                across * FENCE_POST_HALF_M,
                up * (height / 2.0),
            ],
            color,
        );
    }
}

/// La linea del confine: quattro nastri a terra attorno al quadrato.
fn add_bound(mesh: &mut Mesh, world: &World, style: &SceneStyle) {
    let half = world.bound_half;
    if !(half.is_finite() && half > 0.0 && half <= MAX_EXTENT_M) {
        return;
    }
    let (inner, outer) = (half - BOUND_WIDTH_M / 2.0, half + BOUND_WIDTH_M / 2.0);
    let z = -BOUND_LIFT_M;
    let color = rgba(style.bound);
    for (n0, n1, e0, e1) in [
        (-outer, outer, -outer, -inner),
        (-outer, outer, inner, outer),
        (-outer, -inner, -inner, inner),
        (inner, outer, -inner, inner),
    ] {
        mesh.quad(
            [
                Vec3::new(n0, e0, z),
                Vec3::new(n1, e0, z),
                Vec3::new(n1, e1, z),
                Vec3::new(n0, e1, z),
            ],
            Vec3::ZERO,
            color,
        );
    }
}

/// La linea del percorso a terra (nastri fra due punti consecutivi, con le testate
/// quadre perché i giunti non lascino buchi) e l'anello della prossima meta.
/// Punti o raggi non finiti, o oltre `MAX_EXTENT_M`, non si disegnano.
fn add_route(mesh: &mut Mesh, route: &Route, style: &SceneStyle) {
    let ok = |p: [f32; 2]| p.iter().all(|x| x.is_finite() && x.abs() <= MAX_EXTENT_M);
    let ground = |p: [f32; 2], lift: f32| Vec3::new(p[0], p[1], -lift);
    let color = rgba(style.path);
    let half = PATH_WIDTH_M / 2.0;
    for w in route.path.windows(2) {
        let (a, b) = (ground(w[0], PATH_LIFT_M), ground(w[1], PATH_LIFT_M));
        if !(ok(w[0]) && ok(w[1])) {
            continue;
        }
        let dir = (b - a).normalize_or_zero();
        let side = Vec3::new(-dir.y, dir.x, 0.0) * half;
        let (a, b) = (a - dir * half, b + dir * half);
        mesh.quad([a - side, b - side, b + side, a + side], Vec3::ZERO, color);
    }
    if let Some(next) = route.next.filter(|m| ok(m.at) && m.radius.is_finite()) {
        if next.radius > 0.0 && next.radius <= MAX_EXTENT_M {
            let width = NEXT_WIDTH_M.min(next.radius / 2.0);
            mesh.ring(
                ground(next.at, NEXT_LIFT_M),
                Vec3::NEG_Z,
                false,
                next.radius - width,
                next.radius,
                PROP_SIDES,
                rgba(style.next),
            );
        }
    }
}

/// Dove sta il corpo del drone nel mondo: la rotazione dal riferimento del corpo a
/// quello NED, il punto del corpo che sta nell'appoggio (`pivot`, in metri nel
/// riferimento del corpo: il fondo della batteria) e dove sta l'appoggio nel mondo.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct Body {
    pub rotation: Mat3,
    pivot: Vec3,
    at: Vec3,
}

impl Body {
    /// Il corpo di una posa. `Att` è per righe (corpo → mondo, `Att::apply`); glam
    /// vuole le colonne: la trasposta rimette a posto, quindi `rotation * v` è
    /// `att.apply(v)`.
    pub(super) fn of(pose: &DronePose) -> Body {
        Body {
            rotation: rotation_of(&pose.att),
            pivot: Vec3::new(0.0, 0.0, FOOT_Z * UNIT_M),
            at: at(pose.pos),
        }
    }

    /// Un punto del corpo, nel mondo: ruota attorno all'appoggio e si porta in `pos`.
    pub(super) fn point(&self, p: Vec3) -> Vec3 {
        self.rotation * (p - self.pivot) + self.at
    }
}

/// La rotazione di un assetto come matrice di glam.
fn rotation_of(att: &Att) -> Mat3 {
    Mat3::from_cols_array_2d(&att.0).transpose()
}

/// Posa nota, finita e con una matrice finita.
fn pose_is_drawable(p: &DronePose) -> bool {
    p.pos.is_finite() && p.att.0.iter().flatten().all(|x| x.is_finite())
}

fn add_drone(out: &mut SceneMeshes, pose: &DronePose, style: &SceneStyle) {
    let figurine = Figurine::new(style, pose.props_spinning);
    let body = Body::of(pose);
    let centre = at(pose.pos);
    out.opaque.append(&figurine.solid().placed(&body));
    out.glass.append(&figurine.glass.placed(&body));
    // L'ombra: l'impronta del corpo schiacciata sulla terra lungo la verticale, un
    // pelo sopra di lei.
    let mut shadow = figurine.footprint.placed(&body);
    shadow.map_positions(|p| Vec3::new(p.x, p.y, -SHADOW_LIFT_M));
    out.shadow.append(&shadow);
    add_plumb(out, centre, style);
}

/// La linea a piombo dal drone alla terra, con una tacca ogni metro di quota.
fn add_plumb(out: &mut SceneMeshes, centre: Vec3, style: &SceneStyle) {
    let altitude = -centre.z;
    if altitude <= 0.0 {
        return;
    }
    let color = rgba(style.plumb);
    let foot = Vec3::new(centre.x, centre.y, 0.0);
    out.opaque
        .beam(foot, centre, PLUMB_HALF_M, PLUMB_HALF_M, Vec3::X, color);
    let ticks = (altitude.floor() as usize).min(MAX_TICKS);
    // Una tacca a 1 m, 2 m, …, fino a un metro sotto il drone al più: la tacca
    // che cadrebbe sul drone stesso è nascosta dal drone.
    let ticks = if altitude.fract() == 0.0 {
        ticks.saturating_sub(1)
    } else {
        ticks
    };
    for k in 1..=ticks {
        let h = Vec3::new(centre.x, centre.y, -(k as f32));
        out.opaque.beam(
            h - Vec3::X * TICK_HALF_M,
            h + Vec3::X * TICK_HALF_M,
            PLUMB_HALF_M,
            PLUMB_HALF_M,
            Vec3::Z,
            color,
        );
        out.opaque.beam(
            h - Vec3::Y * TICK_HALF_M,
            h + Vec3::Y * TICK_HALF_M,
            PLUMB_HALF_M,
            PLUMB_HALF_M,
            Vec3::Z,
            color,
        );
    }
    #[cfg(test)]
    {
        out.plumb_ticks = ticks;
    }
}

#[cfg(test)]
mod tests {
    use super::super::{DronePose, Scene, SceneStyle};
    use super::*;
    use crate::drone::Att;
    use crate::theme::{tokens, ThemeKind};
    use gc_core::figure::{
        AXIS_TIPS, BATTERY_HALF, BATTERY_Z, MOTORS, PLATE_HALF, PLATE_Z, PROP_RADIUS, PROP_Z,
        UNIT_M,
    };
    use gc_core::training::camera::{eye, CameraKind};
    use gc_core::training::{
        syllabus, world_for, world_in, Environment, ExerciseId, Material, Route, Shape, Solid,
        World, P3,
    };
    use glam::Vec3;

    const EPS: f32 = 1e-5;

    fn style() -> SceneStyle {
        SceneStyle::new(&tokens(ThemeKind::Dark))
    }

    fn near(a: f32, b: f32) -> bool {
        (a - b).abs() < EPS
    }

    /// Il corpo della maglia nelle unità del figurino (il braccio vale 1).
    fn units(mesh: &Mesh) -> (Vec3, Vec3) {
        let (lo, hi) = mesh.bounds().unwrap_or_else(|| panic!("maglia vuota"));
        (lo / UNIT_M, hi / UNIT_M)
    }

    /// Bracci, piastra, batteria, eliche e assi hanno le proporzioni del figurino di
    /// `gc_core::figure` (le stesse del disegno in linea vettoriale), per UNIT_M.
    #[test]
    fn the_figurine_mesh_has_the_figurine_proportions() {
        let f = Figurine::new(&style(), false);
        // La piastra: quadrata, a PLATE_Z.
        let (lo, hi) = units(&f.plate);
        assert!(
            near(hi.x, PLATE_HALF) && near(lo.x, -PLATE_HALF),
            "{lo} {hi}"
        );
        assert!(
            near(hi.y, PLATE_HALF) && near(lo.y, -PLATE_HALF),
            "{lo} {hi}"
        );
        assert!(near((lo.z + hi.z) / 2.0, PLATE_Z), "quota della piastra");
        // La batteria: BATTERY_HALF in X e in Y, sotto il telaio.
        let (lo, hi) = units(&f.battery);
        assert!(near(hi.x, BATTERY_HALF[0]) && near(lo.x, -BATTERY_HALF[0]));
        assert!(near(hi.y, BATTERY_HALF[1]) && near(lo.y, -BATTERY_HALF[1]));
        assert!(near((lo.z + hi.z) / 2.0, BATTERY_Z), "quota della batteria");
        assert!(lo.z > 0.0, "la batteria sta sotto il piano dei bracci");
        // Le eliche: anelli di raggio PROP_RADIUS attorno ai quattro motori, a PROP_Z.
        for v in &f.rings.vertices {
            assert!(near(v.pos.z / UNIT_M, PROP_Z), "quota di un'elica");
            let from_motor = MOTORS
                .iter()
                .map(|m| (v.pos.x / UNIT_M - m[0]).hypot(v.pos.y / UNIT_M - m[1]))
                .fold(f32::MAX, f32::min);
            assert!(from_motor <= PROP_RADIUS + EPS, "{from_motor}");
        }
        for m in MOTORS {
            let far = f
                .rings
                .vertices
                .iter()
                .map(|v| (v.pos.x / UNIT_M - m[0]).hypot(v.pos.y / UNIT_M - m[1]))
                .fold(
                    0.0_f32,
                    |a, d| if d <= PROP_RADIUS + EPS { a.max(d) } else { a },
                );
            assert!(
                near(far, PROP_RADIUS),
                "il raggio dell'elica in {m:?}: {far}"
            );
        }
        // I bracci vanno dalla piastra ai motori e non oltre: il perno sta sul motore.
        let (lo, hi) = units(&f.arms);
        assert!(hi.x >= MOTORS[0][0] && hi.x <= MOTORS[0][0] + 0.1, "{hi}");
        assert!(lo.x <= -MOTORS[0][0] && lo.x >= -MOTORS[0][0] - 0.1, "{lo}");
        let (lo, hi) = units(&f.pins);
        assert!(
            near(hi.z, 0.0) || hi.z <= 0.0 + EPS,
            "il perno parte dal braccio"
        );
        assert!(near(lo.z, PROP_Z), "il perno arriva all'elica");
        // Gli assi del corpo: la punta di X (il muso), Y e Z sono quelle del figurino.
        let (lo, hi) = units(&f.axes);
        assert!(near(hi.x, AXIS_TIPS[0][0]), "punta di X {hi}");
        assert!(near(hi.y, AXIS_TIPS[1][1]), "punta di Y {hi}");
        assert!(near(hi.z, AXIS_TIPS[2][2]), "punta di Z {hi}");
        assert!(lo.x >= -0.1 && lo.y >= -0.1 && lo.z <= 0.1, "{lo}");
    }

    /// Le eliche girano solo se `props_spinning`: lo dice il riempimento dei dischi
    /// (il 6 % da fermi, un disco più pieno in rotazione); il resto del drone è lo
    /// stesso, e nessun altro pezzo cambia.
    #[test]
    fn props_spin_only_when_armed_with_output() {
        let still = Figurine::new(&style(), false);
        let spinning = Figurine::new(&style(), true);
        let alpha =
            |f: &Figurine| -> Vec<f32> { f.glass.vertices.iter().map(|v| v.color[3]).collect() };
        let (a, b) = (alpha(&still), alpha(&spinning));
        assert!(!a.is_empty() && a.len() == b.len());
        assert!(a.iter().all(|x| near(*x, 0.06)), "fermi: il 6 %");
        assert!(b.iter().all(|x| *x >= 0.2), "in rotazione: un disco pieno");
        assert_eq!(still.plate, spinning.plate);
        assert_eq!(still.rings, spinning.rings);
        assert_eq!(still.arms, spinning.arms);
        assert_eq!(still.axes, spinning.axes);
    }

    fn scene_of<'a>(world: &'a World, drone: Option<DronePose>) -> Scene<'a> {
        Scene {
            world,
            drone,
            eye: eye(CameraKind::PilotSpot, None, None, None, 0.0, 1.0),
            route: None,
            style: style(),
            grid: true,
        }
    }

    fn pose(pos: P3) -> DronePose {
        DronePose {
            pos,
            att: Att::from_roll_pitch(0.0, 0.0),
            props_spinning: false,
        }
    }

    /// I solidi hanno le misure del mondo: un paletto è alto `height` sopra la terra
    /// (verso `-d`), largo `radius`; un cono ha la punta a `height`; una porta ha le
    /// quattro travi attorno all'apertura. Un solido non valido o enorme non fa
    /// panico e non si disegna.
    #[test]
    fn solids_have_the_measures_of_the_world() {
        let w = World {
            solids: vec![
                Solid::Pole {
                    at: P3::new(3.0, -2.0, 0.0),
                    radius: 0.1,
                    height: 2.5,
                },
                Solid::Cone {
                    at: P3::new(-4.0, 1.0, 0.0),
                    radius: 0.15,
                    height: 0.5,
                },
            ],
            bound_half: 0.0,
        };
        let m = build(&scene_of(&w, None));
        let (lo, hi) = m.opaque.bounds().unwrap_or_else(|| panic!("vuota"));
        assert!(near(lo.z, -2.5) && near(hi.z, 0.0), "{lo} {hi}");
        assert!(near(lo.x, -4.15) && near(hi.x, 3.1), "{lo} {hi}");
        assert!(near(lo.y, -2.1) && near(hi.y, 1.15), "{lo} {hi}");
        assert!(m.glass.vertices.is_empty() && m.shadow.vertices.is_empty());

        // Una porta a 2 m di quota, apertura 2 × 1,5 m, travi da 0,1 m, verso nord:
        // le quattro travi stanno fuori dall'apertura.
        let gate = World {
            solids: vec![Solid::Gate {
                at: P3::new(5.0, 0.0, -2.0),
                yaw: 0.0,
                width: 2.0,
                height: 1.5,
                bar: 0.1,
            }],
            bound_half: 0.0,
        };
        let m = build(&scene_of(&gate, None));
        let (lo, hi) = m.opaque.bounds().unwrap_or_else(|| panic!("vuota"));
        assert!(near(lo.y, -1.1) && near(hi.y, 1.1), "{lo} {hi}");
        assert!(
            near(lo.z, -2.0 - 0.75 - 0.1) && near(hi.z, -2.0 + 0.75 + 0.1),
            "{lo} {hi}"
        );
        assert!(near(lo.x, 4.95) && near(hi.x, 5.05), "{lo} {hi}");
        let inside = m
            .opaque
            .vertices
            .iter()
            .any(|v| v.pos.y.abs() < 0.99 && (v.pos.z + 2.0).abs() < 0.74);
        assert!(!inside, "l'apertura resta libera");

        let bad = World {
            solids: vec![
                Solid::Pole {
                    at: P3::new(f32::NAN, 0.0, 0.0),
                    radius: 0.1,
                    height: 1.0,
                },
                Solid::Cone {
                    at: P3::new(0.0, 0.0, 0.0),
                    radius: -1.0,
                    height: 1.0,
                },
                Solid::Pole {
                    at: P3::new(0.0, 0.0, 0.0),
                    radius: 1.0e30,
                    height: 1.0,
                },
            ],
            bound_half: f32::NAN,
        };
        let m = build(&scene_of(
            &bad,
            Some(pose(P3::new(f32::INFINITY, 0.0, 0.0))),
        ));
        assert!(m.opaque.vertices.is_empty(), "niente disegnato");
        assert!(m.shadow.vertices.is_empty() && m.glass.vertices.is_empty());
        assert!(m.ground.triangles() == 2, "la terra c'è sempre");
    }

    /// Il drone con una posa nota si disegna, e un drone di posa ignota (`None`) o non
    /// finita non si disegna mai: né corpo, né ombra, né linea a piombo.
    #[test]
    fn an_unknown_pose_draws_no_drone() {
        let w = World {
            solids: vec![],
            bound_half: 0.0,
        };
        let none = build(&scene_of(&w, None));
        assert!(none.opaque.vertices.is_empty());
        assert!(none.shadow.vertices.is_empty() && none.glass.vertices.is_empty());
        let drone = build(&scene_of(&w, Some(pose(P3::new(1.0, 2.0, -3.0)))));
        assert!(!drone.opaque.vertices.is_empty());
        assert!(!drone.shadow.vertices.is_empty() && !drone.glass.vertices.is_empty());
        let mut bad = pose(P3::new(1.0, 2.0, -3.0));
        bad.att = Att([[f32::NAN; 3]; 3]);
        assert!(build(&scene_of(&w, Some(bad))).opaque.vertices.is_empty());
    }

    /// L'ombra sta sulla terra, sotto il drone lungo la verticale; la linea a piombo
    /// scende dal drone alla terra con una tacca ogni metro.
    #[test]
    fn the_shadow_and_the_plumb_line_follow_the_vertical() {
        let w = World {
            solids: vec![],
            bound_half: 0.0,
        };
        let m = build(&scene_of(&w, Some(pose(P3::new(1.0, 2.0, -3.5)))));
        for v in &m.shadow.vertices {
            assert!(v.pos.z < 0.0 && v.pos.z > -0.02, "sulla terra: {}", v.pos.z);
            assert_eq!(v.normal, Vec3::ZERO, "l'ombra non si illumina");
        }
        let (lo, hi) = m.shadow.bounds().unwrap_or_else(|| panic!("ombra"));
        let (cx, cy) = ((lo.x + hi.x) / 2.0, (lo.y + hi.y) / 2.0);
        assert!(
            (cx - 1.0).abs() < 0.05 && (cy - 2.0).abs() < 0.05,
            "{lo} {hi}"
        );
        // La linea: i vertici alla terra e sotto il drone, a n = 1, e = 2.
        let line: Vec<_> = m
            .opaque
            .vertices
            .iter()
            .filter(|v| v.color == rgba(style().plumb) && (v.pos.x - 1.0).abs() < 0.2)
            .collect();
        assert!(!line.is_empty());
        let top = line.iter().map(|v| v.pos.z).fold(0.0_f32, f32::min);
        assert!(
            (-3.6..=-3.4).contains(&top),
            "la linea sale al drone: {top}"
        );
        assert_eq!(m.plumb_ticks, 3, "tacche a 1, 2 e 3 m sotto 3,5 m di quota");
        // A terra non c'è né linea né tacche.
        let ground = build(&scene_of(&w, Some(pose(P3::new(1.0, 2.0, 0.0)))));
        assert_eq!(ground.plumb_ticks, 0);
    }

    /// Un assetto di sola imbardata (rotazione attorno a `d`, positiva verso est), che
    /// `Att::from_roll_pitch` non sa fare.
    fn yaw_att(psi: f32) -> Att {
        let (s, c) = psi.sin_cos();
        Att([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    }

    fn pose_at(pos: P3, att: Att) -> DronePose {
        DronePose {
            pos,
            att,
            props_spinning: false,
        }
    }

    /// Dove sta nel mondo il punto `p` del corpo (in metri, riferimento del corpo)
    /// secondo `Att::apply`, per un drone con l'appoggio in `at`.
    fn world_of(att: &Att, at: P3, p: Vec3) -> Vec3 {
        let rel = [p.x, p.y, p.z - FOOT_Z * UNIT_M];
        let r = att.apply(rel);
        Vec3::new(at.n + r[0], at.e + r[1], at.d + r[2])
    }

    fn has_vertex(mesh: &Mesh, want: Vec3) -> bool {
        mesh.vertices
            .iter()
            .any(|v| (v.pos - want).length() < 1.0e-4)
    }

    /// L'assetto gira il disegno come `Att::apply`: le punte dei tre assi del corpo
    /// stanno dove la conversione le porta (rollio, beccheggio, imbardata e un assetto
    /// combinato), e i segni NED tornano a mano: il muso in su col beccheggio positivo,
    /// l'ala destra in giù col rollio positivo, il muso a est con l'imbardata di 90°. Con
    /// la rotazione inversa (la trasposta sbagliata) nessuna di queste regge.
    #[test]
    fn the_attitude_turns_the_drawing_like_att_apply() {
        let at = P3::new(1.0, 2.0, -3.0);
        let w = World {
            solids: vec![],
            bound_half: 0.0,
        };
        let level = Att::from_roll_pitch(0.0, 0.0);
        let cases = [
            ("rollio", Att::from_roll_pitch(0.5, 0.0)),
            ("beccheggio", Att::from_roll_pitch(0.0, 0.4)),
            ("imbardata", yaw_att(1.0)),
            (
                "combinato",
                yaw_att(0.7).compose(&Att::from_roll_pitch(0.3, -0.5)),
            ),
        ];
        let tip = |i: usize| Vec3::from_array(AXIS_TIPS[i]) * UNIT_M;
        for (name, att) in &cases {
            let m = build(&scene_of(&w, Some(pose_at(at, *att))));
            for axis in 0..3 {
                let want = world_of(att, at, tip(axis));
                assert!(
                    has_vertex(&m.opaque, want),
                    "{name}: punta {axis} in {want}"
                );
            }
            // Le punte dell'assetto sbagliato (la rotazione inversa) non ci sono.
            let transposed = Att(std::array::from_fn(|r| {
                std::array::from_fn(|c| att.0[c][r])
            }));
            if transposed != *att {
                let wrong = world_of(&transposed, at, tip(0));
                assert!(!has_vertex(&m.opaque, wrong), "{name}: la trasposta");
            }
        }
        // I segni, a mano, contro il drone in piano.
        let tip_of = |att: Att, axis: usize| {
            let m = build(&scene_of(&w, Some(pose_at(at, att))));
            (0..m.opaque.vertices.len())
                .map(|i| m.opaque.vertices[i].pos)
                .find(|p| (*p - world_of(&att, at, tip(axis))).length() < 1.0e-4)
                .unwrap_or_else(|| panic!("punta {axis}"))
        };
        let flat_nose = tip_of(level, 0);
        let flat_wing = tip_of(level, 1);
        assert!(
            tip_of(Att::from_roll_pitch(0.0, 0.4), 0).z < flat_nose.z,
            "muso in su"
        );
        assert!(
            tip_of(Att::from_roll_pitch(0.5, 0.0), 1).z > flat_wing.z,
            "ala destra in giù"
        );
        let east = tip_of(yaw_att(std::f32::consts::FRAC_PI_2), 0);
        assert!(
            near(east.x, at.n) && near(east.y, at.e + 1.3 * UNIT_M),
            "muso a est {east}"
        );
        assert!(near(east.z, at.d - FOOT_Z * UNIT_M), "{east}");
    }

    /// Con il rollio di 90° la batteria sta a lato della piastra (non sotto), dalla parte
    /// dell'ovest (il basso del corpo gira verso l'ala sinistra); con l'assetto in piano
    /// sta sotto.
    #[test]
    fn a_rolled_drone_has_its_battery_to_the_side() {
        let f = Figurine::new(&style(), false);
        let centre = |m: &Mesh| {
            let (lo, hi) = m.bounds().unwrap_or_else(|| panic!("vuota"));
            (lo + hi) / 2.0
        };
        let at = P3::new(0.0, 0.0, -2.0);
        let pose = pose_at(at, Att::from_roll_pitch(std::f32::consts::FRAC_PI_2, 0.0));
        let body = Body::of(&pose);
        let (plate, battery) = (
            centre(&f.plate.placed(&body)),
            centre(&f.battery.placed(&body)),
        );
        let gap = (BATTERY_Z - PLATE_Z) * UNIT_M;
        assert!(near(battery.z, plate.z), "stessa quota: {battery} {plate}");
        assert!(
            near(plate.y - battery.y, gap),
            "a ovest della piastra di {gap}"
        );
        let level = Body::of(&pose_at(at, Att::from_roll_pitch(0.0, 0.0)));
        let (plate, battery) = (
            centre(&f.plate.placed(&level)),
            centre(&f.battery.placed(&level)),
        );
        assert!(near(battery.z - plate.z, gap), "in piano sta sotto");
    }

    /// L'origine del drone è l'appoggio: con `d = 0` e in piano nessun pezzo del corpo
    /// (piastra, batteria, bracci, perni, anelli, dischi) ha quota sotto la terra, e la
    /// batteria la tocca; solo l'asse Z, un segno, ne esce. Inclinato, il drone ruota
    /// attorno all'appoggio.
    #[test]
    fn a_drone_at_rest_stands_on_the_ground() {
        let f = Figurine::new(&style(), true);
        let rest = Body::of(&pose(P3::new(0.0, 0.0, 0.0)));
        let mut lowest = f32::MIN;
        for part in [&f.plate, &f.battery, &f.arms, &f.pins, &f.rings, &f.glass] {
            for v in &part.placed(&rest).vertices {
                lowest = lowest.max(v.pos.z);
            }
        }
        assert!(
            near(lowest, 0.0),
            "il punto più basso del corpo è la terra: {lowest}"
        );
        let axes = f.axes.placed(&rest);
        let deepest = axes
            .vertices
            .iter()
            .map(|v| v.pos.z)
            .fold(f32::MIN, f32::max);
        assert!(
            deepest > 0.1,
            "l'asse Z entra nella terra, che lo nasconde: {deepest}"
        );
        // Inclinato: l'appoggio resta nel punto riportato.
        let tilted = Body::of(&pose_at(
            P3::new(3.0, 4.0, 0.0),
            Att::from_roll_pitch(0.4, 0.3),
        ));
        assert!(
            (tilted.point(Vec3::new(0.0, 0.0, FOOT_Z * UNIT_M)) - Vec3::new(3.0, 4.0, 0.0))
                .length()
                < 1.0e-5
        );
        // E in volo il corpo sta sopra il punto, di FOOT_Z.
        let flying = Body::of(&pose(P3::new(0.0, 0.0, -5.0)));
        assert!(near(flying.point(Vec3::ZERO).z, -5.0 - FOOT_Z * UNIT_M));
    }

    /// L'ombra con il drone inclinato e girato: resta sulla terra (a -9 mm) e il suo
    /// centro in pianta è la proiezione verticale del centro del corpo.
    #[test]
    fn the_shadow_stays_on_the_vertical_when_the_drone_is_tilted() {
        let w = World {
            solids: vec![],
            bound_half: 0.0,
        };
        let at = P3::new(1.0, 2.0, -3.5);
        for att in [
            Att::from_roll_pitch(0.6, 0.0),
            Att::from_roll_pitch(0.0, -0.5),
            yaw_att(2.0).compose(&Att::from_roll_pitch(0.4, 0.3)),
        ] {
            let m = build(&scene_of(&w, Some(pose_at(at, att))));
            assert!(m
                .shadow
                .vertices
                .iter()
                .all(|v| near(v.pos.z, -SHADOW_LIFT_M)));
            let (lo, hi) = m.shadow.bounds().unwrap_or_else(|| panic!("ombra"));
            let centre = world_of(&att, at, Vec3::ZERO);
            let mid = (lo + hi) / 2.0;
            assert!(
                (mid.x - centre.x).abs() < 1.0e-3 && (mid.y - centre.y).abs() < 1.0e-3,
                "{mid} contro {centre}"
            );
        }
    }

    /// Piazzola, «H» e confine: la piazzola è un disco del suo raggio a 3 mm, la «H»
    /// sta dentro e sopra (6 mm, quota assoluta), il confine sono quattro nastri larghi
    /// 30 cm attorno al quadrato; le quote vanno in ordine e a 1 mm l'una dall'altra.
    #[test]
    fn the_pad_the_mark_and_the_bound_have_their_shape_and_heights() {
        let w = World {
            solids: vec![Solid::Pad {
                at: P3::new(2.0, -1.0, 0.0),
                radius: 1.2,
            }],
            bound_half: 20.0,
        };
        let m = build(&scene_of(&w, None));
        let st = style();
        let of = |c: [f32; 4]| -> Vec<Vertex> {
            m.opaque
                .vertices
                .iter()
                .copied()
                .filter(|v| v.color == c)
                .collect()
        };
        let (pad, mark, bound) = (of(rgba(st.pad)), of(rgba(st.pad_mark)), of(rgba(st.bound)));
        assert!(pad
            .iter()
            .all(|v| near(v.pos.z, -PAD_LIFT_M) && v.normal == Vec3::ZERO));
        let reach = pad
            .iter()
            .map(|v| (v.pos.x - 2.0).hypot(v.pos.y + 1.0))
            .fold(0.0_f32, f32::max);
        assert!(near(reach, 1.2), "raggio della piazzola {reach}");
        assert!(!mark.is_empty());
        assert!(
            mark.iter().all(|v| near(v.pos.z, -MARK_LIFT_M)),
            "la «H» a 6 mm"
        );
        assert!(
            mark.iter()
                .all(|v| (v.pos.x - 2.0).hypot(v.pos.y + 1.0) < 1.2),
            "dentro il disco"
        );
        assert_eq!(bound.len(), 16, "quattro nastri");
        assert!(bound.iter().all(|v| near(v.pos.z, -BOUND_LIFT_M)));
        let (lo, hi) = (
            bound.iter().fold(Vec3::MAX, |a, v| a.min(v.pos)),
            bound.iter().fold(Vec3::MIN, |a, v| a.max(v.pos)),
        );
        assert!(near(lo.x, -20.15) && near(hi.x, 20.15) && near(lo.y, -20.15) && near(hi.y, 20.15));
        let width = bound
            .iter()
            .map(|v| v.pos.x.abs())
            .filter(|x| *x > 19.0)
            .fold(f32::MAX, f32::min);
        assert!(near(20.15 - width, BOUND_WIDTH_M), "larghezza {width}");
        // L'ordine delle quote sulla terra (z negativo è in alto), a 1 mm di distanza.
        let order = [
            BOUND_LIFT_M,
            PATH_LIFT_M,
            MARK_LIFT_M,
            NEXT_LIFT_M,
            SHADOW_LIFT_M,
        ];
        for pair in order.windows(2) {
            assert!(pair[1] - pair[0] >= 0.001 - 1.0e-6, "{pair:?}");
        }
        const { assert!(PAD_LIFT_M < PATH_LIFT_M && PAD_LIFT_M < MARK_LIFT_M) };
    }

    /// Il percorso è una linea di nastri a terra (5 mm) fra i punti dati, con la
    /// testata; la prossima meta un anello del suo raggio (7 mm); punti e raggi non
    /// finiti non si disegnano e non danno panico; senza percorso niente.
    #[test]
    fn the_route_and_the_next_mark_are_ground_ribbons() {
        let w = World {
            solids: vec![],
            bound_half: 0.0,
        };
        let st = style();
        let route = Route {
            path: vec![[0.0, 0.0], [10.0, 0.0], [10.0, 10.0]],
            next: Some(gc_core::training::Mark {
                at: [10.0, 10.0],
                radius: 1.0,
            }),
        };
        let mut scene = scene_of(&w, None);
        scene.route = Some(&route);
        let m = build(&scene);
        let of = |c: [f32; 4]| -> Vec<Vertex> {
            m.opaque
                .vertices
                .iter()
                .copied()
                .filter(|v| v.color == c)
                .collect()
        };
        let path = of(rgba(st.path));
        assert_eq!(path.len(), 8, "due nastri");
        assert!(path
            .iter()
            .all(|v| near(v.pos.z, -PATH_LIFT_M) && v.normal == Vec3::ZERO));
        let lo = path.iter().fold(Vec3::MAX, |a, v| a.min(v.pos));
        let hi = path.iter().fold(Vec3::MIN, |a, v| a.max(v.pos));
        let half = PATH_WIDTH_M / 2.0;
        assert!(near(lo.x, -half) && near(hi.x, 10.0 + half), "{lo} {hi}");
        assert!(near(lo.y, -half) && near(hi.y, 10.0 + half), "{lo} {hi}");
        let ring = of(rgba(st.next));
        assert!(!ring.is_empty());
        assert!(ring.iter().all(|v| near(v.pos.z, -NEXT_LIFT_M)));
        let (inner, outer) = ring.iter().fold((f32::MAX, 0.0_f32), |(a, b), v| {
            let d = (v.pos.x - 10.0).hypot(v.pos.y - 10.0);
            (a.min(d), b.max(d))
        });
        assert!(
            near(outer, 1.0) && near(inner, 1.0 - NEXT_WIDTH_M),
            "{inner} {outer}"
        );
        // Senza percorso: niente del suo colore. Con numeri brutti: niente e niente panico.
        let none = build(&scene_of(&w, None));
        assert!(none.opaque.vertices.is_empty());
        let nan = f32::NAN;
        let bad = Route {
            path: vec![[nan, 0.0], [1.0, 1.0], [1.0e30, 0.0], [2.0, 2.0]],
            next: Some(gc_core::training::Mark {
                at: [0.0, 0.0],
                radius: nan,
            }),
        };
        scene.route = Some(&bad);
        assert!(build(&scene).opaque.vertices.is_empty());
        let small = Route {
            path: vec![],
            next: Some(gc_core::training::Mark {
                at: [0.0, 0.0],
                radius: 0.2,
            }),
        };
        scene.route = Some(&small);
        let ring = build(&scene).opaque;
        let width = ring
            .vertices
            .iter()
            .map(|v| v.pos.x.hypot(v.pos.y))
            .fold(f32::MAX, f32::min);
        assert!(near(width, 0.1), "anello stretto: metà del raggio {width}");
    }

    /// La porta ruotata di 90° (attraversamento verso est): l'apertura è larga lungo il
    /// nord, le travi sottili lungo l'est, come `collide::hit_gate`.
    #[test]
    fn a_gate_turned_east_has_its_width_along_north() {
        let gate = World {
            solids: vec![Solid::Gate {
                at: P3::new(5.0, 0.0, -2.0),
                yaw: std::f32::consts::FRAC_PI_2,
                width: 2.0,
                height: 1.5,
                bar: 0.1,
            }],
            bound_half: 0.0,
        };
        let m = build(&scene_of(&gate, None));
        let (lo, hi) = m.opaque.bounds().unwrap_or_else(|| panic!("vuota"));
        assert!(near(lo.x, 3.9) && near(hi.x, 6.1), "{lo} {hi}");
        assert!(near(lo.y, -0.05) && near(hi.y, 0.05), "{lo} {hi}");
        assert!(
            near(lo.z, -2.0 - 0.85) && near(hi.z, -2.0 + 0.85),
            "{lo} {hi}"
        );
    }

    /// Il percorso più ricco (tutti i solidi dei sette esercizi insieme, più il drone
    /// con le eliche in rotazione) sta sotto i 10 000 triangoli, e le chiamate di
    /// disegno sono quattro (terra, solidi e drone, ombra, eliche).
    #[test]
    fn a_scene_of_the_richest_course_stays_under_10k_triangles() {
        let mut solids = Vec::new();
        for id in syllabus() {
            solids.extend(world_for(*id).solids);
        }
        assert!(solids.len() >= 20, "{} solidi", solids.len());
        let w = World {
            solids,
            bound_half: 20.0,
        };
        let mut p = pose(P3::new(2.0, 3.0, -30.0));
        p.props_spinning = true;
        let m = build(&scene_of(&w, Some(p)));
        let all = m.triangles();
        assert!(all < 10_000, "{all} triangoli");
        assert!(all > 500, "{all}: il drone e i solidi ci sono");
        assert_eq!(m.draws().len(), 4);
        assert_eq!(m.draws()[0].0, Layer::Ground);
    }

    fn prop_world(shape: Shape, material: Material) -> World {
        World {
            solids: vec![Solid::Prop { shape, material }],
            bound_half: 0.0,
        }
    }

    /// Le maglie di un solo pezzo dell'ambiente: lo strato dei solidi e quello trasparente.
    fn prop_mesh(shape: Shape, material: Material) -> Mesh {
        let built = build(&scene_of(&prop_world(shape, material), None));
        let mut mesh = built.opaque;
        mesh.append(&built.glass);
        mesh
    }

    /// Ogni pezzo dell'ambiente si disegna dove sta e nel colore del suo materiale, con
    /// il numero di triangoli atteso: un blocco 12 (la scatola), un cilindro 48 (16
    /// lati: fianco 32 e tappo 16), un cono 48, una superficie piatta 2, un ellissoide
    /// 120 (6 fasce di 12 lati).
    #[test]
    fn each_prop_shape_is_drawn_in_place_with_its_material_color() {
        let st = style();
        // Un blocco girato di 90°: il lato lungo (2 m) corre verso est, il traverso
        // (1 m) verso sud, e sta fra 0,5 e 1,5 m di quota.
        let block = prop_mesh(
            Shape::Block {
                at: P3::new(10.0, 20.0, -0.5),
                yaw: std::f32::consts::FRAC_PI_2,
                half: [2.0, 0.5],
                height: 1.0,
            },
            Material::Brick,
        );
        assert_eq!(block.triangles(), 12);
        let (lo, hi) = block.bounds().expect("il blocco ha vertici");
        let near = |a: Vec3, b: [f32; 3]| (a - Vec3::from(b)).length() < 1e-4;
        assert!(near(lo, [9.5, 18.0, -1.5]), "{lo}");
        assert!(near(hi, [10.5, 22.0, -0.5]), "{hi}");
        assert!(block.vertices.iter().all(|v| v.color == rgba(st.brick)));
        // Un cilindro e un cono: 16 lati.
        let cyl = prop_mesh(
            Shape::Cylinder {
                at: P3::new(1.0, 2.0, 0.0),
                radius: 0.5,
                height: 3.0,
            },
            Material::Wood,
        );
        assert_eq!(cyl.triangles(), 48);
        assert!(cyl.vertices.iter().all(|v| v.color == rgba(st.wood)));
        let (lo, hi) = cyl.bounds().expect("il cilindro ha vertici");
        assert!(
            near(lo, [0.5, 1.5, -3.0]) && near(hi, [1.5, 2.5, 0.0]),
            "{lo} {hi}"
        );
        let cone = prop_mesh(
            Shape::Cone {
                at: P3::new(0.0, 0.0, -3.2),
                radius: 4.0,
                height: 6.0,
            },
            Material::Conifer,
        );
        assert_eq!(cone.triangles(), 48);
        let (lo, hi) = cone.bounds().expect("il cono ha vertici");
        assert!(
            (lo.z + 9.2).abs() < 1e-4 && (hi.z + 3.2).abs() < 1e-4,
            "{lo} {hi}"
        );
        // Un ellissoide: i semiassi (nord, est, su) 2 × 1 × 3 con il centro a 5 m.
        let egg = prop_mesh(
            Shape::Ellipsoid {
                at: P3::new(0.0, 0.0, -5.0),
                radii: [2.0, 1.0, 3.0],
            },
            Material::Leaf,
        );
        assert_eq!(egg.triangles(), 120);
        let (lo, hi) = egg.bounds().expect("l'ellissoide ha vertici");
        assert!(
            (lo.z + 8.0).abs() < 1e-4 && (hi.z + 2.0).abs() < 1e-4,
            "{lo} {hi}"
        );
        assert!(hi.x <= 2.0 + 1e-4 && hi.x > 1.6 && hi.y <= 1.0 + 1e-4 && hi.y > 0.8);
        // Una chioma (sospesa) non ha luce: normale nulla.
        assert!(egg.vertices.iter().all(|v| v.normal == Vec3::ZERO));
        // Una cupola con il centro a terra: niente sotto la terra, le fasce sotto
        // si appiattiscono su di lei.
        let dome = prop_mesh(
            Shape::Ellipsoid {
                at: P3::new(0.0, 0.0, 0.0),
                radii: [4.0, 2.0, 1.4],
            },
            Material::Leaf,
        );
        let (lo, hi) = dome.bounds().expect("la cupola ha vertici");
        assert!(hi.z <= 0.0 && (lo.z + 1.4).abs() < 1e-4, "{lo} {hi}");
        // Le normali dei pezzi illuminati sono unitarie e puntano fuori (il prodotto con il
        // punto dal centro è positivo, sopra la terra).
        for v in dome.vertices.iter().filter(|v| v.pos.z < 0.0) {
            assert!((v.normal.length() - 1.0).abs() < 1e-4, "{:?}", v.normal);
            assert!(v.normal.dot(v.pos) > 0.0, "{:?}", v);
        }
        // Una superficie piatta: due triangoli a 2 mm sopra la terra, senza luce, nel
        // colore (un rettangolo di 6 × 2 m girato di 90°: 2 m a nord, 6 m a est).
        let flat = prop_mesh(
            Shape::Flat {
                at: P3::new(0.0, 0.0, 0.0),
                yaw: std::f32::consts::FRAC_PI_2,
                half: [3.0, 1.0],
            },
            Material::Asphalt,
        );
        assert_eq!(flat.triangles(), 2);
        assert!(flat.vertices.iter().all(|v| v.normal == Vec3::ZERO
            && v.color == rgba(st.asphalt)
            && v.pos.z == -FLAT_LIFT_M));
        let (lo, hi) = flat.bounds().expect("la superficie ha vertici");
        assert!(
            near(lo, [-1.0, -3.0, -0.002]) && near(hi, [1.0, 3.0, -0.002]),
            "{lo} {hi}"
        );
        // Una macchia tonda: un disco di 16 triangoli, alla stessa quota, senza luce, nel
        // colore, largo quanto il raggio.
        let patch = prop_mesh(
            Shape::Patch {
                at: P3::new(1.0, 2.0, 0.0),
                radius: 2.5,
            },
            Material::Litter,
        );
        assert_eq!(patch.triangles(), SIDES);
        assert!(patch.vertices.iter().all(|v| v.normal == Vec3::ZERO
            && v.color == rgba(st.litter)
            && v.pos.z == -FLAT_LIFT_M
            && (v.pos.x - 1.0).hypot(v.pos.y - 2.0) <= 2.5 + 1e-4));
    }

    /// Un blocco girato di 30° ha i vertici dove li mette l'urto: nel riferimento di
    /// `collide::hit_block` (lungo = (cos, sin), traverso = (-sin, cos)) ogni vertice sta
    /// a metà lunghezza e a metà larghezza. Fissa il segno della rotazione, che a 0° e 90°
    /// una scatola simmetrica non rivela.
    #[test]
    fn a_block_turned_by_30_degrees_has_its_vertices_where_the_collision_puts_them() {
        let yaw = 30.0_f32.to_radians();
        let (s, c) = yaw.sin_cos();
        let m = prop_mesh(
            Shape::Block {
                at: P3::new(5.0, 2.0, 0.0),
                yaw,
                half: [1.0, 0.25],
                height: 0.8,
            },
            Material::Wood,
        );
        assert_eq!(m.triangles(), 12);
        for v in &m.vertices {
            let (dn, de) = (v.pos.x - 5.0, v.pos.y - 2.0);
            let (along, across) = (c * dn + s * de, -s * dn + c * de);
            assert!((along.abs() - 1.0).abs() < 1e-4, "lungo {along}");
            assert!((across.abs() - 0.25).abs() < 1e-4, "traverso {across}");
        }
    }

    /// La recinzione si disegna a correnti e montanti dentro il blocco sottile che urta:
    /// due correnti lunghi quanto il tratto e un montante ogni 2 m (5 su 10 m), 7 scatole
    /// da 12 triangoli. Con un altro materiale lo stesso blocco è una scatola.
    #[test]
    fn a_fence_is_drawn_as_rails_and_posts_inside_its_blocking_block() {
        let block = Shape::Block {
            at: P3::new(0.0, 16.4, 0.0),
            yaw: 0.0,
            half: [5.0, 0.05],
            height: 1.5,
        };
        let fence = prop_mesh(block, Material::Fence);
        assert_eq!(fence.triangles(), 84);
        let (lo, hi) = fence.bounds().expect("la recinzione ha vertici");
        let inside = |a: f32, b: f32, tol: f32| (a - b).abs() < tol;
        assert!(
            inside(lo.x, -5.0, 1e-4) && inside(hi.x, 5.0, 1e-4),
            "{lo} {hi}"
        );
        assert!(lo.y >= 16.35 && hi.y <= 16.45, "{lo} {hi}");
        assert!(
            inside(lo.z, -1.5, 1e-4) && inside(hi.z, 0.0, 1e-4),
            "{lo} {hi}"
        );
        // Il corrente basso sta a 0,555 m (più e meno 3 cm), non attaccato a terra.
        let low_rail = fence
            .vertices
            .iter()
            .filter(|v| inside(v.pos.z, -0.525, 1e-4))
            .count();
        assert!(low_rail >= 4, "{low_rail}");
        assert_eq!(prop_mesh(block, Material::Brick).triangles(), 12);
    }

    /// Le chiome degli alberi (ellissoidi di fogliame sospesi) stanno nello strato
    /// trasparente al 40 %; un cespuglio (il centro a terra) resta opaco.
    #[test]
    fn tree_crowns_are_blended_and_bushes_stay_opaque() {
        let st = style();
        let crown = build(&scene_of(
            &prop_world(
                Shape::Ellipsoid {
                    at: P3::new(0.0, 0.0, -8.0),
                    radii: [3.0, 3.0, 2.5],
                },
                Material::Leaf,
            ),
            None,
        ));
        assert!(crown.opaque.indices.is_empty());
        assert_eq!(crown.glass.triangles(), 120);
        let leaf = rgba(st.leaf);
        assert!(crown
            .glass
            .vertices
            .iter()
            .all(|v| v.color[..3] == leaf[..3] && (v.color[3] - 0.4).abs() < 1e-6));
        // Senza luce e di un solo colore: le due facce di una chioma, che un raggio
        // attraversa una dietro l'altra, danno lo stesso colore in qualunque ordine.
        assert!(crown.glass.vertices.iter().all(|v| v.normal == Vec3::ZERO));
        let bush = build(&scene_of(
            &prop_world(
                Shape::Ellipsoid {
                    at: P3::new(0.0, 0.0, 0.0),
                    radii: [3.0, 2.0, 1.4],
                },
                Material::Leaf,
            ),
            None,
        ));
        assert_eq!(bush.opaque.triangles(), 120);
        assert!(bush.glass.indices.is_empty());
        assert!(bush.opaque.vertices.iter().all(|v| v.color[3] == 1.0));
    }

    /// Un pezzo non valido o enorme non si disegna e non fa panico.
    #[test]
    fn bad_props_are_not_drawn() {
        for shape in [
            Shape::Ellipsoid {
                at: P3::new(0.0, 0.0, -1.0),
                radii: [1.0, 0.0, 1.0],
            },
            Shape::Block {
                at: P3::new(0.0, 0.0, 0.0),
                yaw: f32::NAN,
                half: [1.0; 2],
                height: 1.0,
            },
            Shape::Flat {
                at: P3::new(0.0, 0.0, 0.0),
                yaw: 0.0,
                half: [2.0e4, 1.0],
            },
            Shape::Cylinder {
                at: P3::new(f32::NAN, 0.0, 0.0),
                radius: 1.0,
                height: 1.0,
            },
            Shape::Cone {
                at: P3::new(0.0, 0.0, 0.0),
                radius: 1.0,
                height: 1.0e9,
            },
            Shape::Patch {
                at: P3::new(0.0, 0.0, 0.0),
                radius: -1.0,
            },
        ] {
            assert!(
                prop_mesh(shape, Material::Stone).indices.is_empty(),
                "{shape:?}"
            );
        }
    }

    /// Il Giardino intero (con una posa del drone e le eliche che girano) sta sotto i
    /// 20 000 triangoli, un carico da poco per la scheda video, e ogni indice dei
    /// triangoli punta a un vertice.
    #[test]
    fn the_garden_scene_stays_small_and_well_formed() {
        let w = world_in(Environment::Garden, ExerciseId::TakeoffHover);
        let mut p = pose(P3::new(2.0, 3.0, -2.0));
        p.props_spinning = true;
        let m = build(&scene_of(&w, Some(p)));
        // I soli pezzi del giardino (senza piazzola, confine e drone): 30 superfici piatte
        // (60 triangoli: 6 tratti di vialetto, 20 lastre, 2 marciapiedi, la strada e il
        // campo da tennis) e 8 macchie tonde di foglie secche (8 x 16); 13 tronchi (13 x 48), 11 chiome (11 x
        // 120), 7 lampioni col globo (7 x 168), 4 cilindri del cestino e della scaletta (4 x
        // 48), 7 cespugli (7 x 120); 57 blocchi di panchine, area giochi, rete, palazzi,
        // balconi, muretto e siepe (684); le due recinzioni e la ringhiera a correnti e montanti, 18
        // tratti da (2 + 5) x 12 (1512): 6536 triangoli, 1320 dei quali (le chiome) nello
        // strato trasparente. Al posto dei 4 coni delle conifere e dei 10 blocchi delle auto,
        // i modelli che li vestono.
        let only = World {
            solids: gc_core::training::garden_solids(),
            bound_half: 0.0,
        };
        let garden = build(&scene_of(&only, None));
        let model_tris: usize = models::garden()
            .iter()
            .map(|d| models::baked(d.model).map_or(0, |b| b.triangles()))
            .sum();
        assert!(model_tris > 1000, "{model_tris}");
        assert_eq!(garden.glass.triangles(), 1320);
        assert_eq!(
            garden.opaque.triangles() + garden.glass.triangles(),
            6536 + model_tris
        );
        let all = m.triangles();
        assert!(all > 6536 + model_tris && all < 20_000, "{all} triangoli");
        for (_, layer) in m.draws() {
            assert!(layer
                .indices
                .iter()
                .all(|i| (*i as usize) < layer.vertices.len()));
            assert!(layer
                .vertices
                .iter()
                .all(|v| v.pos.is_finite() && v.normal.is_finite()));
        }
        assert_eq!(m.draws().len(), 4);
        // E con i solidi di un esercizio in più.
        let with_gates = world_in(Environment::Garden, ExerciseId::Gates);
        let more = build(&scene_of(&with_gates, Some(p))).triangles();
        assert!(more > all && more < 20_500, "{more} triangoli");
    }

    /// I modelli vestono il Giardino: le auto e le conifere non si disegnano più con i
    /// loro pezzi ma con i modelli, che riempiono lo stesso parallelepipedo; nel Campo,
    /// dove quei pezzi non ci sono, nessun modello.
    #[test]
    fn the_garden_is_dressed_where_its_pieces_are() {
        let garden = World {
            solids: gc_core::training::garden_solids(),
            bound_half: 0.0,
        };
        let dressed = build(&scene_of(&garden, None));
        for d in models::garden() {
            let mut covers = Mesh::default();
            for c in &d.covers {
                add_solid(&mut covers, c, &style());
            }
            let (lo, hi) = covers.bounds().unwrap();
            // Nel parallelepipedo dei pezzi ci sono vertici del modello e nessuno dei pezzi:
            // il modello ha più vertici di quelli che i pezzi avrebbero.
            let inside = dressed
                .opaque
                .vertices
                .iter()
                .filter(|v| v.pos.cmpge(lo - EPS).all() && v.pos.cmple(hi + EPS).all())
                .count();
            let model = models::baked(d.model).unwrap().fit(lo, hi, &style());
            assert!(inside >= model.vertices.len(), "{:?}: {inside}", d.model);
        }
        // Un mondo con un solo pezzo di un vestito non è vestito: il pezzo si disegna.
        let car = models::garden()
            .iter()
            .find(|d| d.covers.len() == 2)
            .unwrap();
        let half = World {
            solids: vec![car.covers[0]],
            bound_half: 0.0,
        };
        let mut alone = Mesh::default();
        add_solid(&mut alone, &car.covers[0], &style());
        assert_eq!(build(&scene_of(&half, None)).opaque, alone);
        // Il Campo non ha modelli: il volo libero è la piazzola e basta.
        let field = world_in(Environment::Field, ExerciseId::TakeoffHover);
        let plain = build(&scene_of(&field, None));
        assert!(
            plain.opaque.triangles() < 200,
            "{}",
            plain.opaque.triangles()
        );
    }
}
