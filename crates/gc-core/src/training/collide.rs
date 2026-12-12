//! Gli urti del mondo dell'addestramento: dove finisce un passo del drone.
//!
//! Il drone è un punto con il raggio d'urto [`DRONE_RADIUS_M`]: ogni solido si
//! ingrossa di tanto (i paletti e i coni come solidi di rotazione, le travi
//! delle porte come scatole ingrossate: agli spigoli il margine è un poco
//! largo, il lato severo; gli ellissoidi dell'ambiente come ellissoidi più
//! grandi, `hit_ellipsoid`). Si controlla il tratto da `from` a `to`, non il
//! solo punto di arrivo: un passo lungo attraverso un paletto è un urto, non un
//! salto. Vince il contatto che viene prima lungo il tratto; a parità, un
//! solido prima della terra e la terra prima del confine.
//!
//! Semplificazioni dichiarate: la terra è piana a `d = 0` e urta il centro del
//! drone; l'urto è un arresto, non un rimbalzo (a chi lo chiama fermare il
//! drone e farlo cadere); il drone è rigido. Ogni ingresso non valido (un
//! numero non finito in un punto, un solido con misure non valide, un confine
//! non positivo) non dà mai un urto e non fa mai panico; una durata non valida
//! non nasconde nessun urto e rende NaN, cioè schianto, la sola velocità
//! verticale della terra.

use super::world::{Shape, Solid, World, DRONE_RADIUS_M, P3};

/// Che cosa tocca il drone lungo un passo.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Contact {
    /// Niente.
    None,
    /// Il solido con questo indice in `World::solids`. La piazzola non lo dà mai:
    /// è terra.
    Solid(usize),
    /// La terra, con la velocità verticale all'appoggio in m/s, positiva verso
    /// il basso: zero se il drone è già a terra e non scende. Se sia un
    /// atterraggio o uno schianto lo dice [`is_crash`].
    Ground { vz: f32 },
    /// L'uscita dal quadrato dell'area (`World::bound_half`).
    OutOfBounds,
}

/// Velocità verticale d'appoggio oltre la quale il contatto con la terra è uno
/// schianto e non un atterraggio, in m/s. **Scelta del programma**, non
/// verificata sul drone vero. Verificato su ArduPilot master:
/// `Copter::crash_check()` (`ArduCopter/crash_check.cpp`) non guarda la
/// velocità verticale ma accelerazione filtrata, angolo di inclinazione,
/// errore d'assetto e modulo della velocità per 2 s, quindi questa soglia non
/// ne è una copia. Sta sopra `PILOT_SPD_DN` di fabbrica (2,5 m/s): la discesa lecita
/// a fondo corsa della levetta in AltHold non è uno schianto, e 0,5 m/s di margine
/// coprono il sorpasso del controllore all'appoggio. Da confermare al banco (Task 30).
/// Non verificato: il valore di fabbrica della discesa di Land
/// (`LAND_SPD_MS`, in `ModeLand::var_info` di `ArduCopter/mode_land.cpp`, il
/// cui default `LAND_SPD_MS_DEFAULT` non è stato letto).
pub const CRASH_VZ_MPS: f32 = 3.0;

/// Vero se un appoggio con questa velocità verticale (m/s, positiva verso il
/// basso) è uno schianto: oltre [`CRASH_VZ_MPS`], o un numero non valido (il
/// lato severo). Alla soglia esatta è ancora un atterraggio.
pub fn is_crash(vz: f32) -> bool {
    vz.is_nan() || vz > CRASH_VZ_MPS
}

/// Il primo contatto del tratto da `from` a `to`, con il passo letto come
/// lungo un secondo: la velocità verticale di [`Contact::Ground`] è lo
/// spostamento verticale in metri. **Attenzione:** la `vz` di `Ground` è in
/// m/s solo con un passo di un secondo; con passi più corti viene troppo bassa
/// e uno schianto sembra un atterraggio. Chi conosce la durata vera del passo
/// (il finto) usa [`contact_timed`].
pub fn contact(world: &World, from: P3, to: P3) -> Contact {
    contact_timed(world, from, to, 1.0)
}

/// Il primo contatto del tratto da `from` a `to` percorso in `dt` secondi:
/// la velocità verticale di [`Contact::Ground`] è lo spostamento verticale su
/// `dt`. Con un punto non finito non c'è contatto. Un `dt` non finito o non
/// positivo non nasconde nessun urto (solidi e confine non lo usano): solo la
/// velocità verticale della terra diventa NaN, che [`is_crash`] conta come
/// schianto, il lato severo.
pub fn contact_timed(world: &World, from: P3, to: P3, dt: f32) -> Contact {
    if !from.is_finite() || !to.is_finite() {
        return Contact::None;
    }
    let dt_ok = dt.is_finite() && dt > 0.0;
    let seg = Segment::new(from, to);
    // (istante nel passo da 0 a 1, ordine a parità, contatto)
    let mut best: Option<(f64, u8, Contact)> = None;
    let mut offer = |t: f64, rank: u8, c: Contact| {
        let better = match best {
            None => true,
            Some((bt, br, _)) => t < bt || (t == bt && rank < br),
        };
        if better {
            best = Some((t, rank, c));
        }
    };
    for (i, solid) in world.solids.iter().enumerate() {
        if let Some(t) = hit_solid(&seg, solid) {
            offer(t, 0, Contact::Solid(i));
        }
    }
    if let Some(t) = hit_ground(&seg) {
        let down = (f64::from(to.d) - f64::from(from.d)).max(0.0);
        offer(
            t,
            1,
            Contact::Ground {
                vz: if dt_ok {
                    (down / f64::from(dt)) as f32
                } else {
                    f32::NAN
                },
            },
        );
    }
    if let Some(t) = hit_bounds(&seg, world.bound_half) {
        offer(t, 2, Contact::OutOfBounds);
    }
    best.map_or(Contact::None, |(_, _, c)| c)
}

/// Vero se il tratto da `from` a `to` incontra uno dei `solids` (con lo stesso ingrossamento
/// di [`contact`]): solo i solidi, la terra e il confine non contano. Per chi vuole sapere
/// se la strada è libera da un sottoinsieme dei solidi del mondo (la telecamera, che non
/// conta chiome e recinzione) senza copiarli. Un punto non finito non incontra niente.
pub fn hits_any<'a>(solids: impl IntoIterator<Item = &'a Solid>, from: P3, to: P3) -> bool {
    if !from.is_finite() || !to.is_finite() {
        return false;
    }
    let seg = Segment::new(from, to);
    solids
        .into_iter()
        .any(|solid| hit_solid(&seg, solid).is_some())
}

/// Il tratto di un passo, in f64 per tenere i conti dei passi lunghi.
struct Segment {
    from: [f64; 3],
    delta: [f64; 3],
}

impl Segment {
    fn new(from: P3, to: P3) -> Self {
        let f = [f64::from(from.n), f64::from(from.e), f64::from(from.d)];
        let t = [f64::from(to.n), f64::from(to.e), f64::from(to.d)];
        Self {
            from: f,
            delta: [t[0] - f[0], t[1] - f[1], t[2] - f[2]],
        }
    }
}

/// Sotto questa soglia un coefficiente del secondo grado o la lunghezza di un
/// passo sull'asse sono zero.
const EPS: f64 = 1e-12;

/// L'intervallo di `t`, dentro `range`, in cui `lo <= from + t * delta <= hi`
/// su un asse; `None` se non c'è.
fn slab(from: f64, delta: f64, lo: f64, hi: f64, range: (f64, f64)) -> Option<(f64, f64)> {
    if delta.abs() < EPS {
        return (from >= lo && from <= hi).then_some(range);
    }
    let (a, b) = ((lo - from) / delta, (hi - from) / delta);
    let (a, b) = if a <= b { (a, b) } else { (b, a) };
    let (t0, t1) = (range.0.max(a), range.1.min(b));
    (t0 <= t1).then_some((t0, t1))
}

/// Il primo `t` in `[lo, hi]` con `a t² + b t + c <= 0`.
fn first_non_positive(a: f64, b: f64, c: f64, lo: f64, hi: f64) -> Option<f64> {
    let f = |t: f64| (a * t + b) * t + c;
    if f(lo) <= 0.0 {
        return Some(lo);
    }
    // Con f(lo) > 0 il primo punto buono è la prima radice dentro l'intervallo.
    let mut roots = [f64::NAN; 2];
    if a.abs() < EPS {
        if b.abs() >= EPS {
            roots[0] = -c / b;
        }
    } else {
        let disc = b * b - 4.0 * a * c;
        if disc >= 0.0 {
            let s = disc.sqrt();
            roots = [(-b - s) / (2.0 * a), (-b + s) / (2.0 * a)];
        }
    }
    roots
        .into_iter()
        .filter(|r| *r >= lo && *r <= hi)
        .min_by(f64::total_cmp)
}

/// Il primo `t` del tratto dentro un solido di rotazione verticale: asse in
/// `(cn, ce)`, base a `d = base_d`, raggio `r0 - slope * h` a `h` metri sopra
/// la base, per `h` fra `h_lo` e `h_hi`.
fn first_in_revolution(
    seg: &Segment,
    (cn, ce): (f64, f64),
    base_d: f64,
    (r0, slope): (f64, f64),
    (h_lo, h_hi): (f64, f64),
) -> Option<f64> {
    // h(t) = h0 + t dh.
    let h0 = base_d - seg.from[2];
    let dh = -seg.delta[2];
    let (t0, t1) = slab(h0, dh, h_lo, h_hi, (0.0, 1.0))?;
    // Raggio ingrossato: r(t) = aa + bb t.
    let aa = r0 - slope * h0;
    let bb = -slope * dh;
    let (x, y) = (seg.from[0] - cn, seg.from[1] - ce);
    let (dx, dy) = (seg.delta[0], seg.delta[1]);
    let a = dx * dx + dy * dy - bb * bb;
    let b = 2.0 * (x * dx + y * dy) - 2.0 * aa * bb;
    let c = x * x + y * y - aa * aa;
    first_non_positive(a, b, c, t0, t1)
}

fn hit_solid(seg: &Segment, solid: &Solid) -> Option<f64> {
    if !solid.is_valid() {
        return None;
    }
    match *solid {
        // La piazzola è terra: la tocca `hit_ground`.
        Solid::Pad { .. } => None,
        Solid::Pole { at, radius, height } => hit_cylinder(seg, at, radius, height),
        Solid::Cone { at, radius, height } => hit_cone(seg, at, radius, height),
        Solid::Gate {
            at,
            yaw,
            width,
            height,
            bar,
        } => hit_gate(seg, at, yaw, [width, height, bar]),
        Solid::Prop { shape, .. } => match shape {
            Shape::Cylinder { at, radius, height } => hit_cylinder(seg, at, radius, height),
            Shape::Cone { at, radius, height } => hit_cone(seg, at, radius, height),
            Shape::Ellipsoid { at, radii } => hit_ellipsoid(seg, at, radii),
            Shape::Block {
                at,
                yaw,
                half,
                height,
            } => hit_block(seg, at, yaw, half, height),
            // Una superficie piatta è terra: la tocca `hit_ground`.
            Shape::Flat { .. } | Shape::Patch { .. } => None,
        },
    }
}

/// Un cilindro verticale ingrossato del raggio del drone (anche sopra la cima e
/// sotto la base: la cima è un cappuccio piatto, il lato severo).
fn hit_cylinder(seg: &Segment, at: P3, radius: f32, height: f32) -> Option<f64> {
    let r = f64::from(DRONE_RADIUS_M);
    first_in_revolution(
        seg,
        (f64::from(at.n), f64::from(at.e)),
        f64::from(at.d),
        (f64::from(radius) + r, 0.0),
        (-r, f64::from(height) + r),
    )
}

fn hit_cone(seg: &Segment, at: P3, radius: f32, height: f32) -> Option<f64> {
    let r = f64::from(DRONE_RADIUS_M);
    let (radius, height) = (f64::from(radius), f64::from(height));
    let slope = radius / height;
    let axis = (f64::from(at.n), f64::from(at.e));
    let base = f64::from(at.d);
    // Il tronco di cono ingrossato di `r` in perpendicolare al fianco
    // (in orizzontale `r * sqrt(1 + slope²)`), e sopra la punta il
    // cappuccio. Il tronco usato è più largo del vero, alla base e alla
    // punta, di `r * (sqrt(1 + slope²) - 1)`: il vero lì è tondo (un
    // quarto di sfera di raggio `r` attorno allo spigolo e alla punta)
    // e il tronco ne prolunga il fianco. Mai più stretto: lato severo.
    let cone = first_in_revolution(
        seg,
        axis,
        base,
        (radius + r * slope.hypot(1.0), slope),
        (0.0, height),
    );
    let cap = first_in_revolution(seg, axis, base, (r, 0.0), (height, height + r));
    // Sotto la base, il tappo piatto largo quanto il tronco alla base: per un cono
    // sollevato da terra (un piano del cedro) copre la pancia sotto l'aggetto. Un cono
    // a terra non lo sente: il drone non è mai sotto la terra.
    let under = first_in_revolution(
        seg,
        axis,
        base,
        (radius + r * slope.hypot(1.0), 0.0),
        (-r, 0.0),
    );
    [cone, cap, under]
        .into_iter()
        .flatten()
        .min_by(f64::total_cmp)
}

/// Un ellissoide ingrossato del raggio del drone: l'ellissoide con tutti i
/// semiassi moltiplicati per `1 + r / minimo`. È la forma più semplice che
/// contiene di sicuro la somma di Minkowski con la sfera del drone: l'ellissoide
/// contiene una sfera di raggio `minimo`, quindi `E ⊕ B(r) ⊆ E ⊕ (r / minimo) E =
/// (1 + r / minimo) E`. Mai più stretto del vero (lato severo); in una sfera è
/// esatto, in un ellissoide allungato è largo di `r * (a / minimo - 1)` sul
/// semiasse `a` (una chioma di 6 × 6 × 4,5 m: 12 cm; un cespuglio di 4 × 2,2 ×
/// 1,5 m: 58 cm sull'asse lungo).
fn hit_ellipsoid(seg: &Segment, at: P3, radii: [f32; 3]) -> Option<f64> {
    let r = f64::from(DRONE_RADIUS_M);
    let smallest = radii
        .iter()
        .copied()
        .map(f64::from)
        .fold(f64::MAX, f64::min);
    let k = 1.0 + r / smallest;
    let centre = [f64::from(at.n), f64::from(at.e), f64::from(at.d)];
    // Nel riferimento dell'ellissoide scalato diventa la sfera unitaria. Il
    // semiasse verticale guarda in su: il verso di `d` è opposto, ma il quadrato
    // non lo sente.
    let scale = [
        f64::from(radii[0]) * k,
        f64::from(radii[1]) * k,
        f64::from(radii[2]) * k,
    ];
    let x: [f64; 3] = std::array::from_fn(|i| (seg.from[i] - centre[i]) / scale[i]);
    let dx: [f64; 3] = std::array::from_fn(|i| seg.delta[i] / scale[i]);
    let dot = |a: &[f64; 3], b: &[f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    first_non_positive(
        dot(&dx, &dx),
        2.0 * dot(&x, &dx),
        dot(&x, &x) - 1.0,
        0.0,
        1.0,
    )
}

/// Un blocco ingrossato del raggio del drone, come scatola (agli spigoli il
/// margine è un poco largo, il lato severo): nel riferimento del blocco `u` di
/// traverso, `w` lungo la direzione `yaw`, `z` in alto dalla base (come
/// `hit_gate`). Sotto la base la scatola arriva fino a `-r`: la terra la
/// ferma comunque prima.
fn hit_block(seg: &Segment, at: P3, yaw: f32, half: [f32; 2], height: f32) -> Option<f64> {
    let r = f64::from(DRONE_RADIUS_M);
    let (s, c) = f64::from(yaw).sin_cos();
    let local = |n: f64, e: f64, d: f64| [c * n + s * e, -s * n + c * e, -d];
    let from = local(
        seg.from[0] - f64::from(at.n),
        seg.from[1] - f64::from(at.e),
        seg.from[2] - f64::from(at.d),
    );
    let delta = local(seg.delta[0], seg.delta[1], seg.delta[2]);
    let lo_hi = [
        (-f64::from(half[0]) - r, f64::from(half[0]) + r),
        (-f64::from(half[1]) - r, f64::from(half[1]) + r),
        (-r, f64::from(height) + r),
    ];
    let mut range = (0.0, 1.0);
    for axis in 0..3 {
        range = slab(from[axis], delta[axis], lo_hi[axis].0, lo_hi[axis].1, range)?;
    }
    Some(range.0)
}

/// Le quattro travi di una porta, scatole ingrossate del raggio del drone, nel
/// riferimento della porta: `u` laterale, `w` lungo l'attraversamento, `z` in
/// alto.
fn hit_gate(seg: &Segment, at: P3, yaw: f32, [width, height, bar]: [f32; 3]) -> Option<f64> {
    let (w2, h2, b) = (
        f64::from(width) / 2.0,
        f64::from(height) / 2.0,
        f64::from(bar),
    );
    let r = f64::from(DRONE_RADIUS_M);
    let (s, c) = f64::from(yaw).sin_cos();
    // Dal nord-est-giù al riferimento della porta (lineare: vale per il punto
    // di partenza, tolto il centro, e per lo spostamento).
    let local = |n: f64, e: f64, d: f64| [-s * n + c * e, c * n + s * e, -d];
    let from = local(
        seg.from[0] - f64::from(at.n),
        seg.from[1] - f64::from(at.e),
        seg.from[2] - f64::from(at.d),
    );
    let delta = local(seg.delta[0], seg.delta[1], seg.delta[2]);
    // Le travi: [u_lo, u_hi, w_lo, w_hi, z_lo, z_hi], prima dell'ingrossamento.
    let beams = [
        [-w2 - b, -w2, -b / 2.0, b / 2.0, -h2 - b, h2 + b],
        [w2, w2 + b, -b / 2.0, b / 2.0, -h2 - b, h2 + b],
        [-w2 - b, w2 + b, -b / 2.0, b / 2.0, h2, h2 + b],
        [-w2 - b, w2 + b, -b / 2.0, b / 2.0, -h2 - b, -h2],
    ];
    beams
        .iter()
        .filter_map(|m| {
            let mut range = (0.0, 1.0);
            for axis in 0..3 {
                range = slab(
                    from[axis],
                    delta[axis],
                    m[2 * axis] - r,
                    m[2 * axis + 1] + r,
                    range,
                )?;
            }
            Some(range.0)
        })
        .min_by(f64::total_cmp)
}

/// L'istante in cui il tratto raggiunge la terra: subito se parte già a terra e
/// non sale, altrimenti dove attraversa `d = 0` scendendo.
fn hit_ground(seg: &Segment) -> Option<f64> {
    let (d0, dd) = (seg.from[2], seg.delta[2]);
    let d1 = d0 + dd;
    if d0 >= 0.0 {
        return (d1 >= 0.0).then_some(0.0);
    }
    (d1 >= 0.0).then(|| -d0 / dd)
}

/// L'istante in cui il tratto esce dal quadrato di mezzo lato `half`; subito se
/// parte già fuori. Un confine non finito, nullo o negativo non esiste (è
/// spento): un mondo senza area valida non fa uscire il drone a ogni passo.
fn hit_bounds(seg: &Segment, half: f32) -> Option<f64> {
    if !half.is_finite() || half <= 0.0 {
        return None;
    }
    let half = f64::from(half);
    (0..2)
        .filter_map(|axis| {
            let (p0, dp) = (seg.from[axis], seg.delta[axis]);
            let p1 = p0 + dp;
            if p0.abs() > half {
                Some(0.0)
            } else if p1.abs() > half {
                Some((half.copysign(dp) - p0) / dp)
            } else {
                None
            }
        })
        .min_by(f64::total_cmp)
}

#[cfg(test)]
mod tests {
    use super::super::world::{Material, Shape, Solid, AREA_HALF_M, DRONE_RADIUS_M};
    use super::*;
    use crate::figure::{PROP_RADIUS, UNIT_M};

    fn p(n: f32, e: f32, alt: f32) -> P3 {
        P3::new(n, e, -alt)
    }

    fn world(solids: Vec<Solid>) -> World {
        World {
            solids,
            bound_half: AREA_HALF_M,
        }
    }

    fn pole(n: f32, e: f32) -> Solid {
        Solid::Pole {
            at: P3::new(n, e, 0.0),
            radius: 0.1,
            height: 3.0,
        }
    }

    /// Una porta a 2 m di quota, apertura 2 × 1,5 m, travi da 0,1 m, da
    /// attraversare verso nord.
    fn gate(yaw: f32) -> Solid {
        Solid::Gate {
            at: P3::new(5.0, 0.0, -2.0),
            yaw,
            width: 2.0,
            height: 1.5,
            bar: 0.1,
        }
    }

    #[test]
    fn a_pole_stops_a_drone_that_passes_through_in_one_step() {
        let w = world(vec![pole(5.0, 0.0)]);
        // Un passo lungo: parte prima del paletto e arriva dopo. Non è un salto.
        assert_eq!(
            contact(&w, p(0.0, 0.0, 1.0), p(10.0, 0.0, 1.0)),
            Contact::Solid(0)
        );
        // Il verso opposto, e un passo che finisce dentro.
        assert_eq!(
            contact(&w, p(10.0, 0.0, 1.0), p(0.0, 0.0, 1.0)),
            Contact::Solid(0)
        );
        assert_eq!(
            contact(&w, p(0.0, 0.0, 1.0), p(5.0, 0.0, 1.0)),
            Contact::Solid(0)
        );
        // Un passo che non lo raggiunge, o che lo lascia di lato, o sopra.
        assert_eq!(
            contact(&w, p(0.0, 0.0, 1.0), p(4.0, 0.0, 1.0)),
            Contact::None
        );
        assert_eq!(
            contact(&w, p(0.0, 2.0, 1.0), p(10.0, 2.0, 1.0)),
            Contact::None
        );
        assert_eq!(
            contact(&w, p(0.0, 0.0, 3.6), p(10.0, 0.0, 3.6)),
            Contact::None
        );
    }

    #[test]
    fn the_pole_is_fattened_by_the_drone_radius() {
        let w = world(vec![pole(5.0, 0.0)]);
        let reach = 0.1 + DRONE_RADIUS_M;
        assert_eq!(
            contact(&w, p(0.0, reach - 0.02, 1.0), p(10.0, reach - 0.02, 1.0)),
            Contact::Solid(0)
        );
        assert_eq!(
            contact(&w, p(0.0, reach + 0.02, 1.0), p(10.0, reach + 0.02, 1.0)),
            Contact::None
        );
        // Un passo che sale e attraversa l'asse in verticale.
        assert_eq!(
            contact(&w, p(5.0, 0.0, 6.0), p(5.0, 0.0, 1.0)),
            Contact::Solid(0)
        );
    }

    #[test]
    fn a_cone_is_wide_at_the_base_and_narrow_at_the_tip() {
        let w = world(vec![Solid::Cone {
            at: P3::new(5.0, 0.0, 0.0),
            radius: 1.0,
            height: 2.0,
        }]);
        // A metà altezza il cono ha raggio 0,5: con il drone 0,5 + 0,35.
        assert_eq!(
            contact(&w, p(0.0, 0.8, 1.0), p(10.0, 0.8, 1.0)),
            Contact::Solid(0)
        );
        assert_eq!(
            contact(&w, p(0.0, 0.9, 1.0), p(10.0, 0.9, 1.0)),
            Contact::None
        );
        // Vicino alla base lo stesso passo a 0,9 lo prende (raggio 0,95 + 0,35).
        assert_eq!(
            contact(&w, p(0.0, 1.2, 0.1), p(10.0, 1.2, 0.1)),
            Contact::Solid(0)
        );
        // Sopra la punta con il margine del drone passa; appena sotto no.
        assert_eq!(
            contact(&w, p(0.0, 0.0, 2.5), p(10.0, 0.0, 2.5)),
            Contact::None
        );
        assert_eq!(
            contact(&w, p(0.0, 0.0, 2.2), p(10.0, 0.0, 2.2)),
            Contact::Solid(0)
        );
        // Dall'alto, in verticale, sulla punta.
        assert_eq!(
            contact(&w, p(5.0, 0.0, 4.0), p(5.0, 0.0, 1.0)),
            Contact::Solid(0)
        );
    }

    #[test]
    fn a_gate_lets_the_drone_through_the_middle_and_stops_it_on_the_bar() {
        let w = world(vec![gate(0.0)]);
        // Nel mezzo dell'apertura, a 2 m: passa, anche con un passo lungo.
        assert_eq!(
            contact(&w, p(0.0, 0.0, 2.0), p(10.0, 0.0, 2.0)),
            Contact::None
        );
        // Sul montante destro (est +1,05) e su quello sinistro.
        assert_eq!(
            contact(&w, p(0.0, 1.05, 2.0), p(10.0, 1.05, 2.0)),
            Contact::Solid(0)
        );
        assert_eq!(
            contact(&w, p(0.0, -1.05, 2.0), p(10.0, -1.05, 2.0)),
            Contact::Solid(0)
        );
        // Sulla trave alta (apertura sopra a 2,75 m) e su quella bassa (1,25 m).
        assert_eq!(
            contact(&w, p(0.0, 0.0, 3.0), p(10.0, 0.0, 3.0)),
            Contact::Solid(0)
        );
        assert_eq!(
            contact(&w, p(0.0, 0.0, 1.0), p(10.0, 0.0, 1.0)),
            Contact::Solid(0)
        );
        // Di lato, sopra e sotto, a distanza: passa.
        assert_eq!(
            contact(&w, p(0.0, 3.0, 2.0), p(10.0, 3.0, 2.0)),
            Contact::None
        );
        assert_eq!(
            contact(&w, p(0.0, 0.0, 4.0), p(10.0, 0.0, 4.0)),
            Contact::None
        );
        // Il margine del drone stringe l'apertura: al bordo del passaggio libero
        // (1 - 0,35 = 0,65) passa, appena oltre urta.
        assert_eq!(
            contact(&w, p(0.0, 0.6, 2.0), p(10.0, 0.6, 2.0)),
            Contact::None
        );
        assert_eq!(
            contact(&w, p(0.0, 0.7, 2.0), p(10.0, 0.7, 2.0)),
            Contact::Solid(0)
        );
    }

    #[test]
    fn a_gate_follows_its_yaw() {
        // Attraversata verso est: il passaggio è lungo la riga est del centro.
        let w = world(vec![gate(std::f32::consts::FRAC_PI_2)]);
        let at = |n: f32, e: f32, alt: f32| p(n, e, alt);
        assert_eq!(
            contact(&w, at(5.0, -5.0, 2.0), at(5.0, 5.0, 2.0)),
            Contact::None
        );
        // Il montante sta ora a nord e a sud dell'apertura (n = 5 ± 1,05).
        assert_eq!(
            contact(&w, at(6.05, -5.0, 2.0), at(6.05, 5.0, 2.0)),
            Contact::Solid(0)
        );
        // Contro il piano della porta, sul nord: la trave la ferma.
        assert_eq!(
            contact(&w, at(0.0, 0.0, 2.0), at(10.0, 0.0, 2.0)),
            Contact::Solid(0)
        );
    }

    #[test]
    fn the_pad_is_ground_not_an_obstacle() {
        let pad = Solid::Pad {
            at: P3::new(0.0, 0.0, 0.0),
            radius: 1.0,
        };
        let w = world(vec![pad]);
        // Sopra la piazzola si vola senza urtare.
        assert_eq!(
            contact(&w, p(-3.0, 0.0, 0.5), p(3.0, 0.0, 0.5)),
            Contact::None
        );
        // Un atterraggio dolce sulla piazzola è terra, mai `Solid`.
        match contact_timed(&w, p(0.0, 0.0, 0.1), p(0.0, 0.0, -0.0), 0.5) {
            Contact::Ground { vz } => assert!(!is_crash(vz)),
            other => panic!("atteso Ground: {other:?}"),
        }
        // Una piazzola non valida non cambia niente.
        let bad = world(vec![Solid::Pad {
            at: P3::new(0.0, 0.0, 0.0),
            radius: -1.0,
        }]);
        assert_eq!(
            contact(&bad, p(-3.0, 0.0, 0.5), p(3.0, 0.0, 0.5)),
            Contact::None
        );
    }

    #[test]
    fn touching_the_ground_fast_is_a_crash_slow_is_a_landing() {
        let w = world(Vec::new());
        // Scende di 0,3 m in un secondo: 0,3 m/s, un atterraggio.
        match contact_timed(&w, p(0.0, 0.0, 0.3), p(0.0, 0.0, 0.0), 1.0) {
            Contact::Ground { vz } => {
                assert!((vz - 0.3).abs() < 1e-6, "{vz}");
                assert!(!is_crash(vz));
            }
            other => panic!("atteso Ground: {other:?}"),
        }
        // Scende di 1,5 m in 0,1 s: 15 m/s, uno schianto (e va oltre la terra).
        match contact_timed(&w, p(0.0, 0.0, 1.0), p(0.0, 0.0, -0.5), 0.1) {
            Contact::Ground { vz } => {
                assert!((vz - 15.0).abs() < 1e-3, "{vz}");
                assert!(is_crash(vz));
            }
            other => panic!("atteso Ground: {other:?}"),
        }
        // La soglia: esattamente CRASH_VZ_MPS è ancora un atterraggio, poco più no.
        assert!(!is_crash(CRASH_VZ_MPS));
        assert!(is_crash(CRASH_VZ_MPS + 0.01));
        assert!(!is_crash(0.0));
        assert!(is_crash(f32::NAN));
        // Senza durata il passo vale un secondo.
        assert_eq!(
            contact(&w, p(0.0, 0.0, 0.5), p(0.0, 0.0, 0.0)),
            Contact::Ground { vz: 0.5 }
        );
        // Fermo a terra: terra, velocità zero. Un decollo non è un contatto.
        assert_eq!(
            contact(&w, p(0.0, 0.0, 0.0), p(0.0, 0.0, 0.0)),
            Contact::Ground { vz: 0.0 }
        );
        assert_eq!(
            contact(&w, p(0.0, 0.0, 0.0), p(0.0, 0.0, 0.1)),
            Contact::None
        );
        // Scivolare a terra senza scendere ha velocità verticale zero.
        assert_eq!(
            contact(&w, p(0.0, 0.0, 0.0), p(1.0, 0.0, 0.0)),
            Contact::Ground { vz: 0.0 }
        );
    }

    #[test]
    fn leaving_the_square_is_out_of_bounds() {
        let w = world(vec![pole(25.0, 0.0), pole(10.0, 3.0)]);
        assert_eq!(
            contact(&w, p(19.0, 0.0, 1.0), p(21.0, 0.0, 1.0)),
            Contact::OutOfBounds
        );
        assert_eq!(
            contact(&w, p(0.0, -19.0, 1.0), p(0.0, -21.0, 1.0)),
            Contact::OutOfBounds
        );
        assert_eq!(
            contact(&w, p(19.0, 19.0, 1.0), p(19.0, 19.9, 1.0)),
            Contact::None
        );
        // Dentro: il confine è esattamente il mezzo lato.
        assert_eq!(
            contact(&w, p(0.0, 0.0, 1.0), p(AREA_HALF_M, 0.0, 1.0)),
            Contact::None
        );
        // Un passo che esce prima di arrivare a un paletto fuori area: fuori area.
        assert_eq!(
            contact(&w, p(19.0, 0.0, 1.0), p(30.0, 0.0, 1.0)),
            Contact::OutOfBounds
        );
        // Un passo che urta il paletto dentro l'area prima di uscire: l'urto.
        assert_eq!(
            contact(&w, p(0.0, 3.0, 1.0), p(30.0, 3.0, 1.0)),
            Contact::Solid(1)
        );
        // Il confine del mondo è suo, non una costante.
        let small = World {
            solids: Vec::new(),
            bound_half: 5.0,
        };
        assert_eq!(
            contact(&small, p(4.0, 0.0, 1.0), p(6.0, 0.0, 1.0)),
            Contact::OutOfBounds
        );
        // Un confine non finito è spento, senza panico.
        let off = World {
            solids: Vec::new(),
            bound_half: f32::NAN,
        };
        assert_eq!(
            contact(&off, p(0.0, 0.0, 1.0), p(90.0, 0.0, 1.0)),
            Contact::None
        );
    }

    #[test]
    fn the_earliest_contact_wins() {
        // Scende in diagonale: tocca la terra (a 5 m) prima del paletto (a 8 m).
        let w = world(vec![pole(8.0, 0.0)]);
        match contact_timed(&w, p(0.0, 0.0, 1.0), p(10.0, 0.0, -1.0), 1.0) {
            Contact::Ground { .. } => {}
            other => panic!("atteso Ground: {other:?}"),
        }
        // Il paletto che sta prima del punto di arrivo a terra vince.
        assert_eq!(
            contact(&w, p(0.0, 0.0, 1.0), p(10.0, 0.0, 0.5)),
            Contact::Solid(0)
        );
    }

    #[test]
    fn the_first_solid_met_wins_not_the_lowest_index() {
        // Due paletti sullo stesso passo: quello a 8 m ha l'indice più basso, ma
        // il passo incontra prima quello a 3 m (indice 1).
        let w = world(vec![pole(8.0, 0.0), pole(3.0, 0.0)]);
        assert_eq!(
            contact(&w, p(0.0, 0.0, 1.0), p(10.0, 0.0, 1.0)),
            Contact::Solid(1)
        );
        // Dall'altra parte il primo è quello a 8 m.
        assert_eq!(
            contact(&w, p(10.0, 0.0, 1.0), p(0.0, 0.0, 1.0)),
            Contact::Solid(0)
        );
    }

    #[test]
    fn starting_inside_a_solid_is_a_contact_at_once() {
        // Parte dentro il paletto, e il passo poi si allontana: è già un urto.
        let w = world(vec![pole(5.0, 0.0)]);
        assert_eq!(
            contact(&w, p(5.0, 0.0, 1.0), p(5.0, 3.0, 1.0)),
            Contact::Solid(0)
        );
        // Anche prima della terra e del confine lungo lo stesso passo.
        assert_eq!(
            contact(&w, p(5.0, 0.0, 1.0), p(5.0, 0.0, -1.0)),
            Contact::Solid(0)
        );
    }

    #[test]
    fn a_tie_goes_solid_then_ground_then_bounds() {
        // Parte a terra dentro un paletto: solido e terra a t = 0, vince il solido.
        let w = world(vec![pole(5.0, 0.0)]);
        assert_eq!(
            contact(&w, p(5.0, 0.0, 0.0), p(6.0, 0.0, 0.0)),
            Contact::Solid(0)
        );
        // Parte a terra fuori dall'area: terra e confine a t = 0, vince la terra.
        let w = world(Vec::new());
        assert_eq!(
            contact(&w, p(25.0, 0.0, 0.0), p(26.0, 0.0, 0.0)),
            Contact::Ground { vz: 0.0 }
        );
        // Parte in aria fuori dall'area: solo il confine.
        assert_eq!(
            contact(&w, p(25.0, 0.0, 1.0), p(26.0, 0.0, 1.0)),
            Contact::OutOfBounds
        );
    }

    #[test]
    fn a_cone_flank_is_fattened_perpendicular_not_horizontally() {
        // Raggio 1, altezza 2: a h = 1 il cono ha raggio 0,5 e il fianco è
        // inclinato di un fattore sqrt(1 + 0,25) = 1,118, cioè 0,391 m di margine
        // in orizzontale per 0,35 m in perpendicolare. 0,88 m dall'asse è dentro.
        let w = world(vec![Solid::Cone {
            at: P3::new(5.0, 0.0, 0.0),
            radius: 1.0,
            height: 2.0,
        }]);
        assert_eq!(
            contact(&w, p(0.0, 0.88, 1.0), p(10.0, 0.88, 1.0)),
            Contact::Solid(0)
        );
        assert_eq!(
            contact(&w, p(0.0, 0.92, 1.0), p(10.0, 0.92, 1.0)),
            Contact::None
        );
    }

    #[test]
    fn a_non_positive_bound_is_off_like_a_non_finite_one() {
        for half in [0.0, -5.0, f32::NEG_INFINITY] {
            let w = World {
                solids: Vec::new(),
                bound_half: half,
            };
            assert_eq!(
                contact(&w, p(0.0, 0.0, 1.0), p(90.0, 0.0, 1.0)),
                Contact::None,
                "{half}"
            );
        }
    }

    #[test]
    fn nan_positions_are_no_contact_and_never_panic() {
        let w = world(vec![pole(5.0, 0.0), gate(0.0)]);
        let ok = p(0.0, 0.0, 1.0);
        for bad in [
            P3::new(f32::NAN, 0.0, -1.0),
            P3::new(0.0, f32::NAN, -1.0),
            P3::new(0.0, 0.0, f32::NAN),
            P3::new(f32::INFINITY, 0.0, -1.0),
            P3::new(0.0, f32::NEG_INFINITY, -1.0),
        ] {
            assert_eq!(contact(&w, bad, ok), Contact::None);
            assert_eq!(contact(&w, ok, bad), Contact::None);
            assert_eq!(contact(&w, bad, bad), Contact::None);
        }
        // Una durata non valida non nasconde gli urti che non la usano: solo la
        // velocità verticale della terra diventa NaN, che è uno schianto.
        for dt in [f32::NAN, 0.0, -1.0, f32::INFINITY] {
            assert_eq!(
                contact_timed(&w, p(0.0, 0.0, 1.0), p(10.0, 0.0, 1.0), dt),
                Contact::Solid(0)
            );
            match contact_timed(&w, p(0.0, 0.0, 1.0), p(0.0, 0.0, -1.0), dt) {
                Contact::Ground { vz } => assert!(vz.is_nan() && is_crash(vz)),
                other => panic!("atteso Ground: {other:?}"),
            }
            let small = World {
                solids: Vec::new(),
                bound_half: 5.0,
            };
            assert_eq!(
                contact_timed(&small, p(4.0, 0.0, 1.0), p(6.0, 0.0, 1.0), dt),
                Contact::OutOfBounds
            );
        }
        // Solidi con misure non valide o non finite sono invisibili.
        let junk = world(vec![
            Solid::Pole {
                at: P3::new(f32::NAN, 0.0, 0.0),
                radius: 0.1,
                height: 3.0,
            },
            Solid::Pole {
                at: P3::new(5.0, 0.0, 0.0),
                radius: f32::NAN,
                height: 3.0,
            },
            Solid::Cone {
                at: P3::new(5.0, 0.0, 0.0),
                radius: 1.0,
                height: 0.0,
            },
            Solid::Cone {
                at: P3::new(5.0, 0.0, 0.0),
                radius: -1.0,
                height: 2.0,
            },
            Solid::Gate {
                at: P3::new(5.0, 0.0, -2.0),
                yaw: f32::NAN,
                width: 2.0,
                height: 1.5,
                bar: 0.1,
            },
            Solid::Gate {
                at: P3::new(5.0, 0.0, -2.0),
                yaw: 0.0,
                width: 0.0,
                height: 1.5,
                bar: 0.1,
            },
        ]);
        assert_eq!(
            contact(&junk, p(0.0, 0.0, 1.0), p(10.0, 0.0, 1.0)),
            Contact::None
        );
        // Un solido valido in coda allo stesso mondo si vede, con il suo indice:
        // i non validi si saltano senza avvelenare gli altri.
        let mut mixed = junk.clone();
        mixed.solids.push(pole(5.0, 0.0));
        assert_eq!(
            contact(&mixed, p(0.0, 0.0, 1.0), p(10.0, 0.0, 1.0)),
            Contact::Solid(mixed.solids.len() - 1)
        );
    }

    fn prop(shape: Shape) -> Solid {
        Solid::Prop {
            shape,
            material: Material::Wood,
        }
    }

    /// Un ellissoide di semiassi 4 (nord), 2 (est) e 1,5 (alto) m, con il centro
    /// a 3 m di quota.
    fn egg() -> Solid {
        prop(Shape::Ellipsoid {
            at: P3::new(5.0, 0.0, -3.0),
            radii: [4.0, 2.0, 1.5],
        })
    }

    #[test]
    fn an_ellipsoid_stops_a_pass_through_and_is_fattened_on_every_axis() {
        let w = world(vec![egg()]);
        let hit = |from: P3, to: P3| contact(&w, from, to) == Contact::Solid(0);
        // Un passo lungo da una parte all'altra non è un salto.
        assert!(hit(p(-5.0, 0.0, 3.0), p(15.0, 0.0, 3.0)));
        // Ogni semiasse cresce di `1 + r / minimo` (il minimo è 1,5 m): si passa a
        // 2 cm dentro e a 2 cm fuori dal margine, su ognuno dei tre assi.
        let k = 1.0 + DRONE_RADIUS_M / 1.5;
        for dd in [-0.02, 0.02] {
            let inside = dd < 0.0;
            let n = 5.0 - 4.0 * k - dd;
            assert_eq!(hit(p(n, -9.0, 3.0), p(n, 9.0, 3.0)), inside, "nord {dd}");
            let e = 2.0 * k + dd;
            assert_eq!(hit(p(-9.0, e, 3.0), p(19.0, e, 3.0)), inside, "est {dd}");
            let up = 3.0 + 1.5 * k + dd;
            assert_eq!(hit(p(-9.0, 0.0, up), p(19.0, 0.0, up)), inside, "su {dd}");
        }
        // Un passo che finisce dentro, e uno fermo dentro: subito.
        assert!(hit(p(0.0, 0.0, 3.0), p(5.0, 0.0, 3.0)));
        assert!(hit(p(5.0, 0.0, 3.0), p(5.0, 0.0, 3.0)));
        // Un passo lontano, e uno con un numero non finito, non urtano.
        assert!(!hit(p(-20.0, 0.0, 3.0), p(-12.0, 0.0, 3.0)));
        assert!(!hit(p(0.0, 0.0, 3.0), P3::new(5.0, f32::NAN, -3.0)));
    }

    #[test]
    fn an_ellipsoid_is_never_narrower_than_the_true_fattened_shape() {
        // Il vero ingrossamento è tutto ciò che sta a meno di `r` dalla superficie:
        // ogni punto così è un urto. Si prendono punti a 0,3 m dalla superficie di
        // un ellissoide schiacciato, lungo il gradiente, e si cerca il punto più
        // vicino della superficie campionata fitta: se è a meno di `r` (meno 2 cm
        // di campionamento), il punto deve essere un urto.
        let radii = [4.0_f32, 2.2, 1.5];
        let w = world(vec![prop(Shape::Ellipsoid {
            at: P3::new(0.0, 0.0, -2.0),
            radii,
        })]);
        let on = |th: f32, ph: f32| {
            [
                radii[0] * th.sin() * ph.cos(),
                radii[1] * th.sin() * ph.sin(),
                radii[2] * th.cos(),
            ]
        };
        let mut surface = Vec::new();
        for i in 0..=120 {
            for j in 0..240 {
                surface.push(on(
                    (i as f32 * 1.5).to_radians(),
                    (j as f32 * 1.5).to_radians(),
                ));
            }
        }
        let dist = |a: [f32; 3], b: [f32; 3]| {
            ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
        };
        let mut checked = 0;
        for th in (10..=170).step_by(20) {
            for ph in (0..360).step_by(15) {
                let s = on((th as f32).to_radians(), (ph as f32).to_radians());
                let g = [
                    s[0] / radii[0].powi(2),
                    s[1] / radii[1].powi(2),
                    s[2] / radii[2].powi(2),
                ];
                let len = dist(g, [0.0; 3]);
                let q: [f32; 3] = std::array::from_fn(|i| s[i] + 0.3 * g[i] / len);
                let nearest = surface.iter().map(|x| dist(*x, q)).fold(f32::MAX, f32::min);
                if nearest < DRONE_RADIUS_M - 0.02 {
                    let at = p(q[0], q[1], q[2] + 2.0);
                    assert_eq!(contact(&w, at, at), Contact::Solid(0), "{q:?}");
                    checked += 1;
                }
            }
        }
        assert!(checked > 100, "la prova ha guardato {checked} punti");
    }

    #[test]
    fn a_block_is_a_fattened_box_that_turns_with_its_yaw() {
        // Una panchina di 2 × 0,5 m, alta 0,8, con il lato lungo verso est
        // (yaw 90°), centrata in (5, 0).
        let bench = |yaw: f32| {
            world(vec![prop(Shape::Block {
                at: P3::new(5.0, 0.0, 0.0),
                yaw,
                half: [1.0, 0.25],
                height: 0.8,
            })])
        };
        let r = DRONE_RADIUS_M;
        let hit = |w: &World, from: P3, to: P3| contact(w, from, to) == Contact::Solid(0);
        let east = bench(std::f32::consts::FRAC_PI_2);
        // Un passo da nord a sud attraverso la panchina, e un passo lungo.
        assert!(hit(&east, p(0.0, 0.0, 0.4), p(10.0, 0.0, 0.4)));
        // Lungo est la mezza lunghezza è 1 + r; lungo nord la mezza larghezza 0,25 + r.
        for (e, inside) in [(1.0 + r - 0.02, true), (1.0 + r + 0.02, false)] {
            assert_eq!(hit(&east, p(0.0, e, 0.4), p(10.0, e, 0.4)), inside, "e {e}");
        }
        for (n, inside) in [
            (5.0 + 0.25 + r - 0.02, true),
            (5.0 + 0.25 + r + 0.02, false),
        ] {
            assert_eq!(hit(&east, p(n, -9.0, 0.4), p(n, 9.0, 0.4)), inside, "n {n}");
        }
        // Girata di 90° scambia le due misure: ora il lato lungo corre a nord.
        let north = bench(0.0);
        assert!(hit(
            &north,
            p(5.0 + 1.0 + r - 0.02, -9.0, 0.4),
            p(5.0 + 1.0 + r - 0.02, 9.0, 0.4)
        ));
        assert!(!hit(
            &north,
            p(5.0 + 1.0 + r + 0.02, -9.0, 0.4),
            p(5.0 + 1.0 + r + 0.02, 9.0, 0.4)
        ));
        // In verticale: la cima a 0,8 più r; sopra si passa.
        assert!(hit(
            &east,
            p(0.0, 0.0, 0.8 + r - 0.02),
            p(10.0, 0.0, 0.8 + r - 0.02)
        ));
        assert!(!hit(
            &east,
            p(0.0, 0.0, 0.8 + r + 0.02),
            p(10.0, 0.0, 0.8 + r + 0.02)
        ));
        // Con la base in alto (un pezzo sospeso, come la cabina di un'auto) il
        // blocco sta alla sua quota e non a terra.
        let cabin = world(vec![prop(Shape::Block {
            at: P3::new(5.0, 0.0, -2.0),
            yaw: 0.0,
            half: [1.0, 1.0],
            height: 1.0,
        })]);
        assert!(hit(&cabin, p(0.0, 0.0, 2.5), p(10.0, 0.0, 2.5)));
        assert!(!hit(&cabin, p(0.0, 0.0, 0.8), p(10.0, 0.0, 0.8)));
        assert!(!hit(&cabin, p(0.0, 0.0, 3.6), p(10.0, 0.0, 3.6)));
    }

    #[test]
    fn a_prop_cylinder_and_cone_hit_like_the_pole_and_the_cone() {
        let pole = world(vec![pole(5.0, 0.0)]);
        let cyl = world(vec![prop(Shape::Cylinder {
            at: P3::new(5.0, 0.0, 0.0),
            radius: 0.1,
            height: 3.0,
        })]);
        let cone = world(vec![Solid::Cone {
            at: P3::new(5.0, 0.0, 0.0),
            radius: 1.0,
            height: 2.0,
        }]);
        let prop_cone = world(vec![prop(Shape::Cone {
            at: P3::new(5.0, 0.0, 0.0),
            radius: 1.0,
            height: 2.0,
        })]);
        for k in 0..40 {
            let e = -1.5 + 0.075 * k as f32;
            for alt in [0.05, 0.6, 1.4, 2.2, 3.2, 3.6] {
                let (a, b) = (p(0.0, e, alt), p(10.0, e, alt));
                assert_eq!(
                    contact(&pole, a, b),
                    contact(&cyl, a, b),
                    "cilindro {e} {alt}"
                );
                assert_eq!(
                    contact(&cone, a, b),
                    contact(&prop_cone, a, b),
                    "cono {e} {alt}"
                );
            }
        }
    }

    #[test]
    fn a_raised_cone_has_a_cap_under_its_base() {
        // Un piano del cedro: base a 3 m di quota, raggio 1 m, alto 2 m, in (5, 0).
        let w = world(vec![prop(Shape::Cone {
            at: P3::new(5.0, 0.0, -3.0),
            radius: 1.0,
            height: 2.0,
        })]);
        let hit = |alt: f32| contact(&w, p(0.0, 0.0, alt), p(10.0, 0.0, alt)) == Contact::Solid(0);
        // Sotto la base di meno di r: urto (prima del tappo il drone entrava dal
        // fondo); sotto di più di r: si passa; dentro il fianco: urto.
        assert!(hit(3.0 - 0.02 - DRONE_RADIUS_M + 0.3));
        assert!(hit(3.0 - DRONE_RADIUS_M + 0.02));
        assert!(!hit(3.0 - DRONE_RADIUS_M - 0.02));
        assert!(hit(4.0));
        // Anche in verticale, salendo da terra lungo l'asse.
        assert_eq!(
            contact(&w, p(5.0, 0.0, 0.5), p(5.0, 0.0, 6.0)),
            Contact::Solid(0)
        );
        // Un cono a terra non cambia: si passa a r sopra la punta, e basta.
        let ground = world(vec![prop(Shape::Cone {
            at: P3::new(5.0, 0.0, 0.0),
            radius: 1.0,
            height: 2.0,
        })]);
        assert_eq!(
            contact(
                &ground,
                p(0.0, 0.0, 2.0 + DRONE_RADIUS_M + 0.02),
                p(10.0, 0.0, 2.0 + DRONE_RADIUS_M + 0.02)
            ),
            Contact::None
        );
    }

    #[test]
    fn a_block_turned_by_30_degrees_fixes_the_sign_of_the_rotation() {
        // La panchina di 2 x 0,5 m girata di 30° dal nord verso l'est: l'asse lungo
        // è (cos 30°, sin 30°), quello di traverso (-sin 30°, cos 30°) (la stessa
        // convenzione del disegno, `mesh::add_prop`). Un segno sbagliato della
        // rotazione la girerebbe di -30° e questi punti cadrebbero fuori.
        let yaw = 30.0_f32.to_radians();
        let w = world(vec![prop(Shape::Block {
            at: P3::new(5.0, 0.0, 0.0),
            yaw,
            half: [1.0, 0.25],
            height: 0.8,
        })]);
        let (s, c) = yaw.sin_cos();
        let r = DRONE_RADIUS_M;
        // Un punto nel riferimento della panchina (lungo, traverso), a 0,4 m di quota.
        let at =
            |along: f32, across: f32| p(5.0 + c * along - s * across, s * along + c * across, 0.4);
        let hit = |along: f32, across: f32| {
            contact(&w, at(along, across), at(along, across)) == Contact::Solid(0)
        };
        // Appena dentro e appena fuori dal margine, in fondo al lato lungo, di lato
        // e sul vertice della scatola ingrossata.
        assert!(hit(1.0 + r - 0.02, 0.0) && !hit(1.0 + r + 0.02, 0.0));
        assert!(hit(0.0, 0.25 + r - 0.02) && !hit(0.0, 0.25 + r + 0.02));
        assert!(hit(1.0 + r - 0.02, 0.25 + r - 0.02));
        assert!(!hit(1.0 + r + 0.02, 0.25 + r + 0.02));
        // I punti del riferimento girato al contrario sono fuori.
        let wrong =
            |along: f32, across: f32| p(5.0 + c * along + s * across, -s * along + c * across, 0.4);
        assert_eq!(
            contact(&w, wrong(1.0 + r - 0.02, 0.0), wrong(1.0 + r - 0.02, 0.0)),
            Contact::None
        );
    }

    #[test]
    fn a_flat_surface_is_ground_and_never_a_solid() {
        for shape in [
            Shape::Flat {
                at: P3::new(5.0, 0.0, 0.0),
                yaw: 0.3,
                half: [3.0, 1.0],
            },
            Shape::Patch {
                at: P3::new(5.0, 0.0, 0.0),
                radius: 2.0,
            },
        ] {
            let w = world(vec![prop(shape)]);
            // Attraverso la superficie a ogni quota: nessun urto con il solido; scendendo
            // sopra di essa il drone tocca la terra, come altrove.
            assert_eq!(
                contact(&w, p(0.0, 0.0, 0.5), p(10.0, 0.0, 0.5)),
                Contact::None,
                "{shape:?}"
            );
            assert!(matches!(
                contact(&w, p(5.0, 0.0, 2.0), p(5.0, 0.0, 0.0)),
                Contact::Ground { .. }
            ));
        }
    }

    #[test]
    fn a_prop_with_bad_measures_is_never_hit() {
        let bad = |shape: Shape| world(vec![prop(shape)]);
        let nan = f32::NAN;
        for w in [
            bad(Shape::Ellipsoid {
                at: P3::new(5.0, 0.0, -1.0),
                radii: [1.0, 0.0, 1.0],
            }),
            bad(Shape::Ellipsoid {
                at: P3::new(nan, 0.0, -1.0),
                radii: [1.0; 3],
            }),
            bad(Shape::Block {
                at: P3::new(5.0, 0.0, 0.0),
                yaw: nan,
                half: [1.0; 2],
                height: 1.0,
            }),
            bad(Shape::Block {
                at: P3::new(5.0, 0.0, 0.0),
                yaw: 0.0,
                half: [1.0, -1.0],
                height: 1.0,
            }),
            bad(Shape::Cylinder {
                at: P3::new(5.0, 0.0, 0.0),
                radius: 1.0,
                height: nan,
            }),
        ] {
            assert_eq!(
                contact(&w, p(0.0, 0.0, 0.5), p(10.0, 0.0, 0.5)),
                Contact::None
            );
        }
    }

    #[test]
    fn the_drone_radius_covers_what_the_figurine_draws() {
        // Il disegno non può essere più largo dell'urto: lo schianto non arriva
        // mai più tardi di quanto le eliche disegnate toccano. È un'asserzione
        // `const`: se cade non fallisce questa prova ma la compilazione dei test.
        const { assert!(DRONE_RADIUS_M >= UNIT_M * (1.0 + PROP_RADIUS)) };
    }
}
