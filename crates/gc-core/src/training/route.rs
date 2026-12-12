//! Il percorso di un esercizio e la sua prossima meta, come dati per chi li
//! disegna ([`Exercise::route`](super::Exercise::route)): la linea ideale a terra
//! dall'inizio alla fine e il punto che il passo in corso chiede di raggiungere.
//! Niente di grafico: solo punti (nord, est) in metri, nel mondo dell'esercizio.
//!
//! Il percorso è la sequenza dei bersagli dei passi, con le guide dove ci sono: un
//! segmento fra due angoli del quadrato, un arco dell'otto (campionato ogni
//! [`ARC_STEP_DEG`] gradi). I passi che non hanno un punto (un appoggio libero,
//! una porta o un paletto che il mondo non ha) non aggiungono niente: mai un punto
//! inventato.

use super::exercise::LANDED_ALT_M;
use super::syllabus::{
    Guide, Kind, Step, ALT_TOLERANCE_M, RING_RADIUS_M, SLALOM_OFFSET_M, VIA_RADIUS_M,
};
use super::world::{Solid, World};

/// Ogni quanti gradi si campiona un arco del percorso. Scelta del programma
/// (solo aspetto: un arco di 3 m a 15° sta a meno di 1 cm dal cerchio).
pub const ARC_STEP_DEG: f32 = 15.0;
/// Il raggio del segno di un paletto dello slalom, in metri: il punto ideale di
/// passaggio ([`SLALOM_OFFSET_M`] di lato) non ha una tolleranza nel giudizio, che
/// guarda solo da che lato si passa. Scelta del programma (solo aspetto).
pub const POLE_MARK_RADIUS_M: f32 = 0.5;

/// La meta che il passo in corso chiede: il centro in nord ed est e il raggio del
/// suo segno a terra. Solo per l'anello della sosta, il raggio di passaggio e la
/// piazzola il raggio è anche la tolleranza del giudizio; per un paletto è un segno
/// ([`POLE_MARK_RADIUS_M`]: il giudizio guarda solo da che lato si passa) e per una
/// porta è la mezza apertura (il giudizio guarda l'attraversamento).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Mark {
    /// Nord ed est del centro, in metri.
    pub at: [f32; 2],
    /// Il raggio, in metri.
    pub radius: f32,
}

/// Il percorso e la prossima meta di un esercizio.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Route {
    /// La linea ideale a terra, punti (nord, est) in metri nell'ordine di volo.
    /// Vuota se l'esercizio non ha punti (un solo punto è un percorso senza linea).
    pub path: Vec<[f32; 2]>,
    /// La meta del passo in corso; `None` a prova chiusa o per un passo senza punto
    /// (un appoggio libero, una porta o un paletto che il mondo non ha). In pausa
    /// per i dati scaduti la meta resta.
    pub next: Option<Mark>,
}

/// Quanto oltre il piano da attraversare sta il punto a cui consigliare di puntare, in
/// metri. Scelta del programma (solo consiglio).
pub const CROSS_AIM_M: f32 = 1.0;
/// Il raggio del punto oltre il piano di una porta o di un paletto: la freccia resta finché
/// non si è attraversato. Scelta del programma (solo consiglio).
pub const CROSS_AIM_RADIUS_M: f32 = 0.5;

/// Un passo che si supera attraversando un piano, come lo intende il giudizio: una porta
/// (`crosses_gate`: dal davanti al dietro del suo piano, dentro l'apertura) o l'est di un
/// paletto (`run_pole`: il tratto passa il suo est nel verso del passo).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Cross {
    /// Il verso dell'attraversamento, versore (nord, est).
    pub dir: [f32; 2],
    /// Vero per una porta, falso per un paletto.
    pub gate: bool,
}

/// Che cosa chiede il passo in corso, in sola lettura, per chi consiglia i comandi
/// ([`hint`](super::hint)): dove andare, a che quota, con che prua. Gli stessi numeri
/// del giudizio (`Exercise::feed`); niente che il giudizio non guardi. Un dato che il
/// passo non chiede è `None`: mai uno inventato.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Goal {
    /// Nord ed est del punto da raggiungere (per un passo con `cross`, il suo centro sul
    /// piano); `None` per un appoggio libero.
    pub at: Option<[f32; 2]>,
    /// Il raggio entro cui il punto vale, in metri (quello di [`Mark`]; per un passo con
    /// `cross` è [`CROSS_AIM_RADIUS_M`], del punto oltre il piano).
    pub radius: f32,
    /// La quota da tenere, in metri sopra la terra, e quanto può scostarsi; `None` se
    /// il passo non guarda la quota (un passaggio per un punto o per un paletto).
    pub alt: Option<(f32, f32)>,
    /// La prua richiesta in gradi (0 = nord), se il passo la chiede.
    pub face: Option<f32>,
    /// Vero se il passo chiede di stare fermi (una sosta); falso se si passa o si
    /// atterra.
    pub holds: bool,
    /// Vero se il passo è l'appoggio a terra.
    pub land: bool,
    /// Il piano da attraversare, se il passo si supera così (porta, paletto): finché non
    /// si attraversa il passo non è raggiunto, qualunque sia la distanza dal centro.
    pub cross: Option<Cross>,
}

/// Il passo `step` come meta da consigliare: il punto e il raggio sono quelli di
/// [`mark_of`]; la quota, la prua e la sosta quelli del passo.
pub(super) fn goal_of(step: &Step, world: &World) -> Goal {
    let mark = mark_of(step, world);
    let (at, radius) = (mark.map(|m| m.at), mark.map_or(0.0, |m| m.radius));
    let mut goal = Goal {
        at,
        radius,
        alt: None,
        face: None,
        holds: false,
        land: false,
        cross: None,
    };
    match step.kind {
        Kind::Stop { alt, face, .. } => {
            goal.alt = Some((alt, ALT_TOLERANCE_M));
            goal.face = face;
            goal.holds = true;
        }
        Kind::Gate { solid } => {
            if let Some(
                g @ Solid::Gate {
                    at, yaw, height, ..
                },
            ) = world.solids.get(solid)
            {
                if g.is_valid() {
                    // La quota del giudizio: dentro mezza altezza dell'apertura.
                    goal.alt = Some((-at.d, height / 2.0));
                    goal.radius = CROSS_AIM_RADIUS_M;
                    goal.cross = Some(Cross {
                        dir: [yaw.cos(), yaw.sin()],
                        gate: true,
                    });
                }
            }
        }
        Kind::Pole { east, .. } => {
            if goal.at.is_some() {
                goal.radius = CROSS_AIM_RADIUS_M;
                goal.cross = Some(Cross {
                    dir: [0.0, if east { 1.0 } else { -1.0 }],
                    gate: false,
                });
            }
        }
        Kind::Land { .. } => {
            goal.alt = Some((0.0, LANDED_ALT_M));
            goal.land = true;
        }
        Kind::Via { .. } => {}
    }
    goal
}

/// La piazzola dell'esercizio: la prima valida del mondo, quella che il giudizio
/// usa per l'appoggio.
fn pad(world: &World) -> Option<([f32; 2], f32)> {
    world.solids.iter().find_map(|s| match *s {
        Solid::Pad { at, radius } if s.is_valid() => Some(([at.n, at.e], radius)),
        _ => None,
    })
}

/// Il bersaglio di un passo: il punto e il raggio, se il mondo lo dà.
fn mark_of(step: &Step, world: &World) -> Option<Mark> {
    let mark = |at: [f32; 2], radius: f32| Mark { at, radius };
    match step.kind {
        Kind::Stop { at, .. } => Some(mark(at, RING_RADIUS_M)),
        Kind::Via { at } => Some(mark(at, VIA_RADIUS_M)),
        Kind::Gate { solid } => match world.solids.get(solid) {
            Some(g @ Solid::Gate { at, width, .. }) if g.is_valid() => {
                Some(mark([at.n, at.e], width / 2.0))
            }
            _ => None,
        },
        Kind::Pole { solid, side, .. } => match world.solids.get(solid) {
            Some(p @ Solid::Pole { at, .. }) if p.is_valid() => Some(mark(
                [at.n + side * SLALOM_OFFSET_M, at.e],
                POLE_MARK_RADIUS_M,
            )),
            _ => None,
        },
        Kind::Land { on_pad: true } => pad(world).map(|(c, r)| mark(c, r)),
        Kind::Land { on_pad: false } => None,
    }
}

/// Distanza fra due punti (nord, est).
fn apart(a: [f32; 2], b: [f32; 2]) -> f32 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

/// Accoda `p` se non coincide con l'ultimo punto.
fn push(path: &mut Vec<[f32; 2]>, p: [f32; 2]) {
    if path.last().is_none_or(|l| apart(*l, p) > 1.0e-4) {
        path.push(p);
    }
}

/// L'angolo di `p` attorno a `center`, con la convenzione delle guide (`n = cos`,
/// `e = sin`).
fn angle(center: [f32; 2], p: [f32; 2]) -> f32 {
    (p[1] - center[1]).atan2(p[0] - center[0])
}

/// Accoda i punti dell'arco da `from` (l'ultimo punto del percorso) a `to`, attorno
/// a `center`, nel verso in cui l'angolo cresce se `increasing`; `to` compreso.
fn push_arc(
    path: &mut Vec<[f32; 2]>,
    center: [f32; 2],
    radius: f32,
    increasing: bool,
    to: [f32; 2],
) {
    if let Some(from) = path.last().copied() {
        let (a0, a1) = (angle(center, from), angle(center, to));
        let sweep = if increasing { a1 - a0 } else { a0 - a1 }.rem_euclid(std::f32::consts::TAU);
        let step = ARC_STEP_DEG.to_radians();
        let mut k = 1.0_f32;
        while k * step < sweep {
            let a = if increasing {
                a0 + k * step
            } else {
                a0 - k * step
            };
            push(
                path,
                [center[0] + radius * a.cos(), center[1] + radius * a.sin()],
            );
            k += 1.0;
        }
    }
    push(path, to);
}

/// Il percorso dei `steps` nel `world` e la meta del passo `pending` (se la prova
/// ne ha uno in corso).
pub(super) fn route(steps: &[Step], world: &World, pending: Option<usize>) -> Route {
    let mut path = Vec::new();
    for step in steps {
        let Some(mark) = mark_of(step, world) else {
            continue;
        };
        match step.guide {
            Guide::None => push(&mut path, mark.at),
            Guide::Line { from, to } => {
                push(&mut path, from);
                push(&mut path, to);
            }
            Guide::Arc {
                center,
                radius,
                increasing,
            } => push_arc(&mut path, center, radius, increasing, mark.at),
        }
    }
    Route {
        path,
        next: pending
            .and_then(|i| steps.get(i))
            .and_then(|s| mark_of(s, world)),
    }
}

#[cfg(test)]
mod tests {
    use super::super::exercise::{Exercise, Phase, Sample, DEFAULT_MODE};
    use super::super::syllabus::{syllabus, world_for, SLALOM_E, SLALOM_N, SQUARE};
    use super::super::world::{AREA_HALF_M, P3};
    use super::super::ExerciseId;
    use super::*;

    fn sample(t: f64, n: f32, e: f32, alt: f32) -> Sample {
        Sample {
            t,
            pos: Some(P3::new(n, e, -alt)),
            yaw_deg: Some(0.0),
            mode: Some(DEFAULT_MODE),
            armed: Some(true),
            landed: Some(false),
        }
    }

    fn ex(id: ExerciseId) -> Exercise {
        Exercise::new(id, &world_for(id))
    }

    /// Ogni esercizio ha un percorso finito, dentro l'area, e una prima meta; il
    /// percorso non ha due punti uguali di fila.
    #[test]
    fn every_exercise_has_a_finite_route_inside_the_area() {
        for id in syllabus() {
            let r = ex(*id).route();
            assert!(!r.path.is_empty(), "{id:?}: percorso vuoto");
            for p in &r.path {
                assert!(
                    p.iter().all(|x| x.is_finite() && x.abs() <= AREA_HALF_M),
                    "{id:?}: {p:?} fuori dall'area"
                );
            }
            for w in r.path.windows(2) {
                assert!(apart(w[0], w[1]) > 1.0e-4, "{id:?}: punti doppi {w:?}");
            }
            if let Some(m) = r.next {
                assert!(
                    m.radius > 0.0 && m.at.iter().all(|x| x.is_finite()),
                    "{id:?}"
                );
            }
        }
    }

    /// Il quadrato passa per i quattro angoli, nell'ordine di volo, e chiude il giro;
    /// la prima meta è il primo angolo.
    #[test]
    fn the_square_goes_through_its_corners() {
        let r = ex(ExerciseId::Square10).route();
        assert_eq!(r.path.first(), Some(&SQUARE[0]));
        assert_eq!(r.path.last(), Some(&SQUARE[0]));
        for corner in SQUARE {
            assert!(r.path.contains(&corner), "{corner:?}");
        }
        // I lati sono segmenti: nessun punto intermedio.
        assert_eq!(r.path.len(), 1 + 4 + 4, "{:?}", r.path);
        assert_eq!(
            r.next,
            Some(Mark {
                at: SQUARE[0],
                radius: RING_RADIUS_M
            })
        );
    }

    /// L'otto è fatto di archi di 3 m di raggio attorno ai due paletti: ogni punto
    /// sta su uno dei due cerchi, e i punti sono fitti (al più 15° fra due).
    #[test]
    fn the_eight_is_made_of_arcs_around_the_poles() {
        let r = ex(ExerciseId::FigureEight).route();
        let centers = super::super::syllabus::EIGHT_CENTERS;
        assert!(r.path.len() > 40, "{} punti", r.path.len());
        for p in &r.path[1..] {
            let on_circle = centers.iter().any(|c| (apart(*p, *c) - 3.0).abs() < 1.0e-3);
            assert!(on_circle, "{p:?} non sta sui cerchi");
        }
        for w in r.path.windows(2) {
            let chord = 2.0 * 3.0 * (ARC_STEP_DEG / 2.0).to_radians().sin();
            assert!(apart(w[0], w[1]) <= chord + 1.0e-3, "{w:?}");
        }
    }

    /// Lo slalom ha una meta per paletto, di lato: a nord o a sud a turno; con la prima
    /// meta il primo paletto, e quando lo si passa la meta diventa il secondo.
    #[test]
    fn the_slalom_follows_the_poles_and_the_next_mark_moves() {
        let mut e = ex(ExerciseId::Slalom);
        let r = e.route();
        assert_eq!(r.path.len(), 10);
        assert_eq!(
            r.next,
            Some(Mark {
                at: [SLALOM_N + SLALOM_OFFSET_M, SLALOM_E[0]],
                radius: POLE_MARK_RADIUS_M
            })
        );
        // Si decolla (quota di volo) e si passa il primo paletto verso est.
        e.feed(&sample(0.0, 9.5, -13.0, 3.5));
        e.feed(&sample(0.5, 9.5, -11.0, 3.5));
        assert_eq!(e.phase(), &Phase::Running { step: 1 });
        let next = e.route().next;
        assert_eq!(
            next,
            Some(Mark {
                at: [SLALOM_N - SLALOM_OFFSET_M, SLALOM_E[1]],
                radius: POLE_MARK_RADIUS_M
            })
        );
        // Il percorso non cambia mentre si vola.
        assert_eq!(e.route().path, r.path);
    }

    /// Le porte: la meta è il centro della porta, di raggio mezza apertura; il
    /// percorso le collega nell'ordine.
    #[test]
    fn the_gates_route_goes_through_the_gate_centres() {
        let w = world_for(ExerciseId::Gates);
        let r = ex(ExerciseId::Gates).route();
        assert_eq!(r.path.len(), 6);
        let Solid::Gate { at, width, .. } = w.solids[1] else {
            panic!("la prima porta");
        };
        assert_eq!(r.path[0], [at.n, at.e]);
        assert_eq!(
            r.next,
            Some(Mark {
                at: [at.n, at.e],
                radius: width / 2.0
            })
        );
    }

    /// L'appoggio libero non ha una meta e l'appoggio sulla piazzola sì; a prova
    /// chiusa o in attesa del modo giusto: in attesa c'è la prima meta, chiusa no.
    #[test]
    fn landing_marks_follow_the_phase() {
        let mut e = ex(ExerciseId::TakeoffHover);
        assert!(e.route().next.is_some(), "in attesa: la prima meta");
        // Un anello di 10 s a 2 m: dopo, il passo è l'appoggio libero.
        for k in 0..=24 {
            e.feed(&sample(f64::from(k) * 0.5, 0.0, 0.0, 2.0));
        }
        assert_eq!(e.phase(), &Phase::Running { step: 1 });
        assert_eq!(e.route().next, None, "appoggio libero: nessuna meta");
        // Un esercizio chiuso da un'uscita dall'area non ha più una meta.
        let mut out = ex(ExerciseId::Square10);
        out.feed(&sample(0.0, 0.0, 0.0, 2.0));
        out.feed(&sample(0.5, 0.0, 30.0, 2.0));
        assert!(matches!(out.phase(), Phase::Failed(_)));
        assert_eq!(out.route().next, None);
        assert!(!out.route().path.is_empty(), "il percorso resta");
        // L'atterraggio di precisione: il segno a 5 m, poi la piazzola.
        let p = ex(ExerciseId::PrecisionLanding).route();
        assert_eq!(p.path, vec![[5.0, 0.0], [0.0, 0.0]]);
    }

    /// Una prova in pausa per i dati scaduti conserva la meta del passo.
    #[test]
    fn a_paused_exercise_keeps_its_mark() {
        let mut e = ex(ExerciseId::Square10);
        e.feed(&sample(0.0, 0.0, 0.0, 2.0));
        let before = e.route().next;
        let mut late = sample(5.0, 0.0, 0.0, 2.0);
        late.pos = None;
        e.feed(&late);
        assert!(matches!(e.phase(), Phase::Failed(_)), "{:?}", e.phase());
        assert_eq!(e.route().next, before);
        assert!(before.is_some());
    }
}
