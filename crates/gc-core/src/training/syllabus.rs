//! L'elenco degli esercizi e i loro percorsi: l'ordine della sezione «Gli
//! esercizi» del piano, il mondo di ciascuno ([`world_for`]) e i passi che il
//! giudizio di `exercise` controlla uno dopo l'altro.
//!
//! **Da dove vengono i numeri.** Ogni costante dice nel suo commento se è
//! «Dal piano» (la sezione «Gli esercizi» del Piano_Volo: anello di 2 m di
//! diametro, quota 2 m ± 0,5, sosta di 10 s, atterraggio da 3 m su un segno a
//! 5 m, spostamento di 3 m, quadrato di 10 m, fermo di 3 s sugli angoli, due
//! giri, cinque paletti a 6 m, sei porte, area di 40 × 40 m) o «Scelta del
//! programma» (tutto il resto: né misurato sul drone né preso da una norma, serve
//! a dare un giudizio e si cambia senza toccare il giudice). Le scelte vanno
//! nel `DESIGN.md` del Task 29 e nella lista del banco.
//!
//! Gli assi sono quelli del mondo (NED attorno alla piazzola, metri); la quota
//! sopra la terra è `-d`. Il pilota sta 5 m a sud della piazzola (n = −5) e
//! guarda a nord: «muso lontano» è la prua a 0°, «a sinistra» a 270°, «a
//! destra» a 90°, «verso il pilota» a 180°. Gli esercizi di percorso (quadrato,
//! otto, slalom) stanno davanti a lui, a nord della sua linea, per volare a
//! vista; le porte fanno un giro chiuso anch'esso davanti a lui, centrato a
//! [`GATES_CENTRE_N`] a nord della piazzola.

use super::exercise::ExerciseId;
use super::world::{Solid, World, AREA_HALF_M, P3};

/// Raggio della piazzola, in metri. Scelta del programma (non dal piano).
pub const PAD_RADIUS_M: f32 = 1.0;
/// Raggio dell'anello di un esercizio, in metri: 1 m, cioè l'anello di 2 m di
/// diametro dell'esercizio 1. Dal piano (usato anche per tutte le soste).
pub const RING_RADIUS_M: f32 = 1.0;
/// Quanto la quota può scostarsi da quella dell'anello, in metri: i «± 0,5» di
/// «2 m ± 0,5». Dal piano (usato anche per tutte le soste).
pub const ALT_TOLERANCE_M: f32 = 0.5;
/// Quanto la prua può scostarsi da quella richiesta, in gradi. Scelta del
/// programma (non dal piano).
pub const HEADING_TOLERANCE_DEG: f32 = 20.0;
/// Entro quanti metri da un punto del percorso (l'otto) si «passa» per esso.
/// Scelta del programma (non dal piano).
pub const VIA_RADIUS_M: f32 = 1.5;
/// Di quanto, in metri, si passa di lato a un paletto dello slalom: il punto
/// ideale con cui si misura lo scarto. Scelta del programma (non dal piano).
pub const SLALOM_OFFSET_M: f32 = 1.5;
/// Quota di volo dei percorsi e delle soste, in metri: i 2 m dell'esercizio 1
/// e del quadrato. Dal piano.
pub const FLIGHT_ALT_M: f32 = 2.0;
/// Quanto si resta sopra il segno, in secondi, prima di scendere
/// nell'atterraggio di precisione. Scelta del programma (non dal piano).
const MARK_HOLD_S: f64 = 2.0;
/// Quota da cui comincia l'atterraggio di precisione, in metri. Dal piano.
const MARK_ALT_M: f32 = 3.0;
/// Quanto sta ferma ogni sosta degli esercizi lunghi (muso e anello), in
/// secondi. Dal piano: i 10 s dell'esercizio 1 e le quattro direzioni.
const HOLD_S: f64 = 10.0;
/// Quanto dura la sosta dopo lo spostamento del secondo giro delle quattro
/// direzioni e quella agli angoli del quadrato, in secondi. Dal piano per il
/// quadrato (3 s); scelta del programma per lo spostamento delle direzioni.
const SHORT_HOLD_S: f64 = 3.0;

/// Gli esercizi nell'ordine del piano, dal più facile.
pub fn syllabus() -> &'static [ExerciseId] {
    &[
        ExerciseId::TakeoffHover,
        ExerciseId::PrecisionLanding,
        ExerciseId::FourHeadings,
        ExerciseId::Square10,
        ExerciseId::FigureEight,
        ExerciseId::Slalom,
        ExerciseId::Gates,
    ]
}

impl ExerciseId {
    /// Il nome dell'esercizio come lo vede il pilota.
    pub fn title(self) -> &'static str {
        match self {
            ExerciseId::TakeoffHover => "Decollo e hovering",
            ExerciseId::PrecisionLanding => "Atterraggio di precisione",
            ExerciseId::FourHeadings => "Le quattro direzioni del muso",
            ExerciseId::Square10 => "Quadrato di 10 m",
            ExerciseId::FigureEight => "Otto attorno a due paletti",
            ExerciseId::Slalom => "Slalom",
            ExerciseId::Gates => "Porte",
        }
    }
}

/// Che cosa chiede un passo del percorso.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) enum Kind {
    /// Stare `secs` secondi dentro l'anello di `at` (nord, est) alla quota
    /// `alt`, con la prua a `face` gradi se richiesta. Il conto dei secondi si
    /// somma: uscire e rientrare non lo azzera.
    Stop {
        at: [f32; 2],
        alt: f32,
        secs: f64,
        face: Option<f32>,
        group: &'static str,
    },
    /// Passare entro `VIA_RADIUS_M` da `at`.
    Via { at: [f32; 2] },
    /// Attraversare la porta `solid` (indice in `World::solids`) nel suo verso.
    Gate { solid: usize },
    /// Passare il paletto `solid` dal lato `side` (+1 a nord, −1 a sud), andando
    /// verso est (`east`) o verso ovest: la linea dei paletti corre da ovest a
    /// est.
    Pole { solid: usize, side: f32, east: bool },
    /// Posarsi a terra. Con `on_pad` va fatto sulla piazzola.
    Land { on_pad: bool },
}

/// La linea ideale che il pilota deve seguire in un passo, per misurare lo scarto
/// e la direzione della prua.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) enum Guide {
    None,
    /// Il segmento da `from` a `to`.
    Line {
        from: [f32; 2],
        to: [f32; 2],
    },
    /// Un cerchio; `increasing` dice se si gira nel verso in cui l'angolo
    /// (`n = cos`, `e = sin`) cresce, cioè in senso orario visto dall'alto.
    Arc {
        center: [f32; 2],
        radius: f32,
        increasing: bool,
    },
}

/// Che cosa si ricorda della posizione alla fine di un passo (esercizio 4).
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) enum Anchor {
    None,
    /// Il punto di partenza del giro.
    Start,
    /// L'arrivo di un giro: si misura la distanza dalla partenza.
    Arrive,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct Step {
    pub kind: Kind,
    pub guide: Guide,
    /// Vero se la prua va tenuta lungo la guida (se ne misura lo scarto).
    pub follow: bool,
    pub anchor: Anchor,
}

impl Step {
    fn new(kind: Kind) -> Step {
        Step {
            kind,
            guide: Guide::None,
            follow: false,
            anchor: Anchor::None,
        }
    }
}

fn stop(at: [f32; 2], alt: f32, secs: f64, face: Option<f32>, group: &'static str) -> Step {
    Step::new(Kind::Stop {
        at,
        alt,
        secs,
        face,
        group,
    })
}

/// I passi di un esercizio, nell'ordine.
pub(super) fn course(id: ExerciseId) -> Vec<Step> {
    match id {
        ExerciseId::TakeoffHover => vec![
            stop([0.0, 0.0], FLIGHT_ALT_M, HOLD_S, None, "Anello"),
            Step::new(Kind::Land { on_pad: false }),
        ],
        ExerciseId::PrecisionLanding => vec![
            stop(
                [PRECISION_MARK_M, 0.0],
                MARK_ALT_M,
                MARK_HOLD_S,
                None,
                "Segno",
            ),
            Step::new(Kind::Land { on_pad: true }),
        ],
        ExerciseId::FourHeadings => four_headings(),
        ExerciseId::Square10 => square(),
        ExerciseId::FigureEight => eight(),
        ExerciseId::Slalom => slalom(),
        ExerciseId::Gates => (1..=GATES)
            .map(|solid| Step::new(Kind::Gate { solid }))
            .collect(),
    }
}

/// A che distanza dalla piazzola sta il segno dell'atterraggio di precisione,
/// in metri (a nord). Dal piano. Il suo raggio ([`MARK_RADIUS_M`]) è una scelta.
pub const PRECISION_MARK_M: f32 = 5.0;
/// Raggio del segno dell'atterraggio di precisione, in metri. Scelta del
/// programma (non dal piano).
const MARK_RADIUS_M: f32 = 0.5;
/// Le quattro direzioni del muso dell'esercizio 3, con il nome e la prua in
/// gradi (la scelta delle prue è del programma; i quattro versi sono del
/// piano). I nomi sono quelli dei punteggi di `scores()`.
pub(super) const HEADINGS: [(&str, f32); 4] = [
    ("Muso lontano", 0.0),
    ("Muso a sinistra", 270.0),
    ("Muso a destra", 90.0),
    ("Muso verso il pilota", 180.0),
];
/// Di quanto si sposta il drone nel secondo giro delle quattro direzioni, in
/// metri. Dal piano.
const HEADINGS_SHIFT_M: f32 = 3.0;

fn four_headings() -> Vec<Step> {
    let mut steps: Vec<Step> = HEADINGS
        .iter()
        .map(|&(name, deg)| stop([0.0, 0.0], FLIGHT_ALT_M, HOLD_S, Some(deg), name))
        .collect();
    for &(name, deg) in &HEADINGS {
        steps.push(stop(
            [HEADINGS_SHIFT_M, 0.0],
            FLIGHT_ALT_M,
            SHORT_HOLD_S,
            Some(deg),
            name,
        ));
        steps.push(stop(
            [0.0, 0.0],
            FLIGHT_ALT_M,
            SHORT_HOLD_S,
            Some(deg),
            name,
        ));
    }
    steps
}

/// Il lato del quadrato, in metri. Dal piano.
const SQUARE_SIDE_M: f32 = 10.0;
/// A che nord sta il centro del quadrato, in metri: davanti al pilota (che sta a
/// n = −5), con i lati più vicini a lui a n = 3. Scelta del programma.
const SQUARE_CENTRE_N: f32 = 8.0;
/// I quattro angoli del quadrato, nord ed est, nell'ordine di volo.
pub(super) const SQUARE: [[f32; 2]; 4] = [
    [SQUARE_CENTRE_N + SQUARE_SIDE_M / 2.0, -SQUARE_SIDE_M / 2.0],
    [SQUARE_CENTRE_N + SQUARE_SIDE_M / 2.0, SQUARE_SIDE_M / 2.0],
    [SQUARE_CENTRE_N - SQUARE_SIDE_M / 2.0, SQUARE_SIDE_M / 2.0],
    [SQUARE_CENTRE_N - SQUARE_SIDE_M / 2.0, -SQUARE_SIDE_M / 2.0],
];

fn square() -> Vec<Step> {
    let mut steps = Vec::new();
    // Il primo angolo, poi due giri: il secondo con il muso lungo il lato.
    let first = stop(SQUARE[0], FLIGHT_ALT_M, SHORT_HOLD_S, None, "Angolo");
    steps.push(Step {
        anchor: Anchor::Start,
        ..first
    });
    for lap in 0..2 {
        for k in 1..=4 {
            let (from, to) = (SQUARE[k - 1], SQUARE[k % 4]);
            steps.push(Step {
                guide: Guide::Line { from, to },
                follow: lap == 1,
                anchor: if k == 4 { Anchor::Arrive } else { Anchor::None },
                ..stop(to, FLIGHT_ALT_M, SHORT_HOLD_S, None, "Angolo")
            });
        }
    }
    steps
}

/// I centri dei due paletti dell'otto, nord ed est: davanti al pilota, a 8 m a
/// nord della piazzola. Scelta del programma (il piano dice solo «due paletti»).
pub(super) const EIGHT_CENTERS: [[f32; 2]; 2] = [[8.0, 3.0], [8.0, -3.0]];
/// Il raggio dei due giri dell'otto, in metri: i cerchi si toccano al centro.
/// Scelta del programma.
const EIGHT_RADIUS_M: f32 = 3.0;

fn eight() -> Vec<Step> {
    let on = |c: [f32; 2], deg: f32| {
        let a = deg.to_radians();
        [
            c[0] + EIGHT_RADIUS_M * a.cos(),
            c[1] + EIGHT_RADIUS_M * a.sin(),
        ]
    };
    let cross = [
        (EIGHT_CENTERS[0][0] + EIGHT_CENTERS[1][0]) / 2.0,
        (EIGHT_CENTERS[0][1] + EIGHT_CENTERS[1][1]) / 2.0,
    ];
    let via = |at: [f32; 2], center: [f32; 2], increasing: bool| Step {
        guide: Guide::Arc {
            center,
            radius: EIGHT_RADIUS_M,
            increasing,
        },
        follow: true,
        ..Step::new(Kind::Via { at })
    };
    let [c2, c1] = EIGHT_CENTERS;
    let mut steps = vec![Step::new(Kind::Via { at: cross })];
    for _ in 0..2 {
        // Il cerchio a est in senso orario, poi quello a ovest nell'altro.
        for deg in [0.0, 90.0, 180.0] {
            steps.push(via(on(c2, deg), c2, true));
        }
        steps.push(via(cross, c2, true));
        for deg in [0.0, 270.0, 180.0] {
            steps.push(via(on(c1, deg), c1, false));
        }
        steps.push(via(cross, c1, false));
    }
    steps
}

/// Dove stanno i cinque paletti dello slalom: la linea corre da ovest a est,
/// davanti al pilota, a [`SLALOM_N`] a nord della piazzola, con l'est di ciascuno
/// a 6 m dal vicino (il «6 m» è dal piano; la posizione della linea è una scelta
/// del programma: così tutti i paletti sono in vista e la linea sta dentro
/// l'area).
pub(super) const SLALOM_E: [f32; 5] = [-12.0, -6.0, 0.0, 6.0, 12.0];
/// A che nord sta la linea dei paletti dello slalom, in metri. Scelta del
/// programma.
pub(super) const SLALOM_N: f32 = 8.0;

fn slalom() -> Vec<Step> {
    let mut steps = Vec::new();
    // All'andata (verso est) i paletti si passano a nord e a sud a turno; al
    // ritorno ognuno dal lato opposto, così il percorso gira attorno a
    // ciascuno. `side` +1 è a nord del paletto, −1 a sud.
    let out_side = |k: usize| if k.is_multiple_of(2) { 1.0 } else { -1.0 };
    for k in 0..SLALOM_E.len() {
        steps.push(Step::new(Kind::Pole {
            solid: 1 + k,
            side: out_side(k),
            east: true,
        }));
    }
    for k in (0..SLALOM_E.len()).rev() {
        steps.push(Step::new(Kind::Pole {
            solid: 1 + k,
            side: -out_side(k),
            east: false,
        }));
    }
    steps
}

/// Quante sono le porte dell'ultimo esercizio.
const GATES: usize = 6;
/// A che nord sta il centro del giro delle porte, in metri: davanti al pilota
/// (che sta a n = −5), come il quadrato. Scelta del programma.
const GATES_CENTRE_N: f32 = 8.0;
/// Raggio del giro delle porte, in metri: con il centro a [`GATES_CENTRE_N`]
/// tutte le porte stanno a nord della piazzola e dentro l'area. Scelta del
/// programma.
const GATES_RADIUS_M: f32 = 8.0;
/// L'angolo della prima porta sul giro, in gradi: sfasato di mezzo passo perché
/// nessuna porta cada sulla piazzola (il punto del giro più vicino al pilota,
/// n = 0, e = 0, dove il drone decolla). Scelta del programma.
const GATES_PHASE_DEG: f32 = 30.0;
/// Le quote dei centri delle porte, in metri («a quote diverse» è dal piano, i
/// valori sono una scelta del programma).
const GATE_ALTS_M: [f32; GATES] = [1.5, 2.5, 3.5, 2.0, 3.0, 1.5];

/// Raggio di un paletto, in metri. Scelta del programma.
const POLE_RADIUS_M: f32 = 0.1;
/// Altezza di un paletto, in metri. Scelta del programma.
const POLE_HEIGHT_M: f32 = 2.5;
/// Raggio alla base di un cono del quadrato, in metri. Scelta del programma.
const CONE_RADIUS_M: f32 = 0.15;
/// Altezza di un cono del quadrato, in metri. Scelta del programma.
const CONE_HEIGHT_M: f32 = 0.5;
/// Larghezza dell'apertura di una porta, in metri. Scelta del programma.
const GATE_WIDTH_M: f32 = 2.5;
/// Altezza dell'apertura di una porta, in metri. Scelta del programma.
const GATE_HEIGHT_M: f32 = 2.0;
/// Spessore delle travi di una porta, in metri. Scelta del programma.
const GATE_BAR_M: f32 = 0.1;

/// Il mondo di un esercizio: la piazzola, i suoi solidi e l'area di 40 × 40 m.
pub fn world_for(id: ExerciseId) -> World {
    let pad = Solid::Pad {
        at: P3::new(0.0, 0.0, 0.0),
        radius: PAD_RADIUS_M,
    };
    let mut solids = vec![pad];
    let pole = |n: f32, e: f32, height: f32| Solid::Pole {
        at: P3::new(n, e, 0.0),
        radius: POLE_RADIUS_M,
        height,
    };
    match id {
        ExerciseId::TakeoffHover | ExerciseId::FourHeadings => {}
        ExerciseId::PrecisionLanding => solids.push(Solid::Pad {
            at: P3::new(PRECISION_MARK_M, 0.0, 0.0),
            radius: MARK_RADIUS_M,
        }),
        ExerciseId::Square10 => {
            for [n, e] in SQUARE {
                solids.push(Solid::Cone {
                    at: P3::new(n, e, 0.0),
                    radius: CONE_RADIUS_M,
                    height: CONE_HEIGHT_M,
                });
            }
        }
        ExerciseId::FigureEight => {
            for [n, e] in EIGHT_CENTERS {
                solids.push(pole(n, e, POLE_HEIGHT_M));
            }
        }
        ExerciseId::Slalom => {
            for e in SLALOM_E {
                solids.push(pole(SLALOM_N, e, POLE_HEIGHT_M));
            }
        }
        ExerciseId::Gates => {
            for (i, alt) in GATE_ALTS_M.iter().enumerate() {
                // Un giro chiuso davanti al pilota, nel verso in cui l'angolo
                // cresce: la porta guarda lungo la tangente.
                let a = GATES_PHASE_DEG.to_radians()
                    + (i as f32) * std::f32::consts::TAU / GATES as f32;
                solids.push(Solid::Gate {
                    at: P3::new(
                        GATES_CENTRE_N + GATES_RADIUS_M * a.cos(),
                        GATES_RADIUS_M * a.sin(),
                        -alt,
                    ),
                    yaw: a.cos().atan2(-a.sin()),
                    width: GATE_WIDTH_M,
                    height: GATE_HEIGHT_M,
                    bar: GATE_BAR_M,
                });
            }
        }
    }
    World {
        solids,
        bound_half: AREA_HALF_M,
    }
}
