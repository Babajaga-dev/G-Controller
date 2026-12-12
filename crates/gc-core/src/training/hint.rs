//! Che cosa consigliare ai comandi durante un esercizio, la parte pura (senza interfaccia
//! e senza joypad): dalla fase della prova, dalla meta del passo in corso
//! ([`Exercise::goal`](super::Exercise::goal)) e da un campione della telemetria esce un
//! consiglio ([`Hint`]) detto in mosse del drone (avanti, sali, ruota a destra…) e in
//! gesti dei pulsanti (arma, atterra, cambia modo). Chi disegna lo traduce nella mappa
//! vera delle levette e dei pulsanti dell'utente; qui non c'è niente di quella mappa.
//!
//! **Solo dati veri.** Ogni mossa viene da posizione, quota e prua della telemetria e
//! dalla meta del passo. Quello che non si sa (posizione o prua assenti o scadute) non dà
//! mai una mossa: finisce in [`Gaps`] e chi disegna lo dice a parole. Senza armamento o
//! modo noti il consiglio è [`Hint::Unknown`].
//!
//! **Che cosa si consiglia, in ordine** (il primo che vale):
//! 1. armamento non noto: niente, lo dice;
//! 2. prova chiusa (finita, urto, fuori area, disarmo in volo): disarmato, niente da
//!    fare; armato in volo ([`LANDED_ALT_M`] sopra la terra) atterra, o, con la scheda
//!    già in Land, l'atterraggio è in corso; armato a terra disarma; armato con la quota
//!    ignota non si sa quale dei due;
//! 3. modo non noto: lo dice; modo diverso da quello richiesto: il gesto del modo (con
//!    Loiter richiesto valgono AltHold e Loiter: si comincia in AltHold, e staccati da
//!    terra, se la meta non è l'appoggio, il gesto per passare a Loiter);
//! 4. disarmato: il gesto dell'armamento;
//! 5. armato: le mosse verso la meta. A terra ([`AIRBORNE_ALT_M`] non ancora raggiunta,
//!    se la meta non è l'appoggio) solo «sali», senza soglia finché non si è staccati: non
//!    si va avanti né si ruota con le eliche sulla terra. Il decollo è la levetta della
//!    salita nel modo richiesto, non il decollo guidato, che porterebbe la scheda fuori
//!    dal modo giudicato.
//!
//! **Le mosse** sono quelle della meta: la quota (`Goal::alt`), la posizione (`Goal::at`)
//! vista dalla prua del drone (avanti/indietro e a destra/a sinistra del muso, non
//! nord/est: la levetta va spinta nel verso del muso) e la prua (`Goal::face`, per la
//! strada più corta; attorno ai 180° si tiene il verso già acceso). Non c'è una mossa dove
//! il passo non chiede quel dato, né la rotazione senza la posizione (il drone potrebbe
//! essere a terra).
//!
//! **Stare fermi come il giudice.** La posizione si misura come `run_stop`: distanza
//! radiale dal centro contro il raggio dell'anello (`Goal::radius`, le costanti del
//! giudizio), non componente per componente; con la distanza oltre [`ON`] volte il raggio
//! le mosse sono la componente avanti/indietro e quella di lato. Perciò «sosta»
//! ([`Settle::Hold`]) vale solo dove il giudice conterebbe la sosta: distanza, quota e
//! prua dentro la tolleranza (e con tutti i dati noti).
//!
//! **Porte e paletti** ([`Goal::cross`]): il passo finisce solo con l'attraversamento
//! come lo intende il giudizio (`crosses_gate`, `run_pole`), mai avvicinandosi al centro.
//! Il punto a cui puntare sta [`CROSS_AIM_M`] oltre il piano, dalla parte da cui si
//! attraversa (se si è già oltre, prima del piano, per tornare e attraversare nel verso
//! giusto); il consiglio non dice mai «raggiunta» ([`Settle::Cross`]). La quota di una porta
//! è quella del giudizio: dentro mezza altezza dell'apertura.
//!
//! **Isteresi.** Una mossa si accende oltre [`ON`] volte la tolleranza del suo asse e si
//! spegne sotto [`OFF`]: fra le due la mossa che c'era resta com'è (per le orizzontali,
//! nella stessa direzione), così la freccia non sfarfalla al confine dell'obiettivo. La
//! memoria fra un quadro e l'altro è [`Held`], che la funzione prende e restituisce
//! (nessuno stato nascosto). Le soglie sono una scelta del programma, non un fatto del
//! drone.
//!
//! **Una direzione alla volta per asse**: per ogni coppia di mosse opposte vale quella
//! dalla parte dell'errore. Quale mossa conta se due stanno sulla stessa levetta fisica
//! lo decide chi disegna, con [`Need::urgency`] (errore diviso tolleranza).

use super::exercise::{mode_counts, Phase, AIRBORNE_ALT_M, LANDED_ALT_M};
use super::route::{Goal, CROSS_AIM_M};
use super::syllabus::HEADING_TOLERANCE_DEG;
use super::world::P3;
use crate::pilot::FlightMode;

/// Oltre questa parte del raggio una componente orizzontale si consiglia (sotto è rumore).
/// Scelta del programma.
const PART_ON: f32 = 0.3;
/// Sotto questa parte del raggio una componente già consigliata si spegne. Scelta del
/// programma.
const PART_OFF: f32 = 0.2;
/// Oltre questa parte della tolleranza di un asse la mossa si accende. Scelta del
/// programma (solo consiglio, non entra nel giudizio).
pub const ON: f32 = 0.8;
/// Sotto questa parte della tolleranza la mossa accesa si spegne: fra `OFF` e [`ON`]
/// resta com'era. Scelta del programma.
pub const OFF: f32 = 0.5;

/// Una mossa del drone, vista dal pilota che guarda nel verso del muso.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Move {
    Forward,
    Back,
    Right,
    Left,
    Up,
    Down,
    TurnRight,
    TurnLeft,
}

impl Move {
    fn bit(self) -> u8 {
        1 << self as u8
    }
}

/// Una mossa da fare, con quanto manca: metri, o gradi per le rotazioni.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Need {
    pub mv: Move,
    /// Quanto manca all'obiettivo di quell'asse, in metri o in gradi (sempre positivo).
    pub amount: f32,
    /// L'errore diviso la tolleranza dell'asse: confronta assi diversi fra loro.
    pub urgency: f32,
}

/// Un gesto dei pulsanti da consigliare.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Wish {
    /// Passare al modo `custom_mode` dato (quello richiesto dalla prova).
    Mode(u32),
    /// Armare.
    Arm,
    /// Disarmare.
    Disarm,
    /// Atterrare (il modo Land).
    Land,
}

/// Quello che non si sa e che toglie delle mosse.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Gaps {
    /// La posizione (e quindi la quota) non è nota o è scaduta: niente mosse di quota
    /// né di posizione.
    pub position: bool,
    /// La prua non è nota o è scaduta, e il passo ne ha bisogno: niente mosse avanti,
    /// di lato o di rotazione.
    pub heading: bool,
}

/// Perché non c'è nessuna mossa da fare, se i dati ci sono.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Settle {
    /// Una sosta, e si è dentro: stare fermi.
    Hold,
    /// Un passaggio per un punto o un appoggio, e si è sulla meta.
    Reached,
    /// Una porta o un paletto da attraversare e non ancora attraversati: mai «raggiunta»,
    /// il passo finisce solo con l'attraversamento (come lo intende il giudizio).
    Cross,
    /// Il passo non ha un punto (un appoggio libero, un paletto o una porta che il mondo
    /// non ha).
    NoTarget,
}

/// Che cosa si attraversa.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CrossKind {
    Gate,
    Pole,
}

/// Quello che il consiglio non può dire.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Unknown {
    /// Lo stato d'armamento.
    Armed,
    /// Il modo di volo.
    Mode,
    /// La posizione, a prova chiusa con la scheda armata: non si sa se atterrare o
    /// disarmare.
    Position,
}

/// Il consiglio.
#[derive(Debug, Clone, PartialEq)]
pub enum Hint {
    /// Un gesto dei pulsanti.
    Wish(Wish),
    /// Le levette: le mosse da fare, dalla più urgente (anche nessuna), quello che non si
    /// sa e, a terra, che si deve prima salire.
    Fly {
        moves: Vec<Need>,
        gaps: Gaps,
        /// Con `moves` vuoto, perché non c'è niente da fare.
        settle: Settle,
        /// La scheda è armata a terra: solo la salita, prima.
        grounded: bool,
        /// Il passo è un attraversamento: le mosse portano a un punto oltre il piano.
        cross: Option<CrossKind>,
    },
    /// La prova è chiusa, il drone è in volo e la scheda è già in Land: niente da fare.
    Landing,
    /// La prova è chiusa e il drone è disarmato: niente da fare.
    Finished,
    /// Un dato manca.
    Unknown(Unknown),
}

/// Quello che il consiglio ricorda da un quadro al prossimo (l'isteresi e se il drone ha
/// già lasciato la terra).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Held {
    moves: u8,
    lifted: bool,
}

/// Quello che serve per consigliare, al momento di un campione.
#[derive(Debug, Clone, Copy)]
pub struct Input<'a> {
    /// La fase della prova.
    pub phase: &'a Phase,
    /// Il modo richiesto dalla prova (`custom_mode`).
    pub want: u32,
    /// La meta del passo in corso (`Exercise::goal`).
    pub goal: Option<Goal>,
    /// La posizione viva in metri NED attorno alla piazzola, se nota e fresca.
    pub pos: Option<P3>,
    /// La prua in gradi (0 = nord), se nota e fresca.
    pub yaw_deg: Option<f32>,
    /// Se il drone è armato, se noto.
    pub armed: Option<bool>,
    /// Il modo di volo (`custom_mode`), se noto.
    pub mode: Option<u32>,
}

/// Il consiglio per `i`, con la memoria del quadro prima (`Held::default()` al primo) e
/// quella da dare al prossimo.
pub fn advise(i: &Input, held: Held) -> (Hint, Held) {
    let pos = i.pos.filter(P3::is_finite);
    let yaw = i.yaw_deg.filter(|y| y.is_finite());
    let Some(armed) = i.armed else {
        return (Hint::Unknown(Unknown::Armed), Held::default());
    };
    let reset = Held {
        moves: 0,
        lifted: held.lifted,
    };
    if i.phase.is_closed() {
        let landing = i.mode == Some(FlightMode::Land.number());
        let hint = match (armed, pos) {
            (false, _) => Hint::Finished,
            (true, Some(p)) if -p.d > LANDED_ALT_M && landing => Hint::Landing,
            (true, Some(p)) if -p.d > LANDED_ALT_M => Hint::Wish(Wish::Land),
            (true, Some(_)) => Hint::Wish(Wish::Disarm),
            (true, None) => Hint::Unknown(Unknown::Position),
        };
        return (hint, reset);
    }
    match i.mode {
        None => return (Hint::Unknown(Unknown::Mode), reset),
        Some(m) if !mode_counts(i.want, m) => {
            return (Hint::Wish(Wish::Mode(start_mode(i.want))), reset)
        }
        Some(_) => {}
    }
    if !armed {
        return (Hint::Wish(Wish::Arm), reset);
    }
    fly(i, pos, yaw, held)
}

/// I numeri di AltHold e di Loiter (`custom_mode`).
const ALT_HOLD: u32 = FlightMode::AltHold.number();
const LOITER: u32 = FlightMode::Loiter.number();

/// Il modo in cui si comincia la prova che chiede `want`: lo stesso, tranne Loiter, che si
/// comincia in AltHold (decollo e atterraggio in AltHold, spostamenti in Loiter).
fn start_mode(want: u32) -> u32 {
    if want == LOITER {
        ALT_HOLD
    } else {
        want
    }
}

/// Le mosse verso la meta, a scheda armata e nel modo giusto.
fn fly(i: &Input, pos: Option<P3>, yaw: Option<f32>, held: Held) -> (Hint, Held) {
    let goal = i.goal;
    let lifted = match pos.map(|p| -p.d) {
        Some(alt) if alt >= AIRBORNE_ALT_M => true,
        Some(alt) if alt < LANDED_ALT_M => false,
        _ => held.lifted,
    };
    let landing = goal.is_some_and(|g| g.land);
    // Con Loiter richiesto si decolla e si atterra in AltHold: staccati da terra, e non per
    // l'appoggio, il prossimo gesto è il passaggio a Loiter per spostarsi.
    if i.want == LOITER && i.mode == Some(ALT_HOLD) && lifted && !landing {
        return (Hint::Wish(Wish::Mode(LOITER)), Held { moves: 0, lifted });
    }
    let grounded = pos.is_some() && !lifted && !landing;
    let needs_heading = goal.is_some_and(|g| g.at.is_some() || g.face.is_some());
    // La prua serve solo per le mosse che si consigliano: in volo e con la posizione nota.
    let gaps = Gaps {
        position: pos.is_none(),
        heading: yaw.is_none() && needs_heading && pos.is_some() && !grounded,
    };
    let mut moves = Vec::new();
    let mut next = 0_u8;
    if let Some(p) = pos {
        let alt = -p.d;
        if grounded {
            // A terra si sale, sempre, finché non si è staccati (nessuna soglia: la mossa
            // non si spegne a mezza salita), fino alla quota del passo se è più alta.
            let target = goal
                .and_then(|g| g.alt)
                .map_or(AIRBORNE_ALT_M, |(a, _)| a.max(AIRBORNE_ALT_M));
            let amount = target - alt;
            moves.push(Need {
                mv: Move::Up,
                amount,
                urgency: amount / AIRBORNE_ALT_M,
            });
            next |= Move::Up.bit();
        } else if let Some(g) = goal {
            if let Some((target, tol)) = g.alt {
                let mut up = Axis::new(held.moves, Move::Up, Move::Down, tol);
                up.add(target - alt, &mut moves, &mut next);
            }
            if let (Some(at), Some(y)) = (g.at, yaw) {
                let aim = aim_point(&g, at, p);
                let (fwd, right) = in_body_frame([aim[0] - p.n, aim[1] - p.e], y);
                radial(held.moves, (fwd, right), g.radius, &mut moves, &mut next);
            }
            if let (Some(face), Some(y)) = (g.face, yaw) {
                let turn = signed_turn(y, face, held.moves);
                let mut t = Axis::new(
                    held.moves,
                    Move::TurnRight,
                    Move::TurnLeft,
                    HEADING_TOLERANCE_DEG,
                );
                t.add(turn, &mut moves, &mut next);
            }
        }
    }
    moves.sort_by(|a, b| b.urgency.total_cmp(&a.urgency));
    let settle = match goal {
        None => Settle::NoTarget,
        Some(g) if g.cross.is_some() => Settle::Cross,
        Some(g) if g.at.is_none() && !g.land && g.alt.is_none() => Settle::NoTarget,
        Some(g) if g.holds => Settle::Hold,
        Some(_) => Settle::Reached,
    };
    let cross = goal.and_then(|g| g.cross).map(|c| {
        if c.gate {
            CrossKind::Gate
        } else {
            CrossKind::Pole
        }
    });
    (
        Hint::Fly {
            moves,
            gaps,
            settle,
            grounded,
            cross,
        },
        Held {
            moves: next,
            lifted,
        },
    )
}

/// Il punto a cui puntare: il centro del passo, o per un attraversamento un punto oltre
/// il piano sul suo asse (dalla parte da cui si attraversa; se si è già oltre, prima del
/// piano, per tornare e attraversare nel verso giusto).
fn aim_point(g: &Goal, at: [f32; 2], p: P3) -> [f32; 2] {
    let Some(c) = g.cross else {
        return at;
    };
    let w = (p.n - at[0]) * c.dir[0] + (p.e - at[1]) * c.dir[1];
    let side = if w < 0.0 { CROSS_AIM_M } else { -CROSS_AIM_M };
    [at[0] + c.dir[0] * side, at[1] + c.dir[1] * side]
}

/// Le mosse orizzontali, con la distanza radiale come il giudizio (`run_stop`: dentro
/// l'anello se la distanza dal centro è al più il raggio): accese se la distanza supera
/// `ON` volte il raggio `tol`, accese fino a `OFF` se già lo erano. Si dà la componente
/// avanti/indietro e quella di lato se non è trascurabile: si accende oltre `PART_ON`
/// volte il raggio e si spegne sotto `PART_OFF` se era già accesa nello stesso verso, così
/// una componente vicina alla soglia non fa lampeggiare la freccia.
fn radial(prev: u8, (fwd, right): (f32, f32), tol: f32, out: &mut Vec<Need>, next: &mut u8) {
    if !(tol.is_finite() && tol > 0.0 && fwd.is_finite() && right.is_finite()) {
        return;
    }
    let dist = fwd.hypot(right);
    // Le mosse che servirebbero adesso, con la loro componente.
    let wanted: Vec<(Move, f32)> = [
        (Move::Forward, Move::Back, fwd),
        (Move::Right, Move::Left, right),
    ]
    .into_iter()
    .map(|(pos, neg, c)| (if c > 0.0 { pos } else { neg }, c.abs()))
    .filter(|(mv, c)| {
        let was = prev & mv.bit() != 0;
        *c >= if was { PART_OFF } else { PART_ON } * tol
    })
    .collect();
    // Già accesa vale solo per la stessa direzione: oltre il centro la vecchia si spegne.
    let was = wanted.iter().any(|(mv, _)| prev & mv.bit() != 0);
    if !(dist > ON * tol || (was && dist > OFF * tol)) {
        return;
    }
    for (mv, c) in wanted {
        out.push(Need {
            mv,
            amount: c,
            urgency: c / tol,
        });
        *next |= mv.bit();
    }
}

/// Lo scarto `d` (nord, est) visto dal drone con la prua `yaw`: davanti e a destra del
/// muso, in metri.
fn in_body_frame(d: [f32; 2], yaw_deg: f32) -> (f32, f32) {
    let (s, c) = yaw_deg.to_radians().sin_cos();
    (d[0] * c + d[1] * s, -d[0] * s + d[1] * c)
}

/// Di quanti gradi girare, per la strada più corta, da `yaw` a `face`: positivo a destra
/// (la prua cresce), negativo a sinistra, in (−180, 180]. Attorno ai 180° (da 170° a 190°)
/// la strada non conta e la scelta salta con il rumore della prua: si tiene il verso già
/// acceso in `prev`.
fn signed_turn(yaw: f32, face: f32, prev: u8) -> f32 {
    let d = (face - yaw).rem_euclid(360.0);
    let ambiguous = (170.0..=190.0).contains(&d);
    let keep_left = ambiguous && prev & Move::TurnLeft.bit() != 0;
    if ambiguous && prev & Move::TurnRight.bit() != 0 {
        d
    } else if d > 180.0 || keep_left {
        d - 360.0
    } else {
        d
    }
}

/// Un asse con due mosse opposte e la sua tolleranza, con l'isteresi di `prev`.
struct Axis {
    prev: u8,
    pos: Move,
    neg: Move,
    tol: f32,
}

impl Axis {
    fn new(prev: u8, pos: Move, neg: Move, tol: f32) -> Axis {
        Axis {
            prev,
            pos,
            neg,
            tol,
        }
    }

    /// Mette fra le mosse `pos` o `neg` se l'errore `err` (positivo verso `pos`) supera
    /// la soglia dell'asse; segna in `next` la mossa accesa.
    fn add(&mut self, err: f32, out: &mut Vec<Need>, next: &mut u8) {
        let tol = self.tol;
        if !(tol.is_finite() && tol > 0.0 && err.is_finite()) {
            return;
        }
        for (mv, m) in [(self.pos, err), (self.neg, -err)] {
            let was = self.prev & mv.bit() != 0;
            if m > ON * tol || (was && m > OFF * tol) {
                out.push(Need {
                    mv,
                    amount: m,
                    urgency: m / tol,
                });
                *next |= mv.bit();
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::super::exercise::{Fail, Result as Done};
    use super::super::route::Cross;
    use super::super::syllabus::{syllabus, world_for};
    use super::super::{Exercise, ExerciseId};
    use super::*;

    const WANT: u32 = 2;

    fn running() -> Phase {
        Phase::Running { step: 0 }
    }

    /// Una sosta nell'origine a 2 m ± 0,5, anello di 1 m.
    fn goal() -> Goal {
        Goal {
            at: Some([0.0, 0.0]),
            radius: 1.0,
            alt: Some((2.0, 0.5)),
            face: None,
            holds: true,
            land: false,
            cross: None,
        }
    }

    fn input(phase: &Phase, goal: Option<Goal>, pos: Option<P3>, yaw: Option<f32>) -> Input<'_> {
        Input {
            phase,
            want: WANT,
            goal,
            pos,
            yaw_deg: yaw,
            armed: Some(true),
            mode: Some(WANT),
        }
    }

    fn at(n: f32, e: f32, alt: f32) -> Option<P3> {
        Some(P3::new(n, e, -alt))
    }

    fn fly_at(g: Goal, pos: Option<P3>, yaw: Option<f32>, held: Held) -> (Hint, Held) {
        advise(&input(&running(), Some(g), pos, yaw), held)
    }

    fn moves_of(h: &Hint) -> Vec<Move> {
        match h {
            Hint::Fly { moves, .. } => moves.iter().map(|m| m.mv).collect(),
            other => panic!("non è un volo: {other:?}"),
        }
    }

    /// Il verso della freccia è quello del muso, non quello della bussola: lo stesso
    /// bersaglio a nord è «avanti» con il muso a nord, «a sinistra» con il muso a est,
    /// «indietro» con il muso a sud e «a destra» con il muso a ovest.
    #[test]
    fn the_horizontal_moves_follow_the_nose() {
        for (yaw, want) in [
            (0.0, Move::Forward),
            (90.0, Move::Left),
            (180.0, Move::Back),
            (270.0, Move::Right),
        ] {
            let g = Goal {
                alt: None,
                ..goal()
            };
            let (h, _) = fly_at(g, at(-5.0, 0.0, 2.0), Some(yaw), Held::default());
            assert_eq!(moves_of(&h), vec![want], "muso a {yaw}°");
        }
        // Un bersaglio a est: con il muso a nord è a destra, con il muso a est avanti.
        let g = Goal {
            at: Some([0.0, 4.0]),
            alt: None,
            ..goal()
        };
        let (h, _) = fly_at(g, at(0.0, 0.0, 2.0), Some(0.0), Held::default());
        assert_eq!(moves_of(&h), vec![Move::Right]);
        let (h, _) = fly_at(g, at(0.0, 0.0, 2.0), Some(90.0), Held::default());
        assert_eq!(moves_of(&h), vec![Move::Forward]);
    }

    /// Avanti e di lato insieme: l'ampiezza è la componente sul muso, e la più grande è
    /// la prima.
    #[test]
    fn a_diagonal_gives_both_moves_the_larger_first() {
        let g = Goal {
            at: Some([6.0, 2.0]),
            alt: None,
            ..goal()
        };
        let (h, _) = fly_at(g, at(0.0, 0.0, 2.0), Some(0.0), Held::default());
        let Hint::Fly { moves, .. } = h else {
            panic!("volo")
        };
        assert_eq!(
            moves.iter().map(|m| m.mv).collect::<Vec<_>>(),
            vec![Move::Forward, Move::Right]
        );
        assert!((moves[0].amount - 6.0).abs() < 1e-4 && (moves[1].amount - 2.0).abs() < 1e-4);
        assert!(moves[0].urgency > moves[1].urgency);
    }

    /// La distanza è radiale, come per il giudice (`run_stop`: anello di 1 m): a (0,8; 0,8)
    /// m dal centro, 1,13 m, fuori dall'anello, nessuna componente supera 0,8 m ma le mosse
    /// ci sono e «fermo qui» no; a (0,5; 0,5), 0,71 m, dentro, niente.
    #[test]
    fn the_distance_is_radial_like_the_judges() {
        let g = Goal {
            alt: None,
            ..goal()
        };
        let (h, _) = fly_at(g, at(0.8, 0.8, 2.0), Some(0.0), Held::default());
        let Hint::Fly { moves, .. } = &h else {
            panic!("{h:?}")
        };
        assert_eq!(
            moves.iter().map(|m| m.mv).collect::<Vec<_>>(),
            vec![Move::Back, Move::Left].into_iter().collect::<Vec<_>>()
        );
        let (h, _) = fly_at(g, at(0.5, 0.5, 2.0), Some(0.0), Held::default());
        assert!(moves_of(&h).is_empty());
        // Con il muso a 45° la stessa distanza si divide in una sola componente.
        let (h, _) = fly_at(g, at(1.2, 1.2, 2.0), Some(45.0), Held::default());
        assert_eq!(moves_of(&h), vec![Move::Back]);
    }

    /// Sopra la quota si scende, sotto si sale, dentro la banda niente.
    #[test]
    fn the_altitude_moves_follow_the_target() {
        let g = Goal { at: None, ..goal() };
        let go = |alt: f32| moves_of(&fly_at(g, at(0.0, 0.0, alt), Some(0.0), Held::default()).0);
        assert_eq!(go(3.2), vec![Move::Down]);
        assert_eq!(go(0.9), vec![Move::Up]);
        assert!(go(2.0).is_empty());
        assert!(
            go(2.3).is_empty(),
            "dentro 0,8 della tolleranza non c'è freccia"
        );
    }

    /// La rotazione prende la strada più corta, attraversa il nord nei due versi.
    #[test]
    fn the_turn_takes_the_short_way() {
        let g = Goal {
            at: None,
            alt: None,
            face: Some(10.0),
            ..goal()
        };
        let go = |yaw: f32| match fly_at(g, at(0.0, 0.0, 2.0), Some(yaw), Held::default()).0 {
            Hint::Fly { moves, .. } => moves.first().map(|m| (m.mv, m.amount)),
            other => panic!("{other:?}"),
        };
        let (mv, amount) = go(350.0).unwrap_or_else(|| panic!("serve una rotazione"));
        assert_eq!(mv, Move::TurnRight);
        assert!((amount - 20.0).abs() < 1e-3);
        assert_eq!(go(100.0).map(|m| m.0), Some(Move::TurnLeft));
        assert_eq!(go(20.0), None, "10° di scarto sono dentro 16°");
        // A sinistra attraverso lo zero: dalla prua 10° alla richiesta 350°.
        let west = Goal {
            face: Some(350.0),
            ..g
        };
        let (h, _) = fly_at(west, at(0.0, 0.0, 2.0), Some(10.0), Held::default());
        let Hint::Fly { moves, .. } = h else {
            panic!("volo")
        };
        assert_eq!(moves[0].mv, Move::TurnLeft);
        assert!((moves[0].amount - 20.0).abs() < 1e-3);
    }

    /// A 180° esatti la strada non conta: si tiene il verso già acceso, anche se il rumore
    /// della prua scavalca i 180°; senza memoria si sceglie e basta.
    #[test]
    fn a_half_turn_keeps_its_direction() {
        let g = Goal {
            at: None,
            alt: None,
            face: Some(180.0),
            ..goal()
        };
        let pos = at(0.0, 0.0, 2.0);
        let (h, held) = fly_at(g, pos, Some(0.5), Held::default());
        let first = moves_of(&h)[0];
        for yaw in [359.5, 0.5, 359.8, 1.0] {
            let (h, _) = fly_at(g, pos, Some(yaw), held);
            assert_eq!(moves_of(&h)[0], first, "prua {yaw}°");
        }
        let (h, held) = fly_at(g, pos, Some(359.5), Held::default());
        let other = moves_of(&h)[0];
        for yaw in [0.5, 359.5, 0.2] {
            let (h, _) = fly_at(g, pos, Some(yaw), held);
            assert_eq!(moves_of(&h)[0], other, "prua {yaw}°");
        }
    }

    /// L'isteresi: una mossa accesa oltre `ON` resta fino a `OFF`, e una spenta non si
    /// riaccende prima di `ON`. Scorrendo l'errore su e giù la mossa cambia stato una
    /// volta per ogni attraversamento; lo stesso per la distanza radiale.
    #[test]
    fn the_moves_do_not_flicker_at_the_edge() {
        let g = Goal { at: None, ..goal() };
        let step = |alt: f32, held: Held| {
            let (h, held) = fly_at(g, at(0.0, 0.0, alt), Some(0.0), held);
            (moves_of(&h), held)
        };
        let sweep = |f: &dyn Fn(f32, Held) -> (bool, Held)| {
            let mut held = Held::default();
            let mut states = Vec::new();
            let errs: Vec<f32> = (0..=60)
                .map(|k| k as f32 * 0.02)
                .chain((0..=60).rev().map(|k| k as f32 * 0.02))
                .collect();
            for e in errs {
                let (on, h) = f(e, held);
                held = h;
                states.push(on);
            }
            states.windows(2).filter(|w| w[0] != w[1]).count()
        };
        // Errore di quota in metri: 2 − alt; tolleranza 0,5: ON a 0,4, OFF a 0,25.
        let alt_toggles = sweep(&|e, held| {
            let (m, h) = step(2.0 - e, held);
            (!m.is_empty(), h)
        });
        assert_eq!(alt_toggles, 2, "una salita e una discesa");
        // Distanza dal centro dell'anello: ON a 0,8 m, OFF a 0,5 m.
        let flat = Goal {
            alt: None,
            ..goal()
        };
        let radial_toggles = sweep(&|d, held| {
            let (h, held) = fly_at(flat, at(-d, 0.0, 2.0), Some(0.0), held);
            (!moves_of(&h).is_empty(), held)
        });
        assert_eq!(radial_toggles, 2);
        // Dentro la banda morta lo stato dipende da com'era.
        let (m, held_on) = step(1.5, Held::default());
        assert_eq!(m, vec![Move::Up]);
        assert_eq!(step(1.65, held_on).0, vec![Move::Up], "acceso resta acceso");
        assert!(
            step(1.65, Held::default()).0.is_empty(),
            "spento resta spento"
        );
        assert!(step(1.8, held_on).0.is_empty(), "sotto OFF si spegne");
    }

    /// Una componente laterale che oscilla attorno alla soglia non fa lampeggiare la
    /// freccia: accesa oltre 0,3 del raggio resta fino a 0,2, spenta non si accende prima
    /// di 0,3; l'avanti, grande, c'è sempre.
    #[test]
    fn a_small_side_component_does_not_blink() {
        let g = Goal {
            alt: None,
            ..goal()
        };
        // Il bersaglio a nord, il drone a sud con il muso a nord: avanti 3 m, di lato `side`.
        let at_side = |side: f32, held: Held| {
            let (h, held) = fly_at(g, at(-3.0, -side, 2.0), Some(0.0), held);
            (moves_of(&h).contains(&Move::Right), held)
        };
        let run = |values: &[f32], mut held: Held| {
            let mut states = Vec::new();
            for v in values {
                let (on, h) = at_side(*v, held);
                held = h;
                states.push(on);
            }
            (states, held)
        };
        let wobble = [0.22, 0.28, 0.23, 0.27, 0.25, 0.22, 0.28];
        // Da spenta, oscillando sotto 0,3 non si accende mai.
        let (states, _) = run(&wobble, Held::default());
        assert!(states.iter().all(|on| !on), "{states:?}");
        // Accesa oltre 0,3, oscillando fra 0,2 e 0,3 resta accesa; sotto 0,2 si spegne.
        let (states, held) = run(&[0.35], Held::default());
        assert_eq!(states, vec![true]);
        let (states, held) = run(&wobble, held);
        assert!(states.iter().all(|on| *on), "{states:?}");
        let (states, held) = run(&[0.15], held);
        assert_eq!(states, vec![false]);
        let (states, _) = run(&wobble, held);
        assert!(states.iter().all(|on| !on), "{states:?}");
    }

    /// Passando da un lato all'altro del bersaglio la mossa vecchia si spegne e la
    /// nuova non parte dentro la banda.
    #[test]
    fn crossing_the_target_switches_without_overlap() {
        let g = Goal {
            alt: None,
            ..goal()
        };
        let (h, held) = fly_at(g, at(-0.9, 0.0, 2.0), Some(0.0), Held::default());
        assert_eq!(moves_of(&h), vec![Move::Forward]);
        let (h, _) = fly_at(g, at(0.6, 0.0, 2.0), Some(0.0), held);
        assert!(moves_of(&h).is_empty(), "0,6 oltre: fra le due soglie");
    }

    /// Una meta ferma senza mosse dice «sosta», un passaggio per un punto «raggiunta», un
    /// attraversamento mai «raggiunta», un passo senza punto «nessuna meta».
    #[test]
    fn nothing_to_do_says_why() {
        let still = |g: Option<Goal>| match advise(
            &input(&running(), g, at(0.0, 0.0, 2.0), Some(0.0)),
            Held::default(),
        )
        .0
        {
            Hint::Fly { moves, settle, .. } => (moves.len(), settle),
            other => panic!("{other:?}"),
        };
        assert_eq!(still(Some(goal())), (0, Settle::Hold));
        let via = Goal {
            holds: false,
            alt: None,
            ..goal()
        };
        assert_eq!(still(Some(via)), (0, Settle::Reached));
        let free = Goal {
            at: None,
            radius: 0.0,
            alt: None,
            holds: false,
            ..goal()
        };
        assert_eq!(still(Some(free)), (0, Settle::NoTarget));
        assert_eq!(still(None), (0, Settle::NoTarget));
    }

    /// Una porta: il punto a cui puntare sta oltre il piano. Prima del piano la mossa è
    /// «avanti» anche stando al centro dell'apertura (0,5 m prima: manca ancora il piano),
    /// senza mai «raggiunta»; oltre il piano si torna indietro per attraversare nel verso
    /// giusto; la quota è mezza altezza dell'apertura.
    #[test]
    fn a_gate_is_not_reached_before_crossing() {
        // Porta in (10, 0), si attraversa verso nord, apertura alta 2 m a 3 m.
        let gate = Goal {
            at: Some([10.0, 0.0]),
            radius: 0.5,
            alt: Some((3.0, 1.0)),
            face: None,
            holds: false,
            land: false,
            cross: Some(Cross {
                dir: [1.0, 0.0],
                gate: true,
            }),
        };
        for before in [0.5, 0.2, 1.5] {
            let (h, _) = fly_at(
                gate,
                at(10.0 - before, 0.0, 3.0),
                Some(0.0),
                Held::default(),
            );
            assert_eq!(moves_of(&h), vec![Move::Forward], "{before} m prima");
            let Hint::Fly { settle, cross, .. } = h else {
                panic!("volo")
            };
            assert_eq!((settle, cross), (Settle::Cross, Some(CrossKind::Gate)));
        }
        // Già oltre il piano (nel verso sbagliato per ripetere): si torna indietro.
        let (h, _) = fly_at(gate, at(10.5, 0.0, 3.0), Some(0.0), Held::default());
        assert_eq!(moves_of(&h), vec![Move::Back]);
        // 0,9 m oltre il piano: il punto è 1 m prima del piano, si torna indietro.
        let (h, _) = fly_at(gate, at(10.9, 0.0, 3.0), Some(0.0), Held::default());
        assert_eq!(moves_of(&h), vec![Move::Back]);
        // Quota: ±1 m (mezza altezza), la freccia dopo 0,8 m di scarto.
        let (h, _) = fly_at(gate, at(8.0, 0.0, 3.7), Some(0.0), Held::default());
        assert_eq!(moves_of(&h), vec![Move::Forward]);
        let (h, _) = fly_at(gate, at(8.0, 0.0, 3.9), Some(0.0), Held::default());
        assert!(moves_of(&h).contains(&Move::Down));
    }

    /// Un paletto si supera passandone l'est: il punto sta oltre l'est, nel verso del
    /// passo, e il passo non è «raggiunto» sul paletto.
    #[test]
    fn a_pole_is_passed_by_crossing_its_east() {
        let pole = Goal {
            at: Some([8.0, 6.0]),
            radius: 0.5,
            alt: None,
            face: None,
            holds: false,
            land: false,
            cross: Some(Cross {
                dir: [0.0, 1.0],
                gate: false,
            }),
        };
        // Il muso a est, prima del paletto: avanti.
        let (h, _) = fly_at(pole, at(8.0, 5.5, 2.0), Some(90.0), Held::default());
        assert_eq!(moves_of(&h), vec![Move::Forward]);
        let Hint::Fly { settle, cross, .. } = h else {
            panic!("volo")
        };
        assert_eq!((settle, cross), (Settle::Cross, Some(CrossKind::Pole)));
    }

    /// Senza posizione nessuna mossa di quota, di posizione né di rotazione (il drone
    /// potrebbe essere a terra), e lo dice.
    #[test]
    fn a_missing_position_gives_no_move() {
        let g = Goal {
            face: Some(90.0),
            ..goal()
        };
        let (h, _) = fly_at(g, None, Some(0.0), Held::default());
        let Hint::Fly { moves, gaps, .. } = &h else {
            panic!("{h:?}")
        };
        assert!(moves.is_empty());
        assert!(gaps.position && !gaps.heading);
    }

    /// Con la posizione e senza prua restano la quota e niente avanti, di lato o
    /// rotazione, e si dice; una meta senza punto né prua non ha bisogno della prua; i
    /// valori non finiti sono dati mancanti.
    #[test]
    fn a_missing_heading_keeps_only_the_altitude() {
        let g = Goal {
            at: Some([6.0, 0.0]),
            face: Some(90.0),
            ..goal()
        };
        let (h, _) = fly_at(g, at(0.0, 0.0, 1.2), None, Held::default());
        let Hint::Fly { moves, gaps, .. } = &h else {
            panic!("{h:?}")
        };
        assert_eq!(
            moves.iter().map(|m| m.mv).collect::<Vec<_>>(),
            vec![Move::Up]
        );
        assert!(!gaps.position && gaps.heading);
        let none = Goal {
            at: None,
            face: None,
            ..goal()
        };
        let (h, _) = fly_at(none, at(0.0, 0.0, 1.2), None, Held::default());
        let Hint::Fly { gaps, .. } = &h else {
            panic!("{h:?}")
        };
        assert!(!gaps.heading);
        let (h, _) = fly_at(
            goal(),
            Some(P3::new(f32::NAN, 0.0, -2.0)),
            Some(f32::NAN),
            Held::default(),
        );
        let Hint::Fly { moves, gaps, .. } = &h else {
            panic!("{h:?}")
        };
        assert!(moves.is_empty() && gaps.position);
    }

    /// A terra, armati: solo la salita, anche con un punto lontano e una prua da girare,
    /// e la prua ignota non si dice (non serve); la salita non si spegne a mezza strada;
    /// finché si è sotto `AIRBORNE_ALT_M`, e l'isteresi tiene il «già staccato» fino a
    /// `LANDED_ALT_M`.
    #[test]
    fn on_the_ground_only_the_climb_is_suggested() {
        let g = Goal {
            at: Some([6.0, 3.0]),
            face: Some(90.0),
            ..goal()
        };
        let (h, held) = fly_at(g, at(0.0, 0.0, 0.0), Some(0.0), Held::default());
        let Hint::Fly {
            moves, grounded, ..
        } = &h
        else {
            panic!("{h:?}")
        };
        assert!(grounded);
        assert_eq!(
            moves.iter().map(|m| m.mv).collect::<Vec<_>>(),
            vec![Move::Up]
        );
        assert!(
            (moves[0].amount - 2.0).abs() < 1e-4,
            "fino alla quota del passo"
        );
        // Senza prua, a terra: nessuna frase sulla prua.
        let (h, _) = fly_at(g, at(0.0, 0.0, 0.0), None, Held::default());
        let Hint::Fly { gaps, .. } = &h else {
            panic!("{h:?}")
        };
        assert!(!gaps.heading);
        // Una meta senza quota: si sale fino alla soglia, anche a 0,95 m (mezza salita).
        let no_alt = Goal { alt: None, ..g };
        for alt in [0.0, 0.5, 0.95] {
            let (h, _) = fly_at(no_alt, at(0.0, 0.0, alt), Some(0.0), Held::default());
            assert_eq!(moves_of(&h), vec![Move::Up], "a {alt} m");
        }
        // Salita oltre la soglia: tutte le mosse.
        let (h, held) = fly_at(g, at(0.0, 0.0, 1.2), Some(0.0), held);
        let Hint::Fly { grounded, .. } = &h else {
            panic!("{h:?}")
        };
        assert!(!grounded);
        assert!(moves_of(&h).contains(&Move::Forward));
        // Ridiscendendo a 0,6 m (fra le soglie) resta in volo; a 0,2 m è di nuovo a terra.
        let (h, held) = fly_at(g, at(0.0, 0.0, 0.6), Some(0.0), held);
        assert!(moves_of(&h).contains(&Move::Forward));
        let (h, _) = fly_at(g, at(0.0, 0.0, 0.2), Some(0.0), held);
        assert_eq!(moves_of(&h), vec![Move::Up]);
    }

    /// Il passo di appoggio a terra non è «a terra da staccare»: si scende.
    #[test]
    fn the_landing_step_goes_down() {
        // Il passo di appoggio libero non ha un punto, solo la quota zero.
        let land = Goal {
            at: None,
            radius: 0.0,
            alt: Some((0.0, LANDED_ALT_M)),
            holds: false,
            land: true,
            ..goal()
        };
        let (h, _) = fly_at(land, at(0.0, 0.0, 1.5), Some(0.0), Held::default());
        assert_eq!(moves_of(&h), vec![Move::Down]);
        let (h, _) = fly_at(land, at(0.0, 0.0, 0.1), Some(0.0), Held::default());
        assert!(moves_of(&h).is_empty(), "sotto la soglia di appoggio");
    }

    /// Prima del volo: armamento ignoto, modo ignoto, modo sbagliato, disarmato.
    #[test]
    fn before_the_flight_the_wishes_come_in_order() {
        let waiting = Phase::WaitingMode { want: WANT };
        let base = input(&waiting, Some(goal()), at(0.0, 0.0, 0.0), Some(0.0));
        let one = |i: Input| advise(&i, Held::default()).0;
        assert_eq!(
            one(Input {
                armed: None,
                ..base
            }),
            Hint::Unknown(Unknown::Armed)
        );
        assert_eq!(
            one(Input { mode: None, ..base }),
            Hint::Unknown(Unknown::Mode)
        );
        assert_eq!(
            one(Input {
                mode: Some(5),
                ..base
            }),
            Hint::Wish(Wish::Mode(WANT))
        );
        assert_eq!(
            one(Input {
                mode: Some(5),
                armed: Some(false),
                ..base
            }),
            Hint::Wish(Wish::Mode(WANT)),
            "prima il modo, poi l'armamento"
        );
        assert_eq!(
            one(Input {
                armed: Some(false),
                ..base
            }),
            Hint::Wish(Wish::Arm)
        );
        // Armati e nel modo giusto, in attesa del primo campione: le mosse.
        assert!(matches!(one(base), Hint::Fly { grounded: true, .. }));
        // Un modo diverso anche in volo, a prova in corso (la prova torna in attesa).
        let run = running();
        let air = input(&run, Some(goal()), at(0.0, 0.0, 2.0), Some(0.0));
        assert_eq!(
            one(Input {
                mode: Some(0),
                ..air
            }),
            Hint::Wish(Wish::Mode(WANT))
        );
    }

    /// Con Loiter richiesto si comincia in AltHold e, staccati da terra, si passa a Loiter;
    /// per l'appoggio AltHold resta buono.
    #[test]
    fn loiter_starts_in_althold_and_moves_in_loiter() {
        let (alt_hold, loiter) = (Some(ALT_HOLD), Some(LOITER));
        let waiting = Phase::WaitingMode { want: LOITER };
        let ground = Input {
            want: LOITER,
            mode: Some(0),
            ..input(&waiting, Some(goal()), at(0.0, 0.0, 0.0), Some(0.0))
        };
        let one = |i: Input| advise(&i, Held::default()).0;
        assert_eq!(one(ground), Hint::Wish(Wish::Mode(ALT_HOLD)));
        assert!(matches!(
            one(Input {
                mode: alt_hold,
                ..ground
            }),
            Hint::Fly { grounded: true, .. }
        ));
        let run = running();
        let air = Input {
            want: LOITER,
            mode: alt_hold,
            ..input(&run, Some(goal()), at(0.0, 0.0, 2.0), Some(0.0))
        };
        assert_eq!(one(air), Hint::Wish(Wish::Mode(LOITER)));
        assert!(matches!(
            one(Input {
                mode: loiter,
                ..air
            }),
            Hint::Fly { .. }
        ));
        let land = Goal {
            land: true,
            ..goal()
        };
        assert!(matches!(
            one(Input {
                goal: Some(land),
                ..air
            }),
            Hint::Fly { .. }
        ));
    }

    /// A prova chiusa: in volo atterra (o, con la scheda già in Land, l'atterraggio è in
    /// corso), a terra armato disarma, disarmato niente da fare; con la quota ignota non
    /// sceglie.
    #[test]
    fn the_end_asks_to_land_or_to_disarm() {
        let done = Phase::Done(Done {
            scores: Vec::new(),
            complete: true,
            elapsed_s: None,
            note: None,
        });
        let base = input(&done, None, at(0.0, 0.0, 1.5), Some(0.0));
        let one = |i: Input| advise(&i, Held::default()).0;
        assert_eq!(one(base), Hint::Wish(Wish::Land));
        let land = Some(FlightMode::Land.number());
        assert_eq!(one(Input { mode: land, ..base }), Hint::Landing);
        assert_eq!(
            one(Input {
                pos: at(0.0, 0.0, 0.1),
                mode: land,
                ..base
            }),
            Hint::Wish(Wish::Disarm),
            "a terra, anche in Land, si disarma"
        );
        assert_eq!(
            one(Input {
                pos: at(0.0, 0.0, 0.1),
                ..base
            }),
            Hint::Wish(Wish::Disarm)
        );
        assert_eq!(
            one(Input {
                armed: Some(false),
                ..base
            }),
            Hint::Finished
        );
        assert_eq!(
            one(Input { pos: None, ..base }),
            Hint::Unknown(Unknown::Position)
        );
        assert_eq!(
            one(Input {
                armed: None,
                ..base
            }),
            Hint::Unknown(Unknown::Armed)
        );
        for fail in [Fail::OutOfBounds, Fail::Disarmed] {
            let p = Phase::Failed(fail);
            assert_eq!(one(Input { phase: &p, ..base }), Hint::Wish(Wish::Land));
        }
        let crash = Phase::Failed(Fail::Crash {
            at: P3::new(0.0, 0.0, 0.0),
        });
        assert_eq!(
            one(Input {
                phase: &crash,
                pos: at(0.0, 0.0, 0.0),
                ..base
            }),
            Hint::Wish(Wish::Disarm)
        );
        // Una prova in pausa per i dati scaduti non è chiusa: la posizione ignota si dice.
        let stale = Phase::Failed(Fail::LinkStale);
        let h = one(Input {
            phase: &stale,
            pos: None,
            goal: Some(goal()),
            ..base
        });
        assert!(
            matches!(
                h,
                Hint::Fly {
                    gaps: Gaps { position: true, .. },
                    ..
                }
            ),
            "{h:?}"
        );
    }

    /// Per ogni esercizio, a ogni passo che ha un punto (avanzando la prova con campioni
    /// veri, fino all'ultimo: si prova il numero atteso di passi per esercizio), il
    /// consiglio dato da un punto lontano non ha mai una mossa che allontani dalla meta: i
    /// versi si controllano con un conto indipendente (prua a nord: avanti è il nord,
    /// destra è l'est) e la quota con il segno.
    #[test]
    fn every_step_of_every_exercise_moves_toward_its_goal() {
        use super::super::exercise::{Sample, DEFAULT_MODE};
        for id in syllabus() {
            let mut ex = Exercise::new(*id, &world_for(*id));
            let mut t = 0.0_f64;
            let mut steps = 0;
            let mut last_goal = None;
            while let Some(g) = ex.goal() {
                if last_goal != Some(g) {
                    steps += usize::from(g.at.is_some());
                    last_goal = Some(g);
                    let from = P3::new(-8.0, 6.0, -5.0);
                    let (h, _) = fly_at(g, Some(from), Some(0.0), Held::default());
                    let Hint::Fly { moves, .. } = h else {
                        panic!("{id:?}")
                    };
                    if let Some(at_) = g.at.filter(|_| g.cross.is_none()) {
                        for m in &moves {
                            match m.mv {
                                Move::Forward => assert!(at_[0] > from.n, "{id:?}"),
                                Move::Back => assert!(at_[0] < from.n, "{id:?}"),
                                Move::Right => assert!(at_[1] > from.e, "{id:?}"),
                                Move::Left => assert!(at_[1] < from.e, "{id:?}"),
                                _ => {}
                            }
                        }
                    }
                    if let Some((a, _)) = g.alt {
                        for m in &moves {
                            match m.mv {
                                Move::Up => assert!(a > 5.0, "{id:?}"),
                                Move::Down => assert!(a < 5.0, "{id:?}"),
                                _ => {}
                            }
                        }
                    }
                }
                // Porta il drone sul bersaglio del passo (per le porte e i paletti un punto
                // prima e uno dopo il piano) per farlo avanzare.
                let Some(at_) = g.at else {
                    break;
                };
                let alt = g.alt.map_or(2.0, |a| a.0);
                let mut feed = |ex: &mut Exercise, n: f32, e: f32| {
                    t += 0.5;
                    ex.feed(&Sample {
                        t,
                        pos: Some(P3::new(n, e, -alt)),
                        yaw_deg: g.face.or(Some(0.0)),
                        mode: Some(DEFAULT_MODE),
                        armed: Some(true),
                        landed: Some(false),
                    });
                };
                let before = ex.goal();
                if let Some(c) = g.cross {
                    feed(&mut ex, at_[0] - c.dir[0] * 2.0, at_[1] - c.dir[1] * 2.0);
                    feed(&mut ex, at_[0] + c.dir[0] * 2.0, at_[1] + c.dir[1] * 2.0);
                } else {
                    for _ in 0..40 {
                        feed(&mut ex, at_[0], at_[1]);
                    }
                }
                if ex.goal() == before {
                    break;
                }
            }
            // Passi con un punto: l'anello (l'appoggio libero non ne ha), il segno e la
            // piazzola, 4 + 8 soste, 1 + 8 angoli, 1 + 16 passaggi, 10 paletti, 6 porte.
            let expected = match id {
                ExerciseId::TakeoffHover => 1,
                ExerciseId::PrecisionLanding => 2,
                ExerciseId::FourHeadings => 12,
                ExerciseId::Square10 => 9,
                ExerciseId::FigureEight => 17,
                ExerciseId::Slalom => 10,
                ExerciseId::Gates => 6,
            };
            assert_eq!(steps, expected, "{id:?}");
        }
    }

    /// La meta di `Exercise::goal` ha gli stessi numeri del giudizio: l'anello di 1 m, la
    /// quota 2 m ± 0,5, la prua dei quattro versi; l'appoggio ha la quota zero; la porta
    /// ha mezza altezza dell'apertura e il verso del suo piano; il paletto il verso est; a
    /// prova chiusa non c'è.
    #[test]
    fn the_goal_has_the_judges_numbers() {
        let ex = |id: ExerciseId| Exercise::new(id, &world_for(id));
        let g = ex(ExerciseId::TakeoffHover)
            .goal()
            .unwrap_or_else(|| panic!("meta"));
        assert_eq!(g.at, Some([0.0, 0.0]));
        assert_eq!(g.alt, Some((2.0, 0.5)));
        assert!(g.holds && !g.land && g.face.is_none() && g.cross.is_none());
        assert_eq!(
            ex(ExerciseId::FourHeadings).goal().and_then(|g| g.face),
            Some(0.0)
        );
        assert_eq!(
            ex(ExerciseId::PrecisionLanding).goal().map(|g| g.at),
            Some(Some([5.0, 0.0]))
        );
        let g = ex(ExerciseId::Gates)
            .goal()
            .unwrap_or_else(|| panic!("porta"));
        assert!(!g.holds);
        let c = g.cross.unwrap_or_else(|| panic!("piano"));
        assert!(c.gate && (c.dir[0].hypot(c.dir[1]) - 1.0).abs() < 1e-5);
        assert_eq!(g.alt.map(|a| a.1), Some(1.0), "mezza altezza di 2 m");
        let g = ex(ExerciseId::Slalom)
            .goal()
            .unwrap_or_else(|| panic!("paletto"));
        assert!(g.alt.is_none() && g.at.is_some());
        assert_eq!(g.cross.map(|c| (c.gate, c.dir)), Some((false, [0.0, 1.0])));
        // Un passaggio per un punto non è un attraversamento.
        assert!(ex(ExerciseId::FigureEight)
            .goal()
            .is_some_and(|g| g.cross.is_none()));
    }
}
