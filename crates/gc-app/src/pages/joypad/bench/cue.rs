//! Cosa mostra la figura di un passo della prova al banco: la sotto-azione corrente (la riga
//! «Adesso» o sbagliata di `StepJudge::sub_steps`), il comando da usare nella mappa vera e le
//! misure vere accanto. Nessuna logica nuova: la figura segue le righe del giudice, e le
//! istruzioni (spingi, tieni, lascia) sono quelle della procedura. Il valore che si legge
//! sotto la figura viene dai fatti della riga; un dato ignoto è «—».
//!
//! Regole della figura:
//! - dove il giudice accetta entrambi i versi (il rollio ai passi 2, 3 e 6, qualunque direzione
//!   al passo 8) la figura non sceglie un verso d'esempio: freccia a due punte sull'asse, o le
//!   quattro frecce, e le parole «a destra o a sinistra», «in una direzione qualsiasi»; appena
//!   la levetta si muove (un fatto `SubFact::Stick` della riga) mostra il verso vero misurato;
//! - ogni sotto-azione con una levetta ha la sua freccia: di movimento (spingi, lascia), di
//!   pressione dall'esterno verso il cappuccio (tieni);
//! - una riga sbagliata non mostra mai una freccia che inviti a ripetere l'errore: mostra
//!   «Lascia: torna al centro».

use eframe::egui::{vec2, Vec2};
use gc_core::pilot::bench::{
    BenchStep, Dir, SubFact, SubKey, SubState, SubStep, FAILSAFE_WITHIN, STICK_REST,
};
use gc_core::pilot::gestures::GestureProgress;
use gc_core::pilot::shaping::AxisMap;
use gc_core::pilot::{Action, ButtonMap, Gesture, PadAxis, PadButton};

use super::super::sticks::Side;

/// Come si muove la levetta nella figura, in coordinate dello schermo (x a destra, y in
/// giù, ±1 in fondo).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Motion {
    /// Spingi dal centro al verso dato.
    Push(Vec2),
    /// Tieni nel verso dato.
    Hold(Vec2),
    /// Lascia: dal verso dato torna al centro.
    Release(Vec2),
    /// Il giudice accetta entrambi i versi dell'asse dato: freccia a due punte.
    Axis(Vec2),
    /// Il giudice accetta qualunque direzione: le quattro frecce.
    Any,
    /// Al centro, senza movimento.
    Rest,
}

/// La levetta della figura: quale (`None` se va bene qualunque) e come si muove.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StickCue {
    pub side: Option<Side>,
    pub motion: Motion,
}

/// Cosa si fa con la levetta o con i pulsanti.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Verb {
    /// Spingi in fondo (la levetta parte dal centro).
    Push,
    /// Tieni dov'è.
    Hold,
    /// Lascia: torna al centro.
    Release,
    /// Va bene l'uno o l'altro verso (o qualunque direzione).
    Either,
    /// Premi i pulsanti.
    Press,
    /// Tieni premuti i pulsanti (con l'anello di tenuta).
    HoldButtons,
    /// Lascia i pulsanti.
    ReleaseButtons,
    /// Niente da fare con il joypad: aspetta la scheda.
    Wait,
}

/// Il disegno accanto al joypad: un'azione fuori dal joypad o la scena del passo.
#[derive(Debug, Clone, PartialEq)]
pub enum Scene {
    /// Solo il joypad (e la levetta).
    None,
    /// Un pulsante dell'applicazione da premere.
    AppButton(&'static str),
    /// Il joypad perso: cavo, batterie o Bluetooth del PC.
    Cut,
    /// Il joypad che si allontana, con le batterie da togliere (non il pulsante di spegnimento).
    Away,
    /// Due finestre: G-Controller dietro.
    Windows,
}

/// Le tappe della linea del tempo dei passi 5 e 7: nome e millisecondi dal comando, se la
/// scheda li ha riportati.
pub type Milestone = (&'static str, Option<u64>);

/// Tutto quello che la figura e le sue parole devono sapere.
#[derive(Debug, Clone, PartialEq)]
pub struct Cue {
    pub key: SubKey,
    pub state: SubState,
    pub stick: Option<StickCue>,
    pub verb: Verb,
    pub buttons: Vec<PadButton>,
    pub ring: Option<(PadButton, f32)>,
    pub scene: Scene,
    /// Il verbo in parole: «Spingi a sinistra».
    pub headline: String,
    /// Quale levetta o quali pulsanti: «Levetta destra · rollio».
    pub which: String,
    /// Le misure vere della riga, una per riga di testo.
    pub measures: Vec<String>,
    /// La linea del tempo (passi 5 e 7): le tappe e il limite in millisecondi.
    pub timeline: Option<(Vec<Milestone>, u64)>,
}

/// Quello che serve per costruire la figura di un passo.
pub struct CueInput<'a> {
    pub step: BenchStep,
    pub rows: &'a [SubStep],
    /// Le note del passo (`Report::notes`): il flusso fermato per la linea del tempo.
    pub notes: &'a [SubStep],
    pub axis_map: Option<&'a AxisMap>,
    pub buttons: Option<&'a ButtonMap>,
    pub label: &'a dyn Fn(PadButton) -> String,
    pub progress: &'a [GestureProgress],
    /// L'azione del joypad che rende pronto il passo (`StepJudge::ready_action`): con la riga
    /// «Pronto» da fare, la figura mostra il suo gesto.
    pub ready_action: Option<Action>,
}

/// La levetta fisica e il verso sullo schermo di una direzione, dalla mappa vera. `None` se
/// l'asse comandato non è una levetta (un grilletto).
pub fn stick_of(dir: Dir, map: &AxisMap) -> Option<(Side, Vec2)> {
    let src = match dir.axis_index() {
        0 => map.pitch,
        1 => map.roll,
        2 => map.climb,
        _ => map.yaw,
    };
    let (side, vertical) = match src.axis {
        PadAxis::LeftX => (Side::Left, false),
        PadAxis::LeftY => (Side::Left, true),
        PadAxis::RightX => (Side::Right, false),
        PadAxis::RightY => (Side::Right, true),
        PadAxis::LeftTrigger | PadAxis::RightTrigger => return None,
    };
    let v = if dir.positive() { 1.0 } else { -1.0 };
    let s = if src.invert { -v } else { v };
    Some((side, if vertical { vec2(0.0, s) } else { vec2(s, 0.0) }))
}

/// Il verso in parole.
fn move_words(v: Vec2) -> &'static str {
    if v.x < -0.5 {
        "a sinistra"
    } else if v.x > 0.5 {
        "a destra"
    } else if v.y < -0.5 {
        "in su"
    } else {
        "in giù"
    }
}

/// I due versi di un asse in parole.
fn either_words(v: Vec2) -> &'static str {
    if v.x.abs() > 0.5 {
        "a destra o a sinistra"
    } else {
        "in su o in giù"
    }
}

fn side_words(s: Side) -> &'static str {
    match s {
        Side::Left => "sinistra",
        Side::Right => "destra",
    }
}

/// Il gesto assegnato all'azione `a` nella mappa, se c'è.
pub fn gesture_of(map: Option<&ButtonMap>, a: &Action) -> Option<Gesture> {
    map.and_then(|m| {
        m.bindings
            .iter()
            .find(|b| &b.action == a)
            .map(|b| b.gesture)
    })
}

/// I pulsanti di un gesto.
pub fn gesture_pads(g: Gesture) -> Vec<PadButton> {
    match g {
        Gesture::Press(b) | Gesture::DoublePress(b) | Gesture::Hold(b) => vec![b],
        Gesture::Combo(a, b) => vec![a, b],
    }
}

/// I pulsanti del gesto di `a` nella mappa.
pub fn gesture_buttons(map: Option<&ButtonMap>, a: &Action) -> Vec<PadButton> {
    gesture_of(map, a).map_or_else(Vec::new, gesture_pads)
}

/// La riga di cui la figura mostra l'azione: «Pronto» se il passo non è pronto (prima si
/// sistema quella: le azioni dopo non conterebbero); poi «Adesso» o sbagliata; se non ce
/// n'è, la prima da fare; a passo finito l'ultima.
fn current_row(rows: &[SubStep]) -> Option<&SubStep> {
    let open = |r: &&SubStep| r.key != SubKey::Ready;
    rows.iter()
        .find(|r| r.key == SubKey::Ready && r.state == SubState::Now)
        .or_else(|| {
            rows.iter()
                .filter(open)
                .find(|r| matches!(r.state, SubState::Now | SubState::Wrong(_)))
        })
        .or_else(|| rows.iter().filter(open).find(|r| r.state == SubState::Todo))
        .or_else(|| rows.iter().rfind(open))
}

/// Le misure di una riga: ogni fatto in parole.
fn measures(row: &SubStep) -> Vec<String> {
    row.facts.iter().map(SubFact::words).collect()
}

/// La direzione che la levetta ha adesso, misurata: il primo fatto `Stick` sopra il riposo
/// (prima quello della riga, poi quelli delle altre righe), per l'asse `axis` se dato.
fn measured_dir(row: &SubStep, rows: &[SubStep], axis: Option<usize>) -> Option<Dir> {
    let from = |r: &SubStep| {
        r.facts.iter().find_map(|f| match f {
            SubFact::Stick { axis: a, value }
                if value.abs() > STICK_REST && axis.is_none_or(|x| x == *a) =>
            {
                Dir::ALL
                    .into_iter()
                    .find(|d| d.axis_index() == *a && d.positive() == (*value > 0.0))
            }
            _ => None,
        })
    };
    from(row).or_else(|| rows.iter().find_map(from))
}

/// Cosa chiede la riga della levetta.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Ask {
    Push,
    Hold,
    Release,
}

/// Dove il giudice accetta più versi.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Accepts {
    /// Un verso solo, quello della riga.
    One(Dir),
    /// Entrambi i versi del rollio.
    Roll,
    /// Una levetta da sola qualsiasi fra quelle che la scheda rifiuta (passo 2): d'esempio il
    /// rollio, entrambi i versi.
    Arm,
    /// Qualunque direzione.
    Any,
}

/// L'azione corrente del passo.
pub fn cue(i: &CueInput) -> Option<Cue> {
    let row = current_row(i.rows)?;
    let wrong = matches!(row.state, SubState::Wrong(_));
    let mut c = Cue {
        key: row.key,
        state: row.state.clone(),
        stick: None,
        verb: Verb::Wait,
        buttons: Vec::new(),
        ring: None,
        scene: Scene::None,
        headline: String::new(),
        which: String::new(),
        measures: measures(row),
        timeline: None,
    };
    if let SubState::Wrong(why) = &row.state {
        c.measures.insert(0, why.clone());
    }
    let held = row.facts.iter().any(|f| matches!(f, SubFact::Held { .. }));
    let release = row
        .facts
        .iter()
        .any(|f| matches!(f, SubFact::Text(t) if t.starts_with("vista")));
    let done = row.state == SubState::Done;
    let hold_or_push = if held { Ask::Hold } else { Ask::Push };
    match (i.step, row.key) {
        (_, SubKey::Echo(d)) => {
            let ask = if release || wrong {
                Ask::Release
            } else {
                hold_or_push
            };
            stick(&mut c, i, row, Accepts::One(d), ask);
        }
        (_, SubKey::StayDisarmed) => {
            c.headline = "Lascia le levette al centro e aspetta la scheda".into();
        }
        (BenchStep::ArmOffCentre, SubKey::ArmStick) => {
            stick(&mut c, i, row, Accepts::Arm, Ask::Push);
        }
        (BenchStep::ArmOffCentre, SubKey::ArmSent) => {
            stick(&mut c, i, row, Accepts::Arm, Ask::Hold);
            if !wrong {
                c.scene = Scene::AppButton("Prova l'armamento");
            }
        }
        (_, SubKey::RollOnly) => stick(&mut c, i, row, Accepts::Roll, Ask::Push),
        (_, SubKey::RollHeld) => stick(&mut c, i, row, Accepts::Roll, Ask::Hold),
        (_, SubKey::PadLost) => {
            stick(&mut c, i, row, Accepts::Roll, Ask::Hold);
            if !wrong {
                c.scene = Scene::Cut;
            }
        }
        (_, SubKey::StallPressed) => {
            stick(&mut c, i, row, Accepts::Roll, Ask::Hold);
            if !wrong {
                c.scene = Scene::AppButton("Blocca la lettura");
            }
        }
        (_, SubKey::Quiet) => {
            c.headline = "Lascia le levette ferme, joypad acceso".into();
        }
        (_, SubKey::PadSilent) => {
            c.scene = Scene::Away;
            c.headline = "Allontanati o togli le batterie".into();
        }
        (_, SubKey::Pressed) => {
            let label = if i.step == BenchStep::StopStream {
                "Ferma l'invio"
            } else {
                "Silenzia tutto"
            };
            c.scene = Scene::AppButton(label);
            c.headline = format!("Premi «{label}»");
        }
        (_, SubKey::AtRest) => {
            c.verb = Verb::Release;
            c.headline = "Porta le levette al centro".into();
        }
        (_, SubKey::Unfocused) => {
            c.scene = Scene::Windows;
            c.headline = "Metti un'altra finestra davanti a G-Controller".into();
        }
        (_, SubKey::BackMove) => {
            stick(&mut c, i, row, Accepts::Any, hold_or_push);
            c.scene = Scene::Windows;
        }
        (_, SubKey::EchoSeen | SubKey::FocusConfirmed) => {
            stick(&mut c, i, row, Accepts::Any, Ask::Hold);
            c.scene = Scene::Windows;
        }
        (_, SubKey::KillPress) => {
            c.buttons = gesture_buttons(i.buttons, &Action::Kill);
            c.verb = Verb::Press;
            c.headline = format!("Premi {} e lascia subito", words(&c.buttons, i.label));
        }
        (_, SubKey::KillRelease) => {
            c.buttons = gesture_buttons(i.buttons, &Action::Kill);
            c.verb = Verb::ReleaseButtons;
            c.headline = "Lascia prima che scatti".into();
        }
        (_, SubKey::KillHold) => {
            c.buttons = gesture_buttons(i.buttons, &Action::Kill);
            c.verb = Verb::HoldButtons;
            c.headline = format!("Tieni {} fino allo scatto", words(&c.buttons, i.label));
            c.ring = i
                .progress
                .iter()
                .find(|p| p.action == Action::Kill)
                .and_then(|p| c.buttons.first().map(|b| (*b, p.fraction)));
        }
        (_, SubKey::KillQuiet) => c.headline = "Non toccare i pulsanti: aspetta 2 s".into(),
        // Il passo non è pronto: la figura mostra il gesto che lo rende pronto, se è un
        // gesto; il perché lo dicono la riga «Pronto» e l'avviso sotto, una volta.
        (_, SubKey::Ready) => {
            c.measures.clear();
            ready_cue(&mut c, i);
        }
        _ => {}
    }
    // Una riga sbagliata non invita a ripetere l'errore: i pulsanti si lasciano.
    if wrong && !c.buttons.is_empty() {
        c.verb = Verb::ReleaseButtons;
        c.ring = None;
        c.headline = "Lascia i pulsanti".into();
    }
    if matches!(i.step, BenchStep::StopStream | BenchStep::MuteAll) {
        c.timeline = Some((timeline(i.rows, i.notes), failsafe_limit_ms()));
    }
    // Un passo che aspetta la scheda a metà di una azione con la scena resta con la sua frase.
    if c.headline.is_empty() {
        c.headline = if done {
            "Fatto".into()
        } else {
            "Aspetta la scheda".into()
        };
    }
    Some(c)
}

/// La figura della riga «Pronto» da fare: il gesto vero di `ready_action` nella mappa, con
/// il verbo (tieni o premi) e l'anello di tenuta; senza un gesto, solo la frase; con il
/// gesto che manca nella mappa, la frase che lo dice.
fn ready_cue(c: &mut Cue, i: &CueInput) {
    let Some(action) = i.ready_action.clone() else {
        c.headline = "Prima rendi pronto il passo: vedi la riga «Pronto»".into();
        return;
    };
    let what = action.name();
    c.buttons = gesture_buttons(i.buttons, &action);
    if c.buttons.is_empty() {
        // m-3 della revisione: il gesto manca nella mappa dei pulsanti, e lo si dice.
        c.headline = format!(
            "Prima: {what} non assegnato nella mappa: disattiva il joypad e assegnalo nella \
             scheda Pulsanti"
        );
        return;
    }
    let held = matches!(
        gesture_of(i.buttons, &action),
        Some(Gesture::Hold(_) | Gesture::Combo(..))
    );
    let twice = matches!(
        gesture_of(i.buttons, &action),
        Some(Gesture::DoublePress(_))
    );
    let pads = words(&c.buttons, i.label);
    if held {
        c.verb = Verb::HoldButtons;
        c.headline = format!("Prima tieni {pads} ({what})");
        c.ring = i
            .progress
            .iter()
            .find(|p| p.action == action)
            .and_then(|p| c.buttons.first().map(|b| (*b, p.fraction)));
    } else {
        c.verb = Verb::Press;
        let times = if twice { " due volte" } else { "" };
        c.headline = format!("Prima premi {pads}{times} ({what})");
    }
}

/// Il limite della linea del tempo: `FAILSAFE_WITHIN`.
fn failsafe_limit_ms() -> u64 {
    u64::try_from(FAILSAFE_WITHIN.as_millis()).unwrap_or(u64::MAX)
}

/// Le tappe che la scheda ha riportato, con il loro tempo dal comando.
fn timeline(rows: &[SubStep], notes: &[SubStep]) -> Vec<Milestone> {
    let at = |key| {
        rows.iter()
            .chain(notes)
            .find(|r| r.key == key && r.state == SubState::Done)
            .and_then(|r| {
                r.facts.iter().find_map(|f| match f {
                    SubFact::Elapsed { ms, .. } => Some(*ms),
                    _ => None,
                })
            })
    };
    vec![
        ("flusso fermo", at(SubKey::StreamStopped)),
        ("failsafe", at(SubKey::RadioFailsafe)),
        ("disarmo", at(SubKey::DisarmedBeat)),
    ]
}

fn words(b: &[PadButton], label: &dyn Fn(PadButton) -> String) -> String {
    if b.is_empty() {
        return "il gesto".into();
    }
    match b {
        [one] => label(*one),
        [x, y] => crate::fmt::together(&label(*x), &label(*y)),
        _ => b.iter().map(|b| label(*b)).collect::<Vec<_>>().join(", "),
    }
}

/// La levetta della riga con il suo movimento: il verso vero misurato se c'è, altrimenti
/// quello della riga o entrambi i versi che il giudice accetta; una riga sbagliata lascia.
fn stick(c: &mut Cue, i: &CueInput, row: &SubStep, accepts: Accepts, ask: Ask) {
    let wrong = matches!(row.state, SubState::Wrong(_));
    let Some(map) = i.axis_map else {
        c.headline = "Muovi la levetta".into();
        return;
    };
    let axis = match accepts {
        Accepts::One(d) => Some(d.axis_index()),
        Accepts::Roll => Some(1),
        Accepts::Arm | Accepts::Any => None,
    };
    let measured = measured_dir(row, i.rows, axis);
    // La direzione che si conosce: quella della riga, o quella misurata.
    let known = match accepts {
        Accepts::One(d) => Some(d),
        _ => measured,
    };
    let placed = known.and_then(|d| stick_of(d, map));
    let roll_axis = stick_of(Dir::RollRight, map);
    let (side, motion) = match (accepts, placed, wrong, ask) {
        // Sbagliata: dal verso che si sa, a lasciare; senza, al centro.
        (_, Some((s, v)), true, _) => (Some(s), Motion::Release(v)),
        (Accepts::Any, None, true, _) => (None, Motion::Rest),
        (_, None, true, _) => (roll_axis.map(|r| r.0), Motion::Rest),
        (_, Some((s, v)), false, Ask::Release) => (Some(s), Motion::Release(v)),
        (_, Some((s, v)), false, Ask::Hold) => (Some(s), Motion::Hold(v)),
        // Il verso vero misurato appena la levetta si muove.
        (_, Some((s, v)), false, Ask::Push) => (Some(s), Motion::Push(v)),
        (Accepts::Roll | Accepts::Arm, None, false, _) => match roll_axis {
            Some((s, v)) => (Some(s), Motion::Axis(v)),
            None => (None, Motion::Rest),
        },
        (Accepts::Any, None, false, _) => (None, Motion::Any),
        (Accepts::One(_), None, false, _) => (None, Motion::Rest),
    };
    c.stick = Some(StickCue { side, motion });
    c.which = match (side, known) {
        (Some(s), Some(d)) => format!("Levetta {} · {}", side_words(s), d.name()),
        (Some(s), None) if accepts == Accepts::Any => format!("Levetta {}", side_words(s)),
        (Some(s), None) => format!("Levetta {} · rollio", side_words(s)),
        (None, _) => "Una levetta qualsiasi".into(),
    };
    c.verb = match motion {
        Motion::Push(_) => Verb::Push,
        Motion::Hold(_) => Verb::Hold,
        Motion::Release(_) | Motion::Rest => Verb::Release,
        Motion::Axis(_) | Motion::Any => Verb::Either,
    };
    c.headline = match (motion, ask) {
        (Motion::Push(v), _) => format!("Spingi {}", move_words(v)),
        (Motion::Hold(v), _) => format!("Tieni {}", move_words(v)),
        (Motion::Release(_) | Motion::Rest, _) => "Lascia: torna al centro".into(),
        (Motion::Axis(v), Ask::Hold) => format!("Tieni il rollio {}", either_words(v)),
        (Motion::Axis(v), _) => format!("Spingi {}", either_words(v)),
        (Motion::Any, Ask::Hold) => "Tieni la levetta in fondo".into(),
        (Motion::Any, _) => "Spingi in una direzione qualsiasi".into(),
    };
    if ask == Ask::Push && !wrong {
        c.measures.push(format!(
            "Serve oltre {} % in fondo",
            (gc_core::pilot::bench::STICK_FULL * 100.0).round()
        ));
    }
    // Con il pulsante dell'applicazione o la perdita la frase dice anche quello; una riga
    // sbagliata chiede solo di lasciare, senza l'invito a premere o a perdere il joypad.
    if wrong {
        return;
    }
    if row.key == SubKey::ArmSent {
        c.headline = format!("{} e premi «Prova l'armamento»", c.headline);
    } else if row.key == SubKey::StallPressed {
        c.headline = format!("{} e premi «Blocca la lettura»", c.headline);
    } else if row.key == SubKey::PadLost {
        c.headline = format!("{} e perdi il joypad", c.headline);
    }
}
