//! Il consiglio dell'addestramento detto con il joypad dell'utente: dal consiglio puro
//! (`gc_core::training::hint`, in mosse del drone e gesti) alla figura piccola e alle
//! parole, nella mappa vera delle levette (`AxisMap`) e dei gesti (`ButtonMap`) del joypad
//! scelto. Mai un Mode 2 fisso: la levetta e il verso di ogni freccia vengono da
//! `stick_of`, gli stessi della prova al banco, e i pulsanti accesi sono quelli del gesto
//! assegnato.
//!
//! **Che cosa si accende e che cosa si dice**
//! - un gesto (arma, disarma, atterra, cambio di modo): i pulsanti del suo gesto con le
//!   parole «premi», «premi due volte», «tieni … per 1,5 s» (il tempo di tenuta è quello
//!   vero dell'azione, `gestures::hold_time`, lo stesso della pagina dei pulsanti; una
//!   combinazione scatta solo tenuta); se il gesto non è assegnato nessun pulsante, e
//!   «… non assegnato: usa il pulsante sullo schermo»; con la scheda già in Land, a prova
//!   chiusa, «Atterraggio in corso»; con l'attivazione per la prova al banco la riga del
//!   gesto finisce con «(attivato per la prova al banco)», e con un blocco dell'armamento
//!   che il supervisore riceve (`PilotStatus::arm_blockers`) «Arma» non accende niente e
//!   dice il blocco;
//! - le mosse: per ogni levetta fisica la mossa più urgente (una direzione alla volta, la
//!   componente dominante: errore diviso tolleranza), con la freccia nel verso della
//!   mappa; le parole dicono solo le mosse disegnate, con i metri o i gradi che mancano;
//! - niente da fare: le due levette a riposo, e «Fermo qui» (una sosta che il giudice
//!   conterebbe), «Meta raggiunta» (un passaggio per un punto) o «Nessuna meta per questo
//!   passo»; per una porta o un paletto mai «raggiunta»: «Attraversa la porta» / «Passa
//!   il paletto», perché il passo finisce solo con l'attraversamento;
//! - un dato che manca: nessuna freccia per quell'asse e le parole lo dicono («posizione
//!   non nota», «prua non nota»); restano le mosse che si possono dare (senza la prua, la
//!   quota; senza la posizione, nessuna: il drone potrebbe essere a terra);
//! - la mappa non c'è, o il joypad non agisce (non attivato, prova a secco, comando da
//!   riprendere): le mosse a parole, nessuna levetta e nessun pulsante acceso, e il motivo
//!   detto con dove si sistema. Se il joypad agisce lo dice il runtime, non la pagina
//!   (`PadUse`): con l'attivazione per la prova al banco come con quella per il volo le
//!   levette arrivano alla scheda e i gesti agiscono (`Supervisor::apply_actions`), quindi
//!   il consiglio indica levette e pulsanti in tutte e due.
//!
//! **Dove si leggono i fatti del joypad.** `PadCache` copia la configurazione del joypad
//! dal `PilotHandle` (solo `PilotHandle::config()` e lo stato già pubblicato: niente nel
//! pilota). Costo vero: `config()` prende il lucchetto dell'archivio (condiviso con il
//! thread del pilota) e clona la configurazione, che l'archivio tiene in memoria dopo la
//! prima lettura (il disco solo a freddo). Il pilota non offre una generazione della
//! configurazione, quindi oltre al cambio di chiave (joypad scelto, aspetto, attivazione,
//! validità della prova) si rilegge al più ogni `REFRESH`, perché una mappa salvata dalla
//! pagina del joypad si veda senza riaprire la pagina.
//!
//! Il consiglio non comanda niente: non ha accesso al veicolo né al pilota, solo a quello
//! che la pagina ha copiato (`PadFacts`).

use std::sync::Arc;
use std::time::{Duration, Instant};

use gc_core::modes::copter_mode_name;
use gc_core::pilot::bench::Dir;
use gc_core::pilot::gestures::hold_time;
use gc_core::pilot::runtime::{PilotHandle, PilotStatus};
use gc_core::pilot::shaping::AxisMap;
use gc_core::pilot::{Action, Activation, ButtonMap, FlightMode, Gesture, PadButton, PadStyle};
use gc_core::training::hint::{CrossKind, Gaps, Hint, Move, Need, Settle, Unknown, Wish};

use super::super::joypad::bench::cue::{gesture_of, gesture_pads, stick_of, Verb};
use super::super::joypad::bench::figure::{Mini, Well};
use super::super::joypad::buttons::secs_text;
use super::super::joypad::drawing::label_in;
use super::super::joypad::sticks::Side;
use crate::fmt::num;

/// Quello che il consiglio sa del joypad dell'utente, copiato dalla pagina a ogni quadro
/// dal pilota (`Volo::pad`): senza una configurazione le mappe sono `None`.
#[derive(Debug, Clone, Default, PartialEq)]
pub(crate) struct PadFacts {
    /// La mappa delle levette del joypad scelto.
    pub(crate) axis_map: Option<AxisMap>,
    /// La mappa dei gesti dei pulsanti del joypad scelto.
    pub(crate) buttons: Option<ButtonMap>,
    /// L'aspetto del joypad collegato, per i nomi dei pulsanti; `None` se non si sa.
    pub(crate) style: Option<PadStyle>,
    /// Se levette e gesti del joypad agiscono adesso, e se no perché.
    pub(crate) usage: PadUse,
    /// Il primo blocco dell'armamento che il supervisore riceve (`PilotStatus::arm_blockers`:
    /// controlli prima del volo, blocchi comuni, override scartati): con lui il gesto
    /// «Arma / disarma» non arma.
    pub(crate) arm_blocker: Option<String>,
}

/// Che cosa fa il joypad adesso, letto dallo stato del supervisore del pilota: le stesse
/// regole di `Supervisor::apply_actions` (niente con il joypad spento o in prova a secco;
/// dopo una perdita, o attivato con la scheda armata, solo «Arma / disarma» e la ripresa
/// finché il pilota non riprende il comando, con le levette ferme al centro).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub(crate) enum PadUse {
    /// Non attivato: niente arriva alla scheda.
    #[default]
    Off,
    /// Attivato per la prova al banco: levette e gesti agiscono.
    Bench,
    /// Attivato per il volo: levette e gesti agiscono.
    Flight,
    /// Prova a secco: i gesti si riconoscono e non agiscono.
    DryRun,
    /// Comando da riprendere (perso, ripiego, attesa della ripresa): levette al centro,
    /// agiscono solo «Arma / disarma» e la ripresa.
    ResumeFirst,
}

impl PadUse {
    /// Dallo stato del pilota.
    pub(crate) fn of(status: &PilotStatus) -> PadUse {
        use gc_core::pilot::safety::SafetyState;
        match status.activation {
            None => PadUse::Off,
            Some(_) if status.dry_run => PadUse::DryRun,
            Some(_)
                if matches!(
                    status.state,
                    SafetyState::Lost { .. }
                        | SafetyState::Fallback { .. }
                        | SafetyState::AwaitResume { .. }
                ) =>
            {
                PadUse::ResumeFirst
            }
            Some(Activation::Bench) => PadUse::Bench,
            Some(Activation::Flight) => PadUse::Flight,
        }
    }

    /// Le levette arrivano alla scheda.
    fn sticks(self) -> bool {
        matches!(self, PadUse::Bench | PadUse::Flight)
    }
}

/// Dove si attiva il joypad per il volo, nelle parole del consiglio.
pub(crate) const WHERE_TO_ACTIVATE: &str = "Joypad e modi → Volo";

/// Ogni quanto si rilegge la configurazione del joypad dall'archivio, se la chiave non è
/// cambiata: una mappa modificata nella pagina del joypad si vede qui entro questo tempo.
const REFRESH: Duration = Duration::from_secs(1);

/// Che cosa cambia i fatti del joypad: il joypad scelto, se la prova al banco vale, se la
/// configurazione non si carica, l'aspetto, che cosa fa il joypad adesso e il primo blocco
/// dell'armamento.
type Key = (
    Option<String>,
    Option<bool>,
    bool,
    Option<PadStyle>,
    PadUse,
    Option<String>,
);

/// I fatti del joypad letti dal pilota, tenuti fra un quadro e l'altro: la configurazione
/// sta su disco e non si rilegge a ogni quadro, ma solo se la chiave cambia o è passato
/// `REFRESH`.
#[derive(Debug, Default)]
pub(crate) struct PadCache {
    read: Option<(Key, Instant, Arc<PadFacts>)>,
}

impl PadCache {
    /// I fatti del joypad a `now`, dallo stato `status` del pilota di questo giro.
    pub(crate) fn facts(
        &mut self,
        pilot: &PilotHandle,
        status: &PilotStatus,
        now: Instant,
    ) -> Arc<PadFacts> {
        let style = status
            .snapshot
            .as_ref()
            .and_then(|s| s.pad.as_ref())
            .map(|p| p.style);
        let usage = PadUse::of(status);
        let arm_blocker = status.arm_blockers.first().cloned();
        let key: Key = (
            pilot.slot().selected(),
            status.bench_valid,
            status.config_error.is_some(),
            style,
            usage,
            arm_blocker.clone(),
        );
        if let Some((k, at, facts)) = &self.read {
            if !stale(Some((k, *at)), &key, now) {
                return Arc::clone(facts);
            }
        }
        let config = pilot.config();
        let facts = Arc::new(PadFacts {
            axis_map: config.as_ref().map(|c| c.shaping.map),
            buttons: config.map(|c| c.buttons),
            style,
            usage,
            arm_blocker,
        });
        self.read = Some((key, now, Arc::clone(&facts)));
        facts
    }
}

/// Vero se i fatti letti con la chiave e all'ora di `prev` vanno riletti con `key` a `now`:
/// non c'è niente di letto, la chiave è cambiata o è passato `REFRESH` (un'ora indietro
/// non fa rileggere).
fn stale(prev: Option<(&Key, Instant)>, key: &Key, now: Instant) -> bool {
    match prev {
        None => true,
        Some((k, at)) => k != key || now.saturating_duration_since(at) >= REFRESH,
    }
}

/// Il consiglio pronto da mostrare: la figura e le righe di parole, la più importante
/// per prima.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Advice {
    pub(crate) figure: Mini,
    pub(crate) lines: Vec<String>,
}

impl Advice {
    /// La figura senza niente acceso, con le parole `lines`.
    fn words(lines: Vec<String>) -> Advice {
        Advice {
            figure: Mini {
                left: Well::Dim,
                right: Well::Dim,
                buttons: Vec::new(),
                verb: Verb::Press,
                pressed: 0,
            },
            lines,
        }
    }
}

/// Il consiglio `hint` nel joypad `pad`.
pub(crate) fn advice(hint: &Hint, pad: &PadFacts) -> Advice {
    match hint {
        Hint::Unknown(Unknown::Armed) => {
            Advice::words(vec!["Armamento non noto: nessun consiglio".into()])
        }
        Hint::Unknown(Unknown::Mode) => {
            Advice::words(vec!["Modo di volo non noto: nessun consiglio".into()])
        }
        Hint::Unknown(Unknown::Position) => Advice::words(vec![
            "Posizione non nota: non so se atterrare o disarmare".into(),
        ]),
        Hint::Finished => Advice {
            figure: Mini {
                left: Well::Rest,
                right: Well::Rest,
                buttons: Vec::new(),
                verb: Verb::Press,
                pressed: 0,
            },
            lines: vec!["Prova finita, drone disarmato: niente da fare".into()],
        },
        Hint::Wish(w) => wish(*w, pad),
        Hint::Landing => {
            Advice::words(vec!["Atterraggio in corso: lascia fare alla scheda".into()])
        }
        Hint::Fly {
            moves,
            gaps,
            settle,
            grounded,
            cross,
        } => fly(moves, (*gaps, *settle, *grounded, *cross), pad),
    }
}

/// Il verbo e il nome del gesto di un desiderio, e l'azione che lo porta nella mappa.
fn wish_names(w: Wish) -> (String, String, Option<Action>) {
    match w {
        Wish::Arm => ("Arma".into(), "Armamento".into(), Some(Action::ArmDisarm)),
        Wish::Disarm => ("Disarma".into(), "Disarmo".into(), Some(Action::ArmDisarm)),
        Wish::Land => (
            "Atterra".into(),
            "Atterraggio".into(),
            Some(Action::Mode(FlightMode::Land)),
        ),
        Wish::Mode(n) => {
            let name = copter_mode_name(n).map_or_else(|| format!("{n}"), str::to_string);
            (
                format!("Passa a {name}"),
                format!("Cambio di modo {name}"),
                // Un modo che la mappa dei gesti non può avere (Stabilize) non è assegnato.
                FlightMode::from_number(n).map(Action::Mode),
            )
        }
    }
}

/// Un gesto dei pulsanti: i pulsanti accesi e le parole.
fn wish(w: Wish, pad: &PadFacts) -> Advice {
    let (verb, noun, action) = wish_names(w);
    let screen = "usa il pulsante sullo schermo";
    // «Arma / disarma» agisce anche con il comando da riprendere; gli altri gesti no.
    let resume_ok = action == Some(Action::ArmDisarm);
    let reason = match (&pad.buttons, pad.usage) {
        (None, _) => Some(format!("mappa del joypad non disponibile, {screen}")),
        (Some(_), PadUse::Off) => Some(format!(
            "joypad non attivato ({WHERE_TO_ACTIVATE}), {screen}"
        )),
        (Some(_), PadUse::DryRun) => Some("prova a secco in corso, il gesto non agisce".into()),
        (Some(_), PadUse::ResumeFirst) if !resume_ok => {
            Some("prima riprendi il comando dal joypad".into())
        }
        // Il gesto arriverebbe al supervisore, ma con un blocco dell'armamento non arma.
        (Some(_), _) if w == Wish::Arm => pad
            .arm_blocker
            .as_ref()
            .map(|b| format!("non si arma, {b}")),
        (Some(_), _) => None,
    };
    if let Some(why) = reason {
        return Advice::words(vec![format!("{verb}: {why}")]);
    }
    let Some((action, g)) =
        action.and_then(|a| gesture_of(pad.buttons.as_ref(), &a).map(|g| (a, g)))
    else {
        return Advice::words(vec![format!("{noun} non assegnato: {screen}")]);
    };
    let label = |b: PadButton| label_in(b, pad.style);
    // Tenute e combinazioni scattano solo dopo il tempo di tenuta dell'azione.
    let time = hold_time(&action);
    let hold = |what: String| {
        if time.is_zero() {
            format!("tieni {what}")
        } else {
            format!("tieni {what} per {}", secs_text(time))
        }
    };
    let how = match g {
        Gesture::Press(b) => format!("premi {}", label(b)),
        Gesture::DoublePress(b) => format!("premi due volte {}", label(b)),
        Gesture::Hold(b) => hold(label(b)),
        Gesture::Combo(a, b) => hold(crate::fmt::together(&label(a), &label(b))),
    };
    let held = matches!(g, Gesture::Hold(_) | Gesture::Combo(..));
    Advice {
        figure: Mini {
            left: Well::Dim,
            right: Well::Dim,
            buttons: gesture_pads(g),
            verb: if held { Verb::HoldButtons } else { Verb::Press },
            pressed: 0,
        },
        lines: vec![format!("{verb}: {how}{}", bench_note(pad.usage))],
    }
}

/// Con l'attivazione per la prova al banco il gesto agisce, ma i pulsanti dello schermo
/// vogliono quella per il volo: la riga del gesto lo dice, perché l'utente non si creda
/// attivato per il volo.
fn bench_note(usage: PadUse) -> &'static str {
    if usage == PadUse::Bench {
        " (attivato per la prova al banco)"
    } else {
        ""
    }
}

/// La direzione della levetta per una mossa.
fn dir_of(m: Move) -> Dir {
    match m {
        Move::Forward => Dir::PitchFwd,
        Move::Back => Dir::PitchBack,
        Move::Right => Dir::RollRight,
        Move::Left => Dir::RollLeft,
        Move::Up => Dir::Up,
        Move::Down => Dir::Down,
        Move::TurnRight => Dir::YawRight,
        Move::TurnLeft => Dir::YawLeft,
    }
}

/// La mossa in parole, con quanto manca.
fn move_words(n: &Need) -> String {
    let metres = || format!("{} m", num(Some(f64::from(n.amount)), 1));
    let degrees = || format!("{}°", num(Some(f64::from(n.amount)), 0));
    match n.mv {
        Move::Forward => format!("Avanti {}", metres()),
        Move::Back => format!("Indietro {}", metres()),
        Move::Right => format!("A destra {}", metres()),
        Move::Left => format!("A sinistra {}", metres()),
        Move::Up => format!("Sali {}", metres()),
        Move::Down => format!("Scendi {}", metres()),
        Move::TurnRight => format!("Ruota a destra {}", degrees()),
        Move::TurnLeft => format!("Ruota a sinistra {}", degrees()),
    }
}

/// Che cosa si fa con una porta o un paletto.
fn cross_words(kind: CrossKind) -> &'static str {
    match kind {
        CrossKind::Gate => "Attraversa la porta",
        CrossKind::Pole => "Passa il paletto",
    }
}

/// Le mosse sulle levette: una per levetta fisica, la più urgente.
fn fly(
    moves: &[Need],
    (gaps, settle, grounded, cross): (Gaps, Settle, bool, Option<CrossKind>),
    pad: &PadFacts,
) -> Advice {
    let map = pad.axis_map.as_ref().filter(|_| pad.usage.sticks());
    let mut left = Well::Dim;
    let mut right = Well::Dim;
    let mut shown: Vec<&Need> = Vec::new();
    for need in moves {
        let Some(map) = map else {
            // Senza la mappa o il joypad attivato le mosse restano a parole.
            shown.push(need);
            continue;
        };
        match stick_of(dir_of(need.mv), map) {
            // Un grilletto: la mossa si dice, ma non c'è una levetta da disegnare.
            None => shown.push(need),
            Some((side, v)) => {
                let slot = match side {
                    Side::Left => &mut left,
                    Side::Right => &mut right,
                };
                // `moves` è già dalla più urgente: la prima di una levetta vince.
                if *slot == Well::Dim {
                    *slot = Well::Push(v);
                    shown.push(need);
                }
            }
        }
    }
    let mut lines = Vec::new();
    if !shown.is_empty() {
        let list = shown
            .iter()
            .map(|n| move_words(n))
            .collect::<Vec<_>>()
            .join(" · ");
        lines.push(match (grounded, cross) {
            (true, _) => format!("Decolla: {list}"),
            (false, Some(kind)) => format!("{}: {list}", cross_words(kind)),
            (false, None) => list,
        });
    } else if gaps == Gaps::default() {
        let rest = match settle {
            Settle::Hold => Some("Fermo qui: levette a riposo"),
            Settle::Reached => Some("Meta raggiunta: levette a riposo"),
            Settle::NoTarget => Some("Nessuna meta per questo passo: levette a riposo"),
            Settle::Cross => None,
        };
        match (rest, cross) {
            (Some(text), _) => {
                lines.push(text.into());
                if map.is_some() {
                    left = Well::Rest;
                    right = Well::Rest;
                }
            }
            // Mai «raggiunta»: il passo finisce solo attraversando.
            (None, Some(kind)) => lines.push(cross_words(kind).into()),
            (None, None) => {}
        }
    }
    if gaps.position {
        lines.push("Posizione non nota: niente freccia di quota e di posizione".into());
    }
    if gaps.heading {
        lines.push("Prua non nota: niente freccia avanti, di lato o di rotazione".into());
    }
    if map.is_none() {
        lines.push(match (pad.axis_map.is_some(), pad.usage) {
            (false, _) => "Mappa del joypad non disponibile: nessuna levetta indicata".into(),
            (true, PadUse::DryRun) => "Prova a secco in corso: nessuna levetta indicata".into(),
            (true, PadUse::ResumeFirst) => {
                "Prima riprendi il comando dal joypad: levette ferme al centro".into()
            }
            (true, _) => {
                format!("Joypad non attivato ({WHERE_TO_ACTIVATE}): nessuna levetta indicata")
            }
        });
    }
    Advice {
        figure: Mini {
            left,
            right,
            buttons: Vec::new(),
            verb: Verb::Press,
            pressed: 0,
        },
        lines,
    }
}

#[cfg(test)]
mod tests {
    use eframe::egui::vec2;
    use gc_core::pilot::shaping::AxisSource;
    use gc_core::pilot::types::{Binding, PadAxis};

    use super::*;

    fn src(axis: PadAxis, invert: bool) -> AxisSource {
        AxisSource { axis, invert }
    }

    /// Una mappa che non è il Mode 2: beccheggio e rollio a sinistra, salita e imbardata
    /// a destra.
    fn mode_one() -> AxisMap {
        AxisMap {
            pitch: src(PadAxis::LeftY, true),
            roll: src(PadAxis::LeftX, false),
            climb: src(PadAxis::RightY, true),
            yaw: src(PadAxis::RightX, false),
        }
    }

    /// L'altra: beccheggio e rollio a destra, salita e imbardata a sinistra.
    fn mode_two() -> AxisMap {
        AxisMap {
            pitch: src(PadAxis::RightY, true),
            roll: src(PadAxis::RightX, false),
            climb: src(PadAxis::LeftY, true),
            yaw: src(PadAxis::LeftX, false),
        }
    }

    fn buttons() -> ButtonMap {
        ButtonMap {
            bindings: vec![
                Binding {
                    action: Action::ArmDisarm,
                    gesture: Gesture::Hold(PadButton::Start),
                },
                Binding {
                    action: Action::Mode(FlightMode::Land),
                    gesture: Gesture::Combo(PadButton::LeftShoulder, PadButton::South),
                },
                Binding {
                    action: Action::Mode(FlightMode::AltHold),
                    gesture: Gesture::DoublePress(PadButton::North),
                },
            ],
        }
    }

    fn pad(map: AxisMap) -> PadFacts {
        PadFacts {
            axis_map: Some(map),
            buttons: Some(buttons()),
            style: Some(PadStyle::Xbox),
            usage: PadUse::Flight,
            arm_blocker: None,
        }
    }

    fn need(mv: Move, amount: f32, urgency: f32) -> Need {
        Need {
            mv,
            amount,
            urgency,
        }
    }

    fn fly_hint(moves: Vec<Need>, gaps: Gaps, settle: Settle) -> Hint {
        Hint::Fly {
            moves,
            gaps,
            settle,
            grounded: false,
            cross: None,
        }
    }

    /// Un gesto accende i pulsanti del gesto assegnato nella mappa dell'utente, con le
    /// parole del gesto e il suo tempo di tenuta vero (1,5 s per armare e disarmare, 1 s
    /// per atterrare; nessun tempo per un modo) e il nome del pulsante del suo joypad.
    #[test]
    fn a_wish_lights_the_buttons_of_the_users_gesture() {
        let p = pad(mode_two());
        let a = advice(&Hint::Wish(Wish::Arm), &p);
        assert_eq!(a.figure.buttons, vec![PadButton::Start]);
        assert_eq!(a.figure.verb, Verb::HoldButtons);
        assert_eq!(a.lines.len(), 1);
        assert!(
            a.lines[0].starts_with("Arma: tieni ") && a.lines[0].ends_with(" per 1,5 s"),
            "{:?}",
            a.lines
        );
        let a = advice(&Hint::Wish(Wish::Disarm), &p);
        assert!(
            a.lines[0].starts_with("Disarma: tieni ") && a.lines[0].ends_with(" per 1,5 s"),
            "{:?}",
            a.lines
        );
        // Una combinazione scatta solo tenuta: pulsanti e tempo.
        let a = advice(&Hint::Wish(Wish::Land), &p);
        assert_eq!(
            a.figure.buttons,
            vec![PadButton::LeftShoulder, PadButton::South]
        );
        assert_eq!(a.figure.verb, Verb::HoldButtons);
        assert!(
            a.lines[0].starts_with("Atterra: tieni LB e ")
                && a.lines[0].ends_with(" insieme per 1 s"),
            "{:?}",
            a.lines
        );
        let a = advice(&Hint::Wish(Wish::Mode(2)), &p);
        assert_eq!(a.figure.buttons, vec![PadButton::North]);
        assert_eq!(a.figure.verb, Verb::Press);
        assert!(
            a.lines[0].starts_with("Passa a AltHold: premi due volte "),
            "{:?}",
            a.lines
        );
        // I pulsanti non si accendono insieme a una levetta.
        assert_eq!((a.figure.left, a.figure.right), (Well::Dim, Well::Dim));
        // La combinazione di fabbrica per armare: «LB + RB per 1,5 s».
        let mut combo = pad(mode_two());
        combo.buttons = Some(ButtonMap {
            bindings: vec![Binding {
                action: Action::ArmDisarm,
                gesture: Gesture::Combo(PadButton::LeftShoulder, PadButton::RightShoulder),
            }],
        });
        let a = advice(&Hint::Wish(Wish::Arm), &combo);
        assert_eq!(a.lines, vec!["Arma: tieni LB e RB insieme per 1,5 s"]);
    }

    /// Un gesto non assegnato (o un modo che il joypad non ha, come Stabilize) non accende
    /// niente e manda al pulsante sullo schermo; lo stesso senza mappa e senza attivazione.
    #[test]
    fn an_unassigned_gesture_lights_nothing_and_says_so() {
        let mut p = pad(mode_two());
        p.buttons = Some(ButtonMap { bindings: vec![] });
        let a = advice(&Hint::Wish(Wish::Arm), &p);
        assert!(a.figure.buttons.is_empty());
        assert_eq!(
            a.lines,
            vec!["Armamento non assegnato: usa il pulsante sullo schermo"]
        );
        let a = advice(&Hint::Wish(Wish::Land), &p);
        assert_eq!(
            a.lines,
            vec!["Atterraggio non assegnato: usa il pulsante sullo schermo"]
        );
        let a = advice(&Hint::Wish(Wish::Mode(5)), &p);
        assert_eq!(
            a.lines,
            vec!["Cambio di modo Loiter non assegnato: usa il pulsante sullo schermo"]
        );
        // Stabilize non è fra i modi che un gesto può chiamare.
        let a = advice(&Hint::Wish(Wish::Mode(0)), &pad(mode_two()));
        assert!(a.figure.buttons.is_empty());
        assert_eq!(
            a.lines,
            vec!["Cambio di modo Stabilize non assegnato: usa il pulsante sullo schermo"]
        );
        // Senza la mappa, o con il joypad non attivato, le parole dicono perché.
        let none = PadFacts::default();
        let a = advice(&Hint::Wish(Wish::Arm), &none);
        assert!(a.figure.buttons.is_empty());
        assert_eq!(
            a.lines,
            vec!["Arma: mappa del joypad non disponibile, usa il pulsante sullo schermo"]
        );
        let idle = PadFacts {
            usage: PadUse::Off,
            ..pad(mode_two())
        };
        let a = advice(&Hint::Wish(Wish::Arm), &idle);
        assert!(a.figure.buttons.is_empty());
        assert_eq!(
            a.lines,
            vec!["Arma: joypad non attivato (Joypad e modi → Volo), usa il pulsante sullo schermo"]
        );
    }

    /// La freccia va sulla levetta della mappa dell'utente, non su una fissa: la stessa
    /// mossa cambia levetta con la mappa e il verso segue l'inversione.
    #[test]
    fn the_arrow_follows_the_users_axis_map() {
        let hint = fly_hint(
            vec![need(Move::Forward, 3.0, 3.0)],
            Gaps::default(),
            Settle::Hold,
        );
        let a = advice(&hint, &pad(mode_one()));
        assert_eq!(
            a.figure.left,
            Well::Push(vec2(0.0, -1.0)),
            "avanti sulla levetta sinistra"
        );
        assert_eq!(a.figure.right, Well::Dim);
        let a = advice(&hint, &pad(mode_two()));
        assert_eq!(a.figure.right, Well::Push(vec2(0.0, -1.0)));
        assert_eq!(a.figure.left, Well::Dim);
        // Il verso opposto, e un asse non invertito.
        let back = fly_hint(
            vec![need(Move::Back, 3.0, 3.0)],
            Gaps::default(),
            Settle::Hold,
        );
        assert_eq!(
            advice(&back, &pad(mode_two())).figure.right,
            Well::Push(vec2(0.0, 1.0))
        );
        let mut straight = mode_two();
        straight.pitch = src(PadAxis::RightY, false);
        assert_eq!(
            advice(&hint, &pad(straight)).figure.right,
            Well::Push(vec2(0.0, 1.0))
        );
        // Sali e ruota a destra: salita e imbardata, con i loro assi.
        let turn = fly_hint(
            vec![need(Move::Up, 1.0, 2.0), need(Move::TurnRight, 40.0, 1.0)],
            Gaps::default(),
            Settle::Hold,
        );
        let a = advice(&turn, &pad(mode_two()));
        assert_eq!(
            a.figure.left,
            Well::Push(vec2(0.0, -1.0)),
            "la più urgente: sali"
        );
        assert_eq!(
            a.lines,
            vec!["Sali 1,0 m"],
            "una direzione alla volta per levetta"
        );
        let a = advice(&turn, &pad(mode_one()));
        assert_eq!(a.figure.right, Well::Push(vec2(0.0, -1.0)));
    }

    /// Due mosse sulla stessa levetta: vince la più urgente, e le parole dicono solo
    /// quella disegnata; due levette diverse, tutte e due.
    #[test]
    fn one_direction_per_stick_the_most_urgent() {
        // Mode 2: salita e imbardata sulla stessa levetta (la sinistra).
        let moves = vec![
            need(Move::TurnRight, 90.0, 4.5),
            need(Move::Forward, 2.0, 2.0),
            need(Move::Up, 1.0, 2.0),
        ];
        let a = advice(
            &fly_hint(moves, Gaps::default(), Settle::Hold),
            &pad(mode_two()),
        );
        assert_eq!(a.figure.left, Well::Push(vec2(1.0, 0.0)), "ruota a destra");
        assert_eq!(a.figure.right, Well::Push(vec2(0.0, -1.0)), "avanti");
        assert_eq!(a.lines, vec!["Ruota a destra 90° · Avanti 2,0 m"]);
    }

    /// A riposo: «Fermo qui» con le due levette al centro, solo se i dati ci sono tutti.
    #[test]
    fn nothing_to_do_is_said_with_the_sticks_at_rest() {
        let a = advice(
            &fly_hint(vec![], Gaps::default(), Settle::Hold),
            &pad(mode_two()),
        );
        assert_eq!(a.lines, vec!["Fermo qui: levette a riposo"]);
        assert_eq!((a.figure.left, a.figure.right), (Well::Rest, Well::Rest));
        let a = advice(
            &fly_hint(vec![], Gaps::default(), Settle::Reached),
            &pad(mode_two()),
        );
        assert_eq!(a.lines, vec!["Meta raggiunta: levette a riposo"]);
        let a = advice(
            &fly_hint(vec![], Gaps::default(), Settle::NoTarget),
            &pad(mode_two()),
        );
        assert_eq!(
            a.lines,
            vec!["Nessuna meta per questo passo: levette a riposo"]
        );
        // Senza la mappa la frase c'è ma le levette non si accendono.
        let a = advice(
            &fly_hint(vec![], Gaps::default(), Settle::Hold),
            &PadFacts::default(),
        );
        assert_eq!((a.figure.left, a.figure.right), (Well::Dim, Well::Dim));
        assert!(a.lines[0].starts_with("Fermo qui"));
    }

    /// Un dato che manca si dice, non si dice «fermo qui», e non c'è nessuna freccia per
    /// quell'asse.
    #[test]
    fn a_missing_datum_is_said_in_words() {
        let gaps = Gaps {
            position: true,
            heading: false,
        };
        let a = advice(&fly_hint(vec![], gaps, Settle::Hold), &pad(mode_two()));
        assert_eq!(
            a.lines,
            vec!["Posizione non nota: niente freccia di quota e di posizione"]
        );
        assert_eq!((a.figure.left, a.figure.right), (Well::Dim, Well::Dim));
        let both = Gaps {
            position: false,
            heading: true,
        };
        let a = advice(
            &fly_hint(vec![need(Move::Up, 1.0, 2.0)], both, Settle::Hold),
            &pad(mode_two()),
        );
        assert_eq!(a.lines.len(), 2);
        assert_eq!(a.lines[0], "Sali 1,0 m");
        assert!(a.lines[1].starts_with("Prua non nota"), "{:?}", a.lines);
    }

    /// Senza la mappa delle levette o senza joypad attivato le mosse restano a parole,
    /// nessuna levetta si accende e il motivo si dice.
    #[test]
    fn without_the_map_the_moves_stay_in_words() {
        let hint = fly_hint(
            vec![need(Move::Forward, 3.0, 3.0)],
            Gaps::default(),
            Settle::Hold,
        );
        let a = advice(&hint, &PadFacts::default());
        assert_eq!((a.figure.left, a.figure.right), (Well::Dim, Well::Dim));
        assert_eq!(a.lines[0], "Avanti 3,0 m");
        assert_eq!(
            a.lines[1],
            "Mappa del joypad non disponibile: nessuna levetta indicata"
        );
        let idle = PadFacts {
            usage: PadUse::Off,
            ..pad(mode_two())
        };
        let a = advice(&hint, &idle);
        assert_eq!((a.figure.left, a.figure.right), (Well::Dim, Well::Dim));
        assert_eq!(
            a.lines[1],
            "Joypad non attivato (Joypad e modi → Volo): nessuna levetta indicata"
        );
    }

    /// Una mossa su un grilletto si dice ma non si disegna; a terra la frase comincia
    /// con «Decolla».
    #[test]
    fn a_trigger_move_is_words_only_and_the_takeoff_is_named() {
        let mut map = mode_two();
        map.climb = src(PadAxis::RightTrigger, false);
        let hint = Hint::Fly {
            moves: vec![need(Move::Up, 1.9, 3.8)],
            gaps: Gaps::default(),
            settle: Settle::Hold,
            grounded: true,
            cross: None,
        };
        let a = advice(&hint, &pad(map));
        assert_eq!((a.figure.left, a.figure.right), (Well::Dim, Well::Dim));
        assert_eq!(a.lines, vec!["Decolla: Sali 1,9 m"]);
    }

    /// I casi senza joypad: dato ignoto, prova finita.
    #[test]
    fn the_unknowns_and_the_end_have_their_words() {
        let p = pad(mode_two());
        for (hint, text) in [
            (
                Hint::Unknown(Unknown::Armed),
                "Armamento non noto: nessun consiglio",
            ),
            (
                Hint::Unknown(Unknown::Mode),
                "Modo di volo non noto: nessun consiglio",
            ),
            (
                Hint::Unknown(Unknown::Position),
                "Posizione non nota: non so se atterrare o disarmare",
            ),
            (
                Hint::Finished,
                "Prova finita, drone disarmato: niente da fare",
            ),
        ] {
            let a = advice(&hint, &p);
            assert_eq!(a.lines, vec![text]);
            assert!(a.figure.buttons.is_empty());
            assert!(
                !matches!(a.figure.left, Well::Push(_)) && !matches!(a.figure.right, Well::Push(_))
            );
        }
    }

    /// Ogni mossa va sulla levetta e nel verso della mappa dell'utente: le otto, con tre
    /// mappe (due scambiate e una con un asse non invertito).
    #[test]
    fn every_move_lands_on_its_axis_of_the_users_map() {
        let mut straight = mode_two();
        straight.climb = src(PadAxis::LeftY, false);
        straight.yaw = src(PadAxis::LeftX, true);
        // (mossa, levetta di mode_one, verso di mode_one, levetta di mode_two, verso di
        // mode_two, verso con la mappa non invertita su salita e imbardata)
        let up = vec2(0.0, -1.0);
        let down = vec2(0.0, 1.0);
        let left = vec2(-1.0, 0.0);
        let right = vec2(1.0, 0.0);
        let cases = [
            (Move::Forward, (Side::Left, up), (Side::Right, up), None),
            (Move::Back, (Side::Left, down), (Side::Right, down), None),
            (Move::Right, (Side::Left, right), (Side::Right, right), None),
            (Move::Left, (Side::Left, left), (Side::Right, left), None),
            (Move::Up, (Side::Right, up), (Side::Left, up), Some(down)),
            (
                Move::Down,
                (Side::Right, down),
                (Side::Left, down),
                Some(up),
            ),
            (
                Move::TurnRight,
                (Side::Right, right),
                (Side::Left, right),
                Some(left),
            ),
            (
                Move::TurnLeft,
                (Side::Right, left),
                (Side::Left, left),
                Some(right),
            ),
        ];
        let at_side = |a: &Advice, side: Side| match side {
            Side::Left => a.figure.left,
            Side::Right => a.figure.right,
        };
        for (mv, one, two, flipped) in cases {
            let hint = fly_hint(vec![need(mv, 2.0, 2.0)], Gaps::default(), Settle::Hold);
            for (map, (side, v)) in [(mode_one(), one), (mode_two(), two)] {
                let a = advice(&hint, &pad(map));
                assert_eq!(at_side(&a, side), Well::Push(v), "{mv:?}");
            }
            if let Some(v) = flipped {
                let a = advice(&hint, &pad(straight));
                assert_eq!(at_side(&a, two.0), Well::Push(v), "{mv:?} non invertita");
            }
        }
    }

    /// Una porta o un paletto non sono mai «raggiunti»: con le mosse la frase comincia
    /// con «Attraversa la porta» / «Passa il paletto», senza mosse resta quella sola.
    #[test]
    fn a_crossing_is_never_called_reached() {
        let with = |cross, moves| Hint::Fly {
            moves,
            gaps: Gaps::default(),
            settle: Settle::Cross,
            grounded: false,
            cross: Some(cross),
        };
        let a = advice(
            &with(CrossKind::Gate, vec![need(Move::Forward, 3.0, 6.0)]),
            &pad(mode_two()),
        );
        assert_eq!(a.lines, vec!["Attraversa la porta: Avanti 3,0 m"]);
        let a = advice(&with(CrossKind::Pole, vec![]), &pad(mode_two()));
        assert_eq!(a.lines, vec!["Passa il paletto"]);
        assert!(!a.lines[0].contains("raggiunta"));
    }

    /// A prova chiusa con la scheda già in Land: l'atterraggio è in corso, nessun gesto.
    #[test]
    fn landing_in_progress_asks_for_nothing() {
        let a = advice(&Hint::Landing, &pad(mode_two()));
        assert_eq!(
            a.lines,
            vec!["Atterraggio in corso: lascia fare alla scheda"]
        );
        assert!(a.figure.buttons.is_empty());
    }

    /// Quando si rilegge il joypad: mai letto, chiave cambiata, passato `REFRESH`; non
    /// prima, e un'ora indietro non fa rileggere.
    #[test]
    fn the_pad_is_read_again_only_when_due() {
        let key: Key = (
            Some("g".into()),
            Some(true),
            false,
            None,
            PadUse::Flight,
            None,
        );
        let other: Key = (
            Some("g".into()),
            Some(true),
            false,
            None,
            PadUse::Bench,
            None,
        );
        let t0 = Instant::now();
        assert!(stale(None, &key, t0));
        assert!(!stale(Some((&key, t0)), &key, t0));
        assert!(!stale(Some((&key, t0)), &key, t0 + REFRESH / 2));
        assert!(stale(Some((&key, t0)), &key, t0 + REFRESH));
        assert!(stale(Some((&key, t0)), &other, t0));
        assert!(!stale(Some((&key, t0 + REFRESH)), &key, t0));
    }

    /// Lavoro D (08/12/2026): il consiglio segue quello che il runtime fa davvero. Con
    /// l'attivazione per la prova al banco, come con quella per il volo, i gesti agiscono e
    /// le levette arrivano alla scheda: il consiglio dice il tasto vero e il figurino lo
    /// accende. Non attivato dice dove si attiva; in prova a secco e con il comando da
    /// riprendere dice perché il gesto non agisce («Arma / disarma» agisce anche lì).
    /// Visto fallire prima: con la prova al banco attivata diceva «joypad non attivato».
    #[test]
    fn the_advice_follows_what_the_runtime_does() {
        let hint = fly_hint(
            vec![need(Move::Forward, 3.0, 3.0)],
            Gaps::default(),
            Settle::Hold,
        );
        for usage in [PadUse::Bench, PadUse::Flight] {
            let p = PadFacts {
                usage,
                ..pad(mode_two())
            };
            let a = advice(&Hint::Wish(Wish::Mode(2)), &p);
            assert_eq!(a.figure.buttons, vec![PadButton::North], "{usage:?}");
            assert!(a.lines[0].starts_with("Passa a AltHold: premi due volte "));
            let a = advice(&Hint::Wish(Wish::Arm), &p);
            assert_eq!(a.figure.buttons, vec![PadButton::Start], "{usage:?}");
            // m-4 della revisione: al banco la riga del gesto lo dice; un blocco
            // dell'armamento spegne il tasto con il motivo. Viste fallire prima.
            let bench = " (attivato per la prova al banco)";
            assert_eq!(
                a.lines[0].ends_with(bench),
                usage == PadUse::Bench,
                "{usage:?}: {}",
                a.lines[0]
            );
            let blocked = PadFacts {
                arm_blocker: Some("Controlli prima del volo: Batteria del joypad".into()),
                ..p.clone()
            };
            let a = advice(&Hint::Wish(Wish::Arm), &blocked);
            assert!(a.figure.buttons.is_empty(), "{usage:?}");
            assert_eq!(
                a.lines,
                vec!["Arma: non si arma, Controlli prima del volo: Batteria del joypad"]
            );
            let a = advice(&Hint::Wish(Wish::Disarm), &blocked);
            assert_eq!(a.figure.buttons, vec![PadButton::Start], "il disarmo resta");
            let a = advice(&hint, &p);
            assert_eq!(a.figure.right, Well::Push(vec2(0.0, -1.0)), "{usage:?}");
            assert_eq!(a.lines, vec!["Avanti 3,0 m"], "{usage:?}");
        }
        for (usage, wish_line, fly_line) in [
            (
                PadUse::Off,
                "Passa a AltHold: joypad non attivato (Joypad e modi → Volo), usa il pulsante \
                 sullo schermo",
                "Joypad non attivato (Joypad e modi → Volo): nessuna levetta indicata",
            ),
            (
                PadUse::DryRun,
                "Passa a AltHold: prova a secco in corso, il gesto non agisce",
                "Prova a secco in corso: nessuna levetta indicata",
            ),
            (
                PadUse::ResumeFirst,
                "Passa a AltHold: prima riprendi il comando dal joypad",
                "Prima riprendi il comando dal joypad: levette ferme al centro",
            ),
        ] {
            let p = PadFacts {
                usage,
                ..pad(mode_two())
            };
            let a = advice(&Hint::Wish(Wish::Mode(2)), &p);
            assert!(a.figure.buttons.is_empty(), "{usage:?}");
            assert_eq!(a.lines, vec![wish_line], "{usage:?}");
            let a = advice(&hint, &p);
            assert_eq!((a.figure.left, a.figure.right), (Well::Dim, Well::Dim));
            assert_eq!(a.lines[1], fly_line, "{usage:?}");
        }
        // Con il comando da riprendere il disarmo agisce: il gesto si accende.
        let p = PadFacts {
            usage: PadUse::ResumeFirst,
            ..pad(mode_two())
        };
        let a = advice(&Hint::Wish(Wish::Disarm), &p);
        assert_eq!(a.figure.buttons, vec![PadButton::Start]);
    }
}
