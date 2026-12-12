//! La vista «Mappa» del figurino dell'addestramento, accanto al «Consiglio»: che cosa fa
//! ogni tasto del joypad dell'utente, letto dalla mappatura corrente (`ButtonMap`,
//! `AxisMap`), e quale tasto è premuto adesso. Solo i tasti di chi pilota: Y, X, A, B, la
//! croce e le due levette (con la loro pressione, L3 e R3). Un tasto senza funzione, o con
//! la mappa che non si conosce, è «—».
//!
//! Come il consiglio, la mappa non comanda niente: legge i fatti che la pagina ha copiato
//! dal pilota (`PadFacts`) e i pulsanti giù dell'ultima lettura del joypad.

use gc_core::pilot::shaping::{AxisMap, AxisSource};
use gc_core::pilot::types::PadAxis;
use gc_core::pilot::{ButtonMap, Gesture, PadButton, PadStyle};

use super::super::joypad::bench::cue::Verb;
use super::super::joypad::bench::figure::{Mini, Well};
use super::super::joypad::drawing::label_in;
use super::advice::{Advice, PadFacts, PadUse, WHERE_TO_ACTIVATE};
use crate::fmt::MISSING;

/// Che cosa mostra il riquadro del figurino.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Hash)]
pub(crate) enum Tab {
    /// Il consiglio dell'esercizio.
    #[default]
    Advice,
    /// La mappa dei tasti.
    Keys,
}

impl Tab {
    /// Il nome sulla linguetta.
    pub(crate) fn title(self) -> &'static str {
        match self {
            Tab::Advice => super::training::HINT_TITLE,
            Tab::Keys => KEYS_TITLE,
        }
    }
}

/// Il nome della linguetta della mappa.
pub(crate) const KEYS_TITLE: &str = "Mappa tasti";

/// I tasti della mappa, a coppie per riga: i quattro di destra e la croce.
const PAIRS: [(PadButton, PadButton); 4] = [
    (PadButton::North, PadButton::West),
    (PadButton::South, PadButton::East),
    (PadButton::DpadUp, PadButton::DpadDown),
    (PadButton::DpadLeft, PadButton::DpadRight),
];

/// La mappa dei tasti del joypad `pad`, con i pulsanti giù `live` (i bit di
/// `PadButton::bit`; `None` se il joypad non dà una lettura viva).
pub(crate) fn keys(pad: &PadFacts, live: Option<u32>) -> Advice {
    let style = pad.style;
    let buttons = pad.buttons.as_ref();
    let name = |b: PadButton| format!("{}: {}", label_in(b, style), function(buttons, b, style));
    let mut lines: Vec<String> = PAIRS
        .iter()
        .map(|(a, b)| format!("{} · {}", name(*a), name(*b)))
        .collect();
    for (axes, press, side) in [
        (
            [PadAxis::LeftX, PadAxis::LeftY],
            PadButton::LeftStick,
            "sinistra",
        ),
        (
            [PadAxis::RightX, PadAxis::RightY],
            PadButton::RightStick,
            "destra",
        ),
    ] {
        let moves = pad
            .axis_map
            .as_ref()
            .map_or_else(|| MISSING.to_string(), |m| stick_words(m, &axes));
        lines.push(format!("Levetta {side}: {moves} · {}", name(press)));
    }
    if let Some(why) = idle_reason(pad) {
        lines.push(why);
    }
    if live.is_none() {
        lines.push("Joypad senza segnale: i tasti premuti non si accendono".into());
    }
    let shown = PAIRS
        .iter()
        .flat_map(|(a, b)| [*a, *b])
        .chain([PadButton::LeftStick, PadButton::RightStick])
        .fold(0, |mask, b| mask | b.bit());
    Advice {
        figure: Mini {
            left: Well::Dim,
            right: Well::Dim,
            buttons: Vec::new(),
            verb: Verb::Press,
            pressed: live.unwrap_or(0) & shown,
        },
        lines,
    }
}

/// Le funzioni del tasto `b` nella mappa `m`, con il modo del gesto in piccolo
/// («tieni», «due volte», «con LB»); «—» se non ne ha o se la mappa non si conosce.
fn function(m: Option<&ButtonMap>, b: PadButton, style: Option<PadStyle>) -> String {
    let names: Vec<String> = m
        .map(|m| m.bindings.as_slice())
        .unwrap_or_default()
        .iter()
        .filter_map(|x| {
            let how = match x.gesture {
                Gesture::Press(p) if p == b => None,
                Gesture::DoublePress(p) if p == b => Some("due volte".to_string()),
                Gesture::Hold(p) if p == b => Some("tieni".to_string()),
                Gesture::Combo(p, q) if p == b || q == b => Some(format!(
                    "con {}",
                    label_in(if p == b { q } else { p }, style)
                )),
                _ => return None,
            };
            let name = x.action.name();
            Some(match how {
                None => name,
                Some(h) => format!("{name} ({h})"),
            })
        })
        .collect();
    if names.is_empty() {
        MISSING.to_string()
    } else {
        names.join("; ")
    }
}

/// I comandi che muove la levetta dei due assi `axes`, nell'ordine beccheggio, rollio,
/// salita, imbardata; «—» se non ne muove nessuno.
fn stick_words(m: &AxisMap, axes: &[PadAxis; 2]) -> String {
    let on = |s: AxisSource| axes.contains(&s.axis);
    let names: Vec<&str> = [
        (m.pitch, "beccheggio"),
        (m.roll, "rollio"),
        (m.climb, "salita"),
        (m.yaw, "imbardata"),
    ]
    .into_iter()
    .filter(|(s, _)| on(*s))
    .map(|(_, n)| n)
    .collect();
    if names.is_empty() {
        MISSING.to_string()
    } else {
        names.join(", ")
    }
}

/// Perché i gesti non agiscono adesso, se non agiscono: le stesse regole del consiglio
/// (`PadUse`).
fn idle_reason(pad: &PadFacts) -> Option<String> {
    match pad.usage {
        PadUse::Bench | PadUse::Flight => None,
        PadUse::Off => Some(format!(
            "I gesti non agiscono: joypad non attivato ({WHERE_TO_ACTIVATE})"
        )),
        PadUse::DryRun => Some("I gesti non agiscono: prova a secco in corso".into()),
        PadUse::ResumeFirst => {
            Some("Agiscono solo «Arma / disarma» e la ripresa: prima riprendi il comando".into())
        }
    }
}

#[cfg(test)]
mod tests {
    use gc_core::pilot::types::Binding;
    use gc_core::pilot::{Action, FlightMode};

    use super::*;

    fn src(axis: PadAxis, invert: bool) -> AxisSource {
        AxisSource { axis, invert }
    }

    /// Mode 2: salita e imbardata a sinistra, beccheggio e rollio a destra.
    fn mode_two() -> AxisMap {
        AxisMap {
            pitch: src(PadAxis::RightY, true),
            roll: src(PadAxis::RightX, false),
            climb: src(PadAxis::LeftY, true),
            yaw: src(PadAxis::LeftX, false),
        }
    }

    fn bind(action: Action, gesture: Gesture) -> Binding {
        Binding { action, gesture }
    }

    fn pad() -> PadFacts {
        PadFacts {
            axis_map: Some(mode_two()),
            buttons: Some(ButtonMap {
                bindings: vec![
                    bind(
                        Action::Mode(FlightMode::AltHold),
                        Gesture::Press(PadButton::North),
                    ),
                    bind(
                        Action::Mode(FlightMode::Loiter),
                        Gesture::DoublePress(PadButton::West),
                    ),
                    bind(Action::Resume, Gesture::Hold(PadButton::West)),
                    bind(
                        Action::Mode(FlightMode::Land),
                        Gesture::Combo(PadButton::LeftShoulder, PadButton::South),
                    ),
                    // Fuori dalla mappa: le spalle e Start non si mostrano.
                    bind(Action::ArmDisarm, Gesture::Hold(PadButton::Start)),
                ],
            }),
            style: Some(PadStyle::Xbox),
            usage: PadUse::Flight,
            arm_blocker: None,
        }
    }

    #[test]
    fn every_key_says_its_function_from_the_map_or_a_dash() {
        let a = keys(&pad(), Some(0));
        let y = format!("Y: {} · X: {}", Action::Mode(FlightMode::AltHold).name(), {
            let loiter = Action::Mode(FlightMode::Loiter).name();
            let resume = Action::Resume.name();
            format!("{loiter} (due volte); {resume} (tieni)")
        });
        assert_eq!(a.lines[0], y);
        let land = Action::Mode(FlightMode::Land).name();
        assert_eq!(a.lines[1], format!("A: {land} (con LB) · B: —"));
        assert_eq!(a.lines[2], "Croce su: — · Croce giù: —");
        assert_eq!(a.lines[3], "Croce sinistra: — · Croce destra: —");
        assert_eq!(a.lines[4], "Levetta sinistra: salita, imbardata · L3: —");
        assert_eq!(a.lines[5], "Levetta destra: beccheggio, rollio · R3: —");
        assert_eq!(a.lines.len(), 6, "{:?}", a.lines);
        assert!(!a.lines.iter().any(|l| l.contains("Start")));
    }

    #[test]
    fn without_the_map_every_key_is_a_dash() {
        let a = keys(
            &PadFacts {
                usage: PadUse::Flight,
                ..PadFacts::default()
            },
            Some(0),
        );
        assert_eq!(a.lines[0], "Y / △ / X: — · X / □ / Y: —");
        assert_eq!(a.lines[4], "Levetta sinistra: — · L3: —");
        assert_eq!(a.lines.len(), 6);
    }

    #[test]
    fn the_pressed_keys_light_up_and_only_those_of_the_map() {
        let down = PadButton::South.bit() | PadButton::RightStick.bit() | PadButton::Start.bit();
        let a = keys(&pad(), Some(down));
        assert_eq!(
            a.figure.pressed,
            PadButton::South.bit() | PadButton::RightStick.bit()
        );
        assert!(a.figure.buttons.is_empty());
        let dead = keys(&pad(), None);
        assert_eq!(dead.figure.pressed, 0);
        assert_eq!(
            dead.lines.last().map(String::as_str),
            Some("Joypad senza segnale: i tasti premuti non si accendono")
        );
    }

    #[test]
    fn a_line_says_when_the_gestures_do_not_act() {
        for (usage, says) in [
            (PadUse::Off, Some("joypad non attivato")),
            (PadUse::DryRun, Some("prova a secco")),
            (PadUse::ResumeFirst, Some("prima riprendi il comando")),
            (PadUse::Bench, None),
            (PadUse::Flight, None),
        ] {
            let a = keys(&PadFacts { usage, ..pad() }, Some(0));
            let last = a.lines.last().cloned().unwrap_or_default();
            match says {
                Some(s) => assert!(last.contains(s), "{usage:?}: {last}"),
                None => assert!(last.starts_with("Levetta destra"), "{usage:?}: {last}"),
            }
        }
    }

    #[test]
    fn the_advice_is_the_first_tab() {
        assert_eq!(Tab::default(), Tab::Advice);
        assert_eq!(Tab::Advice.title(), super::super::training::HINT_TITLE);
        assert_eq!(Tab::Keys.title(), KEYS_TITLE);
    }
}
