//! La prova al banco guidata: la figura segue la mappa vera, le righe vengono dal giudice, e
//! tutto si disegna intero nei due temi, alle due finestre e a più scale.

use eframe::egui::{self, vec2, Vec2};
use gc_core::pilot::bench::{
    BenchSetup, BenchStep, Dir, SubFact, SubKey, SubState, SubStep, STEPS,
};
use gc_core::pilot::gestures::default_map;
use gc_core::pilot::shaping::{AxisMap, AxisSource, ShapingConfig};
use gc_core::pilot::{Action, Gesture, PadAxis, PadButton};

use super::cue::{self, Cue, CueInput, Motion, Scene, Verb};
use super::{figure, subs};
use crate::pages::joypad::sticks::Side;
use crate::testkit;
use crate::theme::{self, Face, ThemeKind};

fn setup() -> BenchSetup {
    BenchSetup {
        board: None,
        disarm_delay: Some(std::time::Duration::from_secs(10)),
        disarm_halves: true,
        arming_rudder: Some(0),
        rest_noise: None,
        dead_zone: None,
        arm_gesture: "LB + RB".into(),
        kill_gesture: "Back + Start".into(),
    }
}

/// Le righe del passo con `key` nello stato dato, quelle prima fatte e quelle dopo da fare.
fn rows_at(step: BenchStep, key: SubKey, state: SubState, facts: Vec<SubFact>) -> Vec<SubStep> {
    let mut before = true;
    step.subs()
        .iter()
        .map(|&k| {
            if k == key {
                before = false;
                return SubStep {
                    key: k,
                    state: state.clone(),
                    so_far: false,
                    facts: facts.clone(),
                };
            }
            let (state, facts) = if before {
                let ms = match k {
                    SubKey::RadioFailsafe => Some(1020),
                    SubKey::DisarmedBeat => Some(1250),
                    _ => None,
                };
                (
                    SubState::Done,
                    ms.map(|ms| {
                        vec![SubFact::Elapsed {
                            ms,
                            min_ms: None,
                            max_ms: 3500,
                        }]
                    })
                    .unwrap_or_default(),
                )
            } else {
                (SubState::Todo, Vec::new())
            };
            SubStep {
                key: k,
                state,
                so_far: false,
                facts,
            }
        })
        .collect()
}

/// Le misure di una riga in corso, le più lunghe che il giudice dà.
fn busy_facts() -> Vec<SubFact> {
    vec![
        SubFact::Stick {
            axis: 0,
            value: -1.0,
        },
        SubFact::Held {
            ms: 400,
            need_ms: 500,
        },
        SubFact::Echo {
            ch: 2,
            us: Some(1100),
            limit: Some(1260),
            above: false,
        },
        SubFact::Health(gc_core::pilot::PadHealth::Silent),
        SubFact::Elapsed {
            ms: 120,
            min_ms: Some(100),
            max_ms: 200,
        },
        SubFact::Unknown("Assi grezzi"),
    ]
}

fn wrong() -> SubState {
    SubState::Wrong(
        "salita a 0,42: deve stare sotto 0,10 mentre rollio è in fondo (scelta della procedura)"
            .into(),
    )
}

fn cue_of(step: BenchStep, rows: &[SubStep], map: Option<&AxisMap>) -> Cue {
    cue_with(step, rows, &[], map)
}

fn cue_with(step: BenchStep, rows: &[SubStep], notes: &[SubStep], map: Option<&AxisMap>) -> Cue {
    let buttons = default_map();
    let label = |b: PadButton| format!("{b:?}");
    cue::cue(&CueInput {
        step,
        rows,
        notes,
        axis_map: map,
        buttons: Some(&buttons),
        label: &label,
        progress: &[],
        ready_action: None,
    })
    .unwrap_or_else(|| panic!("nessuna azione per {step:?}"))
}

fn src(axis: PadAxis, invert: bool) -> AxisSource {
    AxisSource { axis, invert }
}

#[test]
fn the_stick_and_its_direction_come_from_the_real_axis_map() {
    let m = ShapingConfig::default().map;
    // Predefinito: beccheggio e rollio a destra, salita e imbardata a sinistra.
    assert_eq!(
        cue::stick_of(Dir::PitchFwd, &m),
        Some((Side::Right, vec2(0.0, -1.0)))
    );
    assert_eq!(
        cue::stick_of(Dir::PitchBack, &m),
        Some((Side::Right, vec2(0.0, 1.0)))
    );
    assert_eq!(
        cue::stick_of(Dir::RollLeft, &m),
        Some((Side::Right, vec2(-1.0, 0.0)))
    );
    assert_eq!(
        cue::stick_of(Dir::Up, &m),
        Some((Side::Left, vec2(0.0, -1.0)))
    );
    assert_eq!(
        cue::stick_of(Dir::YawLeft, &m),
        Some((Side::Left, vec2(-1.0, 0.0)))
    );
    // Rollio invertito e scambiato con l'imbardata: la figura lo segue.
    let m = AxisMap {
        roll: src(PadAxis::LeftX, true),
        yaw: src(PadAxis::RightX, false),
        ..m
    };
    assert_eq!(
        cue::stick_of(Dir::RollLeft, &m),
        Some((Side::Left, vec2(1.0, 0.0)))
    );
    assert_eq!(
        cue::stick_of(Dir::YawRight, &m),
        Some((Side::Right, vec2(1.0, 0.0)))
    );
    // Un asse sul grilletto non è una levetta.
    let m = AxisMap {
        climb: src(PadAxis::LeftTrigger, false),
        ..m
    };
    assert_eq!(cue::stick_of(Dir::Up, &m), None);
}

#[test]
fn the_cue_is_the_current_row_and_says_what_to_do() {
    let m = ShapingConfig::default().map;
    let echo = SubKey::Echo(Dir::RollLeft);
    // Da spingere: la levetta destra a sinistra, dal centro in fondo.
    let rows = rows_at(BenchStep::Echo, echo, SubState::Now, Vec::new());
    let c = cue_of(BenchStep::Echo, &rows, Some(&m));
    let s = c.stick.expect("la levetta");
    assert_eq!(
        (s.side, s.motion),
        (Some(Side::Right), Motion::Push(vec2(-1.0, 0.0)))
    );
    assert_eq!(c.verb, Verb::Push);
    assert_eq!(c.headline, "Spingi a sinistra");
    assert!(c.which.contains("destra") && c.which.contains("rollio a sinistra"));
    // Tenuta (c'è la misura della tenuta): si tiene dov'è.
    let rows = rows_at(
        BenchStep::Echo,
        echo,
        SubState::Now,
        vec![SubFact::Held {
            ms: 200,
            need_ms: 500,
        }],
    );
    let c = cue_of(BenchStep::Echo, &rows, Some(&m));
    assert_eq!(c.verb, Verb::Hold);
    assert_eq!(c.headline, "Tieni a sinistra");
    assert!(c.measures.iter().any(|w| w.contains("tenuta")));
    // «Tieni» ha la sua freccia: di pressione, nel verso tenuto.
    assert_eq!(
        c.stick.expect("la levetta").motion,
        Motion::Hold(vec2(-1.0, 0.0))
    );
    // Imbardata a destra vista: si lascia, dalla posizione spinta al centro.
    let rows = rows_at(
        BenchStep::Echo,
        SubKey::Echo(Dir::YawRight),
        SubState::Now,
        vec![SubFact::Text("vista: lasciala".into())],
    );
    let c = cue_of(BenchStep::Echo, &rows, Some(&m));
    let s = c.stick.expect("la levetta");
    assert_eq!(
        (c.verb, s.motion),
        (Verb::Release, Motion::Release(vec2(1.0, 0.0)))
    );
    assert_eq!(c.headline, "Lascia: torna al centro");
    // Sbagliata: la riga è la stessa, in rosso, con il perché fra le sue parole.
    let rows = rows_at(BenchStep::Echo, echo, wrong(), Vec::new());
    let c = cue_of(BenchStep::Echo, &rows, Some(&m));
    assert!(matches!(c.state, SubState::Wrong(_)));
    // E non invita a ripetere l'errore: lascia, e il perché è fra le misure.
    assert_eq!(
        c.stick.expect("la levetta").motion,
        Motion::Release(vec2(-1.0, 0.0))
    );
    assert_eq!(c.headline, "Lascia: torna al centro");
    assert!(c.measures[0].contains("0,42"));
    // Passo finito: l'ultima riga, «Fatto».
    let rows = rows_at(
        BenchStep::Kill,
        SubKey::KillDisarmed,
        SubState::Done,
        Vec::new(),
    );
    assert_eq!(cue_of(BenchStep::Kill, &rows, Some(&m)).headline, "Fatto");
}

#[test]
fn the_figure_never_invents_a_value_without_the_map_or_the_data() {
    let rows = rows_at(
        BenchStep::Echo,
        SubKey::Echo(Dir::Up),
        SubState::Now,
        vec![SubFact::Echo {
            ch: 3,
            us: None,
            limit: None,
            above: true,
        }],
    );
    let c = cue_of(BenchStep::Echo, &rows, None);
    assert!(c.stick.is_none());
    assert!(
        c.measures.iter().any(|w| w.contains('—')),
        "{:?}",
        c.measures
    );
}

#[test]
fn the_kill_figure_uses_the_real_gesture_and_hold_progress() {
    let mut map = default_map();
    let kill = map
        .bindings
        .iter_mut()
        .find(|b| b.action == Action::Kill)
        .expect("lo spegnimento");
    kill.gesture = Gesture::Combo(PadButton::South, PadButton::East);
    let label = |b: PadButton| format!("{b:?}");
    let progress = [gc_core::pilot::gestures::GestureProgress {
        action: Action::Kill,
        gesture: Gesture::Combo(PadButton::South, PadButton::East),
        fraction: 0.4,
    }];
    let rows = rows_at(BenchStep::Kill, SubKey::KillHold, SubState::Now, Vec::new());
    let c = cue::cue(&CueInput {
        step: BenchStep::Kill,
        rows: &rows,
        notes: &[],
        axis_map: None,
        buttons: Some(&map),
        label: &label,
        progress: &progress,
        ready_action: None,
    })
    .expect("l'azione");
    assert_eq!(c.buttons, vec![PadButton::South, PadButton::East]);
    assert_eq!(c.ring, Some((PadButton::South, 0.4)));
    assert_eq!(c.verb, Verb::HoldButtons);
    assert!(
        c.headline.contains("South e East insieme"),
        "{}",
        c.headline
    );
    // Il rilascio della prima fase: gli stessi pulsanti, da lasciare.
    let rows = rows_at(
        BenchStep::Kill,
        SubKey::KillRelease,
        SubState::Now,
        Vec::new(),
    );
    let c = cue::cue(&CueInput {
        step: BenchStep::Kill,
        rows: &rows,
        notes: &[],
        axis_map: None,
        buttons: Some(&map),
        label: &label,
        progress: &[],
        ready_action: None,
    })
    .expect("l'azione");
    assert_eq!(c.verb, Verb::ReleaseButtons);
    assert_eq!(c.buttons, vec![PadButton::South, PadButton::East]);
}

#[test]
fn the_failsafe_timeline_carries_only_what_the_board_reported() {
    let rows = rows_at(
        BenchStep::StopStream,
        SubKey::DisarmedBeat,
        SubState::Now,
        Vec::new(),
    );
    let notes = [SubStep {
        key: SubKey::StreamStopped,
        state: SubState::Done,
        so_far: false,
        facts: vec![SubFact::Elapsed {
            ms: 50,
            min_ms: None,
            max_ms: 3500,
        }],
    }];
    let c = cue_with(BenchStep::StopStream, &rows, &notes, None);
    let (marks, limit) = c.timeline.expect("la linea del tempo");
    assert_eq!(limit, 3500);
    assert_eq!(
        marks,
        vec![
            ("flusso fermo", Some(50)),
            ("failsafe", Some(1020)),
            ("disarmo", None)
        ]
    );
}

#[test]
fn the_app_button_and_the_out_of_pad_scenes_are_the_ones_of_the_step() {
    let m = ShapingConfig::default().map;
    let scene = |step, key| {
        cue_of(
            step,
            &rows_at(step, key, SubState::Now, Vec::new()),
            Some(&m),
        )
        .scene
    };
    assert_eq!(
        scene(BenchStep::ArmOffCentre, SubKey::ArmSent),
        Scene::AppButton("Prova l'armamento")
    );
    assert_eq!(
        scene(BenchStep::StopStream, SubKey::Pressed),
        Scene::AppButton("Ferma l'invio")
    );
    assert_eq!(
        scene(BenchStep::MuteAll, SubKey::Pressed),
        Scene::AppButton("Silenzia tutto")
    );
    assert_eq!(
        scene(BenchStep::StallReader, SubKey::StallPressed),
        Scene::AppButton("Blocca la lettura")
    );
    assert_eq!(scene(BenchStep::PadOff, SubKey::PadLost), Scene::Cut);
    assert_eq!(
        scene(BenchStep::PadOutOfRange, SubKey::PadSilent),
        Scene::Away
    );
    assert_eq!(
        scene(BenchStep::Background, SubKey::Unfocused),
        Scene::Windows
    );
}

#[test]
fn every_row_word_and_figure_text_has_its_glyphs() {
    let s = setup();
    let mut texts: Vec<String> = vec![
        subs::DONE.into(),
        subs::DONE_SO_FAR.into(),
        subs::NOW.into(),
        subs::TODO.into(),
        subs::WRONG.into(),
        subs::TITLE.into(),
        subs::NO_DATA.into(),
        super::THRESHOLDS.into(),
        subs::NINTENDO_NOTE.into(),
    ];
    for step in STEPS {
        for k in step.subs() {
            texts.push(k.label(step, &s));
            let rows = rows_at(step, *k, SubState::Now, busy_facts());
            let c = cue_of(step, &rows, Some(&ShapingConfig::default().map));
            texts.push(c.headline.clone());
            texts.push(c.which.clone());
            texts.extend(c.measures.clone());
        }
    }
    for f in busy_facts() {
        texts.push(f.words());
    }
    for kind in [ThemeKind::Dark, ThemeKind::Light] {
        let ctx = testkit::context(kind, 1.0);
        for face in [Face::Body, Face::Semibold] {
            for text in &texts {
                let font = face.font(13.0);
                assert!(
                    ctx.fonts_mut(|f| f.has_glyphs(&font, text)),
                    "{face:?}: «{text}» ha caratteri che il carattere non ha"
                );
            }
        }
    }
}

/// Le note del passo con una misura vera dove il giudice la darebbe.
fn notes_of(step: BenchStep) -> Vec<SubStep> {
    step.notes()
        .iter()
        .map(|&key| SubStep {
            key,
            state: if key == SubKey::StreamStopped {
                SubState::Done
            } else {
                SubState::Todo
            },
            so_far: false,
            facts: if key == SubKey::StreamStopped {
                vec![SubFact::Elapsed {
                    ms: 50,
                    min_ms: None,
                    max_ms: 3500,
                }]
            } else {
                Vec::new()
            },
        })
        .collect()
}

/// Ogni riga di ogni passo, in corso, sbagliata e fatta, con le misure più lunghe: la figura e
/// l'elenco si disegnano interi.
fn draw_all(sizes: &[Vec2], scales: &[f32]) {
    let s = setup();
    let m = ShapingConfig::default().map;
    for kind in [ThemeKind::Dark, ThemeKind::Light] {
        let t = theme::tokens(kind);
        for &ppp in scales {
            let ctx = testkit::context(kind, ppp);
            for &size in sizes {
                for step in STEPS {
                    for &key in step.subs() {
                        for (name, state) in [
                            ("adesso", SubState::Now),
                            ("sbagliata", wrong()),
                            ("fatto", SubState::Done),
                        ] {
                            let rows = rows_at(step, key, state, busy_facts());
                            let notes = notes_of(step);
                            let c = cue_with(step, &rows, &notes, Some(&m));
                            let case =
                                testkit::case(size, kind, ppp, &format!("{step:?} {key:?} {name}"));
                            let shot = testkit::draw(
                                &ctx,
                                size,
                                egui::style::ScrollStyle::solid(),
                                |ui| {
                                    subs::figure_block(ui, &t, &c);
                                    subs::list(ui, &t, step, &s, &rows);
                                    subs::notes(ui, &t, step, &s, &notes);
                                },
                            );
                            testkit::check(&shot, &case);
                        }
                    }
                }
            }
        }
    }
}

#[test]
fn the_figure_and_the_rows_draw_whole_at_the_minimum_window() {
    draw_all(&[testkit::SIZES[0]], &[1.0, 2.0]);
}

#[test]
#[ignore = "lenta: le due finestre a tutte le scale, la fa girare il coordinatore"]
fn the_figure_and_the_rows_draw_whole_everywhere() {
    draw_all(&testkit::SIZES, &testkit::SCALES);
}

#[test]
fn the_figure_fits_its_space_in_a_narrow_column() {
    // Sotto la soglia delle due colonne le parole vanno sotto la figura.
    let m = ShapingConfig::default().map;
    let rows = rows_at(
        BenchStep::Echo,
        SubKey::Echo(Dir::Up),
        SubState::Now,
        busy_facts(),
    );
    let c = cue_of(BenchStep::Echo, &rows, Some(&m));
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let t = theme::tokens(ThemeKind::Dark);
    let shot = testkit::draw(
        &ctx,
        vec2(900.0, 640.0),
        egui::style::ScrollStyle::solid(),
        |ui| {
            ui.set_max_width(300.0);
            subs::figure_block(ui, &t, &c);
        },
    );
    testkit::check(&shot, "colonna stretta");
    assert!(shot.texts.iter().any(|d| d.text.contains("in su")));
    assert!(shot.height >= figure::HEIGHT);
}

#[test]
fn the_out_of_pad_icons_and_their_captions_fit_a_narrow_figure() {
    let m = ShapingConfig::default().map;
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let t = theme::tokens(ThemeKind::Dark);
    for (step, key) in [
        (BenchStep::PadOff, SubKey::PadLost),
        (BenchStep::PadOutOfRange, SubKey::PadSilent),
    ] {
        for width in [300.0, 400.0] {
            let rows = rows_at(step, key, SubState::Now, busy_facts());
            let c = cue_of(step, &rows, Some(&m));
            let shot = testkit::draw(
                &ctx,
                vec2(900.0, 640.0),
                egui::style::ScrollStyle::solid(),
                |ui| {
                    ui.set_max_width(width);
                    subs::figure_block(ui, &t, &c);
                },
            );
            testkit::check(&shot, &format!("{step:?} a {width}"));
        }
    }
}

#[test]
fn the_failsafe_timeline_with_three_marks_fits() {
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let t = theme::tokens(ThemeKind::Dark);
    let rows = rows_at(
        BenchStep::MuteAll,
        SubKey::NoGcsDisarm,
        SubState::Now,
        Vec::new(),
    );
    let notes = notes_of(BenchStep::MuteAll);
    let c = cue_with(BenchStep::MuteAll, &rows, &notes, None);
    let shot = testkit::draw(
        &ctx,
        vec2(900.0, 640.0),
        egui::style::ScrollStyle::solid(),
        |ui| subs::figure_block(ui, &t, &c),
    );
    testkit::check(&shot, "linea del tempo");
    assert!(shot.texts.iter().any(|d| d.text == "disarmo"));
}

#[test]
fn where_the_judge_accepts_both_verses_the_figure_does_not_pick_one() {
    let m = ShapingConfig::default().map;
    let motion = |step, key, facts: Vec<SubFact>| {
        let rows = rows_at(step, key, SubState::Now, facts);
        let c = cue_of(step, &rows, Some(&m));
        (c.stick.expect("la levetta").motion, c.headline)
    };
    let roll = |v| SubFact::Stick { axis: 1, value: v };
    // Rollio ai passi 2, 3 e 6: freccia a due punte sull'asse del rollio (orizzontale a destra).
    for (step, key) in [
        (BenchStep::ArmOffCentre, SubKey::ArmStick),
        (BenchStep::PadOff, SubKey::RollOnly),
        (BenchStep::StallReader, SubKey::RollOnly),
    ] {
        let (mo, head) = motion(step, key, Vec::new());
        assert_eq!(mo, Motion::Axis(vec2(1.0, 0.0)), "{step:?}");
        assert_eq!(head, "Spingi a destra o a sinistra");
    }
    // Appena si muove, il verso vero misurato.
    let (mo, head) = motion(BenchStep::PadOff, SubKey::RollOnly, vec![roll(-0.9)]);
    assert_eq!(mo, Motion::Push(vec2(-1.0, 0.0)));
    assert_eq!(head, "Spingi a sinistra");
    let (mo, _) = motion(BenchStep::PadOff, SubKey::RollHeld, vec![roll(0.9)]);
    assert_eq!(mo, Motion::Hold(vec2(1.0, 0.0)));
    // Tenuta senza il verso (nessun dato): ancora entrambi.
    let (mo, head) = motion(BenchStep::PadOff, SubKey::RollHeld, Vec::new());
    assert_eq!(mo, Motion::Axis(vec2(1.0, 0.0)));
    assert_eq!(head, "Tieni il rollio a destra o a sinistra");
    // Passo 8: qualunque direzione, poi quella vera.
    let (mo, head) = motion(BenchStep::Background, SubKey::BackMove, Vec::new());
    assert_eq!(mo, Motion::Any);
    assert_eq!(head, "Spingi in una direzione qualsiasi");
    let (mo, _) = motion(
        BenchStep::Background,
        SubKey::EchoSeen,
        vec![SubFact::Stick {
            axis: 2,
            value: 0.9,
        }],
    );
    assert_eq!(mo, Motion::Hold(vec2(0.0, -1.0)));
    // Il passo 2 con un'altra levetta misurata (la salita): il verso vero, non il rollio.
    let rows = rows_at(
        BenchStep::ArmOffCentre,
        SubKey::ArmSent,
        SubState::Now,
        Vec::new(),
    );
    let mut rows = rows;
    rows[1].facts = vec![SubFact::Stick {
        axis: 2,
        value: 1.0,
    }];
    let c = cue_of(BenchStep::ArmOffCentre, &rows, Some(&m));
    assert_eq!(
        c.stick.expect("la levetta").motion,
        Motion::Hold(vec2(0.0, -1.0))
    );
    assert!(c.headline.contains("Prova l'armamento"));
}

#[test]
fn a_wrong_row_never_shows_an_arrow_that_repeats_the_mistake() {
    let m = ShapingConfig::default().map;
    for step in STEPS {
        for &key in step.subs() {
            if key == SubKey::Ready {
                continue;
            }
            let rows = rows_at(step, key, wrong(), busy_facts());
            let c = cue_of(step, &rows, Some(&m));
            if let Some(s) = c.stick {
                assert!(
                    matches!(s.motion, Motion::Release(_) | Motion::Rest),
                    "{step:?} {key:?}: {:?}",
                    s.motion
                );
            }
            if !c.buttons.is_empty() {
                assert_eq!(c.verb, Verb::ReleaseButtons, "{step:?} {key:?}");
            }
        }
    }
    // L'imbardata a destra tenuta oltre 2 s (riga sbagliata, passo in attesa): si lascia.
    let rows = rows_at(
        BenchStep::Echo,
        SubKey::Echo(Dir::YawRight),
        SubState::Wrong("oltre 2 s non conta: lascia la levetta e ripeti".into()),
        Vec::new(),
    );
    let c = cue_of(BenchStep::Echo, &rows, Some(&m));
    assert_eq!(
        c.stick.expect("la levetta").motion,
        Motion::Release(vec2(1.0, 0.0))
    );
    assert_eq!(c.headline, "Lascia: torna al centro");
}

#[test]
fn a_wrong_row_never_asks_for_the_app_button_or_the_pad_loss() {
    let m = ShapingConfig::default().map;
    for step in STEPS {
        for &key in step.subs() {
            if !matches!(
                key,
                SubKey::ArmSent | SubKey::StallPressed | SubKey::PadLost
            ) {
                continue;
            }
            let rows = rows_at(step, key, wrong(), busy_facts());
            let c = cue_of(step, &rows, Some(&m));
            assert!(matches!(c.scene, Scene::None), "{step:?} {key:?}");
            assert!(
                !c.headline.contains("premi «"),
                "{step:?} {key:?}: {}",
                c.headline
            );
            assert!(
                !c.headline.contains("perdi il joypad"),
                "{step:?} {key:?}: {}",
                c.headline
            );
        }
    }
}

#[test]
fn a_nintendo_pad_seen_as_xbox_gets_the_note_and_others_do_not() {
    use gc_core::pilot::PadStyle::{Nintendo, PlayStation, Xbox};
    let note = Some(subs::NINTENDO_NOTE);
    assert_eq!(
        subs::style_note("Nintendo Switch Pro Controller", Xbox),
        note
    );
    assert_eq!(subs::style_note("Pro Controller", Xbox), note);
    assert_eq!(subs::style_note("Pro Controller", Nintendo), None);
    assert_eq!(subs::style_note("Xbox Wireless Controller", Xbox), None);
    assert_eq!(subs::style_note("PS5 Controller", PlayStation), None);
}

/// Il passo non pronto: la figura mostra la riga «Pronto», con il gesto vero dell'azione che
/// lo rende pronto (tieni per «Arma / disarma», premi per «Cine / Normale» e per un modo),
/// e non una levetta da muovere che non conterebbe. Senza un gesto, solo la frase.
#[test]
fn a_step_not_ready_shows_the_gesture_that_makes_it_ready() {
    let map = default_map();
    let label = |b: PadButton| format!("{b:?}");
    let rows = rows_at(
        BenchStep::Echo,
        SubKey::Ready,
        SubState::Now,
        vec![SubFact::Text(
            "Disarma la scheda (LB + RB tenuti 1,5 s): ora è armata in AltHold.".into(),
        )],
    );
    for action in [
        Some(Action::ArmDisarm),
        Some(Action::DriveToggle),
        Some(Action::Mode(gc_core::pilot::FlightMode::AltHold)),
        None,
    ] {
        let c = cue::cue(&CueInput {
            step: BenchStep::Echo,
            rows: &rows,
            notes: &[],
            axis_map: Some(&ShapingConfig::default().map),
            buttons: Some(&map),
            label: &label,
            progress: &[],
            ready_action: action.clone(),
        })
        .expect("figura");
        assert_eq!(c.key, SubKey::Ready, "{action:?}");
        assert!(c.stick.is_none(), "{action:?}: {c:?}");
        assert!(c.measures.is_empty(), "{action:?}: {c:?}");
        let Some(a) = action else {
            assert!(c.buttons.is_empty());
            assert!(c.headline.contains("«Pronto»"), "{}", c.headline);
            continue;
        };
        let want = cue::gesture_buttons(Some(&map), &a);
        assert!(
            !want.is_empty(),
            "{a:?} senza gesto nella mappa di fabbrica"
        );
        assert_eq!(c.buttons, want, "{a:?}");
        assert!(c.headline.contains(&a.name()), "{}", c.headline);
        let held = matches!(
            cue::gesture_of(Some(&map), &a),
            Some(Gesture::Hold(_) | Gesture::Combo(..))
        );
        let verb = if held { Verb::HoldButtons } else { Verb::Press };
        assert_eq!(c.verb, verb, "{a:?}");
        // m-3 della revisione: senza il gesto nella mappa la figura lo dice. Vista fallire:
        // «Prima premi il gesto (…)».
        let c = cue::cue(&CueInput {
            step: BenchStep::Echo,
            rows: &rows,
            notes: &[],
            axis_map: Some(&ShapingConfig::default().map),
            buttons: None,
            label: &label,
            progress: &[],
            ready_action: Some(a.clone()),
        })
        .expect("figura");
        assert!(c.buttons.is_empty());
        assert_eq!(
            c.headline,
            format!(
                "Prima: {} non assegnato nella mappa: disattiva il joypad e assegnalo nella \
                 scheda Pulsanti",
                a.name()
            )
        );
    }
}
