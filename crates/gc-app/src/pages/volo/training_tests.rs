//! Le prove della vista di addestramento nella pagina (`training`): la posa dalla
//! telemetria, il giudizio che riceve i campioni, la disposizione delle scritte in ogni
//! fase della prova a tutte le finestre e a tutti e due i temi, i pulsanti, la freccia
//! «fuori vista» e il finto che riceve le sue richieste. Senza finestra e senza scheda
//! video: il richiamo 3D è una forma che nessuno esegue.

use std::time::{Duration, Instant};

use eframe::egui::{self, vec2, Rect, Shape, Vec2};
use gc_core::flight::geo::LatLon;
use gc_core::flight::view::{Att, Fix};
use gc_core::training::exercise::DEFAULT_MODE;
use gc_core::training::{
    syllabus, world_in, Environment, Exercise, ExerciseId, Fail, Phase, Sample, P3,
};
use gc_core::vehicle::Attitude;

use super::advice::{Advice, PadFacts};
use super::keymap::{Tab, KEYS_TITLE};
use super::tests::{
    bench, callbacks, check_gauges_part, check_hud_part, check_status_part, check_whole, find,
    framed, fresh, page_frame, simulated, with_attitude,
};
use super::training::{
    body_radius, environment_label, pose, state_of, world_tag, Feed, Memory, Pick, View,
    ARMED_UNKNOWN, DISARM_FIRST, HINT_TITLE, MODE_LOITER, MODE_STABILIZE, NEXT, NOSE_MIN, RESTART,
    RESULT,
};
use super::{draw, simpanel, Placed, Status, Volo};
use crate::scene3d::Unavailable;
use crate::testkit::{self, Chrome, SCALES, SIZES};
use crate::theme::{tokens, ThemeKind, Tokens};

const HOME_LAT: f64 = 45.0;
const HOME_LON: f64 = 9.0;
const M_PER_DEG: f64 = 111_195.0;

/// Il punto a `n` metri a nord e `e` a est di casa.
fn near_home(n: f64, e: f64) -> LatLon {
    let lon = e / (M_PER_DEG * HOME_LAT.to_radians().cos());
    LatLon::new(HOME_LAT + n / M_PER_DEG, HOME_LON + lon).unwrap_or_else(|| panic!("punto"))
}

fn home() -> LatLon {
    near_home(0.0, 0.0)
}

/// Lo stato di un drone fermo a `pos` (nord, est, quota sopra casa) con assetto fresco,
/// armato o no, nel modo `mode`: la telemetria che la pagina riceve dal finto.
fn status_at(n: f64, e: f64, alt: f32, armed: bool, mode: u32, now: Instant) -> Status {
    let mut st = with_attitude(&bench(), fresh());
    st.data.home = Some(home());
    st.data.fix = Fix::Live(near_home(n, e));
    st.data.rel_alt = Some(alt);
    st.data.armed = Some(armed);
    st.data.custom_mode = Some(mode);
    st.data.copter = Some(true);
    st.feed = Feed::idle(now);
    st
}

fn sample(t: f64, d: f32, armed: bool) -> Sample {
    Sample {
        t,
        pos: Some(P3::new(0.0, 0.0, d)),
        yaw_deg: Some(0.0),
        mode: Some(2),
        armed: Some(armed),
        landed: None,
    }
}

/// Come finisce la prova che `flown` fa volare.
#[derive(Clone, Copy, PartialEq)]
enum End {
    Waiting,
    Running,
    Done,
    NotJudged,
    Crash,
    OutOfBounds,
    Stale,
    Disarmed,
}

/// Un esercizio di decollo e hovering portato al punto `end` con campioni veri, dal core.
fn flown(end: End) -> (ExerciseId, Exercise) {
    flown_in(end, Environment::Field)
}

/// Lo stesso, nel mondo dell'ambiente `env`.
fn flown_in(end: End, env: Environment) -> (ExerciseId, Exercise) {
    let id = ExerciseId::TakeoffHover;
    let mut ex = Exercise::new(id, &world_in(env, id));
    let mut t = 0.0;
    let feed = |ex: &mut Exercise, s: Sample| {
        ex.feed(&s);
    };
    if end == End::Waiting {
        ex.feed(&Sample {
            mode: Some(0),
            ..sample(0.0, 0.0, true)
        });
        return (id, ex);
    }
    // Il decollo a 2 m in cinque secondi, poi la sosta.
    for i in 0..=25 {
        t = f64::from(i) * 0.2;
        feed(&mut ex, sample(t, -2.0 * (i as f32 / 25.0), true));
    }
    match end {
        End::Running => {}
        End::OutOfBounds => feed(
            &mut ex,
            Sample {
                pos: Some(P3::new(30.0, 0.0, -2.0)),
                ..sample(t + 0.2, -2.0, true)
            },
        ),
        End::Stale => {
            // Nessuna posizione per tre secondi: la prova va in pausa.
            for i in 1..=16 {
                feed(
                    &mut ex,
                    Sample {
                        pos: None,
                        ..sample(t + f64::from(i) * 0.2, -2.0, true)
                    },
                );
            }
        }
        End::Disarmed => feed(&mut ex, sample(t + 0.2, -2.0, false)),
        End::Crash => feed(&mut ex, sample(t + 0.2, 0.0, true)),
        End::Done | End::NotJudged => {
            for _ in 1..=60 {
                t += 0.2;
                feed(&mut ex, sample(t, -2.0, true));
            }
            if end == End::NotJudged {
                // Un buco di posizione, poi il ritorno a terra: la velocità non si sa.
                for i in 1..=16 {
                    feed(
                        &mut ex,
                        Sample {
                            pos: None,
                            ..sample(t + f64::from(i) * 0.2, -2.0, true)
                        },
                    );
                }
                t += 3.2;
                feed(&mut ex, sample(t + 0.2, 0.0, true));
            } else {
                for i in 1..=40 {
                    feed(
                        &mut ex,
                        sample(t + f64::from(i) * 0.1, -2.0 + 0.05 * i as f32, true),
                    );
                }
            }
        }
        End::Waiting => {}
    }
    (id, ex)
}

fn memory_at(end: End) -> Memory {
    memory_at_in(end, Environment::Field)
}

/// Lo stesso, nell'ambiente `env`.
fn memory_at_in(end: End, env: Environment) -> Memory {
    let (id, ex) = flown_in(end, env);
    Memory::in_env(env).with_exercise(id, ex)
}

/// La pagina del simulatore con la vista 3D disponibile e la memoria `memory`.
fn page_with_memory(memory: Memory) -> Volo {
    let mut page = Volo::new().with_gpu(Ok(()));
    page.training = memory;
    page
}

/// Le fasi che la vista deve disegnare pulite.
fn every_end() -> [(&'static str, End); 8] {
    [
        ("in attesa del modo", End::Waiting),
        ("in corso", End::Running),
        ("finita", End::Done),
        ("non giudicabile", End::NotJudged),
        ("urto", End::Crash),
        ("fuori dall'area", End::OutOfBounds),
        ("posizione scaduta", End::Stale),
        ("disarmato in volo", End::Disarmed),
    ]
}

#[test]
fn the_flown_exercises_reach_their_phases() {
    for (name, end) in every_end() {
        let (_, ex) = flown(end);
        let ok = match (end, ex.phase()) {
            (End::Waiting, Phase::WaitingMode { .. }) | (End::Running, Phase::Running { .. }) => {
                true
            }
            (End::Done, Phase::Done(r)) => r.complete,
            (End::NotJudged, Phase::Done(r)) => !r.complete && r.note.is_some(),
            (End::Crash, Phase::Failed(Fail::Crash { .. }))
            | (End::OutOfBounds, Phase::Failed(Fail::OutOfBounds))
            | (End::Stale, Phase::Failed(Fail::LinkStale))
            | (End::Disarmed, Phase::Failed(Fail::Disarmed)) => true,
            _ => false,
        };
        assert!(ok, "{name}: {:?}", ex.phase());
    }
}

/// Un quadro della pagina con il simulatore: l'uscita di egui, dove sono le parti e
/// gli ultimi testi.
fn frame_of(
    ctx: &egui::Context,
    t: &Tokens,
    size: Vec2,
    page: &mut Volo,
    st: &Status,
    events: Vec<egui::Event>,
) -> (egui::FullOutput, Placed) {
    page_frame(ctx, t, size, page, &simulated(st.clone()), events)
}

/// La vista di addestramento appare solo con il simulatore: con una scheda vera la mappa
/// resta (il suo drone e nessun richiamo 3D), con il simulatore c'è il richiamo 3D, la
/// memoria dell'addestramento ha disegnato e il drone della mappa non c'è.
#[test]
fn the_training_view_appears_only_with_the_simulator() {
    let t = tokens(ThemeKind::Dark);
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let st = status_at(1.0, 0.0, 2.0, false, 2, Instant::now());
    let mut real = Volo::new().with_gpu(Ok(()));
    let (out, _) = page_frame(&ctx, &t, SIZES[1], &mut real, &st, Vec::new());
    assert!(callbacks(&out).is_empty());
    assert!(real.training.last().is_none());
    let mut sim = Volo::new().with_gpu(Ok(()));
    let (out, placed) = frame_of(&ctx, &t, SIZES[1], &mut sim, &st, Vec::new());
    let map = placed.map.unwrap_or_else(|| panic!("senza mappa"));
    assert_eq!(callbacks(&out), vec![map]);
    assert!(sim.training.last().is_some());
    // Senza la scheda video non c'è la vista: nessun richiamo, la memoria non disegna.
    let mut none = Volo::new().with_gpu(Err(Unavailable::NoWgpu));
    let (out, _) = frame_of(&ctx, &t, SIZES[1], &mut none, &st, Vec::new());
    assert!(callbacks(&out).is_empty());
    assert!(none.training.last().is_none());
}

/// Ogni fase della prova disegna pulita (`check_overlay`: nessun testo accorciato, fuori
/// posto o sopra un altro o un'icona), alle due finestre, ai due temi e alle scale
/// date; ogni testo della vista sta nel rettangolo della mappa; l'etichetta del mondo,
/// il modo richiesto e attuale, lo stato e il tempo ci sono sempre.
fn sweep(kind: ThemeKind, scales: &[f32], narrow: bool, tab: Tab) {
    let t = tokens(kind);
    let prefs = if narrow {
        gc_core::flight::prefs::FlightPrefs {
            map_w: Some(0.01),
            hud_h: Some(0.01),
            ..Default::default()
        }
    } else {
        gc_core::flight::prefs::FlightPrefs::default()
    };
    for &ppp in scales {
        let ctx = testkit::context(kind, ppp);
        for size in SIZES {
            for (name, end) in every_end() {
                for (armed, env) in Environment::ALL
                    .into_iter()
                    .flat_map(|env| [(false, env), (true, env)])
                {
                    let case = format!(
                        "{}{}{}, {}, {}",
                        testkit::case(size, kind, ppp, name),
                        if armed { ", armato" } else { "" },
                        if narrow { ", mappa stretta" } else { "" },
                        env.title(),
                        tab.title()
                    );
                    let mut page = super::tests::with_prefs(prefs);
                    page = page.with_gpu(Ok(()));
                    page.training = memory_at_in(end, env).with_tab(tab);
                    let mut st = simulated(status_at(3.0, 2.0, 2.0, armed, 2, Instant::now()));
                    st.pad = pad_facts();
                    let mut placed = None;
                    let shot = testkit::draw_fixed(&ctx, size, Chrome::FLIGHT, |ui| {
                        placed = Some(draw(ui, &t, &mut page, &st));
                    });
                    let placed = placed.unwrap_or_else(|| panic!("{case}: non disegnata"));
                    check_whole(&shot, &placed, &case);
                    check_status_part(&shot, &t, &st, &placed, &case);
                    check_hud_part(&shot, &placed, &case);
                    check_gauges_part(&shot, &placed, &case);
                    let (_, map) = framed(&placed, &case);
                    let inside: Vec<_> = shot
                        .texts
                        .iter()
                        .filter(|d| map.intersects(d.rect))
                        .collect();
                    for d in &inside {
                        assert!(
                            map.contains_rect(d.rect),
                            "{case}: \"{}\" fuori dalla mappa",
                            d.text
                        );
                    }
                    // L'etichetta porta il nome dell'ambiente: c'è sempre, anche dove il
                    // selettore cede (la finestra minima da armati).
                    assert!(
                        find(&shot, &world_tag(env)).is_some(),
                        "{case}: senza l'etichetta con il nome dell'ambiente"
                    );
                    let state = state_of(&t, page.training.exercise().phase()).2;
                    assert!(find(&shot, &state).is_some(), "{case}: manca «{state}»");
                    // La mappa dei tasti, dove c'è il suo riquadro, ha tutte le righe; alla
                    // finestra grande e alla mappa larga il riquadro c'è.
                    if tab == Tab::Keys && find(&shot, KEYS_TITLE).is_some() {
                        let keys = super::keymap::keys(&st.pad, st.pad_live);
                        for line in &keys.lines {
                            assert!(find(&shot, line).is_some(), "{case}: manca «{line}»");
                        }
                    }
                    assert!(
                        tab == Tab::Advice
                            || narrow
                            || size == SIZES[0]
                            || find(&shot, KEYS_TITLE).is_some(),
                        "{case}: senza la mappa dei tasti"
                    );
                    if !narrow {
                        assert!(
                            inside
                                .iter()
                                .any(|d| d.text.starts_with("Modo richiesto: AltHold")),
                            "{case}: senza i modi"
                        );
                        // Il selettore dell'ambiente c'è, con l'ambiente di adesso, anche
                        // da armati (spento, con la ragione scritta). Alla finestra
                        // minima, dove da armati non c'è posto per nessun selettore (la
                        // riga dei modi resta), cede insieme agli altri.
                        assert!(
                            (armed && size == SIZES[0])
                                || inside.iter().any(|d| d.text == environment_label(env)),
                            "{case}: senza il selettore dell'ambiente"
                        );
                    }
                    assert!(
                        inside.iter().any(|d| d.text.starts_with("Tempo di volo: ")),
                        "{case}: senza il tempo"
                    );
                    // A prova chiusa il riquadro del risultato non sparisce in silenzio.
                    if !narrow && page.training.exercise().phase().is_closed() {
                        assert!(
                            inside.iter().any(|d| d.text.starts_with(RESULT)),
                            "{case}: senza il risultato"
                        );
                    }
                }
            }
        }
    }
}

#[test]
fn every_training_state_draws_clean() {
    sweep(ThemeKind::Dark, &[1.0, 2.0], false, Tab::Advice);
    sweep(ThemeKind::Light, &[1.0, 2.0], false, Tab::Advice);
}

#[test]
fn the_smallest_map_draws_the_training_clean() {
    sweep(ThemeKind::Dark, &[1.0, 2.0], true, Tab::Advice);
    sweep(ThemeKind::Light, &[1.0, 2.0], true, Tab::Advice);
}

/// La mappa dei tasti, più alta del consiglio, si disegna pulita in ogni fase, alle due
/// finestre, ai due temi e con la mappa stretta.
#[test]
fn the_key_map_draws_clean() {
    for narrow in [false, true] {
        sweep(ThemeKind::Dark, &[1.0], narrow, Tab::Keys);
        sweep(ThemeKind::Light, &[1.0], narrow, Tab::Keys);
    }
}

/// Un clic su «Mappa tasti» mostra la mappa dei tasti al posto del consiglio, con i tasti
/// premuti accesi; un clic su «Consiglio joypad» torna al consiglio. Il consiglio non
/// chiede niente al finto.
#[test]
fn a_click_switches_between_advice_and_key_map() {
    let t = tokens(ThemeKind::Dark);
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let mut page = page_with_memory(memory_at(End::Running));
    let mut st = status_at(3.0, 2.0, 2.0, true, 2, Instant::now());
    st.pad = pad_facts();
    st.pad_live = Some(gc_core::pilot::PadButton::South.bit());
    let keys = super::keymap::keys(&st.pad, st.pad_live);
    let shows_keys = |w: &[String]| keys.lines.iter().all(|l| w.contains(l));
    let before = words(&ctx, &t, &mut page, &st);
    assert!(before.iter().any(|w| w == HINT_TITLE) && before.iter().any(|w| w == KEYS_TITLE));
    assert!(!shows_keys(&before), "{before:?}");
    assert_eq!(click_on(&ctx, &t, &mut page, &st, KEYS_TITLE), None);
    let after = words(&ctx, &t, &mut page, &st);
    assert!(shows_keys(&after), "{after:?}");
    assert_eq!(click_on(&ctx, &t, &mut page, &st, HINT_TITLE), None);
    assert!(!shows_keys(&words(&ctx, &t, &mut page, &st)));
}

#[test]
#[ignore = "lenta: la fa girare il coordinatore all'unione"]
fn every_training_state_draws_clean_every_scale() {
    for narrow in [false, true] {
        for tab in [Tab::Advice, Tab::Keys] {
            sweep(ThemeKind::Dark, &SCALES, narrow, tab);
            sweep(ThemeKind::Light, &SCALES, narrow, tab);
        }
    }
}

/// La richiesta di un esercizio nel modo di fabbrica.
fn pick(id: ExerciseId) -> Pick {
    Pick {
        id,
        mode: DEFAULT_MODE,
        env: Environment::Field,
    }
}

/// Un clic al centro del testo `what` di uno schermo disegnato.
fn click_on(
    ctx: &egui::Context,
    t: &Tokens,
    page: &mut Volo,
    st: &Status,
    what: &str,
) -> Option<Pick> {
    // Il posto del testo nello stesso disegno in cui si preme (la pagina senza guscio).
    let (out, _) = page_frame(ctx, t, SIZES[1], page, &simulated(st.clone()), Vec::new());
    let shot = testkit::shapes(&out.shapes);
    let squeeze = |s: &str| s.split_whitespace().collect::<String>();
    let at = shot
        .texts
        .iter()
        .find(|d| squeeze(&d.text) == squeeze(what))
        .map(|d| d.rect.center())
        .unwrap_or_else(|| panic!("manca «{what}»"));
    let button = |pressed| egui::Event::PointerButton {
        pos: at,
        button: egui::PointerButton::Primary,
        pressed,
        modifiers: Default::default(),
    };
    let events = vec![egui::Event::PointerMoved(at), button(true), button(false)];
    page_frame(ctx, t, SIZES[1], page, &simulated(st.clone()), events);
    page.training.take_pick()
}

/// I testi di un quadro della pagina senza guscio (lo stesso disegno in cui si preme).
fn words(ctx: &egui::Context, t: &Tokens, page: &mut Volo, st: &Status) -> Vec<String> {
    let (out, _) = page_frame(ctx, t, SIZES[1], page, &simulated(st.clone()), Vec::new());
    testkit::shapes(&out.shapes)
        .texts
        .into_iter()
        .map(|d| d.text)
        .collect()
}

/// «Ricomincia» da armato è spento con il motivo scritto («Disarma prima di
/// ricominciare»), e non chiede niente; con l'armamento non noto lo dice; da disarmato
/// chiede lo stesso esercizio. «Esercizio successivo» c'è solo a prova chiusa e chiede
/// il seguente, con le stesse regole.
#[test]
fn restart_is_off_while_armed_with_its_reason() {
    let t = tokens(ThemeKind::Dark);
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let now = Instant::now();
    let mut page = page_with_memory(memory_at(End::Done));
    let armed = status_at(0.0, 0.0, 0.0, true, 2, now);
    let (out, _) = page_frame(
        &ctx,
        &t,
        SIZES[1],
        &mut page,
        &simulated(armed.clone()),
        Vec::new(),
    );
    let shot = testkit::shapes(&out.shapes);
    let why = shot
        .texts
        .iter()
        .find(|d| d.text == DISARM_FIRST)
        .unwrap_or_else(|| {
            panic!(
                "{:?}",
                shot.texts.iter().map(|d| &d.text).collect::<Vec<_>>()
            )
        });
    assert!(
        shot.icons
            .iter()
            .any(|i| i.center().x < why.rect.left()
                && (i.center().y - why.rect.center().y).abs() < 8.0),
        "senza l'icona del motivo"
    );
    assert_eq!(
        click_on(&ctx, &t, &mut page, &armed, RESTART),
        None,
        "armato"
    );
    assert_eq!(click_on(&ctx, &t, &mut page, &armed, NEXT), None, "armato");
    let mut unknown = status_at(0.0, 0.0, 0.0, true, 2, now);
    unknown.data.armed = None;
    let shot = words(&ctx, &t, &mut page, &unknown);
    assert!(shot.contains(&ARMED_UNKNOWN.to_string()));
    assert_eq!(
        click_on(&ctx, &t, &mut page, &unknown, RESTART),
        None,
        "non noto"
    );
    let disarmed = status_at(0.0, 0.0, 0.0, false, 2, now);
    let shot = words(&ctx, &t, &mut page, &disarmed);
    assert!(
        !shot.contains(&DISARM_FIRST.to_string()) && !shot.contains(&ARMED_UNKNOWN.to_string())
    );
    assert_eq!(
        click_on(&ctx, &t, &mut page, &disarmed, RESTART),
        Some(pick(ExerciseId::TakeoffHover))
    );
    assert_eq!(
        click_on(&ctx, &t, &mut page, &disarmed, NEXT),
        Some(pick(ExerciseId::PrecisionLanding))
    );
    // In corso «Esercizio successivo» non c'è.
    let mut running = page_with_memory(memory_at(End::Running));
    let shot = words(&ctx, &t, &mut running, &disarmed);
    assert!(!shot.contains(&NEXT.to_string()));
    assert!(shot.contains(&RESTART.to_string()));
}

/// Ogni risultato dice «nel simulatore», con i punteggi così come li dà il giudizio, e il
/// testo del fallimento così com'è (`Fail::text`), la nota del giudice se c'è.
#[test]
fn results_say_in_the_simulator() {
    let t = tokens(ThemeKind::Dark);
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let st = simulated(status_at(0.0, 0.0, 2.0, false, 2, Instant::now()));
    for (name, end) in every_end() {
        let memory = memory_at(end);
        let phase = memory.exercise().phase().clone();
        let scores = memory.exercise().scores();
        let mut page = page_with_memory(memory);
        let shot = testkit::draw_fixed(&ctx, SIZES[1], Chrome::FLIGHT, |ui| {
            draw(ui, &t, &mut page, &st);
        });
        let has = |prefix: &str| shot.texts.iter().any(|d| d.text.starts_with(prefix));
        match &phase {
            Phase::Done(r) => {
                assert!(has(RESULT), "{name}: «{RESULT}»");
                for (n, v) in &r.scores {
                    assert!(find(&shot, &format!("{n}: {v}")).is_some(), "{name}: {n}");
                }
                if let Some(note) = r.note {
                    assert!(find(&shot, note).is_some(), "{name}: nota");
                }
            }
            Phase::Failed(f @ (Fail::Crash { .. } | Fail::OutOfBounds | Fail::Disarmed)) => {
                assert!(find(&shot, f.text()).is_some(), "{name}: {}", f.text());
                assert!(has(RESULT), "{name}: «{RESULT}»");
            }
            Phase::Failed(f) => {
                assert!(find(&shot, f.text()).is_some(), "{name}: {}", f.text());
                assert!(!has(RESULT), "{name}: la pausa non è un risultato");
            }
            Phase::Running { .. } => {
                assert!(has("Giudizio in corso"), "{name}");
                for (n, v) in &scores {
                    assert!(find(&shot, &format!("{n}: {v}")).is_some(), "{name}: {n}");
                }
            }
            Phase::WaitingMode { .. } => {
                assert!(find(&shot, "In attesa del modo richiesto").is_some())
            }
        }
    }
}

/// Un assetto scaduto toglie il drone e lascia l'ombra tratteggiata dell'ultima posizione
/// nota (anche con la posizione scaduta), con la ragione detta in parole; la posa non
/// inventa niente: senza casa, senza quota o senza assetto il drone non c'è.
#[test]
fn a_stale_attitude_removes_the_drone_and_leaves_the_last_known_shadow() {
    let now = Instant::now();
    let fresh_status = status_at(3.0, 4.0, 2.5, true, 2, now);
    let p = pose(&fresh_status);
    let drone = p.drone.unwrap_or_else(|| panic!("senza drone"));
    assert!((drone.pos.n - 3.0).abs() < 0.01 && (drone.pos.e - 4.0).abs() < 0.01);
    assert!((drone.pos.d + 2.5).abs() < 1e-4, "d = −quota");
    assert!(p.ghost.is_none() && p.hidden.is_none());
    // Assetto scaduto: niente drone, l'ombra a terra nell'ultima posizione.
    let mut stale = fresh_status.clone();
    stale.data.attitude = Att::Stale {
        age: Duration::from_millis(1440),
    };
    let p = pose(&stale);
    assert!(p.drone.is_none());
    let ghost = p.ghost.unwrap_or_else(|| panic!("senza ombra"));
    assert!((ghost.n - 3.0).abs() < 0.01 && (ghost.e - 4.0).abs() < 0.01 && ghost.d == 0.0);
    assert_eq!(p.hidden.as_deref(), Some("assetto scaduto da 1 s"));
    // Posizione scaduta: l'ultima nota, con la sua età.
    let mut last = fresh_status.clone();
    last.data.fix = Fix::Last {
        at: near_home(-2.0, 1.0),
        wall: std::time::SystemTime::now(),
        age: Duration::from_secs(12),
    };
    let p = pose(&last);
    assert!(p.drone.is_none() && p.pos.is_none());
    let ghost = p.ghost.unwrap_or_else(|| panic!("senza ombra"));
    assert!((ghost.n + 2.0).abs() < 0.01 && (ghost.e - 1.0).abs() < 0.01);
    assert_eq!(
        p.hidden.as_deref(),
        Some("posizione scaduta, ultima nota 12 s fa")
    );
    // Casa, quota e assetto non noti: niente drone, niente ombra inventata.
    let mut no_home = fresh_status.clone();
    no_home.data.home = None;
    let p = pose(&no_home);
    assert!(p.drone.is_none() && p.ghost.is_none());
    assert_eq!(p.hidden.as_deref(), Some("casa non nota"));
    let mut no_alt = fresh_status.clone();
    no_alt.data.rel_alt = None;
    let p = pose(&no_alt);
    assert!(p.drone.is_none());
    assert_eq!(p.hidden.as_deref(), Some("quota non nota"));
    assert!(p.ghost.is_some(), "la posizione si sa: l'ombra c'è");
    let mut missing = fresh_status.clone();
    missing.data.attitude = Att::Missing;
    assert_eq!(pose(&missing).hidden.as_deref(), Some("assetto non noto"));
    let mut none = fresh_status;
    none.data.fix = Fix::None;
    let p = pose(&none);
    assert!(p.ghost.is_none());
    assert_eq!(p.hidden.as_deref(), Some("posizione non nota"));

    // Disegnata: la nota in parole e il tratteggio vicino a dove cade l'ombra.
    let t = tokens(ThemeKind::Dark);
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let mut page = page_with_memory(Memory::default());
    let mut low = status_at(3.0, 4.0, 1.0, true, 2, now);
    low.data.attitude = stale.data.attitude;
    let st = simulated(low);
    let (out, placed) = page_frame(&ctx, &t, SIZES[1], &mut page, &st, Vec::new());
    let map = placed.map.unwrap_or_else(|| panic!("senza mappa"));
    let drawn = page
        .training
        .last()
        .unwrap_or_else(|| panic!("non disegnata"));
    assert!(drawn.pose.drone.is_none());
    let aspect = map.width() / map.height();
    let unit = crate::scene3d::project(&drawn.eye, aspect, P3::new(3.0, 4.0, 0.0))
        .unwrap_or_else(|| panic!("l'ombra non è in vista"));
    let centre = map.min + vec2(unit.x * map.width(), unit.y * map.height());
    let shot = testkit::shapes(&out.shapes);
    let dashes = shot
        .lines
        .iter()
        .filter(|[a, b]| {
            (a.to_vec2() - centre.to_vec2()).length() < 40.0 && (*a - *b).length() < 12.0
        })
        .count();
    assert!(
        dashes >= 8,
        "tratteggio: {dashes} segmenti vicino a {centre:?}"
    );
    assert!(
        shot.texts
            .iter()
            .any(|d| d.text == "Drone non visibile: assetto scaduto da 1 s"),
        "{:?}",
        shot.texts.iter().map(|d| &d.text).collect::<Vec<_>>()
    );
}

/// La posa viene dalla telemetria: la posizione in metri attorno a casa, la quota sopra
/// casa, e l'assetto dell'ultimo campione scorrevole; le eliche girano solo con
/// `Feed::props_spinning`.
#[test]
fn the_pose_follows_the_telemetry() {
    let now = Instant::now();
    let mut st = status_at(-3.0, 5.0, 1.2, true, 2, now);
    st.feed.props_spinning = true;
    let a = Attitude {
        roll: 0.3,
        pitch: -0.2,
        yaw: 1.0,
    };
    st.data.attitude = Att::Fresh {
        newest: a,
        drawn: a,
    };
    let drone = pose(&st).drone.unwrap_or_else(|| panic!("senza drone"));
    assert!((drone.pos.n + 3.0).abs() < 0.01 && (drone.pos.e - 5.0).abs() < 0.01);
    assert!(drone.props_spinning);
    let want = crate::drone::Att::from_euler(0.3, -0.2, 1.0);
    for (r, w) in drone.att.0.iter().zip(want.0) {
        for (x, y) in r.iter().zip(w) {
            assert!((x - y).abs() < 1e-6);
        }
    }
    st.feed.props_spinning = false;
    assert!(pose(&st).drone.is_some_and(|d| !d.props_spinning));
}

/// Il giudizio riceve un campione per ogni posizione arrivata; senza posizione per più
/// di `POSITION_STALE_S` la prova va in pausa e lo dice, e riprende con la posizione.
/// Dopo «Ricomincia» la posizione di prima non conta per `SETTLE`.
#[test]
fn the_exercise_is_fed_from_the_telemetry() {
    let t = tokens(ThemeKind::Dark);
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let start = Instant::now();
    let mut page = page_with_memory(Memory::default());
    let at = |ms: u64| start + Duration::from_millis(ms);
    let frame = |page: &mut Volo, st: Status| {
        page_frame(&ctx, &t, SIZES[1], page, &simulated(st), Vec::new());
    };
    // Una posizione in AltHold a terra: il giudizio parte.
    let mut st = status_at(0.0, 0.0, 0.0, true, 2, at(0));
    st.feed.position_at = Some(at(0));
    frame(&mut page, st);
    assert!(matches!(
        page.training.exercise().phase(),
        Phase::Running { .. }
    ));
    // Nessuna posizione per 3 secondi: pausa.
    for ms in (200..=3200).step_by(200) {
        let mut st = status_at(0.0, 0.0, 0.0, true, 2, at(ms));
        st.data.fix = Fix::None;
        frame(&mut page, st);
    }
    assert_eq!(
        page.training.exercise().phase(),
        &Phase::Failed(Fail::LinkStale)
    );
    // La posizione torna: la prova riprende.
    let mut st = status_at(0.0, 0.0, 0.0, true, 2, at(3400));
    st.feed.position_at = Some(at(3400));
    frame(&mut page, st);
    assert!(matches!(
        page.training.exercise().phase(),
        Phase::Running { .. }
    ));
    // Una nuova prova: per un secondo la posizione di prima non si guarda.
    page.training.begin(
        ExerciseId::TakeoffHover,
        DEFAULT_MODE,
        Environment::Field,
        at(3500),
    );
    let mut st = status_at(0.0, 0.0, 0.0, true, 2, at(3600));
    st.feed.position_at = Some(at(3600));
    frame(&mut page, st);
    assert!(matches!(
        page.training.exercise().phase(),
        Phase::WaitingMode { .. }
    ));
    let mut st = status_at(0.0, 0.0, 0.0, true, 2, at(4600));
    st.feed.position_at = Some(at(4600));
    frame(&mut page, st);
    assert!(matches!(
        page.training.exercise().phase(),
        Phase::Running { .. }
    ));
}

/// Il sorgente di `path` senza le righe di commento (i commenti possono nominare tutto).
fn code_of(path: &std::path::Path) -> String {
    let source = std::fs::read_to_string(path).unwrap_or_else(|e| panic!("{path:?}: {e}"));
    source
        .lines()
        .filter(|l| !l.trim_start().starts_with("//"))
        .collect::<Vec<_>>()
        .join("\n")
}

/// La pagina non manda niente al veicolo: la vista di addestramento si disegna con uno
/// `Status` costruito a mano, senza `Gcs`; tutto il sorgente di `training.rs` (non un
/// pezzo) non nomina né il collegamento né i suoi comandi; e le tre richieste al finto
/// (`set_sticks_flight`, `set_world`, `place_on_pad`) stanno solo in `simpanel.rs`: nessun
/// altro file di `pages/volo/` né la pagina stessa le nomina.
#[test]
fn the_page_sends_nothing_to_the_vehicle() {
    let t = tokens(ThemeKind::Dark);
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let st = simulated(status_at(1.0, 1.0, 2.0, false, 2, Instant::now()));
    let mut page = page_with_memory(Memory::default());
    let shot = testkit::draw_fixed(&ctx, SIZES[1], Chrome::FLIGHT, |ui| {
        draw(ui, &t, &mut page, &st);
    });
    assert!(find(&shot, &world_tag(Environment::Field)).is_some());
    let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("src/pages");
    let training = code_of(&dir.join("volo/training.rs"));
    assert!(training.lines().count() > 800, "letto tutto il file");
    for forbidden in ["Gcs", "Command::", ".send(", "gcs.", "MAVLink("] {
        assert!(
            !training.contains(forbidden),
            "training.rs nomina «{forbidden}»"
        );
    }
    let mut files = vec![dir.join("volo.rs")];
    let entries = std::fs::read_dir(dir.join("volo")).unwrap_or_else(|e| panic!("{e}"));
    for entry in entries.flatten() {
        let name = entry.file_name().to_string_lossy().into_owned();
        if name.ends_with(".rs") && name != "simpanel.rs" && name != "training_tests.rs" {
            files.push(entry.path());
        }
    }
    for expected in ["map.rs", "training.rs"] {
        assert!(
            files.iter().any(|f| f.ends_with(expected)),
            "{expected} non è fra i file scansionati: {files:?}"
        );
    }
    for file in files {
        let code = code_of(&file);
        for request in ["set_sticks_flight", "set_world", "place_on_pad"] {
            assert!(!code.contains(request), "{file:?} nomina «{request}»");
        }
    }
}

/// Le scelte della pagina arrivano al finto e non al collegamento: la prima volta
/// accende il volo con le levette e dà il mondo; la richiesta del pilota rimette il finto
/// sulla piazzola (da disarmato) e fa ripartire il giudizio; da armato la richiesta cade
/// e la prova resta; lasciata la vista spegne quello che ha acceso, una volta sola. Lo
/// stato del finto si legge con gli accessori di sola lettura, non dal flag della memoria.
#[test]
fn the_requests_reach_the_fake_and_leaving_turns_the_hooks_off() {
    let listen = std::net::SocketAddr::from(([127, 0, 0, 1], 9));
    let fake = armed_stays_fake(listen);
    let now = Instant::now();
    let mut memory = memory_at(End::Running);
    assert!(!memory.hooked() && !fake.sticks_flight() && !fake.has_world());
    simpanel::drive_training(&fake, &mut memory, now);
    assert!(memory.hooked() && fake.sticks_flight() && fake.has_world());
    // Armato: la piazzola è rifiutata, la prova in corso resta.
    fake.set_armed(true);
    memory.request_for_tests(pick(ExerciseId::Slalom));
    simpanel::drive_training(&fake, &mut memory, now);
    assert_eq!(memory.id(), ExerciseId::TakeoffHover, "armato: non cambia");
    assert!(matches!(memory.exercise().phase(), Phase::Running { .. }));
    // Disarmato: la richiesta passa, un giudizio nuovo nel mondo nuovo.
    fake.set_armed(false);
    memory.request_for_tests(pick(ExerciseId::Slalom));
    simpanel::drive_training(&fake, &mut memory, now);
    assert_eq!(memory.id(), ExerciseId::Slalom);
    assert!(matches!(
        memory.exercise().phase(),
        Phase::WaitingMode { .. }
    ));
    assert_eq!(
        memory.world(),
        &world_in(Environment::Field, ExerciseId::Slalom)
    );
    assert!(fake.has_world());
    simpanel::release_training(&fake, &mut memory);
    assert!(!memory.hooked() && !fake.sticks_flight() && !fake.has_world());
    // Lasciata una seconda volta, niente da spegnere.
    simpanel::release_training(&fake, &mut memory);
    assert!(!memory.hooked() && !fake.sticks_flight());
    fake.stop();
}

/// Il giro della pagina come lo fa il guscio (`Page::poll` con il runtime vero, senza
/// scheda video: `wgpu_render_state()` è `None`), con `sim` come simulatore.
fn poll_page(page: &mut Volo, sim: Option<&gc_core::sim::FakeVehicle>) {
    let gcs = gc_core::link::Gcs::start(Box::new(|| {}));
    let (pilot, _stepper) = crate::banner::tests::stepped_pilot();
    let status = pilot.status();
    let cx = crate::pages::PollCx {
        gcs: &gcs,
        meta: gc_core::params::meta::MetaDb::embedded(),
        sim,
        esc: &crate::pages::EscStore::load(None),
        window: &eframe::Frame::_new_kittest(),
        pilot: &pilot,
        pilot_status: &status,
        now: std::time::Instant::now(),
        wall: std::time::SystemTime::now(),
    };
    crate::pages::Page::poll(page, &cx);
}

/// Il cablaggio della pagina: le richieste partono solo nei giri in cui la vista si è
/// disegnata (`serve_training`, chiamata da `Page::ui` subito dopo `draw`; `Page::ui`
/// intero non si prova qui perché chiede un collegamento vero, e il disegno passa da
/// `page_frame`), e quando la vista è lasciata (un giro di `Page::poll` senza disegno)
/// il finto torna com'era; senza il finto la memoria riparte da capo. Si legge il finto,
/// non la memoria.
#[test]
fn the_page_turns_the_fake_on_when_shown_and_off_when_left() {
    let listen = std::net::SocketAddr::from(([127, 0, 0, 1], 9));
    let fake = gc_core::sim::FakeVehicle::with_params(listen, Vec::new());
    let t = tokens(ThemeKind::Dark);
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let st = simulated(status_at(1.0, 1.0, 2.0, false, 2, Instant::now()));
    let now = Instant::now();
    let on = |fake: &gc_core::sim::FakeVehicle| fake.sticks_flight() && fake.has_world();
    let off = |fake: &gc_core::sim::FakeVehicle| !fake.sticks_flight() && !fake.has_world();
    let mut page = page_with_memory(Memory::default());
    // Senza un quadro con la vista niente parte (la cornice troppo piccola, la finestra a icona).
    poll_page(&mut page, Some(&fake));
    page.serve_training(Some(&fake), now);
    assert!(off(&fake) && !page.training.hooked());
    // Il giro con il disegno della vista: il finto ha le levette e il mondo.
    poll_page(&mut page, Some(&fake));
    page_frame(&ctx, &t, SIZES[1], &mut page, &st, Vec::new());
    page.serve_training(Some(&fake), now);
    assert!(on(&fake));
    // Il giro dopo si disegna ancora: resta acceso. Poi un giro senza disegno: spento.
    poll_page(&mut page, Some(&fake));
    page_frame(&ctx, &t, SIZES[1], &mut page, &st, Vec::new());
    page.serve_training(Some(&fake), now);
    assert!(on(&fake));
    poll_page(&mut page, Some(&fake));
    page.serve_training(Some(&fake), now);
    assert!(on(&fake), "il giro dopo l'ultimo disegno non libera ancora");
    poll_page(&mut page, Some(&fake));
    assert!(off(&fake) && !page.training.hooked(), "vista lasciata");
    // Tornata la vista, si riaccende.
    poll_page(&mut page, Some(&fake));
    page_frame(&ctx, &t, SIZES[1], &mut page, &st, Vec::new());
    page.serve_training(Some(&fake), now);
    assert!(on(&fake));
    // Un altro collegamento al posto del finto: la memoria riparte da capo.
    poll_page(&mut page, None);
    poll_page(&mut page, None);
    assert!(!page.training.hooked());
    fake.stop();
}

/// La freccia verso la prossima meta c'è quando la meta non si vede (per ogni esercizio
/// e ogni telecamera: sul bordo della vista, dalla parte di `direction`, mai sopra una
/// scritta) e non c'è quando si vede, a prova chiusa o senza prossima meta.
#[test]
fn the_arrow_points_at_the_next_target_only_when_it_is_out_of_view() {
    let t = tokens(ThemeKind::Dark);
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let st = simulated(status_at(0.0, 0.0, 2.0, false, 2, Instant::now()));
    let (mut with_arrow, mut without) = (0, 0);
    for id in syllabus() {
        for view in View::ALL {
            let world = world_in(Environment::Field, *id);
            let mut page = page_with_memory(
                Memory::default()
                    .with_exercise(*id, Exercise::new(*id, &world))
                    .with_view(view),
            );
            let (out, placed) = page_frame(&ctx, &t, SIZES[1], &mut page, &st, Vec::new());
            let map = placed.map.unwrap_or_else(|| panic!("senza mappa"));
            let drawn = page
                .training
                .last()
                .unwrap_or_else(|| panic!("non disegnata"))
                .clone();
            let arrows = arrow_polygons(&out, t.train_next);
            let case = format!("{id:?}, {view:?}");
            let Some(next) = drawn.route_next else {
                assert!(arrows.is_empty(), "{case}: freccia senza meta");
                continue;
            };
            let target = P3::new(next[0], next[1], 0.0);
            let aspect = map.width() / map.height();
            let seen = crate::scene3d::project(&drawn.eye, aspect, target)
                .is_some_and(|u| (0.0..=1.0).contains(&u.x) && (0.0..=1.0).contains(&u.y));
            if seen {
                assert!(arrows.is_empty(), "{case}: freccia con la meta in vista");
                without += 1;
                continue;
            }
            let Some(dir) = crate::scene3d::direction(&drawn.eye, target) else {
                continue;
            };
            assert_eq!(arrows.len(), 1, "{case}: una freccia");
            let bounds = arrows[0];
            assert!(
                map.shrink(4.0).contains_rect(bounds),
                "{case}: fuori dalla mappa"
            );
            let along = (bounds.center() - map.center()).dot(dir);
            assert!(along > 0.0, "{case}: dalla parte sbagliata");
            let shot = testkit::shapes(&out.shapes);
            assert!(
                !shot.texts.iter().any(|d| d.rect.intersects(bounds)),
                "{case}: sopra una scritta"
            );
            with_arrow += 1;
        }
    }
    assert!(
        with_arrow > 0 && without > 0,
        "{with_arrow} con, {without} senza"
    );
    // A prova chiusa nessuna meta, nessuna freccia.
    let mut page = page_with_memory(memory_at(End::Done));
    let (out, _) = page_frame(&ctx, &t, SIZES[1], &mut page, &st, Vec::new());
    assert!(arrow_polygons(&out, t.train_next).is_empty());
}

/// I riquadri dei triangoli pieni del colore `fill` di un quadro (la freccia).
fn arrow_polygons(out: &egui::FullOutput, fill: egui::Color32) -> Vec<Rect> {
    fn walk(shape: &Shape, fill: egui::Color32, found: &mut Vec<Rect>) {
        match shape {
            Shape::Vec(v) => v.iter().for_each(|s| walk(s, fill, found)),
            Shape::Path(p) if p.fill == fill && p.points.len() == 3 => {
                found.push(Rect::from_points(&p.points));
            }
            _ => {}
        }
    }
    let mut found = Vec::new();
    for c in &out.shapes {
        walk(&c.shape, fill, &mut found);
    }
    found
}

/// Dove cadono i centri del testo `what` in un quadro della pagina senza guscio, nell'ordine
/// di disegno (con un selettore aperto la voce corrente è anche il suo pulsante: due).
fn texts_at(
    ctx: &egui::Context,
    t: &Tokens,
    page: &mut Volo,
    st: &Status,
    what: &str,
) -> Vec<egui::Pos2> {
    let (out, _) = page_frame(ctx, t, SIZES[1], page, &simulated(st.clone()), Vec::new());
    let shot = testkit::shapes(&out.shapes);
    let squeeze = |s: &str| s.split_whitespace().collect::<String>();
    shot.texts
        .iter()
        .filter(|d| squeeze(&d.text) == squeeze(what))
        .map(|d| d.rect.center())
        .collect()
}

/// Dove cade il centro del testo `what`, la prima volta che compare.
fn text_at(
    ctx: &egui::Context,
    t: &Tokens,
    page: &mut Volo,
    st: &Status,
    what: &str,
) -> Option<egui::Pos2> {
    texts_at(ctx, t, page, st, what).first().copied()
}

/// Un clic nel punto `at`, e qualche quadro per lasciare finire le animazioni.
fn press(ctx: &egui::Context, t: &Tokens, page: &mut Volo, st: &Status, at: egui::Pos2) {
    let button = |pressed| egui::Event::PointerButton {
        pos: at,
        button: egui::PointerButton::Primary,
        pressed,
        modifiers: Default::default(),
    };
    let events = vec![egui::Event::PointerMoved(at), button(true), button(false)];
    page_frame(ctx, t, SIZES[1], page, &simulated(st.clone()), events);
    for _ in 0..3 {
        page_frame(ctx, t, SIZES[1], page, &simulated(st.clone()), Vec::new());
    }
}

/// Apre il selettore che mostra `current` e sceglie la voce `item`: `None` se il
/// selettore non si apre (spento) o la voce non c'è. La richiesta che ne viene si legge
/// da `take_pick`.
fn choose(
    ctx: &egui::Context,
    t: &Tokens,
    page: &mut Volo,
    st: &Status,
    (current, item): (&str, &str),
) -> Option<()> {
    let combo = text_at(ctx, t, page, st, current)?;
    press(ctx, t, page, st, combo);
    // La voce è l'ultima a comparire: se è la corrente, prima c'è il pulsante del selettore.
    let entry = texts_at(ctx, t, page, st, item).last().copied()?;
    press(ctx, t, page, st, entry);
    Some(())
}

/// La telecamera scelta si cambia dal selettore (anche da armati) e cambia l'occhio
/// (stacco voluto); le voci ci sono tutte e tre.
#[test]
fn the_view_is_chosen_from_the_menu() {
    let t = tokens(ThemeKind::Dark);
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    for armed in [false, true] {
        let st = status_at(3.0, 0.0, 2.0, armed, 2, Instant::now());
        let mut page = page_with_memory(Memory::default());
        let mut eyes = vec![page_frame_eye(&ctx, &t, &mut page, &st)];
        let mut names = vec![View::Pilot.name()];
        for next in [View::Chase, View::Top] {
            let current = names[names.len() - 1];
            assert!(
                choose(&ctx, &t, &mut page, &st, (current, next.name())).is_some(),
                "armato {armed}: {current} → {}",
                next.name()
            );
            assert_eq!(page.training.chosen_view(), next, "armato {armed}");
            eyes.push(page_frame_eye(&ctx, &t, &mut page, &st));
            names.push(next.name());
        }
        assert!(
            eyes[0] != eyes[1] && eyes[1] != eyes[2] && eyes[0] != eyes[2],
            "armato {armed}: {eyes:?}"
        );
        assert_eq!(
            page.training.take_pick(),
            None,
            "la vista non chiede al finto"
        );
    }
}

/// Col mouse sulla scena: trascinare col tasto sinistro gira l'occhio attorno al drone
/// alla stessa distanza, la rotella stringe il campo visivo, il doppio clic torna alla
/// telecamera, e la telecamera nuova riparte senza lo sguardo del mouse.
#[test]
fn the_mouse_turns_and_zooms_the_scene() {
    let t = tokens(ThemeKind::Dark);
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let st = status_at(3.0, 0.0, 2.0, false, 2, Instant::now());
    let mut page = page_with_memory(Memory::default().with_view(View::Chase));
    let (_, placed) = frame_of(&ctx, &t, SIZES[1], &mut page, &st, Vec::new());
    let scene = placed.map.unwrap_or_else(|| panic!("scena"));
    let plain = page_frame_eye(&ctx, &t, &mut page, &st);
    let at = scene.center();
    let button = |pos, pressed| egui::Event::PointerButton {
        pos,
        button: egui::PointerButton::Primary,
        pressed,
        modifiers: Default::default(),
    };
    let to = at + vec2(120.0, -40.0);
    for events in [
        vec![egui::Event::PointerMoved(at), button(at, true)],
        vec![egui::Event::PointerMoved(at + vec2(60.0, -20.0))],
        vec![egui::Event::PointerMoved(to)],
        vec![button(to, false)],
    ] {
        frame_of(&ctx, &t, SIZES[1], &mut page, &st, events);
    }
    let turned = page_frame_eye(&ctx, &t, &mut page, &st);
    let span = |e: &gc_core::training::camera::Eye| {
        let (n, e2, d) = (
            e.pos.n - e.target.n,
            e.pos.e - e.target.e,
            e.pos.d - e.target.d,
        );
        (n * n + e2 * e2 + d * d).sqrt()
    };
    assert!(turned.pos != plain.pos, "{plain:?} → {turned:?}");
    assert!(
        (span(&turned) - span(&plain)).abs() < 0.05,
        "{plain:?} → {turned:?}"
    );
    let wheel = egui::Event::MouseWheel {
        unit: egui::MouseWheelUnit::Line,
        delta: vec2(0.0, 1.0),
        phase: egui::TouchPhase::Move,
        source: egui::MouseWheelSource::Unknown,
        modifiers: egui::Modifiers::NONE,
    };
    frame_of(
        &ctx,
        &t,
        SIZES[1],
        &mut page,
        &st,
        vec![egui::Event::PointerMoved(to), wheel],
    );
    let zoomed = page_frame_eye(&ctx, &t, &mut page, &st);
    assert!(zoomed.vfov_deg < turned.vfov_deg, "{turned:?} → {zoomed:?}");
    for _ in 0..2 {
        frame_of(
            &ctx,
            &t,
            SIZES[1],
            &mut page,
            &st,
            vec![button(to, true), button(to, false)],
        );
    }
    let back = page_frame_eye(&ctx, &t, &mut page, &st);
    assert!(
        (back.pos.n - plain.pos.n).abs() < 0.05,
        "{plain:?} → {back:?}"
    );
    assert!(
        (back.vfov_deg - plain.vfov_deg).abs() < 0.05,
        "{plain:?} → {back:?}"
    );
    assert_eq!(
        page.training.take_pick(),
        None,
        "il mouse non chiede al finto"
    );
}

/// Un quadro e l'occhio che ha usato.
fn page_frame_eye(
    ctx: &egui::Context,
    t: &Tokens,
    page: &mut Volo,
    st: &Status,
) -> gc_core::training::camera::Eye {
    page_frame(ctx, t, SIZES[1], page, &simulated(st.clone()), Vec::new());
    page.training
        .last()
        .map(|d| d.eye)
        .unwrap_or_else(|| panic!("non disegnata"))
}

/// I selettori dell'esercizio e del modo chiedono al finto solo da disarmati: con la
/// scheda armata o con l'armamento non noto sono spenti (non si aprono, niente richiesta),
/// da disarmati la voce scelta dà la richiesta con l'esercizio e il modo giusti.
#[test]
fn the_exercise_and_mode_menus_ask_only_when_disarmed() {
    let t = tokens(ThemeKind::Dark);
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let now = Instant::now();
    let other = syllabus()[1];
    let first = syllabus()[0];
    let mut unknown = status_at(0.0, 0.0, 0.0, false, 2, now);
    unknown.data.armed = None;
    for (name, st) in [
        ("armato", status_at(0.0, 0.0, 0.0, true, 2, now)),
        ("armamento non noto", unknown),
    ] {
        let mut page = page_with_memory(Memory::default());
        assert_eq!(
            choose(&ctx, &t, &mut page, &st, (first.title(), other.title())),
            None,
            "{name}: l'esercizio"
        );
        assert_eq!(page.training.take_pick(), None, "{name}");
        assert_eq!(
            choose(
                &ctx,
                &t,
                &mut page,
                &st,
                ("Modo: AltHold", "Modo: Stabilize")
            ),
            None,
            "{name}: il modo"
        );
        assert_eq!(page.training.take_pick(), None, "{name}");
    }
    let st = status_at(0.0, 0.0, 0.0, false, 2, now);
    let mut page = page_with_memory(Memory::default());
    assert!(choose(&ctx, &t, &mut page, &st, (first.title(), other.title())).is_some());
    assert_eq!(
        page.training.take_pick(),
        Some(Pick {
            id: other,
            mode: DEFAULT_MODE,
            env: Environment::Field
        })
    );
    let mut page = page_with_memory(Memory::default());
    assert!(choose(
        &ctx,
        &t,
        &mut page,
        &st,
        ("Modo: AltHold", "Modo: Stabilize")
    )
    .is_some());
    assert_eq!(
        page.training.take_pick(),
        Some(Pick {
            id: first,
            mode: MODE_STABILIZE,
            env: Environment::Field
        })
    );
    // La stessa voce che c'è già non chiede niente: né il modo né l'esercizio.
    let mut page = page_with_memory(Memory::default());
    assert!(choose(&ctx, &t, &mut page, &st, ("Modo: AltHold", "Modo: AltHold")).is_some());
    assert_eq!(page.training.take_pick(), None, "stesso modo");
    assert!(choose(&ctx, &t, &mut page, &st, (first.title(), first.title())).is_some());
    assert_eq!(page.training.take_pick(), None, "stesso esercizio");
}

/// Il selettore dell'ambiente chiede solo da disarmati (da armati o con l'armamento non
/// noto è spento, e la ragione è scritta: «Disarma prima di ricominciare» o «Armamento non
/// noto: non si ricomincia»); chiede l'ambiente con lo stesso esercizio e lo stesso modo;
/// la stessa voce che c'è già non chiede niente. Vale per tutti e sette gli esercizi.
#[test]
fn the_environment_menu_asks_only_when_disarmed() {
    let t = tokens(ThemeKind::Dark);
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let now = Instant::now();
    let (field, garden) = (
        environment_label(Environment::Field),
        environment_label(Environment::Garden),
    );
    let mut unknown = status_at(0.0, 0.0, 0.0, false, 2, now);
    unknown.data.armed = None;
    for (name, st, why) in [
        (
            "armato",
            status_at(0.0, 0.0, 0.0, true, 2, now),
            DISARM_FIRST,
        ),
        ("armamento non noto", unknown, ARMED_UNKNOWN),
    ] {
        let mut page = page_with_memory(Memory::default());
        assert_eq!(
            choose(&ctx, &t, &mut page, &st, (&field, &garden)),
            None,
            "{name}"
        );
        assert_eq!(page.training.take_pick(), None, "{name}");
        // Il selettore resta visibile, e la ragione è scritta a parole.
        let shown = words(&ctx, &t, &mut page, &st);
        assert!(shown.contains(&field), "{name}: il selettore resta");
        assert!(shown.contains(&why.to_string()), "{name}: la ragione");
    }
    let st = status_at(0.0, 0.0, 0.0, false, 2, now);
    for id in syllabus() {
        let mut page = page_with_memory(
            Memory::default()
                .with_exercise(*id, Exercise::new(*id, &world_in(Environment::Field, *id))),
        );
        assert!(choose(&ctx, &t, &mut page, &st, (&field, &garden)).is_some());
        assert_eq!(
            page.training.take_pick(),
            Some(Pick {
                id: *id,
                mode: DEFAULT_MODE,
                env: Environment::Garden
            }),
            "{id:?}"
        );
    }
    let mut page = page_with_memory(Memory::default());
    assert!(choose(&ctx, &t, &mut page, &st, (&field, &field)).is_some());
    assert_eq!(page.training.take_pick(), None, "lo stesso ambiente");
}

/// La scelta dell'ambiente arriva al finto e al giudizio insieme: il mondo del finto è
/// quello dell'ambiente scelto (con i solidi del giardino), la prova riparte da capo nel
/// mondo nuovo e il selettore dice il nuovo ambiente; da armato la piazzola è rifiutata e
/// non cambia niente (né il mondo né l'ambiente); l'esercizio e il modo restano. Per tutti
/// e sette gli esercizi il mondo del finto e quello del giudizio sono lo stesso.
#[test]
fn the_chosen_environment_reaches_the_fake_and_the_judge() {
    let listen = std::net::SocketAddr::from(([127, 0, 0, 1], 9));
    let fake = armed_stays_fake(listen);
    let now = Instant::now();
    let mut memory = memory_at(End::Running);
    simpanel::drive_training(&fake, &mut memory, now);
    assert_eq!(memory.env(), Environment::Field);
    let garden_pick = |id| Pick {
        id,
        mode: DEFAULT_MODE,
        env: Environment::Garden,
    };
    // Armato: rifiutato, tutto com'era.
    fake.set_armed(true);
    memory.request_for_tests(garden_pick(ExerciseId::TakeoffHover));
    simpanel::drive_training(&fake, &mut memory, now);
    assert_eq!(memory.env(), Environment::Field, "armato");
    assert_eq!(
        memory.world(),
        &world_in(Environment::Field, ExerciseId::TakeoffHover)
    );
    assert!(matches!(memory.exercise().phase(), Phase::Running { .. }));
    // Disarmato: passa, per ogni esercizio.
    fake.set_armed(false);
    for id in syllabus() {
        memory.request_for_tests(garden_pick(*id));
        simpanel::drive_training(&fake, &mut memory, now);
        assert_eq!((memory.id(), memory.env()), (*id, Environment::Garden));
        assert_eq!(
            memory.world(),
            &world_in(Environment::Garden, *id),
            "{id:?}"
        );
        assert_eq!(memory.world().bound_half, gc_core::training::GARDEN_HALF_M);
        assert!(matches!(
            memory.exercise().phase(),
            Phase::WaitingMode { .. }
        ));
        assert!(fake.has_world());
    }
    // Tornare al Campo rimette il mondo di prima.
    memory.request_for_tests(pick(ExerciseId::Gates));
    simpanel::drive_training(&fake, &mut memory, now);
    assert_eq!(memory.env(), Environment::Field);
    assert_eq!(
        memory.world(),
        &world_in(Environment::Field, ExerciseId::Gates)
    );
    fake.stop();
}

/// L'ambiente si salva con le altre preferenze: la pagina riparte da quello salvato, e
/// quello scelto passa alle preferenze (che il loro thread scrive); senza niente di
/// salvato è il Campo. Nelle prove le preferenze stanno in memoria, mai in `%APPDATA%`.
#[test]
fn the_environment_is_kept_in_the_preferences() {
    let t = tokens(ThemeKind::Dark);
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let st = simulated(status_at(0.0, 0.0, 0.0, false, 2, Instant::now()));
    let page = super::tests::with_prefs(gc_core::flight::prefs::FlightPrefs::default());
    assert_eq!(page.training.env(), Environment::Field, "di fabbrica");
    let saved = gc_core::flight::prefs::FlightPrefs {
        training_env: Environment::Garden,
        ..Default::default()
    };
    let mut page = super::tests::with_prefs(saved).with_gpu(Ok(()));
    assert_eq!(page.training.env(), Environment::Garden, "salvato");
    assert_eq!(
        page.training.world(),
        &world_in(Environment::Garden, syllabus()[0])
    );
    // Un quadro non cambia quello che c'è; scegliendo il Campo le preferenze lo dicono.
    page_frame(&ctx, &t, SIZES[1], &mut page, &st, Vec::new());
    assert_eq!(page.prefs.current.training_env, Environment::Garden);
    page.training.request_for_tests(pick(syllabus()[0]));
    let listen = std::net::SocketAddr::from(([127, 0, 0, 1], 9));
    let fake = armed_stays_fake(listen);
    simpanel::drive_training(&fake, &mut page.training, Instant::now());
    fake.stop();
    page_frame(&ctx, &t, SIZES[1], &mut page, &st, Vec::new());
    assert_eq!(page.training.env(), Environment::Field);
    assert_eq!(page.prefs.current.training_env, Environment::Field);
}

/// Un veicolo finto che resta armato senza un flusso MANUAL_CONTROL: con `FS_THR_ENABLE`
/// di fabbrica un modello armato senza flusso va in failsafe radio e a terra si disarma
/// da solo al primo giro del finto (`FakeVehicle::set_armed`), e la prova leggerebbe lo
/// stato prima o dopo quel giro a seconda del carico.
fn armed_stays_fake(listen: std::net::SocketAddr) -> gc_core::sim::FakeVehicle {
    gc_core::sim::FakeVehicle::with_params(listen, vec![("FS_THR_ENABLE".to_string(), 0.0)])
}

/// Il modo scelto vale da quando il finto è sulla piazzola: la richiesta del selettore
/// passa da `drive_training`, che dà il giudizio nuovo nel modo nuovo («Modo richiesto:
/// Stabilize» sullo schermo) e lo tiene con «Ricomincia»; una piazzola rifiutata non lo
/// cambia.
#[test]
fn the_chosen_mode_starts_the_trial_in_that_mode() {
    let listen = std::net::SocketAddr::from(([127, 0, 0, 1], 9));
    let fake = armed_stays_fake(listen);
    let t = tokens(ThemeKind::Dark);
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let now = Instant::now();
    let st = status_at(0.0, 0.0, 0.0, false, 2, now);
    let mut page = page_with_memory(Memory::default());
    assert!(choose(
        &ctx,
        &t,
        &mut page,
        &st,
        ("Modo: AltHold", "Modo: AltHold e Loiter")
    )
    .is_some());
    assert_eq!(page.training.want(), DEFAULT_MODE, "prima della piazzola");
    // Da armato la piazzola è rifiutata: il modo resta quello di prima.
    let asked = page
        .training
        .take_pick()
        .unwrap_or_else(|| panic!("richiesta"));
    assert_eq!(asked.mode, MODE_LOITER);
    fake.set_armed(true);
    page.training.request_for_tests(asked);
    simpanel::drive_training(&fake, &mut page.training, now);
    assert_eq!(page.training.want(), DEFAULT_MODE, "piazzola rifiutata");
    // Da disarmato il giudizio riparte nel modo scelto.
    fake.set_armed(false);
    page.training.request_for_tests(asked);
    simpanel::drive_training(&fake, &mut page.training, now);
    assert_eq!(page.training.want(), MODE_LOITER);
    assert!(matches!(
        page.training.exercise().phase(),
        Phase::WaitingMode { want: MODE_LOITER }
    ));
    let words = words(&ctx, &t, &mut page, &st);
    assert!(
        words
            .iter()
            .any(|w| w.starts_with("Modo richiesto: AltHold e Loiter")),
        "{words:?}"
    );
    // «Ricomincia» tiene il modo.
    assert_eq!(
        click_on(&ctx, &t, &mut page, &st, RESTART),
        Some(Pick {
            id: asked.id,
            mode: MODE_LOITER,
            env: Environment::Field
        })
    );
    fake.stop();
}

/// «X avanti» sta accanto alla punta del muso quando il drone è abbastanza grande sullo
/// schermo (la punta lontana almeno due raggi di freccia dal centro) e c'è un posto
/// libero; mai sopra un'altra scritta (lo garantisce `check_overlay` dello `sweep`).
#[test]
fn the_nose_label_sits_by_the_nose_tip_when_the_drone_is_big_enough() {
    let t = tokens(ThemeKind::Dark);
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let (mut with, mut without) = (0, 0);
    for view in View::ALL {
        for quarter in 0_u8..4 {
            let mut st = status_at(1.0, 0.0, 1.0, false, 2, Instant::now());
            let a = Attitude {
                roll: 0.0,
                pitch: 0.0,
                yaw: f32::from(quarter) * std::f32::consts::FRAC_PI_2,
            };
            st.data.attitude = Att::Fresh {
                newest: a,
                drawn: a,
            };
            let st = simulated(st);
            let case = format!("{view:?}, muso a {} gradi", u32::from(quarter) * 90);
            let mut page = page_with_memory(Memory::default().with_view(view));
            let (out, placed) = page_frame(&ctx, &t, SIZES[1], &mut page, &st, Vec::new());
            let map = placed.map.unwrap_or_else(|| panic!("senza mappa"));
            let drawn = page
                .training
                .last()
                .unwrap_or_else(|| panic!("non disegnata"));
            let drone = drawn
                .pose
                .drone
                .unwrap_or_else(|| panic!("{case}: senza drone"));
            let aspect = map.width() / map.height();
            let screen = |p: P3| {
                crate::scene3d::project(&drawn.eye, aspect, p)
                    .map(|u| map.min + vec2(u.x * map.width(), u.y * map.height()))
            };
            let nose = drone.att.apply([
                gc_core::figure::AXIS_TIPS[0][0] * gc_core::figure::UNIT_M,
                0.0,
                0.0,
            ]);
            let tip = P3::new(
                drone.pos.n + nose[0],
                drone.pos.e + nose[1],
                drone.pos.d + nose[2],
            );
            let (centre, tip) = (
                screen(drone.pos).unwrap_or_else(|| panic!("{case}: drone fuori")),
                screen(tip).unwrap_or_else(|| panic!("{case}: muso fuori")),
            );
            let shot = testkit::shapes(&out.shapes);
            // La quota accanto al drone (1 m sopra casa) c'è, vicino al suo centro.
            let quota = shot.texts.iter().find(|d| d.text == "1,0 m");
            let quota = quota.unwrap_or_else(|| panic!("{case}: senza la quota"));
            assert!(
                quota.rect.expand(40.0).contains(centre),
                "{case}: quota lontana"
            );
            let label = shot.texts.iter().find(|d| d.text == "X avanti");
            if (tip - centre).length() >= NOSE_MIN {
                let label = label.unwrap_or_else(|| panic!("{case}: manca l'etichetta"));
                assert!(
                    label.rect.expand(40.0).contains(tip),
                    "{case}: lontana dal muso"
                );
                // Mai sopra il corpo del drone: il punto dell'etichetta più vicino al centro
                // sta fuori dal disco di raggio `body_radius`.
                let near = label.rect.clamp(centre);
                let reach = body_radius((tip - centre).length());
                assert!(
                    (near - centre).length() >= reach,
                    "{case}: l'etichetta {:?} copre il drone ({reach} attorno a {centre:?})",
                    label.rect
                );
                with += 1;
            } else {
                assert!(label.is_none(), "{case}: drone piccolo con l'etichetta");
                without += 1;
            }
        }
    }
    assert!(with > 0 && without > 0, "{with} con, {without} senza");
}

/// I segmenti di linea del colore `color` di un quadro (la croce dell'urto).
fn segments(out: &egui::FullOutput, color: egui::Color32) -> Vec<[egui::Pos2; 2]> {
    fn walk(shape: &Shape, color: egui::Color32, found: &mut Vec<[egui::Pos2; 2]>) {
        match shape {
            Shape::Vec(v) => v.iter().for_each(|s| walk(s, color, found)),
            Shape::LineSegment { points, stroke } if stroke.color == color => found.push(*points),
            _ => {}
        }
    }
    let mut found = Vec::new();
    for c in &out.shapes {
        walk(&c.shape, color, &mut found);
    }
    found
}

/// Il punto dell'urto è una croce (due segmenti) sulla scena, e lo stato lo dice in
/// parole; l'esercizio finito riporta quanto fa la prova nel conto della sessione:
/// due prove finite di fila sono «prova 1» e «prova 2».
#[test]
fn the_crash_is_a_cross_and_the_session_counts_the_trials() {
    let t = tokens(ThemeKind::Dark);
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let st = simulated(status_at(0.5, 0.5, 0.3, false, 2, Instant::now()));
    let mut page = page_with_memory(memory_at(End::Crash));
    let (out, placed) = page_frame(&ctx, &t, SIZES[1], &mut page, &st, Vec::new());
    let map = placed.map.unwrap_or_else(|| panic!("senza mappa"));
    let drawn = page
        .training
        .last()
        .unwrap_or_else(|| panic!("non disegnata"));
    let Phase::Failed(Fail::Crash { at }) = drawn.phase else {
        panic!("{:?}", drawn.phase);
    };
    let aspect = map.width() / map.height();
    let u = crate::scene3d::project(&drawn.eye, aspect, at)
        .unwrap_or_else(|| panic!("l'urto non è in vista"));
    let p = map.min + vec2(u.x * map.width(), u.y * map.height());
    let shot = testkit::shapes(&out.shapes);
    let arms: Vec<_> = segments(&out, t.bad)
        .into_iter()
        .filter(|[a, b]| ((a.to_vec2() + b.to_vec2()) / 2.0 - p.to_vec2()).length() < 1.0)
        .collect();
    assert_eq!(arms.len(), 2, "i due tratti della croce in {p:?}");
    let state = state_of(&t, &drawn.phase).2;
    assert!(
        shot.texts.iter().any(|d| d.text == state),
        "manca «{state}»"
    );
    // Il conto della sessione: «prova 1», poi, ricominciata e finita di nuovo, «prova 2».
    let has =
        |page: &mut Volo, what: &str| words(&ctx, &t, page, &st).iter().any(|w| w.contains(what));
    let mut page = page_with_memory(memory_at(End::Done));
    assert!(has(&mut page, "(prova 1 in questa sessione)"));
    let (id, ex) = flown(End::Done);
    let mut memory = std::mem::take(&mut page.training);
    memory.begin(
        id,
        DEFAULT_MODE,
        Environment::Field,
        st.feed.now - Duration::from_secs(5),
    );
    page.training = memory.with_exercise(id, ex);
    assert!(has(&mut page, "(prova 2 in questa sessione)"));
}

// ---- Il figurino del joypad ----

/// Il joypad dell'utente nelle prove: gesti di fabbrica e una mappa delle levette non
/// di fabbrica (beccheggio e rollio a destra, salita e imbardata a sinistra, tutti e
/// quattro invertiti sull'asse verticale come i joypad veri).
fn pad_facts() -> std::sync::Arc<PadFacts> {
    use gc_core::pilot::config::PadConfig;
    use gc_core::pilot::shaping::{AxisMap, AxisSource};
    use gc_core::pilot::PadAxis;
    let cfg = PadConfig::defaults("g", "n");
    let src = |axis, invert| AxisSource { axis, invert };
    std::sync::Arc::new(PadFacts {
        axis_map: Some(AxisMap {
            pitch: src(PadAxis::RightY, true),
            roll: src(PadAxis::RightX, false),
            climb: src(PadAxis::LeftY, true),
            yaw: src(PadAxis::LeftX, false),
        }),
        buttons: Some(cfg.buttons),
        style: Some(gc_core::pilot::PadStyle::Xbox),
        usage: super::advice::PadUse::Flight,
        arm_blocker: None,
    })
}

/// Il consiglio di un quadro con la memoria `memory` e lo stato `st` (con il joypad
/// dell'utente).
fn advice_in(memory: Memory, st: &Status) -> Advice {
    let t = tokens(ThemeKind::Dark);
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let mut page = page_with_memory(memory);
    let mut st = st.clone();
    st.pad = pad_facts();
    page_frame(&ctx, &t, SIZES[1], &mut page, &simulated(st), Vec::new());
    page.training
        .last()
        .unwrap_or_else(|| panic!("non disegnata"))
        .advice
        .clone()
}

/// Il figurino segue la fase: modo sbagliato (il gesto del modo richiesto), disarmato
/// (arma), armato a terra (decolla), in volo lontano dall'anello (le mosse, nel muso del
/// drone), dentro l'anello (fermo qui), e a prova chiusa (atterra o disarma).
#[test]
fn the_figure_follows_the_phase_of_the_trial() {
    use gc_core::pilot::{Action, FlightMode};
    let now = Instant::now();
    let facts = pad_facts();
    let buttons =
        |a: Action| super::super::joypad::bench::cue::gesture_buttons(facts.buttons.as_ref(), &a);
    // Disarmato in un altro modo: prima il cambio di modo.
    let a = advice_in(Memory::default(), &status_at(0.0, 0.0, 0.0, false, 5, now));
    assert_eq!(a.figure.buttons, buttons(Action::Mode(FlightMode::AltHold)));
    assert!(a.lines[0].starts_with("Passa a AltHold"), "{:?}", a.lines);
    // Nel modo giusto, disarmato: arma.
    let a = advice_in(Memory::default(), &status_at(0.0, 0.0, 0.0, false, 2, now));
    assert_eq!(a.figure.buttons, buttons(Action::ArmDisarm));
    assert!(a.lines[0].starts_with("Arma: "), "{:?}", a.lines);
    // Armato a terra: solo la salita, sulla levetta della salita (la sinistra, in su).
    let a = advice_in(Memory::default(), &status_at(0.0, 0.0, 0.0, true, 2, now));
    assert!(a.lines[0].starts_with("Decolla: Sali "), "{:?}", a.lines);
    assert_eq!(
        a.figure.left,
        super::super::joypad::bench::figure::Well::Push(vec2(0.0, -1.0))
    );
    assert!(a.figure.buttons.is_empty());
    // In volo a 3 m a nord dell'anello, con il muso a 33° (l'assetto delle prove): la
    // meta è dietro (3·cos 33° = 2,5 m) e a destra del muso (3·sin 33° = 1,6 m); sulla
    // levetta destra beccheggio e rollio vanno insieme: vince «indietro».
    let a = advice_in(Memory::default(), &status_at(3.0, 0.0, 2.0, true, 2, now));
    assert_eq!(a.lines, vec!["Indietro 2,5 m"], "{:?}", a.lines);
    assert_eq!(
        a.figure.right,
        super::super::joypad::bench::figure::Well::Push(vec2(0.0, 1.0))
    );
    assert_eq!(
        a.figure.left,
        super::super::joypad::bench::figure::Well::Dim
    );
    // Dentro l'anello, alla quota giusta: fermo qui, levette a riposo.
    let a = advice_in(Memory::default(), &status_at(0.2, 0.1, 2.0, true, 2, now));
    assert_eq!(a.lines, vec!["Fermo qui: levette a riposo"]);
    // A prova finita: in volo atterra, a terra armato disarma, disarmato niente.
    let done = || memory_at(End::Done);
    let a = advice_in(done(), &status_at(0.0, 0.0, 1.5, true, 2, now));
    assert_eq!(a.figure.buttons, buttons(Action::Mode(FlightMode::Land)));
    assert!(a.lines[0].starts_with("Atterra: "), "{:?}", a.lines);
    let a = advice_in(done(), &status_at(0.0, 0.0, 0.1, true, 2, now));
    assert_eq!(a.figure.buttons, buttons(Action::ArmDisarm));
    assert!(a.lines[0].starts_with("Disarma: "), "{:?}", a.lines);
    let a = advice_in(done(), &status_at(0.0, 0.0, 0.1, false, 2, now));
    assert!(a.lines[0].starts_with("Prova finita"), "{:?}", a.lines);
}

/// Un dato che manca non dà una freccia inventata: senza posizione la frase lo dice, senza
/// prua nessuna mossa orizzontale, con l'armamento o il modo ignoti nessun consiglio.
#[test]
fn a_missing_datum_gives_no_arrow() {
    use super::super::joypad::bench::figure::Well;
    let now = Instant::now();
    let none = |a: &Advice| a.figure.left == Well::Dim && a.figure.right == Well::Dim;
    let mut st = status_at(3.0, 0.0, 2.0, true, 2, now);
    st.data.fix = Fix::None;
    st.data.heading_deg = None;
    st.data.attitude = Att::Missing;
    let a = advice_in(Memory::default(), &st);
    assert!(none(&a), "{a:?}");
    assert!(
        a.lines.iter().any(|l| l.starts_with("Posizione non nota")),
        "{:?}",
        a.lines
    );
    // Posizione e quota note, prua no: la quota resta, il resto si dice; a terra la prua
    // non serve e non si dice.
    let mut st = status_at(3.0, 0.0, 1.2, true, 2, now);
    st.data.heading_deg = None;
    st.data.attitude = Att::Missing;
    let a = advice_in(Memory::default(), &st);
    assert!(a.lines[0].starts_with("Sali "), "{:?}", a.lines);
    assert!(
        a.lines.iter().any(|l| l.starts_with("Prua non nota")),
        "{:?}",
        a.lines
    );
    assert!(!a.lines[0].contains("Avanti") && !a.lines[0].contains("Indietro"));
    let mut st = status_at(3.0, 0.0, 0.5, true, 2, now);
    st.data.heading_deg = None;
    st.data.attitude = Att::Missing;
    let a = advice_in(Memory::default(), &st);
    assert!(a.lines[0].starts_with("Decolla: Sali "), "{:?}", a.lines);
    assert!(
        !a.lines.iter().any(|l| l.starts_with("Prua non nota")),
        "a terra la prua non serve: {:?}",
        a.lines
    );
    for (armed, mode, what) in [
        (None, Some(2), "Armamento non noto"),
        (Some(true), None, "Modo di volo non noto"),
    ] {
        let mut st = status_at(0.0, 0.0, 2.0, true, 2, now);
        st.data.armed = armed;
        st.data.custom_mode = mode;
        let a = advice_in(Memory::default(), &st);
        assert!(a.lines[0].starts_with(what), "{:?}", a.lines);
        assert!(none(&a) && a.figure.buttons.is_empty());
    }
}

/// Senza la mappa del joypad o con il joypad non attivato il figurino dice la cosa a
/// parole e non accende né levette né pulsanti; la frase delle mosse resta.
#[test]
fn without_the_pad_the_figure_lights_nothing() {
    use super::super::joypad::bench::figure::Well;
    let t = tokens(ThemeKind::Dark);
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let now = Instant::now();
    for (mut st, why) in [
        (
            status_at(3.0, 0.0, 2.0, true, 2, now),
            "Mappa del joypad non disponibile",
        ),
        (
            status_at(0.0, 0.0, 0.0, false, 2, now),
            "mappa del joypad non disponibile",
        ),
    ] {
        st.pad = std::sync::Arc::default();
        let mut page = page_with_memory(Memory::default());
        page_frame(&ctx, &t, SIZES[1], &mut page, &simulated(st), Vec::new());
        let a = page
            .training
            .last()
            .unwrap_or_else(|| panic!("non disegnata"))
            .advice
            .clone();
        assert_eq!((a.figure.left, a.figure.right), (Well::Dim, Well::Dim));
        assert!(a.figure.buttons.is_empty());
        assert!(a.lines.iter().any(|l| l.contains(why)), "{:?}", a.lines);
    }
}

/// Il riquadro del figurino sta in alto a destra della mappa larga, dentro la mappa, con
/// le parole del consiglio del suo quadro, ai due temi e alle scale date; le scritte e i
/// pulsanti della colonna di sinistra restano dove erano con il figurino spento (joypad
/// senza mappa: le sole parole); nessuna scritta ne copre un'altra (`check_overlay`, in
/// `every_training_state_draws_clean`).
#[test]
fn the_figure_box_sits_top_right_and_moves_nothing() {
    for kind in [ThemeKind::Dark, ThemeKind::Light] {
        let t = tokens(kind);
        for ppp in [1.0, 2.0] {
            let ctx = testkit::context(kind, ppp);
            let size = SIZES[1];
            let case = testkit::case(size, kind, ppp, "figurino");
            let draw_with = |pad: std::sync::Arc<PadFacts>| {
                let mut page = super::tests::with_prefs(Default::default()).with_gpu(Ok(()));
                page.training = memory_at(End::Running);
                let mut st = simulated(status_at(3.0, 2.0, 2.0, true, 2, Instant::now()));
                st.pad = pad;
                let mut placed = None;
                let shot = testkit::draw_fixed(&ctx, size, Chrome::FLIGHT, |ui| {
                    placed = Some(draw(ui, &t, &mut page, &st));
                });
                let placed = placed.unwrap_or_else(|| panic!("{case}: non disegnata"));
                let advice = page
                    .training
                    .last()
                    .unwrap_or_else(|| panic!("{case}: senza quadro"))
                    .advice
                    .clone();
                (shot, placed, advice)
            };
            let (with, placed, advice) = draw_with(pad_facts());
            let (_, map) = framed(&placed, &case);
            let title = find(&with, HINT_TITLE)
                .unwrap_or_else(|| panic!("{case}: senza il titolo del figurino"))
                .rect;
            let with_title = title;
            assert!(map.contains_rect(title), "{case}: titolo fuori dalla mappa");
            assert!(
                title.right() < map.right() - 8.0 && title.left() > map.center().x,
                "{case}: il titolo non è in alto a destra: {title:?} nella mappa {map:?}"
            );
            assert!(
                title.top() < map.top() + 40.0,
                "{case}: il titolo non è in alto: {title:?}"
            );
            assert!(!advice.lines.is_empty());
            for line in &advice.lines {
                let d = find(&with, line)
                    .unwrap_or_else(|| panic!("{case}: manca la frase «{line}»"))
                    .rect;
                assert!(
                    map.contains_rect(d) && d.left() > map.center().x,
                    "{case}: «{line}» fuori posto: {d:?}"
                );
            }
            for name in ["Sinistra", "Destra"] {
                assert!(find(&with, name).is_some(), "{case}: manca «{name}»");
            }
            // Senza la mappa del joypad il figurino ha solo parole, nello stesso posto: il
            // resto della vista sta dove stava, nessuna scritta si sposta né sparisce.
            let (without, _, _) = draw_with(std::sync::Arc::default());
            let bare = find(&without, HINT_TITLE)
                .unwrap_or_else(|| panic!("{case}: senza il titolo a joypad spento"));
            assert_eq!(bare.rect, with_title, "{case}: il titolo si è mosso");
            let tag = world_tag(Environment::Field);
            for what in [tag.as_str(), RESTART] {
                let a = find(&with, what).unwrap_or_else(|| panic!("{case}: manca «{what}»"));
                let b = find(&without, what).unwrap_or_else(|| panic!("{case}: manca «{what}»"));
                assert_eq!(a.rect, b.rect, "{case}: «{what}» si è mosso");
            }
        }
    }
}

/// La freccia non sfarfalla al confine: a 0,9 m sotto la quota la mossa «sali» si accende
/// e resta con 0,35 m di scarto (fra le due soglie); una memoria nuova, con lo stesso
/// scarto, non la accende; ricominciare la prova azzera la memoria.
#[test]
fn the_arrow_keeps_its_state_between_frames() {
    let now = Instant::now();
    let t = tokens(ThemeKind::Dark);
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let mut page = page_with_memory(Memory::default());
    let at = |alt: f32| {
        let mut st = simulated(status_at(0.0, 0.0, alt, true, 2, now));
        st.pad = pad_facts();
        st
    };
    let frame = |page: &mut Volo, alt: f32| {
        page_frame(&ctx, &t, SIZES[1], page, &at(alt), Vec::new());
        page.training
            .last()
            .unwrap_or_else(|| panic!("non disegnata"))
            .advice
            .lines
            .clone()
    };
    assert!(frame(&mut page, 1.1)[0].starts_with("Sali "));
    assert!(
        frame(&mut page, 1.65)[0].starts_with("Sali "),
        "fra le soglie resta"
    );
    let fresh_page = &mut page_with_memory(Memory::default());
    assert_eq!(frame(fresh_page, 1.65), vec!["Fermo qui: levette a riposo"]);
    // Ricominciare azzera la memoria.
    assert!(frame(&mut page, 1.1)[0].starts_with("Sali "));
    let mut memory = std::mem::take(&mut page.training);
    memory.begin(
        ExerciseId::TakeoffHover,
        DEFAULT_MODE,
        Environment::Field,
        now - Duration::from_secs(5),
    );
    page.training = memory;
    assert_eq!(frame(&mut page, 1.65), vec!["Fermo qui: levette a riposo"]);
}

/// Un testo disegnato che contiene la frase `line` (le righe del consiglio stanno in un
/// riquadro o in un'etichetta, a capo o una sotto l'altra).
fn showing<'a>(shot: &'a testkit::Shot, line: &str) -> Option<&'a testkit::Drawn> {
    let squeeze = |s: &str| s.split_whitespace().collect::<String>();
    let want = squeeze(line);
    shot.texts.iter().find(|d| squeeze(&d.text).contains(&want))
}

/// Il consiglio non sparisce mai, alle due finestre (a 1000×640 la mappa è 354 punti e il
/// riquadro intero non ci sta accanto alla colonna), ai due temi, con la mappa di fabbrica
/// e con la più stretta, in ogni fase, armati o no, con e senza joypad e con la posizione
/// ignota: ogni riga del consiglio (comprese «posizione non nota» e le altre che spiegano
/// una freccia che manca) è disegnata dentro la mappa, sotto il titolo; e a 1360×860 c'è il
/// riquadro intero in alto a destra.
#[test]
fn the_advice_never_disappears() {
    for kind in [ThemeKind::Dark, ThemeKind::Light] {
        let t = tokens(kind);
        let ctx = testkit::context(kind, 1.0);
        for narrow in [false, true] {
            let prefs = if narrow {
                gc_core::flight::prefs::FlightPrefs {
                    map_w: Some(0.01),
                    hud_h: Some(0.01),
                    ..Default::default()
                }
            } else {
                gc_core::flight::prefs::FlightPrefs::default()
            };
            for size in SIZES {
                for (name, end) in every_end() {
                    for armed in [false, true] {
                        for (what, pad, blind) in [
                            ("joypad", pad_facts(), false),
                            ("senza mappa", std::sync::Arc::default(), false),
                            ("posizione ignota", pad_facts(), true),
                        ] {
                            let case = format!(
                                "{}, {what}{}{}",
                                testkit::case(size, kind, 1.0, name),
                                if armed { ", armato" } else { "" },
                                if narrow { ", mappa stretta" } else { "" }
                            );
                            let mut page = super::tests::with_prefs(prefs).with_gpu(Ok(()));
                            page.training = memory_at(end);
                            let mut st =
                                simulated(status_at(3.0, 2.0, 2.0, armed, 2, Instant::now()));
                            st.pad = pad;
                            if blind {
                                st.data.fix = Fix::None;
                            }
                            let mut placed = None;
                            let shot = testkit::draw_fixed(&ctx, size, Chrome::FLIGHT, |ui| {
                                placed = Some(draw(ui, &t, &mut page, &st));
                            });
                            let placed = placed.unwrap_or_else(|| panic!("{case}: non disegnata"));
                            let (_, map) = framed(&placed, &case);
                            let advice = page
                                .training
                                .last()
                                .unwrap_or_else(|| panic!("{case}: senza quadro"))
                                .advice
                                .clone();
                            assert!(!advice.lines.is_empty(), "{case}");
                            for line in &advice.lines {
                                let d = showing(&shot, line)
                                    .unwrap_or_else(|| panic!("{case}: manca la riga «{line}»"));
                                assert!(
                                    map.contains_rect(d.rect),
                                    "{case}: «{line}» fuori dalla mappa"
                                );
                            }
                            let title = showing(&shot, HINT_TITLE)
                                .unwrap_or_else(|| panic!("{case}: senza il titolo"));
                            if !narrow && size == SIZES[1] {
                                assert!(
                                    find(&shot, HINT_TITLE).is_some()
                                        && title.rect.left() > map.center().x,
                                    "{case}: il riquadro intero non è in alto a destra"
                                );
                            }
                            // Armato e senza posizione il consiglio lo dice sempre.
                            if blind && armed {
                                assert!(
                                    advice
                                        .lines
                                        .iter()
                                        .any(|l| l.starts_with("Posizione non nota")),
                                    "{case}: {:?}",
                                    advice.lines
                                );
                            }
                        }
                    }
                }
            }
        }
    }
}
