use std::cell::RefCell;
use std::collections::HashMap;

use eframe::egui::{self, Event, Pos2, Rect};
use gc_core::link::{BoardIdentity, BoardUid};
use gc_core::params::file::parse_param_file;
use gc_core::pilot::bench::BenchObs;
use gc_core::pilot::bench_run::{AWAY_RUN, DATA_LOST, LATE_ENTRY, PARAMS_CHANGED, RESTARTED};
use gc_core::pilot::config::ConfigIssue;
use gc_core::pilot::preflight::{gate, identity_item};
use gc_core::pilot::safety::FallbackKind;
use gc_core::pilot::Sticks;
use gc_core::sim::BASELINE_PARAMS;

use super::*;
use crate::banner::tests::quiet;
use crate::testkit;
use crate::theme::{self, ThemeKind};

const GUID: &str = "030000005e040000130b000011050000";

/// Le uscite annotate; `record_bench_pass` dà, una per volta, le risposte di `answers`.
#[derive(Default)]
struct Rec {
    sent: RefCell<Vec<Intent>>,
    saved: RefCell<Vec<PassFacts>>,
    tested: RefCell<Vec<BenchIdentity>>,
    answers: RefCell<Vec<Result<(), ConfigError>>>,
    withdrawn: RefCell<Vec<BenchIdentity>>,
    /// Le risposte di `withdraw_bench_pass`, una per volta; finite, `Ok(true)`.
    withdraw_answers: RefCell<Vec<Result<bool, ConfigError>>>,
    /// I passi superati salvati da `record_bench_steps`, uno per chiamata.
    steps: RefCell<Vec<StepProgress>>,
    /// Quello che `bench_steps` trova nel file.
    stored_steps: RefCell<Option<StepProgress>>,
}

/// Il joypad, la configurazione e la scheda delle prove.
fn pid() -> BenchIdentity {
    BenchIdentity::new(
        GUID,
        0x0123_4567_89ab_cdef,
        BoardIdentity {
            system: 1,
            component: 1,
            uid: BoardUid::Known {
                uid: 42,
                uid2: [0; 18],
            },
        },
    )
}

impl BenchControls for Rec {
    fn send(&self, i: Intent) {
        self.sent.borrow_mut().push(i);
    }
    fn record_bench_pass(
        &self,
        facts: PassFacts,
        tested: &BenchIdentity,
    ) -> Result<(), ConfigError> {
        self.saved.borrow_mut().push(facts);
        self.tested.borrow_mut().push(tested.clone());
        let mut a = self.answers.borrow_mut();
        if a.is_empty() {
            Ok(())
        } else {
            a.remove(0)
        }
    }
    fn withdraw_bench_pass(&self, tested: &BenchIdentity) -> Result<bool, ConfigError> {
        self.withdrawn.borrow_mut().push(tested.clone());
        let mut a = self.withdraw_answers.borrow_mut();
        if a.is_empty() {
            Ok(true)
        } else {
            a.remove(0)
        }
    }
    fn record_bench_steps(
        &self,
        progress: StepProgress,
        _tested: &BenchIdentity,
    ) -> Result<(), ConfigError> {
        self.steps.borrow_mut().push(progress);
        Ok(())
    }
    fn bench_steps(&self, _tested: &BenchIdentity) -> Result<Option<StepProgress>, ConfigError> {
        Ok(self.stored_steps.borrow().clone())
    }
}

fn config(noise: Option<f32>) -> PadConfig {
    let mut c = PadConfig::defaults(GUID, "Xbox Wireless Controller");
    c.shaping.rest_noise = noise;
    c
}

fn facts() -> BenchFacts {
    BenchFacts {
        disarm_delay: Some(10.0),
        disarm_halves: true,
        arming_rudder: Some(0.0),
        downloading: false,
        board: "MAV_SYSID 1 · ArduCopter 4.8.0 dev".into(),
        sdl_version: "3.4.20".into(),
        now: Instant::now(),
        focused: true,
        identity: Ok(pid()),
        not_saved: false,
    }
}

/// Lo stato con i requisiti a posto: cancello superato, joypad vivo, eliche tolte,
/// attivato per la prova, guida Normale.
fn ready() -> PilotStatus {
    let params: HashMap<String, f32> = parse_param_file(BASELINE_PARAMS)
        .unwrap_or_else(|e| panic!("file dei parametri: {e:?}"))
        .into_iter()
        .collect();
    let mut s = quiet();
    s.gate = gate(&params);
    s.gate.push(identity_item(true));
    s.gate.retain(|g| g.ok);
    s.health = PadHealth::Alive;
    s.props_off = true;
    s.activation = Some(Activation::Bench);
    s.bench_activate_blocker = None;
    s.deactivate_blocker = None;
    s
}

fn view<'a>(s: &'a PilotStatus, c: Option<&'a PadConfig>, width: f32) -> JoypadView<'a> {
    JoypadView {
        status: s,
        config: c,
        mode: Some(2),
        selected: Some(GUID.into()),
        last_text: Some("Arm: Roll (RC1) is not neutral".into()),
        pilot_y_expo: None,
        width,
    }
}

/// Un giro di egui sulla scheda, in una finestra alta senza fine.
struct Drive {
    ctx: egui::Context,
    time: f64,
}

impl Drive {
    fn new() -> Drive {
        Drive {
            ctx: testkit::context(ThemeKind::Dark, 1.0),
            time: 0.0,
        }
    }

    fn frame(
        &mut self,
        events: Vec<Event>,
        tab: &mut BenchTab,
        v: &JoypadView,
        f: &BenchFacts,
        ctl: &dyn BenchControls,
    ) -> testkit::Shapes {
        self.time += 1.0 / 60.0;
        let input = egui::RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, egui::vec2(1100.0, 5000.0))),
            time: Some(self.time),
            events,
            ..Default::default()
        };
        let t = theme::tokens(ThemeKind::Dark);
        let mut out = self.ctx.run_ui(input, |ui| tab.draw(ui, &t, v, f, ctl));
        out.textures_delta.clear();
        testkit::shapes(&out.shapes)
    }

    /// Il clic sul testo `text`, che c'è una volta sola, con il pulsante fermo da prima.
    fn click(
        &mut self,
        text: &str,
        tab: &mut BenchTab,
        v: &JoypadView,
        f: &BenchFacts,
        ctl: &dyn BenchControls,
    ) -> testkit::Shapes {
        let shapes = self.frame(vec![Event::PointerGone], tab, v, f, ctl);
        let at = find(&shapes, text)
            .unwrap_or_else(|| panic!("«{text}» non c'è"))
            .center();
        self.time += 1.0;
        self.frame(
            vec![Event::PointerMoved(at), primary(at, true)],
            tab,
            v,
            f,
            ctl,
        );
        self.frame(vec![primary(at, false)], tab, v, f, ctl);
        self.frame(vec![Event::PointerGone], tab, v, f, ctl)
    }
}

fn primary(at: Pos2, pressed: bool) -> Event {
    Event::PointerButton {
        pos: at,
        button: egui::PointerButton::Primary,
        pressed,
        modifiers: egui::Modifiers::NONE,
    }
}

/// Il posto del testo `text`, che c'è al più una volta.
fn find(shapes: &testkit::Shapes, text: &str) -> Option<Rect> {
    let found: Vec<Rect> = shapes
        .texts
        .iter()
        .filter(|d| d.text == text)
        .map(|d| d.rect)
        .collect();
    assert!(found.len() <= 1, "«{text}» c'è {} volte", found.len());
    found.first().copied()
}

/// Tutti i testi disegnati, uno per riga.
fn all_text(shapes: &testkit::Shapes) -> String {
    shapes
        .texts
        .iter()
        .map(|d| d.text.as_str())
        .collect::<Vec<_>>()
        .join("\n")
}

#[test]
fn empty_mapping_blocks_the_run() {
    let mut s = ready();
    s.activation = None;
    s.bench_blockers = vec![NO_SDL_MAPPING.into()];
    // Anche se il runtime non l'ha ancora messo fra i motivi dell'attivazione.
    s.bench_activate_blocker = None;
    let c = config(None);
    let v = view(&s, Some(&c), 1024.0);
    let f = facts();
    let setup = bench_setup(&s, Some(&c), &f);
    let reqs = requirements(&v, &setup, &f);
    let mapping = reqs
        .iter()
        .find(|r| r.label == "Mappa di SDL del joypad")
        .expect("requisito della mappa");
    assert_eq!(
        (mapping.state, mapping.detail.as_str()),
        (ReqState::Fail, NO_SDL_MAPPING)
    );
    assert_eq!(activate_blocker(&v).as_deref(), Some(NO_SDL_MAPPING));
    assert!(start_blocker(&reqs).is_some_and(|w| w.contains(NO_SDL_MAPPING)));
    let rec = Rec::default();
    let mut tab = BenchTab::new();
    let mut d = Drive::new();
    let shapes = d.click(ACTIVATE, &mut tab, &v, &f, &rec);
    assert!(all_text(&shapes).contains(NO_SDL_MAPPING));
    assert!(rec.sent.borrow().is_empty(), "{:?}", rec.sent.borrow());
    d.click(START, &mut tab, &v, &f, &rec);
    assert!(tab.run.is_none());
}

/// Con il joypad attivato per il volo «Inizia la prova» non è bloccato: il clic manda
/// «Disattiva», con il joypad visto spento «Attiva per la prova», e la prova parte appena il
/// joypad è attivato per la prova, senza un altro clic.
#[test]
fn start_from_flight_switches_to_bench_and_starts() {
    let mut s = ready();
    s.activation = Some(Activation::Flight);
    s.bench_activate_blocker = Some(gc_core::pilot::safety::ALREADY_ACTIVE.into());
    let c = config(None);
    let f = facts();
    let v = view(&s, Some(&c), 1024.0);
    let setup = bench_setup(&s, Some(&c), &f);
    let reqs = requirements(&v, &setup, &f);
    let row = reqs
        .iter()
        .find(|r| r.label == "Joypad attivato per la prova")
        .expect("requisito dell'attivazione");
    assert_eq!((row.state, row.blocks), (ReqState::Info, false));
    assert_eq!(row.detail, FLIGHT_SWITCHES);
    assert_eq!(start_blocker(&reqs), None);
    let rec = Rec::default();
    let mut tab = BenchTab::new();
    let mut d = Drive::new();
    d.click(START, &mut tab, &v, &f, &rec);
    assert_eq!(*rec.sent.borrow(), [Intent::Deactivate]);
    assert!(tab.run.is_none());
    // Il joypad spento: il secondo passo.
    s.activation = None;
    s.bench_activate_blocker = None;
    d.frame(vec![], &mut tab, &view(&s, Some(&c), 1024.0), &f, &rec);
    assert_eq!(
        *rec.sent.borrow(),
        [
            Intent::Deactivate,
            Intent::Activate(Activation::Bench, None)
        ]
    );
    assert!(tab.run.is_none());
    // Attivato per la prova: la prova parte da sola.
    s.activation = Some(Activation::Bench);
    d.frame(vec![], &mut tab, &view(&s, Some(&c), 1024.0), &f, &rec);
    assert!(tab.run.is_some());
    assert_eq!(rec.sent.borrow().len(), 2);
}

/// Con il joypad attivato per il volo e «Disattiva» che non vale (la scheda armata) la
/// prova non parte, e il requisito dice perché.
#[test]
fn start_from_flight_is_blocked_by_the_deactivate_blocker() {
    let mut s = ready();
    s.activation = Some(Activation::Flight);
    s.deactivate_blocker = Some(gc_core::pilot::safety::DEACTIVATE_ARMED.into());
    let c = config(None);
    let f = facts();
    let v = view(&s, Some(&c), 1024.0);
    let setup = bench_setup(&s, Some(&c), &f);
    let reqs = requirements(&v, &setup, &f);
    assert!(
        start_blocker(&reqs).is_some_and(|w| w.contains(gc_core::pilot::safety::DEACTIVATE_ARMED))
    );
    let rec = Rec::default();
    let mut tab = BenchTab::new();
    let mut d = Drive::new();
    d.click(START, &mut tab, &v, &f, &rec);
    assert!(rec.sent.borrow().is_empty(), "{:?}", rec.sent.borrow());
    assert!(tab.run.is_none());
}

#[test]
fn save_shows_every_error() {
    let s = ready();
    let c = config(None);
    let v = view(&s, Some(&c), 1024.0);
    let f = facts();
    let rec = Rec::default();
    let issue = ConfigIssue::WrongSchema(0);
    *rec.answers.borrow_mut() = vec![
        Err(ConfigError::NoSdlMapping),
        Err(ConfigError::Invalid(vec![issue])),
        Ok(()),
    ];
    let mut tab = BenchTab::new();
    tab.run = Some(BenchRun::finished(
        f.now,
        bench_setup(&s, Some(&c), &f),
        pid(),
    ));
    let mut d = Drive::new();
    for e in [
        ConfigError::NoSdlMapping,
        ConfigError::Invalid(vec![ConfigIssue::WrongSchema(0)]),
    ] {
        let shapes = d.click(SAVE, &mut tab, &v, &f, &rec);
        let text = all_text(&shapes);
        assert!(
            text.contains(&format!("La prova non è salvata: {e}")),
            "{e}: {text}"
        );
        assert!(!text.contains("Prova al banco salvata"), "{text}");
    }
    let shapes = d.click(SAVE, &mut tab, &v, &f, &rec);
    assert!(all_text(&shapes).contains(&format!("Prova al banco salvata il {}", jui::today())));
    // I fatti salvati: data, versioni, scheda e i tentativi dei nove passi.
    let saved = rec.saved.borrow();
    assert_eq!(saved.len(), 3);
    let p = &saved[0];
    assert_eq!(p.date, jui::today());
    assert_eq!(p.gc_version, env!("CARGO_PKG_VERSION"));
    assert_eq!(p.sdl_version, "3.4.20");
    assert_eq!(p.board, "MAV_SYSID 1 · ArduCopter 4.8.0 dev");
    assert_eq!(p.attempts.len(), 9);
}

#[test]
fn param_change_reopens_the_judge() {
    let s = ready();
    let c = config(None);
    let v = view(&s, Some(&c), 1024.0);
    let mut f = facts();
    let rec = Rec::default();
    let mut tab = BenchTab::new();
    tab.run = Some(BenchRun::starting_at(
        f.now,
        bench_setup(&s, Some(&c), &f),
        pid(),
        BenchStep::PadOff,
    ));
    let mut d = Drive::new();
    let shapes = d.frame(vec![], &mut tab, &v, &f, &rec);
    assert!(!all_text(&shapes).contains(PARAMS_CHANGED));
    f.disarm_delay = Some(5.0);
    let shapes = d.frame(vec![], &mut tab, &v, &f, &rec);
    assert!(
        all_text(&shapes).contains(PARAMS_CHANGED),
        "{}",
        all_text(&shapes)
    );
    assert_eq!(
        tab.run.as_ref().map(|r| r.setup().disarm_delay),
        Some(Some(Duration::from_secs(5)))
    );
    // Durante uno scarico dei parametri nessun passo parte; finito, il passo ricomincia.
    f.downloading = true;
    let shapes = d.frame(vec![], &mut tab, &v, &f, &rec);
    assert!(all_text(&shapes).contains(DOWNLOADING));
    f.downloading = false;
    let shapes = d.frame(vec![], &mut tab, &v, &f, &rec);
    assert!(all_text(&shapes).contains(AFTER_DOWNLOAD));
}

#[test]
fn bench_setup_carries_the_measured_rest_noise() {
    let s = ready();
    let f = facts();
    let measured = config(Some(0.08));
    let setup = bench_setup(&s, Some(&measured), &f);
    assert_eq!(setup.rest_noise, Some(0.08));
    assert_eq!(setup.dead_zone, Some(lowest_dead_zone(&measured)));
    assert_eq!(setup.disarm_delay, Some(Duration::from_secs(10)));
    assert_eq!(setup.arming_rudder, Some(0));
    assert_ne!(setup.arm_gesture, "nessun gesto");
    assert_ne!(setup.kill_gesture, "nessun gesto");
    assert_eq!(bench_setup(&s, Some(&config(None)), &f).rest_noise, None);
    let none = bench_setup(&s, None, &f);
    assert_eq!((none.rest_noise, none.dead_zone), (None, None));
    // Il requisito dice la soglia del passo 4 che ne viene.
    let v = view(&s, Some(&measured), 1024.0);
    let reqs = requirements(&v, &setup, &f);
    let noise = reqs
        .iter()
        .find(|r| r.label == "Rumore a riposo della calibrazione")
        .expect("requisito del rumore");
    assert!(noise.detail.contains("0,16"), "{}", noise.detail);
}

/// m-6 della ri-revisione del task 25: il requisito dell'altra stazione dice i due casi che
/// il filtro del destinatario degli ACK non separa: gli stessi numeri di G-Controller e un
/// ACK in MAVLink 1.
#[test]
fn the_other_station_requirement_says_what_the_filter_misses() {
    let s = ready();
    let c = config(None);
    let v = view(&s, Some(&c), 1024.0);
    let f = facts();
    let reqs = requirements(&v, &bench_setup(&s, Some(&c), &f), &f);
    let r = reqs
        .iter()
        .find(|r| r.label == "Nessun'altra stazione di terra collegata")
        .expect("requisito dell'altra stazione");
    for needle in ["255", "190", "Mission Planner", "MAVLink 1"] {
        assert!(r.detail.contains(needle), "«{}» senza «{needle}»", r.detail);
    }
}

/// La scheda non manda niente da sola: senza clic, nessun intento e nessun salvataggio.
#[test]
fn the_tab_never_acts_by_itself() {
    let s = ready();
    let c = config(None);
    let v = view(&s, Some(&c), 1024.0);
    let f = facts();
    let rec = Rec::default();
    for step in [
        BenchStep::ArmOffCentre,
        BenchStep::StopStream,
        BenchStep::MuteAll,
    ] {
        let mut tab = BenchTab::new();
        tab.run = Some(BenchRun::starting_at(
            f.now,
            bench_setup(&s, Some(&c), &f),
            pid(),
            step,
        ));
        let mut d = Drive::new();
        for _ in 0..30 {
            d.frame(vec![], &mut tab, &v, &f, &rec);
        }
    }
    let mut tab = BenchTab::new();
    tab.run = Some(BenchRun::finished(
        f.now,
        bench_setup(&s, Some(&c), &f),
        pid(),
    ));
    let mut d = Drive::new();
    for _ in 0..30 {
        d.frame(vec![], &mut tab, &v, &f, &rec);
    }
    assert!(rec.sent.borrow().is_empty());
    assert!(rec.saved.borrow().is_empty());
}

/// «Attiva per la prova» con un effetto lo dice prima e chiede; il sì lo rimanda
/// nell'intento.
#[test]
fn an_activation_with_an_effect_asks_first() {
    const EFFECT: ArmedEntry = ArmedEntry {
        loiter: true,
        fallback: FallbackKind::Rtl,
    };
    let mut s = ready();
    s.activation = None;
    s.bench_activate_effect = Some(EFFECT);
    let c = config(None);
    let v = view(&s, Some(&c), 1024.0);
    let f = facts();
    let rec = Rec::default();
    let mut tab = BenchTab::new();
    let mut d = Drive::new();
    d.click(ACTIVATE, &mut tab, &v, &f, &rec);
    assert!(rec.sent.borrow().is_empty());
    d.click(ACTIVATE_YES, &mut tab, &v, &f, &rec);
    assert_eq!(
        *rec.sent.borrow(),
        [Intent::Activate(Activation::Bench, Some(EFFECT))]
    );
}

/// Il pulsante di prova del passo manda il suo intento, solo con il joypad attivato per la
/// prova.
#[test]
fn the_step_button_sends_its_intent() {
    let c = config(None);
    let f = facts();
    let rec = Rec::default();
    let (s, mut tab) = at_arm_off_centre(&c, &f);
    let v = view(&s, Some(&c), 1024.0);
    let mut d = Drive::new();
    d.click(TRY_ARM, &mut tab, &v, &f, &rec);
    assert_eq!(*rec.sent.borrow(), [Intent::BenchArmOffCentre]);
    let mut off = s.clone();
    off.activation = None;
    let v = view(&off, Some(&c), 1024.0);
    let shapes = d.click(TRY_ARM, &mut tab, &v, &f, &rec);
    assert_eq!(rec.sent.borrow().len(), 1);
    assert!(all_text(&shapes).contains(NOT_ACTIVE));
}

/// Il rifiuto dell'eco ferma, come lo scrive il supervisore (la sessione vera dell'08/12).
fn echo_refusal() -> String {
    format!(
        "{BENCH_ARM_REFUSED}: Eco della scheda: Non verificata: {}",
        gc_core::pilot::preflight::echo_settling_reason(Duration::from_millis(20))
    )
}

/// Il rifiuto di «Prova l'armamento» si legge accanto al pulsante del passo 2, con le
/// parole del supervisore, e solo per un clic fatto prima dell'avviso.
#[test]
fn a_refused_arm_try_says_why_next_to_the_button() {
    let c = config(None);
    let f = facts();
    let rec = Rec::default();
    let (mut s, mut tab) = at_arm_off_centre(&c, &f);
    // Un rifiuto di prima del clic non è la risposta al clic.
    let old = format!("{BENCH_ARM_REFUSED}: le levette sono al centro");
    s.notices
        .push_back((f.now - Duration::from_millis(100), old.clone()));
    let v = view(&s, Some(&c), 1024.0);
    let mut d = Drive::new();
    let shapes = d.click(TRY_ARM, &mut tab, &v, &f, &rec);
    assert_eq!(*rec.sent.borrow(), [Intent::BenchArmOffCentre]);
    assert!(!near_button(&shapes, &old), "{}", all_text(&shapes));
    // La risposta al clic, poi un avviso d'altro: resta il rifiuto.
    s.notices
        .push_back((f.now + Duration::from_millis(40), echo_refusal()));
    s.notices.push_back((
        f.now + Duration::from_millis(60),
        "Un avviso d'altro".to_string(),
    ));
    let v = view(&s, Some(&c), 1024.0);
    let shapes = d.frame(vec![Event::PointerGone], &mut tab, &v, &f, &rec);
    assert!(
        near_button(&shapes, &echo_refusal()),
        "{}",
        all_text(&shapes)
    );
    // Un clic nuovo, più tardi, toglie la risposta del clic di prima.
    let mut later = facts();
    later.now = f.now + Duration::from_millis(500);
    let shapes = d.click(TRY_ARM, &mut tab, &v, &later, &rec);
    assert!(
        !near_button(&shapes, &echo_refusal()),
        "{}",
        all_text(&shapes)
    );
}

/// A prova in corso un passo «Da fare» si sceglie con un clic sulla sua riga e diventa il
/// passo corrente (il passo 2 si salta al chiuso); un passo superato non si sceglie.
#[test]
fn a_click_on_a_step_to_do_opens_it() {
    let c = config(None);
    let f = facts();
    let rec = Rec::default();
    let (s, mut tab) = at_arm_off_centre(&c, &f);
    let v = view(&s, Some(&c), 1024.0);
    let mut d = Drive::new();
    let shapes = d.frame(vec![Event::PointerGone], &mut tab, &v, &f, &rec);
    assert!(
        all_text(&shapes).contains(CHOOSE_STEP),
        "{}",
        all_text(&shapes)
    );
    let echo = format!("1. {}", BenchStep::Echo.title());
    d.click(&echo, &mut tab, &v, &f, &rec);
    let current = |tab: &BenchTab| tab.run.as_ref().and_then(BenchRun::current);
    assert_eq!(current(&tab), Some(BenchStep::ArmOffCentre));
    let third = format!("3. {}", STEPS[2].title());
    d.click(&third, &mut tab, &v, &f, &rec);
    assert_eq!(current(&tab), Some(STEPS[2]));
}

/// Il testo `text` subito sotto «Prova l'armamento».
fn near_button(shapes: &testkit::Shapes, text: &str) -> bool {
    let button = find(shapes, TRY_ARM).expect("il pulsante");
    shapes.texts.iter().any(|d| {
        d.text == text && d.rect.min.y >= button.max.y && d.rect.min.y < button.max.y + 80.0
    })
}

/// Il rifiuto di un clic vale solo per il suo tentativo: sparisce con «Ripeti solo questo passo» e
/// con il pulsante spento (il motivo vero è già accanto), e non torna dopo.
#[test]
fn a_refusal_goes_with_a_retry_or_a_blocked_button() {
    let c = config(None);
    let f = facts();
    let rec = Rec::default();
    let (mut s, tab) = at_arm_off_centre(&c, &f);
    s.notices
        .push_back((f.now + Duration::from_millis(40), echo_refusal()));
    let v = view(&s, Some(&c), 1024.0);
    let refused = |tab: &mut BenchTab, d: &mut Drive| {
        tab.arm_try = Some(ArmTry::at(f.now));
        let shapes = d.frame(vec![Event::PointerGone], tab, &v, &f, &rec);
        assert!(
            near_button(&shapes, &echo_refusal()),
            "{}",
            all_text(&shapes)
        );
    };
    // «Ripeti solo questo passo».
    let mut d = Drive::new();
    let mut retried = tab;
    refused(&mut retried, &mut d);
    let shapes = d.click(RETRY, &mut retried, &v, &f, &rec);
    assert!(
        !near_button(&shapes, &echo_refusal()),
        "{}",
        all_text(&shapes)
    );
    // Il pulsante spento, poi di nuovo acceso.
    let (_, mut off_tab) = at_arm_off_centre(&c, &f);
    let mut d = Drive::new();
    refused(&mut off_tab, &mut d);
    let mut off = s.clone();
    off.activation = None;
    let v_off = view(&off, Some(&c), 1024.0);
    let shapes = d.frame(vec![Event::PointerGone], &mut off_tab, &v_off, &f, &rec);
    assert!(all_text(&shapes).contains(NOT_ACTIVE));
    assert!(
        !near_button(&shapes, &echo_refusal()),
        "{}",
        all_text(&shapes)
    );
    let shapes = d.frame(vec![Event::PointerGone], &mut off_tab, &v, &f, &rec);
    assert!(
        !near_button(&shapes, &echo_refusal()),
        "{}",
        all_text(&shapes)
    );
}

/// Gli avvisi che rispondono a un clic: il rifiuto e l'Arm annullato, con un'ora dopo il
/// segno del clic (un giro prima del clic).
#[test]
fn arm_try_refusal_reads_only_the_answers_after_the_click() {
    let mut s = ready();
    let t0 = Instant::now();
    let ms = |n: u64| t0 + Duration::from_millis(n);
    let click = ArmTry::at(ms(100));
    let mut early = s.clone();
    s.notices
        .push_back((ms(50), format!("{BENCH_ARM_REFUSED}: prima")));
    assert_eq!(arm_try_refusal(&s, click), None);
    s.notices.push_back((ms(110), "Un avviso d'altro".into()));
    assert_eq!(arm_try_refusal(&s, click), None);
    let overridden = format!("{ARM_OVERRIDDEN} «Disarma»");
    s.notices.push_back((ms(120), overridden.clone()));
    assert_eq!(arm_try_refusal(&s, click), Some(overridden.as_str()));
    s.notices.push_back((ms(140), echo_refusal()));
    assert_eq!(arm_try_refusal(&s, click), Some(echo_refusal().as_str()));
    // Il giro che legge il clic può aver preso la sua ora poco prima del clic.
    early.notices.push_back((ms(90), echo_refusal()));
    assert_eq!(
        arm_try_refusal(&early, click),
        Some(echo_refusal().as_str())
    );
}

/// Il passo 2 aperto, con una scheda disarmata in AltHold nella cronologia: il pulsante di
/// prova è acceso.
fn at_arm_off_centre(c: &PadConfig, f: &BenchFacts) -> (PilotStatus, BenchTab) {
    let mut s = ready();
    let mut tab = BenchTab::new();
    tab.run = Some(BenchRun::starting_at(
        f.now,
        bench_setup(&s, Some(c), f),
        pid(),
        BenchStep::ArmOffCentre,
    ));
    s.timeline
        .push_back(gc_core::pilot::bench::BenchObs::Vehicle {
            at: f.now,
            armed: false,
            mode: FlightMode::AltHold.number(),
            critical: false,
        });
    s.timeline
        .push_back(gc_core::pilot::bench::BenchObs::Drive {
            at: f.now,
            mode: DriveMode::Normal,
        });
    s.timeline
        .push_back(gc_core::pilot::bench::BenchObs::Health {
            at: f.now,
            health: PadHealth::Alive,
            life_at: Some(f.now),
        });
    // La cronologia va oltre: il giudice riceve le voci fino a `PASS_LAG` prima dell'ultima.
    s.timeline
        .push_back(gc_core::pilot::bench::BenchObs::Drive {
            at: f.now + gc_core::pilot::bench_run::PASS_LAG,
            mode: DriveMode::Normal,
        });
    s.timeline_seq = 4;
    (s, tab)
}

fn sweep(sizes: &[egui::Vec2], scales: &[f32]) {
    use crate::pages::joypad::ui::Tab;
    use crate::widgets::{self, Icon, PANEL_GAP};
    let c = config(Some(0.05));
    let f = facts();
    let mut worst = ready();
    worst.activation = None;
    worst.props_off = false;
    worst.drive = DriveMode::Cine;
    worst.bench_blockers = vec![NO_SDL_MAPPING.into()];
    worst.health = PadHealth::Silent;
    let mut worst_f = facts();
    worst_f.identity = Err(gc_core::pilot::runtime::BENCH_NO_BOARD.to_string());
    worst_f.not_saved = true;
    worst_f.downloading = true;
    worst_f.disarm_delay = None;
    worst_f.arming_rudder = Some(2.0);
    let ready_s = ready();
    let setup = bench_setup(&ready_s, Some(&c), &f);
    // Il rifiuto dell'eco della sessione vera, accanto al pulsante del passo 2: l'avviso va
    // a capo, e c'è anche nel riquadro degli avvisi.
    let mut refused_s = ready();
    refused_s.notices.push_back((f.now, echo_refusal()));
    let mut not_saved_f = facts();
    not_saved_f.not_saved = true;
    not_saved_f.downloading = true;
    let failed = || {
        let mut tab = BenchTab::new();
        tab.run = Some(BenchRun::finished(f.now, setup.clone(), pid()));
        tab.saved = Some(Err(ConfigError::NoSdlMapping.to_string()));
        tab
    };
    type Make<'a> = Box<dyn Fn() -> BenchTab + 'a>;
    let states: Vec<(&str, &PilotStatus, &BenchFacts, Make)> = vec![
        ("nessuna prova", &ready_s, &f, Box::new(BenchTab::new)),
        (
            "requisiti mancanti",
            &worst,
            &worst_f,
            Box::new(BenchTab::new),
        ),
        (
            "passo 2",
            &ready_s,
            &f,
            Box::new(|| {
                let mut tab = BenchTab::new();
                tab.run = Some(BenchRun::starting_at(
                    f.now,
                    setup.clone(),
                    pid(),
                    BenchStep::ArmOffCentre,
                ));
                tab
            }),
        ),
        (
            "passo 2 con il clic rifiutato",
            &refused_s,
            &f,
            Box::new(|| {
                let mut tab = BenchTab::new();
                tab.run = Some(BenchRun::starting_at(
                    f.now,
                    setup.clone(),
                    pid(),
                    BenchStep::ArmOffCentre,
                ));
                tab.arm_try = Some(ArmTry { after: None });
                tab
            }),
        ),
        (
            "passo 1",
            &ready_s,
            &f,
            Box::new(|| {
                let mut tab = BenchTab::new();
                tab.run = Some(BenchRun::starting_at(
                    f.now,
                    setup.clone(),
                    pid(),
                    BenchStep::Echo,
                ));
                tab
            }),
        ),
        (
            "passo 3",
            &ready_s,
            &f,
            Box::new(|| {
                let mut tab = BenchTab::new();
                tab.run = Some(BenchRun::starting_at(
                    f.now,
                    setup.clone(),
                    pid(),
                    BenchStep::PadOff,
                ));
                tab
            }),
        ),
        (
            "passo 4",
            &ready_s,
            &f,
            Box::new(|| {
                let mut tab = BenchTab::new();
                tab.run = Some(BenchRun::starting_at(
                    f.now,
                    setup.clone(),
                    pid(),
                    BenchStep::PadOutOfRange,
                ));
                tab
            }),
        ),
        (
            "passo 6",
            &ready_s,
            &f,
            Box::new(|| {
                let mut tab = BenchTab::new();
                tab.run = Some(BenchRun::starting_at(
                    f.now,
                    setup.clone(),
                    pid(),
                    BenchStep::StallReader,
                ));
                tab
            }),
        ),
        (
            "passo 7",
            &ready_s,
            &f,
            Box::new(|| {
                let mut tab = BenchTab::new();
                tab.run = Some(BenchRun::starting_at(
                    f.now,
                    setup.clone(),
                    pid(),
                    BenchStep::MuteAll,
                ));
                tab
            }),
        ),
        (
            "passo 8",
            &ready_s,
            &f,
            Box::new(|| {
                let mut tab = BenchTab::new();
                tab.run = Some(BenchRun::starting_at(
                    f.now,
                    setup.clone(),
                    pid(),
                    BenchStep::Background,
                ));
                tab
            }),
        ),
        (
            "passo 9",
            &ready_s,
            &f,
            Box::new(|| {
                let mut tab = BenchTab::new();
                tab.run = Some(BenchRun::starting_at(
                    f.now,
                    setup.clone(),
                    pid(),
                    BenchStep::Kill,
                ));
                tab
            }),
        ),
        ("salvataggio fallito", &ready_s, &f, Box::new(failed)),
        (
            "prova salvata non tolta",
            &ready_s,
            &f,
            Box::new(|| {
                let mut tab = BenchTab::new();
                tab.run = Some(BenchRun::starting_at(
                    f.now,
                    setup.clone(),
                    pid(),
                    BenchStep::Kill,
                ));
                tab.withdrawn = Some(withdraw_words("2026-12-03", Err(ConfigError::NoSdlMapping)));
                tab
            }),
        ),
        (
            "ricomincia chiesto",
            &ready_s,
            &f,
            Box::new(|| {
                let mut tab = BenchTab::new();
                tab.run = Some(BenchRun::starting_at(
                    f.now,
                    setup.clone(),
                    pid(),
                    BenchStep::StopStream,
                ));
                tab.restart_ask = true;
                tab
            }),
        ),
        (
            "finto, passo fermo",
            &ready_s,
            &not_saved_f,
            Box::new(|| {
                let mut tab = BenchTab::new();
                let mut run =
                    BenchRun::starting_at(f.now, setup.clone(), pid(), BenchStep::StopStream);
                run.pause(Pause::Download, DOWNLOADING);
                tab.run = Some(run);
                tab
            }),
        ),
    ];
    for kind in [ThemeKind::Dark, ThemeKind::Light] {
        let t = theme::tokens(kind);
        for &ppp in scales {
            let ctx = testkit::context(kind, ppp);
            for &size in sizes {
                for (name, s, facts, make) in &states {
                    let mut tab = make();
                    let rec = Rec::default();
                    let case = testkit::case(size, kind, ppp, name);
                    let shot = testkit::draw(&ctx, size, egui::style::ScrollStyle::solid(), |ui| {
                        let options: Vec<(Option<Icon>, &str)> =
                            Tab::ALL.iter().map(|x| (None, x.label())).collect();
                        widgets::segmented(ui, &t, &options, 5, true);
                        ui.add_space(PANEL_GAP);
                        let v = view(s, Some(&c), ui.available_width());
                        tab.draw(ui, &t, &v, facts, &rec);
                    });
                    testkit::check(&shot, &case);
                }
            }
        }
    }
}

#[test]
fn the_bench_tab_draws_whole_at_the_minimum_window() {
    sweep(&[testkit::SIZES[0]], &[1.0, 2.0]);
}

#[test]
#[ignore = "lenta: le due finestre a tutte le scale, la fa girare il coordinatore"]
fn the_bench_tab_draws_whole_everywhere() {
    sweep(&testkit::SIZES, &testkit::SCALES);
}

/// Una prova al passo `step` con la scheda e i gesti di `s`, `c` e `f`.
fn at_step(s: &PilotStatus, c: &PadConfig, f: &BenchFacts, step: BenchStep) -> BenchTab {
    let mut tab = BenchTab::new();
    tab.run = Some(BenchRun::starting_at(
        f.now,
        bench_setup(s, Some(c), f),
        pid(),
        step,
    ));
    tab
}

/// C-1: un altro joypad, un'altra configurazione o un'altra scheda, anche dopo i nove passi,
/// fanno ricominciare la prova dal passo 1 e il salvataggio sparisce; il salvataggio porta
/// al runtime l'identità fissata all'avvio.
#[test]
fn a_changed_identity_restarts_the_run() {
    let s = ready();
    let c = config(None);
    let v = view(&s, Some(&c), 1024.0);
    let f = facts();
    let rec = Rec::default();
    let mut tab = BenchTab::new();
    tab.run = Some(BenchRun::finished(
        f.now,
        bench_setup(&s, Some(&c), &f),
        pid(),
    ));
    let mut d = Drive::new();
    d.click(SAVE, &mut tab, &v, &f, &rec);
    assert_eq!(*rec.tested.borrow(), [pid()]);
    let mut changed = facts();
    let mut id = pid();
    id.fingerprint ^= 1;
    changed.identity = Ok(id.clone());
    let shapes = d.frame(vec![], &mut tab, &v, &changed, &rec);
    let text = all_text(&shapes);
    assert_eq!(
        tab.run.as_ref().and_then(BenchRun::current),
        Some(BenchStep::Echo)
    );
    assert!(text.contains(RESTARTED), "{text}");
    assert!(find(&shapes, SAVE).is_none());
    assert_eq!(tab.run.as_ref().map(BenchRun::identity), Some(&id));
    // Non saperlo adesso (il joypad scollegato, la scheda da riconfermare) non è un cambio.
    let mut tab = at_step(&s, &c, &f, BenchStep::PadOff);
    let mut unknown = facts();
    unknown.identity = Err(NO_SDL_MAPPING.to_string());
    d.frame(vec![], &mut tab, &v, &unknown, &rec);
    assert_eq!(
        tab.run.as_ref().and_then(BenchRun::current),
        Some(BenchStep::PadOff)
    );
}

/// I-2: il pulsante di prova è spento durante uno scarico dei parametri, con il passo
/// fermo (qui per dati persi) e senza la casella delle eliche, con il motivo a parole.
#[test]
fn the_step_button_is_off_while_the_step_cannot_judge() {
    let c = config(None);
    let f = facts();
    let rec = Rec::default();
    let mut d = Drive::new();
    // Lo scarico.
    let s = ready();
    let v = view(&s, Some(&c), 1024.0);
    let mut down = facts();
    down.downloading = true;
    let mut tab = at_step(&s, &c, &f, BenchStep::StopStream);
    let shapes = d.click(STOP_STREAM, &mut tab, &v, &down, &rec);
    assert!(all_text(&shapes).contains(DOWNLOADING));
    // Le eliche non confermate.
    let mut props = ready();
    props.props_off = false;
    let v = view(&props, Some(&c), 1024.0);
    let mut tab = at_step(&props, &c, &f, BenchStep::StopStream);
    let shapes = d.click(STOP_STREAM, &mut tab, &v, &f, &rec);
    assert!(all_text(&shapes).contains(PROPS_ON));
    // I dati persi: un buco nella cronologia.
    let mut s = ready();
    s.timeline.push_back(BenchObs::Drive {
        at: f.now,
        mode: DriveMode::Normal,
    });
    s.timeline_seq = 1;
    let mut tab = at_step(&s, &c, &f, BenchStep::StopStream);
    let v = view(&s, Some(&c), 1024.0);
    d.frame(vec![], &mut tab, &v, &f, &rec);
    let mut gap = s.clone();
    gap.timeline.clear();
    gap.timeline.push_back(BenchObs::Drive {
        at: f.now + Duration::from_millis(20),
        mode: DriveMode::Normal,
    });
    gap.timeline_seq = 4;
    let v = view(&gap, Some(&c), 1024.0);
    let shapes = d.click(STOP_STREAM, &mut tab, &v, &f, &rec);
    assert!(all_text(&shapes).contains(DATA_LOST));
    assert!(rec.sent.borrow().is_empty(), "{:?}", rec.sent.borrow());
}

/// I-4: con il joypad finto o con il simulatore la scheda lo dice prima di cominciare (con
/// icona e parole, senza fermare la partenza) e il salvataggio è spento con lo stesso testo.
#[test]
fn fake_pad_or_simulator_is_said_before_starting() {
    let s = ready();
    let c = config(None);
    let v = view(&s, Some(&c), 1024.0);
    let mut f = facts();
    f.not_saved = true;
    let setup = bench_setup(&s, Some(&c), &f);
    let reqs = requirements(&v, &setup, &f);
    let r = reqs
        .iter()
        .find(|r| r.detail == NOT_SAVED)
        .expect("requisito del finto");
    assert_eq!((r.state, r.blocks), (ReqState::Warn, false));
    assert_eq!(start_blocker(&reqs), None);
    let rec = Rec::default();
    let mut tab = BenchTab::new();
    let mut d = Drive::new();
    let shapes = d.frame(vec![], &mut tab, &v, &f, &rec);
    assert!(all_text(&shapes).contains(NOT_SAVED));
    tab.run = Some(BenchRun::finished(f.now, setup, pid()));
    d.click(SAVE, &mut tab, &v, &f, &rec);
    assert!(rec.saved.borrow().is_empty());
    // Con il joypad vero il requisito è a posto.
    let reqs = requirements(&v, &bench_setup(&s, Some(&c), &facts()), &facts());
    assert!(reqs.iter().all(|r| r.detail != NOT_SAVED));
}

/// M-a: «Ricomincia dal passo 1» chiede prima; M-c: senza l'attivazione per la prova il
/// passo aspetta e, tornata, ricomincia.
#[test]
fn restart_asks_first_and_a_lost_activation_holds_the_step() {
    let s = ready();
    let c = config(None);
    let v = view(&s, Some(&c), 1024.0);
    let f = facts();
    let rec = Rec::default();
    let mut d = Drive::new();
    let mut tab = at_step(&s, &c, &f, BenchStep::StopStream);
    let shapes = d.click(RESTART, &mut tab, &v, &f, &rec);
    assert!(all_text(&shapes).contains(RESTART_QUESTION));
    assert_eq!(
        tab.run.as_ref().and_then(BenchRun::current),
        Some(BenchStep::StopStream)
    );
    d.click(RESTART_YES, &mut tab, &v, &f, &rec);
    assert_eq!(
        tab.run.as_ref().and_then(BenchRun::current),
        Some(BenchStep::Echo)
    );
    let mut off = ready();
    off.activation = None;
    let v_off = view(&off, Some(&c), 1024.0);
    let shapes = d.frame(vec![], &mut tab, &v_off, &f, &rec);
    assert!(all_text(&shapes).contains(NOT_ACTIVE_RUN));
    let shapes = d.frame(vec![], &mut tab, &v, &f, &rec);
    assert!(all_text(&shapes).contains(ACTIVE_AGAIN));
    assert!(rec.sent.borrow().is_empty());
}

/// M-f: con un'altra scheda della pagina davanti la prova legge lo stesso la cronologia.
#[test]
fn the_run_follows_the_timeline_from_another_tab() {
    let mut s = ready();
    let c = config(None);
    let f = facts();
    for k in 0..3u64 {
        s.timeline.push_back(BenchObs::Drive {
            at: f.now + Duration::from_millis(20 * k),
            mode: DriveMode::Normal,
        });
    }
    s.timeline_seq = 3;
    let v = view(&s, Some(&c), 1024.0);
    let mut tab = at_step(&s, &c, &f, BenchStep::Echo);
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let rec = Rec::default();
    let _ = ctx.run_ui(egui::RawInput::default(), |ui| {
        tab.follow_with(ui, &v, &f, &rec)
    });
    assert_eq!(tab.run.as_ref().and_then(BenchRun::cursor), Some(3));
}

/// n-1 della ri-revisione 2 del task 25: una voce in ritardo che riapre un passo superato
/// dopo «Salva» toglie la prova salvata dal file (per l'identità provata) e la scheda lo
/// dice; anche con un'altra scheda della pagina davanti. Una prova non salvata non si tocca.
#[test]
fn a_late_entry_after_saving_withdraws_the_saved_pass() {
    let c = config(None);
    let f = facts();
    let late = |s: &mut PilotStatus| {
        s.timeline.push_back(BenchObs::Drive {
            at: f.now - Duration::from_millis(10),
            mode: DriveMode::Normal,
        });
        s.timeline_seq = 1;
    };
    let finished = |s: &PilotStatus| {
        let mut tab = BenchTab::new();
        tab.run = Some(BenchRun::finished_at(
            f.now,
            bench_setup(s, Some(&c), &f),
            pid(),
            f.now,
        ));
        tab
    };
    let s = ready();
    let v = view(&s, Some(&c), 1024.0);
    let mut d = Drive::new();
    // Salvata, poi la voce in ritardo.
    let rec = Rec::default();
    let mut tab = finished(&s);
    d.click(SAVE, &mut tab, &v, &f, &rec);
    assert_eq!(rec.saved.borrow().len(), 1);
    let mut back = ready();
    late(&mut back);
    let v_back = view(&back, Some(&c), 1024.0);
    let shapes = d.frame(vec![], &mut tab, &v_back, &f, &rec);
    let text = all_text(&shapes);
    assert_eq!(
        tab.run.as_ref().and_then(BenchRun::current),
        Some(BenchStep::Kill)
    );
    assert_eq!(*rec.withdrawn.borrow(), [pid()]);
    assert!(text.contains(WITHDRAWN), "{text}");
    assert!(text.contains("è tolta dal file"), "{text}");
    assert!(find(&shapes, SAVE).is_none());
    // Una volta sola.
    d.frame(vec![], &mut tab, &v_back, &f, &rec);
    assert_eq!(rec.withdrawn.borrow().len(), 1);
    // Con un'altra scheda davanti.
    let rec = Rec::default();
    let mut tab = finished(&s);
    d.click(SAVE, &mut tab, &v, &f, &rec);
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let _ = ctx.run_ui(egui::RawInput::default(), |ui| {
        tab.follow_with(ui, &v_back, &f, &rec)
    });
    assert_eq!(*rec.withdrawn.borrow(), [pid()]);
    // Non salvata: niente da togliere.
    let rec = Rec::default();
    let mut tab = finished(&s);
    d.frame(vec![], &mut tab, &v_back, &f, &rec);
    assert_eq!(
        tab.run.as_ref().and_then(BenchRun::current),
        Some(BenchStep::Kill)
    );
    assert!(rec.withdrawn.borrow().is_empty());
}

/// Una voce in ritardo nella cronologia: rimette in dubbio un passo di una prova finita a
/// `f.now`.
fn with_late_entry(f: &BenchFacts) -> PilotStatus {
    let mut s = ready();
    s.timeline.push_back(BenchObs::Drive {
        at: f.now - Duration::from_millis(10),
        mode: DriveMode::Normal,
    });
    s.timeline_seq = 1;
    s
}

/// Una prova finita a `f.now` per `id` e salvata con «Salva».
fn finished_and_saved(
    s: &PilotStatus,
    c: &PadConfig,
    f: &BenchFacts,
    id: BenchIdentity,
    rec: &Rec,
) -> BenchTab {
    let mut tab = BenchTab::new();
    tab.run = Some(BenchRun::finished_at(
        f.now,
        bench_setup(s, Some(c), f),
        id,
        f.now,
    ));
    let v = view(s, Some(c), 1024.0);
    Drive::new().click(SAVE, &mut tab, &v, f, rec);
    assert!(matches!(tab.saved, Some(Ok(_))), "salvata");
    tab
}

/// n3-2 della ri-revisione 3 del task 25: una prova salvata che ricomincia dal passo 1 per
/// un'identità cambiata non porta il salvataggio nella corsa nuova. Finita, una voce in
/// ritardo non toglie dal file una prova che questa corsa non ha salvato, e la pagina non la
/// dice salvata.
#[test]
fn a_restarted_run_forgets_the_old_save() {
    let c = config(None);
    let f = facts();
    let s = ready();
    let v = view(&s, Some(&c), 1024.0);
    let rec = Rec::default();
    let mut tab = finished_and_saved(&s, &c, &f, pid(), &rec);
    tab.withdrawn = Some(Ok("di prima".into()));
    let mut changed = facts();
    let mut id = pid();
    id.fingerprint ^= 1;
    changed.identity = Ok(id.clone());
    let mut d = Drive::new();
    d.frame(vec![], &mut tab, &v, &changed, &rec);
    assert_eq!(
        tab.run.as_ref().and_then(BenchRun::current),
        Some(BenchStep::Echo)
    );
    assert!(tab.saved.is_none(), "{:?}", tab.saved);
    assert!(tab.withdrawn.is_none(), "{:?}", tab.withdrawn);
    // La corsa nuova finita, poi una voce in ritardo.
    tab.run = Some(BenchRun::finished_at(
        changed.now,
        bench_setup(&s, Some(&c), &changed),
        id,
        changed.now,
    ));
    let back = with_late_entry(&changed);
    let shapes = d.frame(
        vec![],
        &mut tab,
        &view(&back, Some(&c), 1024.0),
        &changed,
        &rec,
    );
    let text = all_text(&shapes);
    assert_eq!(
        tab.run.as_ref().and_then(BenchRun::current),
        Some(BenchStep::Kill)
    );
    assert!(rec.withdrawn.borrow().is_empty());
    assert!(!text.contains("salvata il"), "{text}");
}

/// n3-3 della ri-revisione 3 del task 25: con un'altra pagina davanti o la finestra ridotta a
/// icona (il guscio chiama solo `Page::poll` del joypad, mai `ui`) una voce in ritardo toglie
/// la prova salvata, prima che esca dalla cronologia.
#[test]
fn a_late_entry_withdraws_the_saved_pass_with_another_page_in_front() {
    let c = config(None);
    let f = facts();
    let s = ready();
    let back = with_late_entry(&f);
    // `watch`, senza un `Ui`.
    let rec = Rec::default();
    let mut tab = finished_and_saved(&s, &c, &f, pid(), &rec);
    tab.watch(&back, &rec, f.now);
    assert_eq!(
        tab.run.as_ref().and_then(BenchRun::current),
        Some(BenchStep::Kill)
    );
    assert_eq!(*rec.withdrawn.borrow(), [pid()]);
    // Il `poll` della pagina del joypad, con il runtime vero.
    let gcs = gc_core::link::Gcs::start(Box::new(|| {}));
    let (pilot, _stepper) = crate::banner::tests::stepped_pilot();
    let cx = crate::pages::PollCx {
        gcs: &gcs,
        meta: gc_core::params::meta::MetaDb::embedded(),
        sim: None,
        esc: &crate::pages::EscStore::load(None),
        window: &eframe::Frame::_new_kittest(),
        pilot: &pilot,
        pilot_status: &back,
        now: std::time::Instant::now(),
        wall: std::time::SystemTime::now(),
    };
    let mut page = crate::pages::joypad::Joypad::new();
    // n5-2: senza prova né rimozioni da ritentare la finestra ridotta a icona non chiede giri;
    // con una prova sì.
    assert!(!crate::pages::Page::busy_while_hidden(&page));
    page.bench = finished_and_saved(&s, &c, &f, pid(), &Rec::default());
    assert!(crate::pages::Page::busy_while_hidden(&page));
    crate::pages::Page::poll(&mut page, &cx);
    assert_eq!(
        page.bench.run.as_ref().and_then(BenchRun::current),
        Some(BenchStep::Kill)
    );
    assert!(
        matches!(&page.bench.withdrawn, Some(Ok(t)) if t.contains(WITHDRAWN)),
        "{:?}",
        page.bench.withdrawn
    );
    assert!(page.bench.saved.is_none());
}

/// n-1: le parole della prova tolta, anche quando nel file non c'era o non si toglie.
#[test]
fn the_withdrawal_says_how_it_went() {
    let ok = withdraw_words("2026-12-03", Ok(true));
    assert!(ok
        .as_ref()
        .is_ok_and(|t| t.contains("2026-12-03") && t.contains("tolta")));
    let gone = withdraw_words("2026-12-03", Ok(false));
    assert!(gone
        .as_ref()
        .is_ok_and(|t| t.contains("non è più nel file")));
    let bad = withdraw_words("2026-12-03", Err(ConfigError::NoSdlMapping));
    let e = ConfigError::NoSdlMapping.to_string();
    assert!(bad
        .as_ref()
        .is_err_and(|t| t.contains(&e) && t.contains("ancora superata")));
}

/// Lo stato `ready()` con la cronologia `entries` (istanti dopo `base`, in ms) che finisce
/// alla voce n. `last`.
fn with_timeline(base: Instant, entries: &[i64], last: u64) -> PilotStatus {
    let mut s = ready();
    for ms in entries {
        let at = if *ms < 0 {
            base - Duration::from_millis(ms.unsigned_abs())
        } else {
            base + Duration::from_millis(ms.unsigned_abs())
        };
        s.timeline.push_back(BenchObs::Drive {
            at,
            mode: DriveMode::Normal,
        });
    }
    s.timeline_seq = last;
    s
}

/// n4-1 della ri-revisione 4 del task 25: con una prova in corso e un'altra pagina davanti
/// (solo `watch`), una voce in ritardo che smentisce il passo 1 già superato esce dalla
/// cronologia prima del ritorno; al ritorno sulla pagina del joypad la prova la riceve dalla
/// coda, nell'ordine e con la sua ora, e il passo 1 torna in dubbio.
#[test]
fn a_late_entry_with_another_page_in_front_reopens_a_passed_step() {
    let c = config(None);
    let f = facts();
    let rec = Rec::default();
    let s = ready();
    let mut tab = BenchTab::new();
    tab.run = Some(BenchRun::starting_after_pass(
        f.now,
        bench_setup(&s, Some(&c), &f),
        pid(),
        STEPS[1],
        f.now,
    ));
    let mut d = Drive::new();
    // Sulla pagina: la voce n. 0.
    let first = with_timeline(f.now, &[20], 1);
    d.frame(vec![], &mut tab, &view(&first, Some(&c), 1024.0), &f, &rec);
    assert_eq!(tab.run.as_ref().and_then(BenchRun::cursor), Some(1));
    // Su un'altra pagina: la voce n. 1 in ritardo, prima del superamento del passo 1.
    tab.watch(&with_timeline(f.now, &[20, -10, 40], 3), &rec, f.now);
    // Le voci n. 0-2 escono dalla cronologia.
    let after = with_timeline(f.now, &[60, 80], 5);
    tab.watch(&after, &rec, f.now);
    assert_eq!(
        tab.run.as_ref().and_then(BenchRun::current),
        Some(STEPS[1]),
        "il giudice non riceve niente con un'altra pagina davanti"
    );
    // Il ritorno.
    let shapes = d.frame(vec![], &mut tab, &view(&after, Some(&c), 1024.0), &f, &rec);
    let text = all_text(&shapes);
    assert_eq!(
        tab.run.as_ref().and_then(BenchRun::current),
        Some(STEPS[0]),
        "{text}"
    );
    assert!(text.contains(LATE_ENTRY), "{text}");
    assert!(!text.contains(DATA_LOST), "{text}");
    assert_eq!(tab.run.as_ref().and_then(BenchRun::cursor), Some(5));
}

/// n4-1: una coda che copre più di `BACKLOG_SPAN` si butta, e al ritorno la prova ricomincia
/// dal passo 1 e lo dice: una voce buttata poteva smentire un passo superato.
#[test]
fn a_backlog_too_long_restarts_the_run() {
    let c = config(None);
    let f = facts();
    let rec = Rec::default();
    let s = ready();
    let mut tab = at_step(&s, &c, &f, BenchStep::Kill);
    let span = i64::try_from(BACKLOG_SPAN.as_millis()).unwrap_or(i64::MAX);
    let away = with_timeline(f.now, &[0, span + 1000], 2);
    tab.watch(&away, &rec, f.now);
    assert!(tab.backlog.is_empty());
    let mut d = Drive::new();
    let shapes = d.frame(vec![], &mut tab, &view(&away, Some(&c), 1024.0), &f, &rec);
    let text = all_text(&shapes);
    assert_eq!(
        tab.run.as_ref().and_then(BenchRun::current),
        Some(STEPS[0]),
        "{text}"
    );
    assert!(text.contains(&backlog_lost_words()), "{text}");
}

/// n5-1 della ri-revisione 5 del task 25: con il cursore della prova già avanzato, una coda
/// buttata non lascia al ritorno un buco di numeri. La prova ricomincia dal passo 1 e lo dice
/// (`backlog_lost_words`), senza «dati persi» e senza un tentativo scartato al passo 1 che il
/// pilota non ha fatto.
#[test]
fn a_backlog_too_long_restarts_from_step_one_without_a_data_loss() {
    let c = config(None);
    let f = facts();
    let rec = Rec::default();
    let s = ready();
    let mut tab = at_step(&s, &c, &f, BenchStep::Kill);
    let mut d = Drive::new();
    // Sulla pagina: le voci n. 0-1.
    let first = with_timeline(f.now, &[10, 20], 2);
    d.frame(vec![], &mut tab, &view(&first, Some(&c), 1024.0), &f, &rec);
    assert_eq!(tab.run.as_ref().and_then(BenchRun::cursor), Some(2));
    let step_one = |tab: &BenchTab| {
        tab.run
            .as_ref()
            .map(BenchRun::attempts)
            .and_then(|a| a.first().copied())
    };
    let before = step_one(&tab);
    // Su un'altra pagina: le voci n. 2-3 coprono più di `BACKLOG_SPAN`, la coda si butta.
    let span = i64::try_from(BACKLOG_SPAN.as_millis()).unwrap_or(i64::MAX);
    tab.watch(
        &with_timeline(f.now, &[10, 20, 30, span + 1000], 4),
        &rec,
        f.now,
    );
    assert!(tab.backlog_lost);
    // Il ritorno: la cronologia tiene solo le voci n. 10-11, degli ultimi 30 s.
    let back = with_timeline(f.now, &[span + 30_000, span + 31_000], 12);
    let shapes = d.frame(vec![], &mut tab, &view(&back, Some(&c), 1024.0), &f, &rec);
    let text = all_text(&shapes);
    assert_eq!(
        tab.run.as_ref().and_then(BenchRun::current),
        Some(STEPS[0]),
        "{text}"
    );
    assert!(text.contains(&backlog_lost_words()), "{text}");
    assert!(!text.contains(DATA_LOST), "{text}");
    assert_eq!(tab.run.as_ref().and_then(BenchRun::cursor), Some(12));
    assert_eq!(
        step_one(&tab),
        before,
        "nessun tentativo scartato in più al passo 1"
    );
}

/// Lo stato `base` con la cronologia `entries`, in ordine dei loro istanti, che finisce alla
/// voce n. `last`.
fn with_entries(base: &PilotStatus, mut entries: Vec<BenchObs>, last: u64) -> PilotStatus {
    entries.sort_by_key(BenchObs::at);
    let mut s = base.clone();
    s.timeline = entries.into();
    s.timeline_seq = last;
    s
}

/// Un HEARTBEAT disarmato al secondo, da `from` a `to` compresi.
fn disarmed_beats(from: Instant, to: Instant) -> Vec<BenchObs> {
    let mut v = Vec::new();
    let mut at = from;
    while at <= to {
        v.push(BenchObs::Vehicle {
            at,
            armed: false,
            mode: 2,
            critical: false,
        });
        at += Duration::from_secs(1);
    }
    v
}

/// n6-1 della ri-revisione 6 del task 25: dopo la coda buttata il giudice del passo 1 si
/// apre oltre il buco, come dopo «Ripeti solo questo passo». Il primo giro completo delle otto
/// direzioni dopo il ritorno, con un HEARTBEAT al secondo, supera il passo: niente
/// «Fallito» per un buco di HEARTBEAT che il pilota non ha fatto, nessun tentativo in più.
#[test]
fn after_a_backlog_too_long_the_first_full_sweep_passes_step_one() {
    let c = config(None);
    let f = facts();
    let rec = Rec::default();
    let s = echo_ready();
    let mut tab = at_step(&s, &c, &f, BenchStep::Kill);
    let mut d = Drive::new();
    let ms = |x: u64| f.now + Duration::from_millis(x);
    let first = with_entries(&s, disarmed_beats(ms(0), ms(2000)), 3);
    d.frame(vec![], &mut tab, &view(&first, Some(&c), 1024.0), &f, &rec);
    let before = tab.run.as_ref().map(BenchRun::attempts);
    // Su un'altra pagina: la coda copre più di `BACKLOG_SPAN` e si butta.
    let span = u64::try_from(BACKLOG_SPAN.as_millis()).unwrap_or(u64::MAX);
    let mut away = disarmed_beats(ms(0), ms(3000));
    away.push(BenchObs::Drive {
        at: ms(span + 4000),
        mode: DriveMode::Normal,
    });
    tab.watch(&with_entries(&s, away, 5), &rec, f.now);
    assert!(tab.backlog_lost);
    // Il ritorno: la cronologia degli ultimi 30 s, con lo stato di adesso.
    let back = span + 60_000;
    let mut kept = disarmed_beats(ms(back - 29_000), ms(back));
    kept.extend(pad_state(ms(back - 29_000)));
    let last = 1000;
    let shown = with_entries(&s, kept.clone(), last);
    d.frame(vec![], &mut tab, &view(&shown, Some(&c), 1024.0), &f, &rec);
    assert_eq!(tab.run.as_ref().and_then(BenchRun::current), Some(STEPS[0]));
    let more = eight_way(ms(back + 1000));
    let n = more.len() as u64;
    kept.extend(more);
    let after = with_entries(&s, kept, last + n);
    let shapes = d.frame(vec![], &mut tab, &view(&after, Some(&c), 1024.0), &f, &rec);
    let text = all_text(&shapes);
    let results = tab.run.as_ref().map(BenchRun::results).unwrap_or_default();
    assert_eq!(
        results.first(),
        Some(&(BenchStep::Echo, StepVerdict::Passed)),
        "{results:?}\n{text}"
    );
    let attempts = tab.run.as_ref().map(BenchRun::attempts);
    assert_eq!(
        attempts.as_ref().and_then(|a| a.first()),
        before.as_ref().and_then(|a| a.first()),
        "nessun tentativo in più al passo 1"
    );
}

/// Lo stato `ready()` con i canali della scheda letti: l'eco si verifica.
fn echo_ready() -> PilotStatus {
    let mut s = ready();
    let params: HashMap<String, f32> = parse_param_file(BASELINE_PARAMS)
        .unwrap_or_else(|e| panic!("file dei parametri: {e:?}"))
        .into_iter()
        .collect();
    s.board = gc_core::pilot::board::BoardModel::from_params(&params).ok();
    assert!(s.board.is_some());
    s
}

/// Le levette al centro all'istante `at`.
fn neutral(at: Instant) -> BenchObs {
    BenchObs::Shaped {
        at,
        sticks: Sticks {
            pitch: 0.0,
            roll: 0.0,
            climb: 0.0,
            yaw: 0.0,
        },
    }
}

/// Lo stato del joypad all'istante `at`: guida Normale, joypad vivo, levette al centro.
fn pad_state(at: Instant) -> Vec<BenchObs> {
    vec![
        BenchObs::Drive {
            at,
            mode: DriveMode::Normal,
        },
        BenchObs::Health {
            at,
            health: PadHealth::Alive,
            life_at: Some(at),
        },
        neutral(at),
    ]
}

/// Il giro delle otto direzioni da `from`: una direzione al secondo con l'eco giusta e le
/// levette al centro, un HEARTBEAT disarmato al secondo per 13 s e un giro del pilota a
/// 14 s, che porta la cronologia oltre `PASS_LAG`.
fn eight_way(from: Instant) -> Vec<BenchObs> {
    let eight: [([f32; 4], [u16; 4]); 8] = [
        ([1.0, 0.0, 0.0, 0.0], [1500, 1100, 1500, 1500]),
        ([-1.0, 0.0, 0.0, 0.0], [1500, 1900, 1500, 1500]),
        ([0.0, 1.0, 0.0, 0.0], [1900, 1500, 1500, 1500]),
        ([0.0, -1.0, 0.0, 0.0], [1100, 1500, 1500, 1500]),
        ([0.0, 0.0, 1.0, 0.0], [1500, 1500, 1900, 1500]),
        ([0.0, 0.0, -1.0, 0.0], [1500, 1500, 1100, 1500]),
        ([0.0, 0.0, 0.0, 1.0], [1500, 1500, 1500, 1900]),
        ([0.0, 0.0, 0.0, -1.0], [1500, 1500, 1500, 1100]),
    ];
    let ms = |x: u64| from + Duration::from_millis(x);
    let mut v = disarmed_beats(from, ms(13_000));
    for (i, (st, ch)) in eight.iter().enumerate() {
        let at = 1000 * i as u64;
        v.push(BenchObs::Shaped {
            at: ms(at),
            sticks: Sticks {
                pitch: st[0],
                roll: st[1],
                climb: st[2],
                yaw: st[3],
            },
        });
        v.push(BenchObs::Echo {
            at: ms(at + 600),
            ch: *ch,
        });
        v.push(neutral(ms(at + 800)));
        v.push(BenchObs::Echo {
            at: ms(at + 900),
            ch: [1500; 4],
        });
    }
    v.push(BenchObs::LateTick {
        at: ms(14_000),
        missed: 0,
    });
    v.sort_by_key(BenchObs::at);
    v
}

/// Il giro dell'app (`GcApp`): a ogni fotogramma, ogni 50 ms da `from` a `to` compresi (ms
/// dopo `f.now`), `watch` (da `GcApp::logic`) e poi il disegno della scheda (da `ui`), con
/// la cronologia delle voci di `entries` (in ordine dei loro istanti) fino a quell'istante,
/// dalla voce n. `seq0`. Negli istanti di `away` solo `watch`: un'altra pagina a schermo o
/// la finestra ridotta a icona. Dà il testo di ogni fotogramma disegnato, con il suo istante.
struct AppFrames<'a> {
    base: &'a PilotStatus,
    c: &'a PadConfig,
    f: &'a BenchFacts,
    entries: &'a [BenchObs],
    seq0: u64,
}

impl AppFrames<'_> {
    fn run(
        &self,
        d: &mut Drive,
        tab: &mut BenchTab,
        rec: &Rec,
        (from, to): (u64, u64),
        away: std::ops::Range<u64>,
    ) -> Vec<(u64, String)> {
        let mut texts = Vec::new();
        let mut t = from;
        while t <= to {
            let now = self.f.now + Duration::from_millis(t);
            let seen: Vec<BenchObs> = self
                .entries
                .iter()
                .filter(|o| o.at() <= now)
                .cloned()
                .collect();
            let n = seen.len() as u64;
            let s = with_entries(self.base, seen, self.seq0 + n);
            tab.watch(&s, rec, now);
            if !away.contains(&t) {
                let g = BenchFacts {
                    now,
                    ..self.f.clone()
                };
                let shapes = d.frame(vec![], tab, &view(&s, Some(self.c), 1024.0), &g, rec);
                texts.push((t, all_text(&shapes)));
            }
            t += 50;
        }
        texts
    }
}

/// n7-1 della ri-revisione 7 del task 25: come nell'app, `watch` e poi il disegno a ogni
/// fotogramma, con la cronologia che cresce di qualche voce per volta. Il giro delle otto
/// direzioni davanti alla pagina supera il passo 1: il passo non si riapre mai con
/// «la pagina del joypad non era a schermo», e nessun tentativo in più.
#[test]
fn with_the_page_on_screen_the_sweep_passes_step_one() {
    let c = config(None);
    let f = facts();
    let rec = Rec::default();
    let s = echo_ready();
    let ms = |x: u64| f.now + Duration::from_millis(x);
    let mut tab = BenchTab::new();
    // «Comincia la prova» è un clic nel disegno: il disegno c'è già stato.
    tab.run = Some(BenchRun::new(f.now, bench_setup(&s, Some(&c), &f), pid()));
    let mut d = Drive::new();
    d.frame(vec![], &mut tab, &view(&s, Some(&c), 1024.0), &f, &rec);
    let before = tab.run.as_ref().map(BenchRun::attempts);
    let mut entries = pad_state(ms(0));
    entries.extend(disarmed_beats(ms(0), ms(0)));
    entries.extend(eight_way(ms(1000)));
    entries.sort_by_key(BenchObs::at);
    let app = AppFrames {
        base: &s,
        c: &c,
        f: &f,
        entries: &entries,
        seq0: 0,
    };
    let texts = app.run(&mut d, &mut tab, &rec, (0, 16_000), 0..0);
    for (t, text) in &texts {
        assert!(!text.contains(AWAY_RUN), "a {t} ms: {text}");
    }
    let results = tab.run.as_ref().map(BenchRun::results).unwrap_or_default();
    assert_eq!(
        results.first(),
        Some(&(BenchStep::Echo, StepVerdict::Passed)),
        "{results:?}"
    );
    assert_eq!(tab.run.as_ref().map(BenchRun::attempts), before);
}

/// n7-1: un'uscita vera dalla pagina (un secondo di soli `watch`, come con un'altra pagina
/// davanti o la finestra ridotta a icona) a metà del giro riapre il passo in corso al
/// ritorno, e solo allora lo dice; il giro rifatto davanti alla pagina lo supera, senza
/// tentativi in più.
#[test]
fn a_real_exit_reopens_the_step_in_progress() {
    let c = config(None);
    let f = facts();
    let rec = Rec::default();
    let s = echo_ready();
    let ms = |x: u64| f.now + Duration::from_millis(x);
    let mut tab = BenchTab::new();
    tab.run = Some(BenchRun::new(f.now, bench_setup(&s, Some(&c), &f), pid()));
    let mut d = Drive::new();
    d.frame(vec![], &mut tab, &view(&s, Some(&c), 1024.0), &f, &rec);
    let before = tab.run.as_ref().map(BenchRun::attempts);
    let mut entries = pad_state(ms(0));
    entries.extend(disarmed_beats(ms(0), ms(0)));
    entries.extend(eight_way(ms(1000)));
    entries.extend(eight_way(ms(15_000)));
    entries.sort_by_key(BenchObs::at);
    let app = AppFrames {
        base: &s,
        c: &c,
        f: &f,
        entries: &entries,
        seq0: 0,
    };
    let texts = app.run(&mut d, &mut tab, &rec, (0, 14_950), 4000..5000);
    for (t, text) in &texts {
        assert_eq!(text.contains(AWAY_RUN), *t >= 5000, "a {t} ms: {text}");
        assert!(!text.contains("Fallito"), "a {t} ms: {text}");
    }
    assert_eq!(tab.run.as_ref().and_then(BenchRun::current), Some(STEPS[0]));
    app.run(&mut d, &mut tab, &rec, (15_000, 30_000), 0..0);
    let results = tab.run.as_ref().map(BenchRun::results).unwrap_or_default();
    assert_eq!(
        results.first(),
        Some(&(BenchStep::Echo, StepVerdict::Passed)),
        "{results:?}"
    );
    assert_eq!(tab.run.as_ref().map(BenchRun::attempts), before);
}

/// n7-2 della ri-revisione 7 del task 25: dopo una coda buttata il ritorno trova la
/// cronologia vuota (30 s senza HEARTBEAT né cambi). La prova ricomincia dal passo 1 e lo
/// dice, con il passo fermo senza contare finché non arriva una voce: il giudice si apre
/// dopo la prima, oltre il buco, e il giro completo del pilota supera il passo 1, senza
/// «Fallito» per un buco di HEARTBEAT che comprende i minuti fuori dalla pagina.
#[test]
fn after_a_backlog_too_long_an_empty_timeline_waits_for_the_first_entry() {
    let c = config(None);
    let f = facts();
    let rec = Rec::default();
    let s = echo_ready();
    let mut tab = at_step(&s, &c, &f, BenchStep::Kill);
    let mut d = Drive::new();
    let ms = |x: u64| f.now + Duration::from_millis(x);
    let mut first = pad_state(ms(0));
    first.extend(disarmed_beats(ms(0), ms(2000)));
    let n0 = first.len() as u64;
    d.frame(
        vec![],
        &mut tab,
        &view(&with_entries(&s, first.clone(), n0), Some(&c), 1024.0),
        &f,
        &rec,
    );
    let before = tab.run.as_ref().map(BenchRun::attempts);
    // Su un'altra pagina: la coda copre più di `BACKLOG_SPAN` e si butta.
    let span = u64::try_from(BACKLOG_SPAN.as_millis()).unwrap_or(u64::MAX);
    let mut away = first;
    away.extend(disarmed_beats(ms(3000), ms(3000)));
    away.push(BenchObs::Drive {
        at: ms(span + 4000),
        mode: DriveMode::Normal,
    });
    tab.watch(&with_entries(&s, away, n0 + 2), &rec, f.now);
    assert!(tab.backlog_lost);
    // Il ritorno con la cronologia vuota; il pilota ricomincia un secondo dopo.
    let back = span + 60_000;
    let entries = eight_way(ms(back + 1000));
    let app = AppFrames {
        base: &s,
        c: &c,
        f: &f,
        entries: &entries,
        seq0: n0 + 2,
    };
    let texts = app.run(&mut d, &mut tab, &rec, (back, back + 900), 0..0);
    for (t, text) in &texts {
        assert!(text.contains(&backlog_lost_words()), "a {t} ms: {text}");
    }
    assert_eq!(tab.run.as_ref().and_then(BenchRun::current), Some(STEPS[0]));
    let texts = app.run(&mut d, &mut tab, &rec, (back + 950, back + 16_000), 0..0);
    for (t, text) in &texts {
        assert!(!text.contains("Fallito"), "a {t} ms: {text}");
    }
    let results = tab.run.as_ref().map(BenchRun::results).unwrap_or_default();
    assert_eq!(
        results.first(),
        Some(&(BenchStep::Echo, StepVerdict::Passed)),
        "{results:?}"
    );
    assert_eq!(
        tab.run
            .as_ref()
            .map(BenchRun::attempts)
            .and_then(|a| a.first().copied()),
        before.and_then(|a| a.first().copied()),
        "nessun tentativo in più al passo 1"
    );
}

/// n4-3 della ri-revisione 4 del task 25: una rimozione dal file non riuscita si ritenta
/// ogni `WITHDRAW_RETRY`, anche con un'altra pagina davanti, finché non riesce; le parole lo
/// seguono. Una prova nuova salvata per la stessa coppia ferma i tentativi.
#[test]
fn a_failed_withdrawal_is_retried_until_it_succeeds() {
    let c = config(None);
    let f = facts();
    let s = ready();
    let back = with_late_entry(&f);
    let locked = || ConfigError::Io("accesso negato".into());
    let rec = Rec::default();
    let mut tab = finished_and_saved(&s, &c, &f, pid(), &rec);
    *rec.withdraw_answers.borrow_mut() = vec![Err(locked()), Err(locked())];
    tab.watch(&back, &rec, f.now);
    assert_eq!(rec.withdrawn.borrow().len(), 1);
    assert!(
        matches!(&tab.withdrawn, Some(Err(t)) if t.contains("ritenta")),
        "{:?}",
        tab.withdrawn
    );
    // Non prima del tempo.
    tab.watch(&back, &rec, f.now + WITHDRAW_RETRY / 2);
    assert_eq!(rec.withdrawn.borrow().len(), 1);
    tab.watch(&back, &rec, f.now + WITHDRAW_RETRY);
    assert_eq!(rec.withdrawn.borrow().len(), 2);
    assert!(matches!(tab.withdrawn, Some(Err(_))), "{:?}", tab.withdrawn);
    // Il file sbloccato: tolta, e basta tentativi.
    tab.watch(&back, &rec, f.now + WITHDRAW_RETRY * 2);
    assert_eq!(*rec.withdrawn.borrow(), [pid(), pid(), pid()]);
    assert!(
        matches!(&tab.withdrawn, Some(Ok(t)) if t.contains("è tolta dal file")),
        "{:?}",
        tab.withdrawn
    );
    tab.watch(&back, &rec, f.now + WITHDRAW_RETRY * 3);
    assert_eq!(rec.withdrawn.borrow().len(), 3);
    // Non riuscita, poi una prova nuova salvata per la stessa coppia: non si tocca.
    let rec = Rec::default();
    let mut tab = finished_and_saved(&s, &c, &f, pid(), &rec);
    *rec.withdraw_answers.borrow_mut() = vec![Err(locked())];
    tab.watch(&back, &rec, f.now);
    tab.run = Some(BenchRun::finished(
        f.now,
        bench_setup(&s, Some(&c), &f),
        pid(),
    ));
    let v = view(&s, Some(&c), 1024.0);
    Drive::new().click(SAVE, &mut tab, &v, &f, &rec);
    assert!(matches!(tab.saved, Some(Ok(_))), "{:?}", tab.saved);
    tab.watch(&s, &rec, f.now + WITHDRAW_RETRY * 2);
    assert_eq!(rec.withdrawn.borrow().len(), 1);
}

/// Un fermo della pagina nella tabella dei fermi (giro 9 del task 25).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum PageHalt {
    /// Un'altra pagina davanti o la finestra ridotta a icona: per la pagina sono lo stesso,
    /// `watch` senza disegno (`GcApp::logic` da solo).
    Away,
    /// Lo scarico dei parametri, con la pagina a schermo.
    Download,
    /// L'attivazione per la prova persa, con la pagina a schermo.
    Inactive,
}

/// Come `AppFrames::run`, con il fermo `halt` negli istanti di `halted`: dà il testo di ogni
/// fotogramma disegnato, con il suo istante.
fn frames_with_halt(
    app: &AppFrames,
    d: &mut Drive,
    tab: &mut BenchTab,
    rec: &Rec,
    (from, to): (u64, u64),
    halt: (PageHalt, std::ops::Range<u64>),
) -> Vec<(u64, String)> {
    let mut texts = Vec::new();
    let mut t = from;
    while t <= to {
        let now = app.f.now + Duration::from_millis(t);
        let seen: Vec<BenchObs> = app
            .entries
            .iter()
            .filter(|o| o.at() <= now)
            .cloned()
            .collect();
        let n = seen.len() as u64;
        let mut s = with_entries(app.base, seen, app.seq0 + n);
        let halted = halt.1.contains(&t);
        if halted && halt.0 == PageHalt::Inactive {
            s.activation = None;
        }
        tab.watch(&s, rec, now);
        if !(halted && halt.0 == PageHalt::Away) {
            let g = BenchFacts {
                now,
                downloading: halted && halt.0 == PageHalt::Download,
                ..app.f.clone()
            };
            let shapes = d.frame(vec![], tab, &view(&s, Some(app.c), 1024.0), &g, rec);
            texts.push((t, all_text(&shapes)));
        }
        t += 50;
    }
    texts
}

/// La regola dei fermi (n8-2 della ri-revisione 8 del task 25, giro 9) come la fa la
/// pagina: le otto direzioni fatte, il superamento che aspetta l'HEARTBEAT dopo, e un fermo
/// di quasi 6 s (oltre la scadenza di 1,5 s degli HEARTBEAT) per ogni causa. Al ritorno
/// nessun «Fallito» e nessun tentativo in più; il giro rifatto supera il passo.
#[test]
fn a_page_halt_never_adds_attempts_or_failures() {
    let c = config(None);
    let f = facts();
    let s = echo_ready();
    let ms = |x: u64| f.now + Duration::from_millis(x);
    let mut entries = pad_state(ms(0));
    entries.extend(disarmed_beats(ms(0), ms(0)));
    entries.extend(eight_way(ms(1000)));
    entries.extend(disarmed_beats(ms(15_000), ms(15_000)));
    entries.extend(eight_way(ms(16_000)));
    entries.sort_by_key(BenchObs::at);
    let app = AppFrames {
        base: &s,
        c: &c,
        f: &f,
        entries: &entries,
        seq0: 0,
    };
    for halt in [PageHalt::Away, PageHalt::Download, PageHalt::Inactive] {
        let rec = Rec::default();
        let mut tab = BenchTab::new();
        tab.run = Some(BenchRun::new(f.now, bench_setup(&s, Some(&c), &f), pid()));
        let mut d = Drive::new();
        d.frame(vec![], &mut tab, &view(&s, Some(&c), 1024.0), &f, &rec);
        let before = tab.run.as_ref().map(BenchRun::attempts);
        // Fino alle otto direzioni viste: il superamento aspetta l'HEARTBEAT di 9 s.
        let texts = frames_with_halt(&app, &mut d, &mut tab, &rec, (0, 9100), (halt, 0..0));
        let last = texts.last().map(|(_, x)| x.as_str()).unwrap_or_default();
        assert!(
            last.contains("Direzioni viste"),
            "{halt:?}: prima del fermo {last}"
        );
        let texts = frames_with_halt(
            &app,
            &mut d,
            &mut tab,
            &rec,
            (9150, 30_000),
            (halt, 9150..15_000),
        );
        for (t, text) in &texts {
            assert!(!text.contains("Fallito"), "{halt:?} a {t} ms: {text}");
        }
        let results = tab.run.as_ref().map(BenchRun::results).unwrap_or_default();
        assert_eq!(
            results.first(),
            Some(&(BenchStep::Echo, StepVerdict::Passed)),
            "{halt:?}: {results:?}"
        );
        assert_eq!(
            tab.run.as_ref().map(BenchRun::attempts),
            before,
            "{halt:?}: tentativi"
        );
    }
}

/// n8-3 della ri-revisione 8 del task 25: dopo la coda buttata, con la cronologia vuota,
/// l'attivazione persa per qualche fotogramma (anche con «RC overrides cleared by pilot
/// input» già visto, che fa fallire ogni giudice nuovo) non fa ricominciare la prova a ogni
/// fotogramma: l'attesa della prima voce è un fermo della prova (`Pause::Gap`), non un testo,
/// e i conti del passo 1 restano quelli di prima.
#[test]
fn an_empty_timeline_after_a_lost_backlog_does_not_restart_every_frame() {
    let c = config(None);
    let f = facts();
    let s = echo_ready();
    let ms = |x: u64| f.now + Duration::from_millis(x);
    let span = u64::try_from(BACKLOG_SPAN.as_millis()).unwrap_or(u64::MAX);
    for cleared in [false, true] {
        let rec = Rec::default();
        let mut tab = at_step(&s, &c, &f, BenchStep::Kill);
        let mut d = Drive::new();
        let mut first = pad_state(ms(0));
        first.extend(disarmed_beats(ms(0), ms(2000)));
        if cleared {
            first.push(BenchObs::Text {
                at: ms(1500),
                text: "RC overrides cleared by pilot input".into(),
            });
        }
        let n0 = first.len() as u64;
        let shown = with_entries(&s, first.clone(), n0);
        d.frame(vec![], &mut tab, &view(&shown, Some(&c), 1024.0), &f, &rec);
        let before = tab.run.as_ref().map(BenchRun::attempts);
        // Su un'altra pagina: la coda copre più di `BACKLOG_SPAN` e si butta.
        let mut away = first;
        away.extend(disarmed_beats(ms(3000), ms(3000)));
        away.push(BenchObs::Drive {
            at: ms(span + 4000),
            mode: DriveMode::Normal,
        });
        tab.watch(&with_entries(&s, away, n0 + 2), &rec, f.now);
        assert!(tab.backlog_lost);
        // Il ritorno con la cronologia vuota: attivazione persa per dieci fotogrammi, poi di
        // nuovo attivato.
        let empty = with_entries(&s, Vec::new(), n0 + 2);
        let mut inactive = empty.clone();
        inactive.activation = None;
        for k in 0..20u64 {
            let now = ms(span + 60_000 + 50 * k);
            let st = if k < 10 { &inactive } else { &empty };
            tab.watch(st, &rec, now);
            let g = BenchFacts { now, ..f.clone() };
            let shapes = d.frame(vec![], &mut tab, &view(st, Some(&c), 1024.0), &g, &rec);
            let text = all_text(&shapes);
            assert!(
                text.contains(&backlog_lost_words()) || text.contains(NOT_ACTIVE_RUN),
                "overrides {cleared}, fotogramma {k}: {text}"
            );
            assert_eq!(
                tab.run.as_ref().map(BenchRun::attempts),
                before,
                "overrides {cleared}, fotogramma {k}"
            );
        }
        assert!(tab.run.as_ref().is_some_and(|r| r.paused(Pause::Gap)));
    }
}

/// n8-1 della ri-revisione 8 del task 25: con una prova al banco in corso l'armamento non
/// porta alla schermata di volo. Il giro dell'app: `watch` (da `GcApp::logic`), poi
/// l'apertura all'armamento del guscio (`app::ArmOpening`, con `holds_on_arm` della pagina
/// del joypad), poi il disegno della pagina se è ancora lei. Il pilota arma la scheda al
/// passo 3: la pagina resta, l'avviso dell'armamento è sopra di lei, e il passo non si
/// riapre con «la pagina del joypad non era a schermo».
#[test]
fn arming_during_the_run_keeps_the_joypad_page() {
    use crate::app::{ArmFacts, ArmOpening};
    use crate::pages::joypad::{Joypad, ID};
    use crate::pages::Page;

    /// La pagina aperta come la vede il guscio: il suo nome e il suo `holds_on_arm`.
    struct Seen {
        holds: bool,
    }
    impl Page for Seen {
        fn id(&self) -> &'static str {
            ID
        }
        fn title(&self) -> &'static str {
            ID
        }
        fn holds_on_arm(&self) -> bool {
            self.holds
        }
        fn ui(&mut self, _ui: &mut egui::Ui, _cx: &mut crate::pages::PageCx) {}
    }

    let c = config(None);
    let f = facts();
    let rec = Rec::default();
    let s = ready();
    let ms = |x: u64| f.now + Duration::from_millis(x);
    let mut joypad = Joypad::new();
    assert!(
        !joypad.holds_on_arm(),
        "senza prova la pagina non trattiene"
    );
    joypad.bench = at_step(&s, &c, &f, BenchStep::PadOff);
    let mut d = Drive::new();
    let mut entries = pad_state(ms(0));
    entries.extend(disarmed_beats(ms(0), ms(2000)));
    let mut armed = disarmed_beats(ms(3000), ms(8000));
    for b in &mut armed {
        if let BenchObs::Vehicle { armed, .. } = b {
            *armed = true;
        }
    }
    entries.extend(armed);
    entries.sort_by_key(BenchObs::at);
    // «Comincia la prova» è un clic nel disegno: il disegno c'è già stato.
    d.frame(
        vec![],
        &mut joypad.bench,
        &view(&s, Some(&c), 1024.0),
        &f,
        &rec,
    );
    let mut opening = ArmOpening::default();
    let mut current = ID.to_string();
    let before = joypad.bench.run.as_ref().map(BenchRun::attempts);
    let mut t = 0;
    while t <= 8000 {
        let now = ms(t);
        let seen: Vec<BenchObs> = entries.iter().filter(|o| o.at() <= now).cloned().collect();
        let arm_events = u32::from(
            seen.iter()
                .any(|o| matches!(o, BenchObs::Vehicle { armed: true, .. })),
        );
        let n = seen.len() as u64;
        let st = with_entries(&s, seen, n);
        joypad.bench.watch(&st, &rec, now);
        assert!(joypad.holds_on_arm(), "a {t} ms");
        let pages: Vec<Box<dyn Page>> = vec![Box::new(Seen {
            holds: joypad.holds_on_arm(),
        })];
        let facts = ArmFacts {
            connected: true,
            armed: arm_events > 0,
            by_test: false,
        };
        opening.update(1, arm_events, facts, &pages, &mut current);
        assert_eq!(
            current, ID,
            "a {t} ms la pagina del joypad è stata lasciata"
        );
        if arm_events > 0 {
            assert!(
                opening.notice_on(ID),
                "a {t} ms manca l'avviso dell'armamento"
            );
        }
        let g = BenchFacts { now, ..f.clone() };
        let shapes = d.frame(
            vec![],
            &mut joypad.bench,
            &view(&st, Some(&c), 1024.0),
            &g,
            &rec,
        );
        let text = all_text(&shapes);
        assert!(!text.contains(AWAY_RUN), "a {t} ms: {text}");
        t += 50;
    }
    let run = joypad.bench.run.as_ref();
    assert_eq!(run.and_then(BenchRun::current), Some(BenchStep::PadOff));
    assert_eq!(run.and_then(BenchRun::held), None);
    assert_eq!(run.map(BenchRun::attempts), before);
}

/// n9-1 della ri-revisione 9 del task 25: una prova lasciata a metà non trattiene
/// l'armamento di un volo vero. Il pilota ha lasciato la prova al passo 3 e attiva il joypad
/// per il volo dalla scheda «Volo» della stessa pagina: all'armamento il guscio apre la
/// schermata di volo, senza l'avviso `ARM_HELD`. Con l'attivazione per la prova la pagina
/// resta (`arming_during_the_run_keeps_the_joypad_page`).
#[test]
fn a_run_left_halfway_does_not_hold_a_flight_arming() {
    use crate::app::{ArmFacts, ArmOpening, FLIGHT_PAGE};
    use crate::pages::joypad::{Joypad, ID};
    use crate::pages::Page;

    /// La pagina aperta come la vede il guscio: il suo nome e il suo `holds_on_arm`.
    struct Seen {
        holds: bool,
    }
    impl Page for Seen {
        fn id(&self) -> &'static str {
            ID
        }
        fn title(&self) -> &'static str {
            ID
        }
        fn holds_on_arm(&self) -> bool {
            self.holds
        }
        fn ui(&mut self, _ui: &mut egui::Ui, _cx: &mut crate::pages::PageCx) {}
    }

    let c = config(None);
    let f = facts();
    let rec = Rec::default();
    let s = ready();
    let ms = |x: u64| f.now + Duration::from_millis(x);
    let mut joypad = Joypad::new();
    joypad.bench = at_step(&s, &c, &f, BenchStep::PadOff);
    let mut d = Drive::new();
    d.frame(
        vec![],
        &mut joypad.bench,
        &view(&s, Some(&c), 1024.0),
        &f,
        &rec,
    );
    let mut entries = pad_state(ms(0));
    entries.extend(disarmed_beats(ms(0), ms(2000)));
    let mut armed = disarmed_beats(ms(3000), ms(4000));
    for b in &mut armed {
        if let BenchObs::Vehicle { armed, .. } = b {
            *armed = true;
        }
    }
    entries.extend(armed);
    entries.sort_by_key(BenchObs::at);
    let mut opening = ArmOpening::default();
    let mut current = ID.to_string();
    let mut t = 0;
    while t <= 4000 {
        let now = ms(t);
        let seen: Vec<BenchObs> = entries.iter().filter(|o| o.at() <= now).cloned().collect();
        let arm_events = u32::from(
            seen.iter()
                .any(|o| matches!(o, BenchObs::Vehicle { armed: true, .. })),
        );
        let n = seen.len() as u64;
        let mut st = with_entries(&s, seen, n);
        st.activation = Some(Activation::Flight);
        joypad.bench.watch(&st, &rec, now);
        let pages: Vec<Box<dyn Page>> = vec![Box::new(Seen {
            holds: joypad.holds_on_arm(),
        })];
        let facts = ArmFacts {
            connected: true,
            armed: arm_events > 0,
            by_test: false,
        };
        opening.update(1, arm_events, facts, &pages, &mut current);
        if current != ID {
            break;
        }
        let g = BenchFacts { now, ..f.clone() };
        d.frame(
            vec![],
            &mut joypad.bench,
            &view(&st, Some(&c), 1024.0),
            &g,
            &rec,
        );
        t += 50;
    }
    assert_eq!(
        current, FLIGHT_PAGE,
        "l'armamento del volo è stato trattenuto"
    );
    assert!(!opening.notice_on(ID));
    assert!(!opening.notice_on(FLIGHT_PAGE));
    assert_eq!(
        joypad.bench.run.as_ref().and_then(BenchRun::current),
        Some(BenchStep::PadOff),
        "la prova lasciata a metà resta"
    );
}

/// Il difetto visto al banco col simulatore l'08/12: la guida, la salute e le levette ferme
/// da oltre 30 s non sono più nella cronologia, ma solo nello stato di prima
/// (`timeline_base`). «Comincia la prova» le dà alla prova: il giro delle otto direzioni
/// supera il passo 1, e la pagina non dice mai «Guida (Normale o Cine) non ancora». Visto
/// fallire senza `seed`: il passo 1 restava fermo con «Pronto» su «Adesso» e due avvisi
/// uguali sulla guida.
#[test]
fn a_run_started_after_thirty_quiet_seconds_knows_the_pad_state() {
    let c = config(None);
    let f = facts();
    let rec = Rec::default();
    let mut s = echo_ready();
    let ms = |x: u64| f.now + Duration::from_millis(x);
    let old = f.now - Duration::from_secs(60);
    s.timeline_base = pad_state(old);
    let mut tab = BenchTab::new();
    let mut d = Drive::new();
    d.click(START, &mut tab, &view(&s, Some(&c), 1024.0), &f, &rec);
    assert!(tab.run.is_some(), "la prova è partita");
    let mut entries = disarmed_beats(ms(0), ms(0));
    entries.extend(eight_way(ms(1000)));
    entries.sort_by_key(BenchObs::at);
    let app = AppFrames {
        base: &s,
        c: &c,
        f: &f,
        entries: &entries,
        seq0: 0,
    };
    let texts = app.run(&mut d, &mut tab, &rec, (0, 16_000), 0..0);
    for (t, text) in &texts {
        assert!(!text.contains("Guida (Normale o Cine)"), "a {t} ms: {text}");
    }
    let results = tab.run.as_ref().map(BenchRun::results).unwrap_or_default();
    assert_eq!(
        results.first(),
        Some(&(BenchStep::Echo, StepVerdict::Passed)),
        "{results:?}"
    );
}

/// m-1 della revisione: lo stato del joypad che il runtime sposta nella base dopo il clic, e
/// prima che la prova legga una voce della cronologia, arriva lo stesso alla prova. Vista
/// fallire senza il seme ripetuto: la guida restava ignota («Guida (Normale o Cine) …»).
#[test]
fn the_pad_state_moved_to_the_base_after_the_click_still_arrives() {
    let c = config(None);
    let f = facts();
    let rec = Rec::default();
    let at_click = echo_ready();
    let ms = |x: u64| f.now + Duration::from_millis(x);
    let mut s = at_click.clone();
    s.timeline_base = pad_state(f.now - Duration::from_secs(30));
    let mut tab = BenchTab::new();
    let mut d = Drive::new();
    d.click(
        START,
        &mut tab,
        &view(&at_click, Some(&c), 1024.0),
        &f,
        &rec,
    );
    assert!(tab.run.is_some(), "la prova è partita");
    let mut entries = disarmed_beats(ms(0), ms(0));
    entries.extend(eight_way(ms(1000)));
    entries.sort_by_key(BenchObs::at);
    let app = AppFrames {
        base: &s,
        c: &c,
        f: &f,
        entries: &entries,
        seq0: 0,
    };
    let texts = app.run(&mut d, &mut tab, &rec, (0, 16_000), 0..0);
    for (t, text) in &texts {
        assert!(!text.contains("Guida (Normale o Cine)"), "a {t} ms: {text}");
    }
    let results = tab.run.as_ref().map(BenchRun::results).unwrap_or_default();
    assert_eq!(
        results.first(),
        Some(&(BenchStep::Echo, StepVerdict::Passed)),
        "{results:?}"
    );
}

/// Il passo 1 con la scheda armata: la pagina dice il motivo vero una volta sola (l'avviso
/// giallo, senza la riga grigia uguale), con il gesto per disarmare nella figura; nessuna
/// azione delle levette è «Adesso».
#[test]
fn step_one_with_the_board_armed_says_disarm_once() {
    let c = config(None);
    let f = facts();
    let rec = Rec::default();
    let mut s = echo_ready();
    let ms = |x: u64| f.now + Duration::from_millis(x);
    s.timeline_base = pad_state(f.now - Duration::from_secs(60));
    let mut tab = BenchTab::new();
    let mut d = Drive::new();
    d.click(START, &mut tab, &view(&s, Some(&c), 1024.0), &f, &rec);
    let mut entries: Vec<BenchObs> = (0..4u64)
        .map(|k| BenchObs::Vehicle {
            at: ms(1000 * k),
            armed: true,
            mode: 2,
            critical: false,
        })
        .collect();
    entries.push(BenchObs::Shaped {
        at: ms(500),
        sticks: Sticks {
            pitch: 1.0,
            roll: 0.0,
            climb: 0.0,
            yaw: 0.0,
        },
    });
    let app = AppFrames {
        base: &s,
        c: &c,
        f: &f,
        entries: &entries,
        seq0: 0,
    };
    let texts = app.run(&mut d, &mut tab, &rec, (3000, 3000), 0..0);
    let text = &texts.last().expect("un fotogramma").1;
    let why = tab
        .run
        .as_ref()
        .and_then(BenchRun::judge)
        .and_then(|j| {
            j.ready(tab.run.as_ref().map_or(f.now, BenchRun::clock))
                .err()
        })
        .expect("passo non pronto");
    assert!(why.starts_with("Disarma la scheda"), "{why}");
    // Il perché come avviso una volta, più la riga «Pronto» che lo porta: mai un terzo.
    let lines = text.lines().filter(|l| l.contains(why.as_str())).count();
    assert!(lines <= 2, "{lines} volte: {text}");
    assert!(!text.contains("Guida (Normale o Cine)"), "{text}");
    assert!(
        text.lines()
            .any(|l| l.starts_with("Prima tieni") && l.contains("Arma / disarma")),
        "{text}"
    );
}

/// I passi superati salvati (09/12/2026): «Inizia la prova» li riprende e lo dice, la prova
/// salva i passi a ogni cambio e «Ricomincia dal passo 1» li toglie. Con il joypad finto o il
/// simulatore non si riprendono.
#[test]
fn saved_steps_are_resumed_and_kept_in_step() {
    use gc_core::pilot::bench::STEPS;
    let s = ready();
    let c = config(None);
    let v = view(&s, Some(&c), 1024.0);
    let f = facts();
    let rec = Rec::default();
    let first = BenchRun::starting_at(
        f.now,
        bench_setup(&s, Some(&c), &f),
        pid(),
        BenchStep::ArmOffCentre,
    );
    *rec.stored_steps.borrow_mut() = Some(first.progress());
    let mut tab = BenchTab::new();
    let mut d = Drive::new();
    d.click(START, &mut tab, &v, &f, &rec);
    let shapes = d.frame(vec![], &mut tab, &v, &f, &rec);
    assert_eq!(
        tab.run.as_ref().and_then(BenchRun::current),
        Some(BenchStep::ArmOffCentre)
    );
    assert!(all_text(&shapes).contains(&resumed_words(1)));
    // Niente di cambiato: niente da salvare.
    tab.watch(&s, &rec, f.now);
    assert!(rec.steps.borrow().is_empty());
    // Un passo in più superato: si salvano i due.
    tab.run = Some(BenchRun::starting_at(
        f.now,
        bench_setup(&s, Some(&c), &f),
        pid(),
        BenchStep::PadOff,
    ));
    tab.watch(&s, &rec, f.now);
    let saved: Vec<String> = rec
        .steps
        .borrow()
        .last()
        .map(|p| p.passed.iter().map(|x| x.step.clone()).collect())
        .unwrap_or_default();
    assert_eq!(saved, [STEPS[0].title(), STEPS[1].title()]);
    // «Ricomincia dal passo 1»: i passi salvati si tolgono.
    d.click(RESTART, &mut tab, &v, &f, &rec);
    d.click(RESTART_YES, &mut tab, &v, &f, &rec);
    tab.watch(&s, &rec, f.now);
    assert_eq!(rec.steps.borrow().last().map(|p| p.passed.len()), Some(0));
    let shapes = d.frame(vec![], &mut tab, &v, &f, &rec);
    assert!(!all_text(&shapes).contains(&resumed_words(1)));
    // Joypad finto o simulatore: la prova parte dal passo 1.
    let mut fake = facts();
    fake.not_saved = true;
    let mut tab = BenchTab::new();
    d.click(START, &mut tab, &v, &fake, &rec);
    assert_eq!(
        tab.run.as_ref().and_then(BenchRun::current),
        Some(BenchStep::Echo)
    );
}
