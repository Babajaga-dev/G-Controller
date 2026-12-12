use std::cell::RefCell;
use std::sync::mpsc;

use eframe::egui::{self, Event, Pos2};
use gc_core::pilot::config::{BenchPass, PassFacts};
use gc_core::pilot::gestures::GestureProgress;
use gc_core::pilot::runtime::LastGesture;
use gc_core::pilot::{Activation, AuxPosition, PadBattery};

use super::*;
use crate::pages::joypad::curves::{APPLY, CONFIRM, MODIFIED};
use crate::pages::joypad::flight::tests::{alive, view};
use crate::testkit;
use crate::theme::{self, ThemeKind};

const GUID: &str = "0123456789abcdef0123456789abcdef";

/// Mette il gesto `g` al primo gesto dell'azione `a` (o lo toglie con `None`).
fn set_gesture(m: &mut ButtonMap, a: &Action, g: Option<Gesture>) {
    let old = gestures_of(m, a).first().copied();
    set_binding(m, a, old, g);
}

/// L'avanzamento di `action` con il suo gesto della mappa predefinita o di `crowded`.
fn progress(action: Action, fraction: f32) -> GestureProgress {
    let gesture = gestures_of(&crowded(), &action)
        .first()
        .copied()
        .unwrap_or_else(|| panic!("{action:?} senza gesto"));
    GestureProgress {
        action,
        gesture,
        fraction,
    }
}

/// Un gesto riconosciuto adesso, a secco o no.
fn recognised(action: Action, dry: bool) -> Option<LastGesture> {
    Some(LastGesture {
        action,
        at: Instant::now(),
        dry,
    })
}

fn ms(v: u64) -> Duration {
    Duration::from_millis(v)
}

fn edge(b: PadButton, at: Instant) -> ButtonEdge {
    ButtonEdge {
        button: b,
        pressed: true,
        at,
    }
}

#[test]
fn capture_one_two_cancelled() {
    let t0 = Instant::now();
    use PadButton::*;
    assert_eq!(capture_from_edges(&[], t0, t0 + ms(4900)), Capture::Pending);
    assert_eq!(
        capture_from_edges(&[], t0, t0 + ms(5000)),
        Capture::Cancelled
    );
    let one = [edge(North, t0 + ms(100))];
    assert_eq!(capture_from_edges(&one, t0, t0 + ms(300)), Capture::Pending);
    assert_eq!(
        capture_from_edges(&one, t0, t0 + ms(401)),
        Capture::One(North)
    );
    let two = [
        edge(LeftShoulder, t0 + ms(100)),
        edge(RightShoulder, t0 + ms(390)),
    ];
    assert_eq!(
        capture_from_edges(&two, t0, t0 + ms(390)),
        Capture::Two(LeftShoulder, RightShoulder)
    );
    // La seconda oltre la finestra: resta la prima.
    let late = [
        edge(LeftShoulder, t0 + ms(100)),
        edge(RightShoulder, t0 + ms(500)),
    ];
    assert_eq!(
        capture_from_edges(&late, t0, t0 + ms(500)),
        Capture::One(LeftShoulder)
    );
    // Lo stesso pulsante due volte non è una combinazione; le pressioni prima dell'inizio
    // non contano.
    let twice = [edge(North, t0 + ms(100)), edge(North, t0 + ms(200))];
    assert_eq!(
        capture_from_edges(&twice, t0, t0 + ms(450)),
        Capture::One(North)
    );
    let before = [edge(North, t0)];
    assert_eq!(
        capture_from_edges(&before, t0 + ms(1), t0 + ms(900)),
        Capture::Pending
    );
}

#[test]
fn diff_maps_lists_changes() {
    let old = default_map();
    let mut new = old.clone();
    set_gesture(
        &mut new,
        &Action::Mode(FlightMode::Loiter),
        Some(Gesture::Press(PadButton::Touchpad)),
    );
    assert_eq!(
        diff_maps(&old, &new, Some(PadStyle::Xbox)),
        vec!["Modo Loiter: Y → Touchpad".to_string()]
    );
    assert_eq!(
        diff_maps(&old, &new, None),
        vec!["Modo Loiter: Y / △ / X → Touchpad".to_string()]
    );
    set_gesture(&mut new, &Action::DriveToggle, None);
    set_gesture(
        &mut new,
        &Action::Takeoff,
        Some(Gesture::Hold(PadButton::RightStick)),
    );
    assert_eq!(
        diff_maps(&old, &new, Some(PadStyle::PlayStation)),
        vec![
            "Modo Loiter: △ → Touchpad".to_string(),
            "Cine / Normale: Croce giù → nessun gesto".to_string(),
            "Decollo: nessun gesto → R3 tenuto".to_string(),
        ]
    );
    assert!(diff_maps(&old, &old, None).is_empty());
}

/// I tipi di gesto offerti sono quelli che il nucleo ammette per l'azione; un comando che
/// non ne dà nessuno ha il motivo del nucleo.
#[test]
fn the_choices_follow_the_core() {
    use PadButton::*;
    let aux = Action::Aux {
        function: 9,
        position: AuxPosition::High,
    };
    assert_eq!(
        choices(&aux, Capture::One(North)),
        Ok(vec![Gesture::Press(North), Gesture::DoublePress(North)])
    );
    assert_eq!(
        choices(&Action::Resume, Capture::One(South)),
        Ok(vec![Gesture::Hold(South)])
    );
    assert_eq!(
        choices(&Action::ArmDisarm, Capture::Two(LeftShoulder, Start)),
        Ok(vec![Gesture::Combo(LeftShoulder, Start)])
    );
    let kill = choices(&Action::Kill, Capture::One(Back));
    let why = MapIssue::NotAllowed(Binding {
        action: Action::Kill,
        gesture: Gesture::Press(Back),
    })
    .text();
    assert_eq!(kill, Err(why));
    let loiter = Action::Mode(FlightMode::Loiter);
    assert!(choices(&loiter, Capture::Two(North, South)).is_err());
}

#[test]
fn the_actions_list_has_every_action_and_the_aux() {
    let aux = vec![Action::Aux {
        function: 41,
        position: AuxPosition::Low,
    }];
    let list = all_actions(&aux, &[&default_map()]);
    assert_eq!(list.len(), 4 + FlightMode::ALL.len() + 1 + 1);
    assert_eq!(list.first(), Some(&Action::Kill));
    assert!(list.contains(&aux[0]));
    assert_eq!(secs_text(Duration::from_millis(1500)), "1,5 s");
    assert_eq!(secs_text(Duration::from_secs(1)), "1 s");
}

/// Le uscite annotate.
#[derive(Default)]
struct Rec {
    saved: RefCell<Vec<ButtonMap>>,
    answer: RefCell<Option<ConfigError>>,
    sent: RefCell<Vec<Intent>>,
}

impl ButtonControls for Rec {
    fn save_buttons(&self, m: ButtonMap) -> Receiver<Result<(), ConfigError>> {
        self.saved.borrow_mut().push(m);
        let (tx, rx) = mpsc::channel();
        let _ = tx.send(self.answer.borrow().clone().map_or(Ok(()), Err));
        rx
    }

    fn send(&self, i: Intent) {
        self.sent.borrow_mut().push(i);
    }
}

/// Il joypad vivo, la scheda disarmata.
fn free() -> PilotStatus {
    let mut s = alive(PadBattery::NoBattery);
    s.armed = Some(false);
    s.dry_run_blocker = None;
    s
}

fn press(s: &mut PilotStatus, buttons: &[PadButton]) {
    if let Some(snap) = s.snapshot.as_mut() {
        snap.buttons = buttons.iter().fold(0, |m, b| m | b.bit());
    }
}

fn benched(cfg: &PadConfig) -> PadConfig {
    let mut c = cfg.clone();
    c.bench = Some(
        BenchPass::for_config(
            cfg,
            "mappa",
            PassFacts {
                date: "2026-12-03".into(),
                gc_version: "0".into(),
                sdl_version: "3.4.20".into(),
                board: "b".into(),
                measures: Vec::new(),
                attempts: vec![gc_core::pilot::config::StepAttempts {
                    step: "Eco delle levette".into(),
                    discarded: 0,
                    failures: 0,
                }],
            },
        )
        .expect("prova"),
    );
    c
}

/// Un contesto egui con il tempo dei giri guidato dalle prove.
struct Drive {
    ctx: egui::Context,
    time: f64,
    width: f32,
}

impl Drive {
    fn new() -> Drive {
        Drive {
            ctx: testkit::context(ThemeKind::Dark, 1.0),
            time: 0.0,
            width: 1000.0,
        }
    }

    fn frame(
        &mut self,
        events: Vec<Event>,
        tab: &mut ButtonsTab,
        s: &PilotStatus,
        cfg: &PadConfig,
        ctl: &dyn ButtonControls,
    ) -> egui::FullOutput {
        self.time += 1.0 / 60.0;
        let input = egui::RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, vec2(self.width, 5000.0))),
            time: Some(self.time),
            events,
            ..Default::default()
        };
        let t = theme::tokens(ThemeKind::Dark);
        let mut out = self.ctx.run_ui(input, |ui| {
            tab.poll();
            let mut v = view(s, ui.available_width());
            v.config = Some(cfg);
            tab.draw(ui, &t, &v, &[], ctl);
        });
        out.textures_delta.clear();
        out
    }

    fn shapes(
        &mut self,
        tab: &mut ButtonsTab,
        s: &PilotStatus,
        cfg: &PadConfig,
        ctl: &dyn ButtonControls,
    ) -> testkit::Shapes {
        testkit::shapes(
            &self
                .frame(vec![Event::PointerGone], tab, s, cfg, ctl)
                .shapes,
        )
    }

    /// Un clic sul testo `text` (il `nth` uguale, dall'alto), dopo la guardia dei clic.
    fn click_nth(
        &mut self,
        text: &str,
        nth: usize,
        tab: &mut ButtonsTab,
        s: &PilotStatus,
        cfg: &PadConfig,
        ctl: &dyn ButtonControls,
    ) {
        self.time += 1.0;
        let shapes = self.shapes(tab, s, cfg, ctl);
        let mut found: Vec<Rect> = shapes
            .texts
            .iter()
            .filter(|d| d.text == text)
            .map(|d| d.rect)
            .collect();
        found.sort_by(|a, b| a.top().total_cmp(&b.top()));
        let at = found
            .get(nth)
            .unwrap_or_else(|| panic!("«{text}» n. {nth} non c'è: {:?}", all(&shapes)))
            .center();
        let button = |pressed| Event::PointerButton {
            pos: at,
            button: egui::PointerButton::Primary,
            pressed,
            modifiers: Modifiers::NONE,
        };
        self.frame(
            vec![Event::PointerMoved(at), button(true)],
            tab,
            s,
            cfg,
            ctl,
        );
        self.frame(vec![button(false)], tab, s, cfg, ctl);
        self.frame(vec![Event::PointerGone], tab, s, cfg, ctl);
    }

    fn click(
        &mut self,
        text: &str,
        tab: &mut ButtonsTab,
        s: &PilotStatus,
        cfg: &PadConfig,
        ctl: &dyn ButtonControls,
    ) {
        self.click_nth(text, 0, tab, s, cfg, ctl);
    }
}

fn all(s: &testkit::Shapes) -> Vec<String> {
    s.texts.iter().map(|d| d.text.clone()).collect()
}

fn has(s: &testkit::Shapes, text: &str) -> bool {
    s.texts.iter().any(|d| d.text == text)
}

fn count(s: &testkit::Shapes, text: &str) -> usize {
    s.texts.iter().filter(|d| d.text == text).count()
}

/// La posizione nell'elenco delle azioni del pulsante «Cambia» di `a`.
fn change_index(a: &Action, cfg: &PadConfig) -> usize {
    all_actions(&[], &[&cfg.buttons])
        .iter()
        .position(|x| x == a)
        .expect("azione")
}

/// Un pulsante premuto si accende con la parola; senza joypad vivo il disegno è spento e
/// lo dice.
#[test]
fn a_pressed_button_lights_up_with_its_word() {
    let rec = Rec::default();
    let cfg = PadConfig::defaults(GUID, "joypad");
    let mut s = free();
    let mut d = Drive::new();
    let mut tab = ButtonsTab::new();
    let idle = d.shapes(&mut tab, &s, &cfg, &rec);
    assert_eq!(count(&idle, PRESSED), 0, "{:?}", all(&idle));
    press(&mut s, &[PadButton::North, PadButton::DpadUp]);
    let lit = d.shapes(&mut tab, &s, &cfg, &rec);
    assert_eq!(count(&lit, PRESSED), 2, "{:?}", all(&lit));
    let mut gone = s.clone();
    gone.health = PadHealth::Absent;
    let off = d.shapes(&mut tab, &gone, &cfg, &rec);
    assert_eq!(count(&off, PRESSED), 0);
    assert!(has(&off, no_pad_text(PadHealth::Absent)), "{:?}", all(&off));
    // Le luci cambiano le forme del disegno.
    let a = format!("{:?}", d.frame(Vec::new(), &mut tab, &s, &cfg, &rec).shapes);
    let b = format!(
        "{:?}",
        d.frame(Vec::new(), &mut tab, &gone, &cfg, &rec).shapes
    );
    assert_ne!(a, b);
}

/// L'avanzamento pubblicato dal runtime si legge sul pulsante, in parole e percentuale, e
/// nella riga del gesto in corso; l'ultimo gesto riconosciuto è quello del runtime.
#[test]
fn the_runtime_progress_is_shown_as_words_and_ring() {
    let rec = Rec::default();
    let cfg = PadConfig::defaults(GUID, "joypad");
    let mut s = free();
    press(&mut s, &[PadButton::LeftShoulder, PadButton::RightShoulder]);
    s.progress = vec![progress(Action::ArmDisarm, 0.4)];
    s.last_gesture = recognised(Action::Mode(FlightMode::Loiter), false);
    let mut d = Drive::new();
    let mut tab = ButtonsTab::new();
    let shown = d.shapes(&mut tab, &s, &cfg, &rec);
    assert_eq!(count(&shown, "tenuto 40 %"), 2, "{:?}", all(&shown));
    assert!(has(&shown, "40 %"));
    assert!(has(&shown, "Modo Loiter"));
    assert!(!has(&shown, DRY_MARK));
    s.last_gesture = recognised(Action::Mode(FlightMode::Loiter), true);
    let dry = d.shapes(&mut tab, &s, &cfg, &rec);
    assert!(
        has(&dry, &format!("Modo Loiter {DRY_MARK}")),
        "{:?}",
        all(&dry)
    );
    let still = d.frame(Vec::new(), &mut tab, &s, &cfg, &rec);
    let mut none = s.clone();
    none.progress.clear();
    let without = d.frame(Vec::new(), &mut tab, &none, &cfg, &rec);
    assert_ne!(
        format!("{:?}", still.shapes),
        format!("{:?}", without.shapes)
    );
}

/// «Cambia» per Loiter, il Touchpad premuto sul joypad, «Pressione»: la bozza, la domanda
/// con la riga di quello che cambia e la prova che resta valida, il sì che salva la mappa.
#[test]
fn a_new_gesture_is_captured_previewed_and_applied() {
    let rec = Rec::default();
    let cfg = benched(&PadConfig::defaults(GUID, "joypad"));
    let mut s = free();
    s.bench_valid = Some(true);
    let mut d = Drive::new();
    let mut tab = ButtonsTab::new();
    let loiter = Action::Mode(FlightMode::Loiter);
    d.click_nth(
        CHANGE,
        change_index(&loiter, &cfg),
        &mut tab,
        &s,
        &cfg,
        &rec,
    );
    let asked = d.shapes(&mut tab, &s, &cfg, &rec);
    assert!(has(&asked, PRESS_PROMPT), "{:?}", all(&asked));
    press(&mut s, &[PadButton::Touchpad]);
    d.shapes(&mut tab, &s, &cfg, &rec);
    press(&mut s, &[]);
    d.time += 0.5;
    let picked = d.shapes(&mut tab, &s, &cfg, &rec);
    assert!(has(&picked, "Premuto: Touchpad"), "{:?}", all(&picked));
    assert!(!has(&picked, kind_label(GestureKind::DoublePress)));
    d.click(kind_label(GestureKind::Press), &mut tab, &s, &cfg, &rec);
    let drafted = d.shapes(&mut tab, &s, &cfg, &rec);
    assert!(
        has(&drafted, &MODIFIED.to_uppercase()),
        "{:?}",
        all(&drafted)
    );
    assert!(has(&drafted, "pressione di Touchpad"));
    assert!(rec.saved.borrow().is_empty());
    d.click(APPLY, &mut tab, &s, &cfg, &rec);
    let q = d.shapes(&mut tab, &s, &cfg, &rec);
    assert!(has(&q, "· Modo Loiter: Y → Touchpad"), "{:?}", all(&q));
    assert!(has(&q, BENCH_STAYS), "{:?}", all(&q));
    d.click(CONFIRM, &mut tab, &s, &cfg, &rec);
    let saved = rec.saved.borrow().first().cloned().expect("salvata");
    assert_eq!(
        gestures_of(&saved, &loiter),
        vec![Gesture::Press(PadButton::Touchpad)]
    );
    assert_eq!(tab.draft, None);
}

/// Una nuova combinazione per «Arma / disarma»: la domanda dice che la prova al banco andrà
/// rifatta (i gesti di armamento sono nell'impronta).
#[test]
fn remapping_the_arm_gesture_invalidates_the_bench() {
    let rec = Rec::default();
    let cfg = benched(&PadConfig::defaults(GUID, "joypad"));
    let mut s = free();
    s.bench_valid = Some(true);
    let mut d = Drive::new();
    let mut tab = ButtonsTab::new();
    d.click_nth(
        CHANGE,
        change_index(&Action::ArmDisarm, &cfg),
        &mut tab,
        &s,
        &cfg,
        &rec,
    );
    press(&mut s, &[PadButton::LeftTrigger]);
    d.shapes(&mut tab, &s, &cfg, &rec);
    press(&mut s, &[PadButton::LeftTrigger, PadButton::RightTrigger]);
    d.shapes(&mut tab, &s, &cfg, &rec);
    press(&mut s, &[]);
    let picked = d.shapes(&mut tab, &s, &cfg, &rec);
    assert!(has(&picked, "Premuti: LT e RT"), "{:?}", all(&picked));
    d.click(kind_label(GestureKind::Combo), &mut tab, &s, &cfg, &rec);
    d.click(APPLY, &mut tab, &s, &cfg, &rec);
    let q = d.shapes(&mut tab, &s, &cfg, &rec);
    assert!(has(&q, BENCH_WILL_REDO), "{:?}", all(&q));
    assert!(has(
        &q,
        "· Arma / disarma: LB e RB insieme → LT e RT insieme"
    ));
}

/// «Spegni i motori» su un pulsante solo: il motivo del nucleo e nessuna bozza; Esc e i
/// 5 s annullano l'ascolto.
#[test]
fn the_kill_gesture_on_one_button_is_refused_and_listening_cancels() {
    let rec = Rec::default();
    let cfg = PadConfig::defaults(GUID, "joypad");
    let mut s = free();
    let mut d = Drive::new();
    let mut tab = ButtonsTab::new();
    let kill = change_index(&Action::Kill, &cfg);
    d.click_nth(CHANGE, kill, &mut tab, &s, &cfg, &rec);
    press(&mut s, &[PadButton::Back]);
    d.shapes(&mut tab, &s, &cfg, &rec);
    d.time += 0.5;
    let refused = d.shapes(&mut tab, &s, &cfg, &rec);
    let why = choices(&Action::Kill, Capture::One(PadButton::Back)).expect_err("rifiutata");
    assert!(has(&refused, &why), "{:?}", all(&refused));
    assert!(!has(&refused, kind_label(GestureKind::Press)));
    assert_eq!(tab.draft, None);
    d.click(CANCEL, &mut tab, &s, &cfg, &rec);
    assert!(tab.choice.is_none());
    // Esc.
    let s = free();
    d.click_nth(CHANGE, kill, &mut tab, &s, &cfg, &rec);
    assert!(tab.listening.is_some());
    d.frame(
        vec![Event::Key {
            key: Key::Escape,
            physical_key: None,
            pressed: true,
            repeat: false,
            modifiers: Modifiers::NONE,
        }],
        &mut tab,
        &s,
        &cfg,
        &rec,
    );
    assert!(tab.listening.is_none());
    // Il tempo.
    d.click_nth(CHANGE, kill, &mut tab, &s, &cfg, &rec);
    assert!(tab.listening.is_some());
    d.time += CAPTURE_TIMEOUT.as_secs_f64();
    d.shapes(&mut tab, &s, &cfg, &rec);
    assert!(tab.listening.is_none() && tab.choice.is_none());
}

/// Togliere un'azione obbligatoria: il problema di `validate` con la parola, «Applica»
/// spento con il motivo; «Ripristina i predefiniti» apre la domanda con quello che cambia.
#[test]
fn the_core_issues_block_and_the_reset_asks_first() {
    let rec = Rec::default();
    let cfg = PadConfig::defaults(GUID, "joypad");
    let s = free();
    let mut d = Drive::new();
    let mut tab = ButtonsTab::new();
    d.click_nth(
        REMOVE,
        change_index(&Action::Resume, &cfg),
        &mut tab,
        &s,
        &cfg,
        &rec,
    );
    let shown = d.shapes(&mut tab, &s, &cfg, &rec);
    let issue = MapIssue::MissingRequired(Action::Resume).text();
    assert!(has(&shown, &issue), "{:?}", all(&shown));
    assert!(has(&shown, &BLOCKS.to_uppercase()));
    assert!(has(&shown, HAS_ISSUES));
    d.click(APPLY, &mut tab, &s, &cfg, &rec);
    assert!(!tab.flow.ask);
    d.click(RESET, &mut tab, &s, &cfg, &rec);
    assert_eq!(tab.draft, None, "la mappa predefinita è la salvata");
    // Da una mappa salvata diversa, il ripristino chiede con l'elenco.
    let mut moved = cfg.clone();
    set_gesture(
        &mut moved.buttons,
        &Action::Mode(FlightMode::Loiter),
        Some(Gesture::Press(PadButton::Touchpad)),
    );
    let mut tab = ButtonsTab::new();
    d.click(RESET, &mut tab, &s, &moved, &rec);
    let q = d.shapes(&mut tab, &s, &moved, &rec);
    assert!(has(&q, "· Modo Loiter: Touchpad → Y"), "{:?}", all(&q));
    assert!(rec.saved.borrow().is_empty());
}

/// Con il joypad attivato, la scheda armata o d'armamento ignoto: sola lettura con il
/// motivo del runtime, niente «Cambia» né «Togli».
#[test]
fn read_only_with_the_runtime_reason() {
    let rec = Rec::default();
    let cfg = PadConfig::defaults(GUID, "joypad");
    let mut active = free();
    active.activation = Some(Activation::Bench);
    let mut armed = free();
    armed.armed = Some(true);
    for s in [active, armed] {
        let why = s.config_edit_blocker().expect("blocco");
        let mut d = Drive::new();
        let mut tab = ButtonsTab::new();
        let shown = d.shapes(&mut tab, &s, &cfg, &rec);
        assert!(
            has(&shown, &format!("Sola lettura: {why}")),
            "{:?}",
            all(&shown)
        );
        assert!(!has(&shown, CHANGE) && !has(&shown, REMOVE));
    }
}

/// «Prova a secco» è spenta con il motivo del runtime; accesa manda l'intento; in corso si
/// ferma.
#[test]
fn the_dry_run_follows_the_runtime() {
    let rec = Rec::default();
    let cfg = PadConfig::defaults(GUID, "joypad");
    let mut blocked = free();
    let why = gc_core::pilot::safety::DRY_RUN_NOT_DISARMED;
    blocked.dry_run_blocker = Some(why.to_string());
    let mut d = Drive::new();
    let mut tab = ButtonsTab::new();
    let shown = d.shapes(&mut tab, &blocked, &cfg, &rec);
    assert!(has(&shown, why), "{:?}", all(&shown));
    d.click(DRY_RUN, &mut tab, &blocked, &cfg, &rec);
    assert!(rec.sent.borrow().is_empty());
    let s = free();
    d.click(DRY_RUN, &mut tab, &s, &cfg, &rec);
    assert_eq!(*rec.sent.borrow(), vec![Intent::DryRun(true)]);
    let mut on = free();
    on.dry_run = true;
    let shown = d.shapes(&mut tab, &on, &cfg, &rec);
    assert!(has(&shown, DRY_RUN_ON));
    d.click(DRY_RUN_STOP, &mut tab, &on, &cfg, &rec);
    assert_eq!(
        *rec.sent.borrow(),
        vec![Intent::DryRun(true), Intent::DryRun(false)]
    );
}

fn repaint_delay(out: &egui::FullOutput) -> Option<Duration> {
    out.viewport_output
        .get(&egui::ViewportId::ROOT)
        .map(|v| v.repaint_delay)
}

/// Il ridisegno veloce solo mentre i pulsanti cambiano o un gesto è in corso.
#[test]
fn repaints_only_while_the_pad_changes_or_a_gesture_runs() {
    let rec = Rec::default();
    let cfg = PadConfig::defaults(GUID, "joypad");
    let mut s = free();
    let mut d = Drive::new();
    let mut tab = ButtonsTab::new();
    let fast = |out: &egui::FullOutput| repaint_delay(out).is_some_and(|x| x <= MOVING_REPAINT);
    for _ in 0..3 {
        d.frame(Vec::new(), &mut tab, &s, &cfg, &rec);
    }
    assert!(!fast(&d.frame(Vec::new(), &mut tab, &s, &cfg, &rec)));
    press(&mut s, &[PadButton::South]);
    assert!(fast(&d.frame(Vec::new(), &mut tab, &s, &cfg, &rec)));
    for _ in 0..3 {
        d.frame(Vec::new(), &mut tab, &s, &cfg, &rec);
    }
    assert!(!fast(&d.frame(Vec::new(), &mut tab, &s, &cfg, &rec)));
    s.progress = vec![progress(Action::Resume, 0.2)];
    assert!(fast(&d.frame(Vec::new(), &mut tab, &s, &cfg, &rec)));
}

/// Le etichette non si spostano con i pulsanti premuti e le tenute: cambiano solo le
/// parole di stato; i richiami stanno sui lati a 1360 e in elenco a 1000.
#[test]
fn the_labels_do_not_move_with_the_pad() {
    let rec = Rec::default();
    let mut cfg = PadConfig::defaults(GUID, "joypad");
    cfg.buttons = crowded();
    let labels = |s: &PilotStatus, width: f32| {
        let mut d = Drive::new();
        d.width = width;
        let mut tab = ButtonsTab::new();
        let shapes = d.shapes(&mut tab, s, &cfg, &rec);
        let mut texts: Vec<(String, [i32; 2])> = shapes
            .texts
            .iter()
            .filter(|x| {
                !x.text.starts_with(HELD)
                    && x.text != PRESSED
                    && x.text != IGNORED
                    && !x.text.contains('%')
                    && x.text != MISSING
                    && !x.text.contains(RELEASE_AGAIN)
                    && !x.text.starts_with("Arma")
            })
            .map(|x| (x.text.clone(), [x.rect.left() as i32, x.rect.top() as i32]))
            .collect();
        texts.sort();
        texts
    };
    let still = free();
    let mut busy = free();
    press(&mut busy, &PadButton::ALL);
    busy.progress = vec![progress(Action::ArmDisarm, 1.0)];
    busy.muted = vec![PadButton::North, PadButton::DpadUp];
    for width in [work(1000.0), narrowest_sides_drive(), work(1360.0)] {
        assert_eq!(labels(&still, width), labels(&busy, width), "{width}");
    }
}

/// L'area di lavoro della pagina in una finestra larga `window`: meno il binario e i
/// margini della pagina.
fn work(window: f32) -> f32 {
    window - crate::app::RAIL_WIDTH - 44.0
}

/// A 1360 i richiami stanno sui lati del disegno (i primi due accanto al titolo del
/// pannello), a 1000 in elenco sotto il disegno.
#[test]
fn the_callouts_go_beside_at_1360_and_below_at_1000() {
    let rec = Rec::default();
    let cfg = PadConfig::defaults(GUID, "joypad");
    let s = free();
    let first = |window: f32| {
        let mut d = Drive::new();
        d.width = work(window);
        let mut tab = ButtonsTab::new();
        let shapes = d.shapes(&mut tab, &s, &cfg, &rec);
        let top = |text: &str| {
            shapes
                .texts
                .iter()
                .find(|x| x.text == text)
                .map(|x| x.rect.top())
                .unwrap_or_else(|| panic!("«{text}»: {:?}", all(&shapes)))
        };
        first_callout(&shapes.texts) - top("Il joypad")
    };
    let beside = first(1360.0);
    let below = first(1000.0);
    assert!(beside < 80.0, "{beside}");
    assert!(below > 200.0, "{below}");
}

/// Lo stesso ingresso dà lo stesso disegno.
#[test]
fn the_buttons_tab_draws_the_same_frame() {
    let rec = Rec::default();
    let cfg = PadConfig::defaults(GUID, "joypad");
    let mut s = free();
    press(&mut s, &[PadButton::East]);
    let mut d = Drive::new();
    let mut tab = ButtonsTab::new();
    d.frame(Vec::new(), &mut tab, &s, &cfg, &rec);
    let a = d.frame(Vec::new(), &mut tab, &s, &cfg, &rec);
    let b = d.frame(Vec::new(), &mut tab, &s, &cfg, &rec);
    assert_eq!(format!("{:?}", a.shapes), format!("{:?}", b.shapes));
}

/// Una mappa con le azioni dai nomi più lunghi su ogni pulsante possibile.
fn crowded() -> ButtonMap {
    use PadButton::*;
    let mut m = default_map();
    let aux = |function, position| Action::Aux { function, position };
    for (a, g) in [
        (Action::Takeoff, Gesture::Hold(RightStick)),
        (
            aux(65535, AuxPosition::Middle),
            Gesture::DoublePress(Touchpad),
        ),
        (aux(65534, AuxPosition::High), Gesture::Press(Misc1)),
        (aux(65533, AuxPosition::Low), Gesture::Press(Guide)),
        (aux(65532, AuxPosition::Middle), Gesture::Press(LeftStick)),
        (
            Action::Mode(FlightMode::SmartRtl),
            Gesture::Hold(LeftTrigger),
        ),
        (
            aux(65531, AuxPosition::High),
            Gesture::DoublePress(RightTrigger),
        ),
    ] {
        set_gesture(&mut m, &a, Some(g));
    }
    m
}

/// Gli stati delle prove di disposizione.
fn every_state() -> Vec<(&'static str, PilotStatus, Option<PadConfig>, ButtonsTab)> {
    let mut cfg = benched(&PadConfig::defaults(GUID, "joypad"));
    cfg.buttons = crowded();
    let mut worst = free();
    press(&mut worst, &PadButton::ALL);
    worst.progress = vec![
        progress(Action::ArmDisarm, 1.0),
        progress(Action::Mode(FlightMode::SmartRtl), 0.55),
        progress(Action::Takeoff, 0.05),
    ];
    worst.last_gesture = recognised(
        Action::Aux {
            function: 65535,
            position: AuxPosition::Middle,
        },
        true,
    );
    // I pulsanti dai nomi più lunghi ignorati fino al rilascio.
    worst.muted = vec![
        PadButton::DpadLeft,
        PadButton::DpadRight,
        PadButton::DpadDown,
        PadButton::DpadUp,
        PadButton::Touchpad,
        PadButton::LeftTrigger,
        PadButton::RightTrigger,
    ];
    worst.bench_valid = Some(false);
    worst.dry_run_blocker = Some(gc_core::pilot::safety::DRY_RUN_NOT_DISARMED.into());
    let mut asking = ButtonsTab::new();
    let mut broken = cfg.buttons.clone();
    set_gesture(
        &mut broken,
        &Action::Kill,
        Some(Gesture::Press(PadButton::Back)),
    );
    set_gesture(&mut broken, &Action::Resume, None);
    set_gesture(
        &mut broken,
        &Action::ArmDisarm,
        Some(Gesture::Combo(PadButton::Start, PadButton::Back)),
    );
    asking.draft = Some(broken);
    let mut question = ButtonsTab::new();
    let mut moved = cfg.buttons.clone();
    set_gesture(
        &mut moved,
        &Action::ArmDisarm,
        Some(Gesture::Combo(
            PadButton::LeftTrigger,
            PadButton::RightShoulder,
        )),
    );
    question.draft = Some(moved);
    question.flow.ask = true;
    let mut listening = ButtonsTab::new();
    let aux_row = (
        Action::Aux {
            function: 65535,
            position: AuxPosition::Middle,
        },
        Some(Gesture::DoublePress(PadButton::Touchpad)),
    );
    listening.listening = Some(Listening {
        row: aux_row.clone(),
        since: listening.base,
        last: 0,
        edges: Vec::new(),
    });
    let mut refusing = ButtonsTab::new();
    refusing.choice = Some((
        (
            Action::Kill,
            Some(Gesture::Combo(PadButton::Back, PadButton::Start)),
        ),
        Capture::One(PadButton::DpadRight),
    ));
    let mut picking = ButtonsTab::new();
    picking.choice = Some((aux_row, Capture::One(PadButton::DpadLeft)));
    let mut refused = ButtonsTab::new();
    refused.draft = Some(default_map());
    refused.flow.outcome = Some(Err(ConfigError::Active));
    let mut dry = free();
    dry.dry_run = true;
    press(
        &mut dry,
        &[PadButton::Back, PadButton::Start, PadButton::South],
    );
    dry.progress = vec![progress(Action::Kill, 0.7)];
    dry.muted = vec![PadButton::South];
    dry.last_gesture = recognised(Action::Mode(FlightMode::SmartRtl), true);
    let mut active = worst.clone();
    active.activation = Some(Activation::Flight);
    let mut gone = worst.clone();
    gone.health = PadHealth::Disconnected;
    vec![
        (
            "nessun joypad scelto",
            crate::banner::tests::quiet(),
            None,
            ButtonsTab::new(),
        ),
        ("partenza", free(), Some(cfg.clone()), ButtonsTab::new()),
        (
            "caso peggiore con i problemi",
            worst.clone(),
            Some(cfg.clone()),
            asking,
        ),
        ("domanda", worst.clone(), Some(cfg.clone()), question),
        ("ascolto", free(), Some(cfg.clone()), listening),
        ("scelta rifiutata", free(), Some(cfg.clone()), refusing),
        ("scelta", free(), Some(cfg.clone()), picking),
        (
            "rifiuto del runtime",
            worst.clone(),
            Some(cfg.clone()),
            refused,
        ),
        ("prova a secco", dry, Some(cfg.clone()), ButtonsTab::new()),
        ("sola lettura", active, Some(cfg.clone()), ButtonsTab::new()),
        ("joypad scollegato", gone, Some(cfg), ButtonsTab::new()),
    ]
}

/// La scheda in una finestra `size`, con il selettore delle schede sopra.
fn shot(
    ctx: &egui::Context,
    size: egui::Vec2,
    kind: ThemeKind,
    s: &PilotStatus,
    cfg: Option<&PadConfig>,
    tab: &mut ButtonsTab,
) -> testkit::Shot {
    use crate::pages::joypad::ui::Tab;
    let t = theme::tokens(kind);
    let rec = Rec::default();
    testkit::draw(ctx, size, egui::style::ScrollStyle::solid(), |ui| {
        let options: Vec<(Option<Icon>, &str)> =
            Tab::ALL.iter().map(|x| (None, x.label())).collect();
        let at = Tab::ALL
            .iter()
            .position(|x| *x == Tab::Buttons)
            .unwrap_or(0);
        widgets::segmented(ui, &t, &options, at, true);
        ui.add_space(PANEL_GAP);
        let mut v = view(s, ui.available_width());
        v.config = cfg;
        tab.draw(ui, &t, &v, &[], &rec);
    })
}

/// L'alto del primo richiamo, quale che sia: l'ordine è scelto perché le linee non si
/// incrocino.
fn first_callout(texts: &[testkit::Drawn]) -> f32 {
    PadButton::ALL
        .iter()
        .map(|b| super::super::drawing::label_in(*b, Some(PadStyle::Xbox)))
        .filter_map(|name| texts.iter().find(|x| x.text == name).map(|x| x.rect.top()))
        .fold(f32::INFINITY, f32::min)
}

/// I richiami stanno sui lati: il primo richiamo è accanto al titolo del pannello.
fn beside(texts: &[testkit::Drawn]) -> bool {
    let top = |text: &str| {
        texts
            .iter()
            .find(|x| x.text == text)
            .map(|x| x.rect.top())
            .unwrap_or_else(|| panic!("«{text}» non c'è"))
    };
    first_callout(texts) - top("Il joypad") < 80.0
}

/// La larghezza più piccola fra `lo` (in elenco) e `hi` (sui lati) per cui `sides` dà i
/// richiami sui lati: il caso più stretto dei lati, con l'interno del pannello largo
/// `SIDES_FROM`.
fn narrowest_sides(mut lo: f32, mut hi: f32, sides: impl Fn(f32) -> bool) -> f32 {
    assert!(!sides(lo) && sides(hi), "{lo} {hi}");
    while hi - lo > 1.0 {
        let mid = ((lo + hi) / 2.0).floor();
        if sides(mid) {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    hi
}

/// La finestra (alta 640) più stretta con i richiami sui lati.
fn narrowest_sides_window() -> egui::Vec2 {
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let mut cfg = PadConfig::defaults(GUID, "joypad");
    cfg.buttons = crowded();
    let s = free();
    let w = narrowest_sides(testkit::SIZES[0].x, testkit::SIZES[1].x, |w| {
        let mut tab = ButtonsTab::new();
        let size = vec2(w, testkit::SIZES[0].y);
        beside(&shot(&ctx, size, ThemeKind::Dark, &s, Some(&cfg), &mut tab).texts)
    });
    vec2(w, testkit::SIZES[0].y)
}

/// La larghezza della scheda di `Drive` più stretta con i richiami sui lati.
fn narrowest_sides_drive() -> f32 {
    let cfg = PadConfig::defaults(GUID, "joypad");
    let s = free();
    let rec = Rec::default();
    narrowest_sides(work(1000.0), work(1360.0), |w| {
        let mut d = Drive::new();
        d.width = w;
        let mut tab = ButtonsTab::new();
        beside(&d.shapes(&mut tab, &s, &cfg, &rec).texts)
    })
}

/// Ogni stato, con il selettore delle schede sopra: nessun testo tagliato, accorciato o
/// sovrapposto.
fn sweep(sizes: &[egui::Vec2], scales: &[f32]) {
    for kind in [ThemeKind::Dark, ThemeKind::Light] {
        for &ppp in scales {
            let ctx = testkit::context(kind, ppp);
            for &size in sizes {
                for (name, s, cfg, mut tab) in every_state() {
                    let case = testkit::case(size, kind, ppp, name);
                    let drawn = shot(&ctx, size, kind, &s, cfg.as_ref(), &mut tab);
                    testkit::check(&drawn, &case);
                }
            }
        }
    }
}

/// La finestra più piccola e quella più stretta con i richiami sui lati (l'interno del
/// pannello largo `SIDES_FROM`, con la mappa affollata), alle scale 1 e 2.
#[test]
fn the_buttons_tab_draws_whole_at_the_minimum_window() {
    sweep(&[testkit::SIZES[0], narrowest_sides_window()], &[1.0, 2.0]);
}

#[test]
#[ignore = "lenta: le due finestre e la più stretta con i lati, a tutte le scale, la fa girare il coordinatore"]
fn the_buttons_tab_draws_whole_everywhere() {
    let mut sizes = testkit::SIZES.to_vec();
    sizes.push(narrowest_sides_window());
    sweep(&sizes, &testkit::SCALES);
}

/// Nessun testo della scheda, in nessuno stato, ha due spazi di seguito: si vedrebbero a
/// schermo.
#[test]
fn no_text_of_the_tab_has_two_consecutive_spaces() {
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let mut seen = 0;
    for (name, s, cfg, mut tab) in every_state() {
        let drawn = shot(
            &ctx,
            testkit::SIZES[1],
            ThemeKind::Dark,
            &s,
            cfg.as_ref(),
            &mut tab,
        );
        for d in &drawn.texts {
            seen += 1;
            assert!(!d.text.contains("  "), "{name}: {:?}", d.text);
        }
    }
    assert!(seen > 200, "{seen}");
    for text in [
        PAD_NOTE,
        DRY_RUN_NOTE,
        DRY_RUN_ON,
        RELEASE_AGAIN,
        BENCH_WILL_REDO,
        BENCH_STAYS,
        BENCH_UNCHANGED,
        PRESS_PROMPT,
    ] {
        assert!(!text.contains("  "), "{text:?}");
    }
}

/// Un pulsante giù che il motore ignora fino al rilascio (lo stato pubblicato dal runtime)
/// si legge «ignorato» nel richiamo, con la frase «premuto, ignorato: rilascia e ripremi»
/// e i nomi sotto il disegno e un contorno tratteggiato attorno al pulsante; rilasciato,
/// tutto sparisce. Senza un joypad vivo non si mostra.
#[test]
fn an_ignored_button_says_release_and_press_again() {
    let rec = Rec::default();
    let cfg = PadConfig::defaults(GUID, "joypad");
    let mut s = free();
    press(&mut s, &[PadButton::LeftShoulder, PadButton::RightShoulder]);
    let mut d = Drive::new();
    let mut tab = ButtonsTab::new();
    let pressed = d.frame(Vec::new(), &mut tab, &s, &cfg, &rec);
    s.muted = vec![PadButton::LeftShoulder, PadButton::RightShoulder];
    let ignored = d.frame(Vec::new(), &mut tab, &s, &cfg, &rec);
    let shown = testkit::shapes(&ignored.shapes);
    assert_eq!(count(&shown, IGNORED), 2, "{:?}", all(&shown));
    assert_eq!(count(&shown, PRESSED), 0, "{:?}", all(&shown));
    assert!(
        has(&shown, &format!("LB, RB · {RELEASE_AGAIN}")),
        "{:?}",
        all(&shown)
    );
    assert_eq!(
        ignored_text(&s).as_deref(),
        Some("LB, RB · premuto, ignorato: rilascia e ripremi")
    );
    // Il contorno: il disegno cambia oltre alle parole.
    let dashes = |o: &egui::FullOutput| {
        o.shapes
            .iter()
            .filter(|c| {
                matches!(&c.shape, egui::Shape::LineSegment { stroke, .. }
                    if stroke.color == theme::tokens(ThemeKind::Dark).warn)
            })
            .count()
    };
    assert_eq!(dashes(&pressed), 0);
    assert!(dashes(&ignored) > 4, "{}", dashes(&ignored));
    let mut gone = s.clone();
    gone.health = PadHealth::Silent;
    assert_eq!(ignored_text(&gone), None);
    s.muted.clear();
    let released = d.shapes(&mut tab, &s, &cfg, &rec);
    assert_eq!(count(&released, IGNORED), 0);
    assert!(!has(&released, RELEASE_AGAIN));
}

/// Un'azione con due gesti (una mappa scritta a mano) ha una riga per gesto, ognuna con
/// «Togli» suo; la corona va sui pulsanti del gesto che il runtime segue; le righe di
/// quello che cambia dicono tutti i gesti.
#[test]
fn an_action_with_two_gestures_has_a_row_each() {
    let rec = Rec::default();
    let loiter = Action::Mode(FlightMode::Loiter);
    let mut cfg = PadConfig::defaults(GUID, "joypad");
    cfg.buttons.bindings.push(Binding {
        action: loiter.clone(),
        gesture: Gesture::Press(PadButton::Touchpad),
    });
    assert!(validate(&cfg.buttons).is_empty());
    let s = free();
    let mut d = Drive::new();
    let mut tab = ButtonsTab::new();
    let shown = d.shapes(&mut tab, &s, &cfg, &rec);
    let one = gesture_text(
        &loiter,
        Some(&Gesture::Press(PadButton::North)),
        Some(PadStyle::Xbox),
    );
    let two = gesture_text(
        &loiter,
        Some(&Gesture::Press(PadButton::Touchpad)),
        Some(PadStyle::Xbox),
    );
    assert!(has(&shown, &one) && has(&shown, &two), "{:?}", all(&shown));
    let rows = |sh: &testkit::Shapes| {
        let mut v: Vec<(f32, String)> = sh
            .texts
            .iter()
            .filter(|x| x.text == REMOVE || x.text == two)
            .map(|x| (x.rect.top(), x.text.clone()))
            .collect();
        v.sort_by(|a, b| a.0.total_cmp(&b.0));
        v
    };
    // «Togli» della riga del Touchpad: la sua posizione fra i «Togli», dall'alto.
    let list = rows(&shown);
    let at = list.iter().position(|(_, x)| *x == two).expect("riga");
    let nth = list[..at].iter().filter(|(_, x)| x == REMOVE).count();
    d.click_nth(REMOVE, nth, &mut tab, &s, &cfg, &rec);
    let draft = tab.draft.clone().expect("bozza");
    assert_eq!(
        gestures_of(&draft, &loiter),
        vec![Gesture::Press(PadButton::North)]
    );
    assert_eq!(
        diff_maps(&cfg.buttons, &draft, Some(PadStyle::Xbox)),
        vec!["Modo Loiter: Y e Touchpad → Y".to_string()]
    );
    // La corona sui pulsanti del gesto in corso.
    let mut held = free();
    held.progress = vec![GestureProgress {
        action: Action::ArmDisarm,
        gesture: Gesture::Combo(PadButton::LeftTrigger, PadButton::RightTrigger),
        fraction: 0.5,
    }];
    assert_eq!(
        rings(&held),
        vec![
            (PadButton::LeftTrigger, 0.5),
            (PadButton::RightTrigger, 0.5)
        ]
    );
}
