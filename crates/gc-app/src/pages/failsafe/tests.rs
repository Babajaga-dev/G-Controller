use std::collections::{BTreeSet, HashMap};

use eframe::egui::style::ScrollStyle;
use eframe::egui::{self, Event, Modifiers, PointerButton, Pos2, RawInput, Rect, Vec2};
use gc_core::checks::{evaluate, Doubt, EscRegisterFact, ParamLookup, PieceReport, PilotFacts};
use gc_core::config::Hold;
use gc_core::failsafe::{fence_types_text, fence_types_unknown, options_text, options_unknown};
use gc_core::link::{BoardIdentity, BoardUid, Gcs};
use gc_core::params::meta::MetaDb;
use gc_core::profile::Profile;
use mavlink::dialects::ardupilotmega::MavParamType;
use std::time::{Duration, SystemTime};

use super::cards::{
    self, active_look, firmware_name, mask_lines, then_text, unrecognized, FENCE_NOTE,
};
use super::*;
use crate::calib_ui::BoardState;
use crate::testkit::{self, SIZES};
use crate::theme::{tokens, ThemeKind};

/// Parametri di prova: valori, dubbi e «tutti letti».
#[derive(Clone)]
struct Lookup {
    values: HashMap<String, f32>,
    doubt: HashMap<String, Doubt>,
    all_read: bool,
}

impl Lookup {
    fn new(values: &[(&str, f32)], all_read: bool) -> Lookup {
        Lookup {
            values: values.iter().map(|(n, v)| (n.to_string(), *v)).collect(),
            doubt: HashMap::new(),
            all_read,
        }
    }

    fn with(mut self, name: &str, v: f32) -> Lookup {
        self.values.insert(name.to_string(), v);
        self
    }

    fn doubting(mut self, name: &str, d: Doubt) -> Lookup {
        self.doubt.insert(name.to_string(), d);
        self
    }
}

impl ParamLookup for Lookup {
    fn value(&self, name: &str) -> Option<f32> {
        if self.doubt.contains_key(name) {
            return None;
        }
        self.values.get(name).copied()
    }
    fn kind(&self, name: &str) -> Option<MavParamType> {
        self.value(name)
            .map(|_| MavParamType::MAV_PARAM_TYPE_REAL32)
    }
    fn all_read(&self) -> bool {
        self.all_read
    }
    fn doubt(&self, name: &str) -> Option<Doubt> {
        self.doubt.get(name).copied()
    }
}

/// I consigliati del profilo più i valori della scheda fuori dal profilo: la
/// scheda del proprietario con i consigliati scritti.
fn owner() -> Lookup {
    let mut l = Lookup::new(&[], true);
    for r in &Profile::embedded().recommended {
        l = l.with(&r.param, r.value);
    }
    for (n, v) in [
        ("BATT_LOW_TIMER", 10.0),
        ("BATT_LOW_MAH", 0.0),
        ("BATT_CRT_MAH", 0.0),
        ("BATT_FS_VOLTSRC", 0.0),
        ("FS_EKF_THRESH", 0.8),
        ("FENCE_AUTOENABLE", 0.0),
        ("FENCE_ALT_MIN", -10.0),
        ("FS_CRASH_CHECK", 1.0),
    ] {
        l = l.with(n, v);
    }
    l
}

/// La scheda come l'elenco del 18/11: i failsafe spenti.
fn baseline() -> Lookup {
    owner()
        .with("FS_GCS_ENABLE", 0.0)
        .with("BATT_FS_LOW_ACT", 0.0)
        .with("BATT_FS_CRT_ACT", 0.0)
        .with("FS_THR_ENABLE", 0.0)
        .with("FENCE_ENABLE", 0.0)
}

fn snap(p: &Lookup, fix: Option<u8>) -> Snapshot {
    Snapshot::of(p, true, fix, 3, &BTreeSet::new())
}

/// Il banco: il collegamento (mai collegato), il profilo, la finestra finta.
struct Bench {
    gcs: Gcs,
    profile: Profile,
    window: eframe::Frame,
    pilot: gc_core::pilot::runtime::PilotHandle,
}

impl Bench {
    fn new() -> Bench {
        Bench {
            gcs: Gcs::start(Box::new(|| {})),
            profile: Profile::embedded(),
            window: eframe::Frame::_new_kittest(),
            pilot: crate::banner::tests::stepped_pilot().0,
        }
    }

    /// `f` con un `PageCx` di prova nel tema `kind`, con i giudizi `pieces`.
    fn with_cx<R>(
        &self,
        kind: ThemeKind,
        pieces: Option<&[PieceReport]>,
        f: impl FnOnce(&mut PageCx) -> R,
    ) -> (R, Option<String>) {
        let t = tokens(kind);
        let mut map_key = crate::keystore::MapKey::user();
        let status = self.pilot.status();
        let mut cx = PageCx {
            board_video: None,
            gcs: &self.gcs,
            profile: &self.profile,
            tokens: &t,
            meta: MetaDb::embedded(),
            pieces,
            sim: None,
            window: &self.window,
            goto: None,
            map_key: &mut map_key,
            esc: &mut crate::pages::EscStore::load(None),
            rail_settled: true,
            pilot: &self.pilot,
            pilot_status: &status,
            vehicle: None,
            fake_pad: None,
            handoff: None,
            now: std::time::Instant::now(),
            wall: std::time::SystemTime::now(),
        };
        let r = f(&mut cx);
        (r, cx.goto)
    }
}

fn texts_of(shot: &testkit::Shot) -> Vec<String> {
    shot.texts.iter().map(|d| d.text.clone()).collect()
}

fn has(texts: &[String], needle: &str) -> bool {
    texts.iter().any(|t| t.contains(needle))
}

/// La pagina intera con la fotografia `s`, a 1360 px, tema scuro, scala 100 %.
fn page(bench: &Bench, s: &Snapshot, pieces: Option<&[PieceReport]>) -> testkit::Shot {
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let mut p = Failsafe::new();
    testkit::draw(&ctx, SIZES[1], ScrollStyle::solid(), |ui| {
        bench.with_cx(ThemeKind::Dark, pieces, |cx| p.body(ui, cx, s));
    })
}

// ---- Le frasi vengono da gc-core ----

#[test]
fn an_unrecognized_action_is_told_with_the_number_and_the_name_if_any() {
    let meta = MetaDb::embedded();
    let s = snap(&owner().with("FS_GCS_ENABLE", 42.0), Some(3));
    let gcs = &s.lines[3];
    assert_eq!(gcs.trigger, Trigger::Gcs);
    assert_eq!(then_text(meta, gcs), "valore 42 (non riconosciuto)");
    // Con un nome nei metadati, detto per quello che è.
    let named = unrecognized(7.0, Some("Qualcosa"));
    assert!(named.starts_with("valore 7 (non riconosciuto)"), "{named}");
    assert!(
        named.contains("«Qualcosa»") && named.contains("nome del firmware, senza traduzione"),
        "{named}"
    );
    // Il nome viene dai metadati del firmware per quel parametro e quel valore.
    let meta_db = MetaDb::embedded();
    assert_eq!(
        firmware_name(meta_db, "FS_GCS_ENABLE", 3.0),
        Some("SmartRTL or RTL")
    );
    assert_eq!(firmware_name(meta_db, "FS_GCS_ENABLE", 42.0), None);
    assert_eq!(firmware_name(meta_db, "NOT_A_PARAMETER", 3.0), None);
    // E la pagina lo mostra, mai il solo numero.
    let shot = page(&Bench::new(), &s, None);
    assert!(has(&texts_of(&shot), "valore 42 (non riconosciuto)"));
}

#[test]
fn an_action_without_a_value_says_why_not_a_number() {
    let meta = MetaDb::embedded();
    let none = Snapshot::of(&Lookup::new(&[], false), false, None, 3, &BTreeSet::new());
    assert_eq!(then_text(meta, &none.lines[0]), "— (non letto)");
    let absent = Snapshot::of(&Lookup::new(&[], true), true, None, 3, &BTreeSet::new());
    assert_eq!(
        then_text(meta, &absent.lines[0]),
        "— (assente sulla scheda)"
    );
    let doubt = owner().doubting("FS_THR_ENABLE", Doubt::Writing);
    assert_eq!(
        then_text(meta, &snap(&doubt, None).lines[0]),
        "— (in dubbio)"
    );
    let nan = owner().with("FS_THR_ENABLE", f32::NAN);
    assert_eq!(
        then_text(meta, &snap(&nan, None).lines[0]),
        "— (valore della scheda non finito)"
    );
}

#[test]
fn the_known_sentences_are_shown_as_they_are() {
    let meta = MetaDb::embedded();
    let s = snap(&owner(), Some(3));
    let texts = texts_of(&page(&Bench::new(), &s, None));
    for l in &s.lines {
        assert!(has(&texts, &l.when), "{}", l.when);
        assert!(has(&texts, &then_text(meta, l)), "{}", l.trigger.title());
        assert!(has(&texts, l.trigger.title()));
    }
    assert_eq!(s.lines.len(), 7);
    assert!(has(&texts, "Urto rilevato"));
}

#[test]
fn not_active_and_not_known_differ_by_icon_and_word() {
    let t = tokens(ThemeKind::Light);
    let looks = [
        active_look(&t, Some(true)),
        active_look(&t, Some(false)),
        active_look(&t, None),
    ];
    for i in 0..3 {
        for j in (i + 1)..3 {
            assert_ne!(looks[i].0, looks[j].0, "icona");
            assert_ne!(looks[i].2, looks[j].2, "parola");
        }
    }
    // Il giudizio «non attivo» viene dal core: azione 0 = failsafe spento.
    let s = snap(&baseline(), Some(3));
    assert_eq!(s.lines[3].active, Some(false));
    assert_eq!(s.lines[0].active, Some(false));
    let texts = texts_of(&page(&Bench::new(), &s, None));
    assert!(texts.iter().any(|t| t.eq_ignore_ascii_case("Non attivo")));
}

// ---- Bit e maschere ----

#[test]
fn masks_show_bits_in_italian_and_the_unknown_ones_by_number() {
    let ok = Ok(8.0);
    assert_eq!(
        mask_lines(&ok, options_text, options_unknown),
        ["continua un atterraggio in corso, qualunque failsafe"]
    );
    assert_eq!(
        mask_lines(&Ok(0.0), options_text, options_unknown),
        ["nessun bit acceso"]
    );
    let with_unknown = mask_lines(&Ok(8.0 + 1_048_576.0), options_text, options_unknown);
    assert_eq!(with_unknown.len(), 2);
    assert_eq!(with_unknown[1], "bit 20 (non riconosciuto)");
    assert_eq!(
        mask_lines(&Ok(1.5), options_text, options_unknown),
        ["— (valore non scomponibile in bit)"]
    );
    assert_eq!(
        mask_lines(&Err(Hold::NotRead), fence_types_text, options_unknown),
        ["— (non letto)"]
    );
    assert_eq!(
        mask_lines(&Ok(3.0), fence_types_text, options_unknown),
        ["quota massima", "cerchio attorno al punto di decollo"]
    );
}

#[test]
fn the_options_and_fence_types_are_on_the_page() {
    let s = snap(&owner(), Some(3));
    let texts = texts_of(&page(&Bench::new(), &s, None));
    assert!(has(
        &texts,
        "· continua un atterraggio in corso, qualunque failsafe"
    ));
    assert!(has(&texts, "· quota massima"));
    assert!(has(
        &texts,
        "· cerchi e poligoni di inclusione ed esclusione"
    ));
}

// ---- Il recinto è un consiglio ----

#[test]
fn fence_is_advice_not_judgment() {
    let profile = Profile::embedded();
    let judged = |p: &Lookup| {
        evaluate(
            &profile,
            p,
            &PilotFacts::default(),
            EscRegisterFact::Latest(None),
        )
        .into_iter()
        .find(|r| r.id == "failsafe")
        .expect("pezzo failsafe")
    };
    let on = owner();
    let off = owner().with("FENCE_ENABLE", 0.0).with("FENCE_TYPE", 0.0);
    let (report_on, report_off) = (judged(&on), judged(&off));
    // Il giudizio del pezzo non guarda il recinto.
    assert_eq!(report_on.status, report_off.status);
    assert_eq!(report_on.detail, report_off.detail);
    // La pagina mostra quello di `cx.pieces`, una volta, con il recinto acceso
    // o spento, e non ne calcola un altro.
    let word = crate::widgets::status_look(&tokens(ThemeKind::Dark), report_on.status).word;
    let bench = Bench::new();
    for (p, report) in [(&on, &report_on), (&off, &report_off)] {
        let reports = [report.clone()];
        let shot = page(&bench, &snap(p, Some(3)), Some(&reports));
        let chips = shot
            .texts
            .iter()
            .filter(|d| d.text.eq_ignore_ascii_case(word))
            .count();
        assert_eq!(chips, 1, "una sola pastiglia del pezzo: {word}");
        assert_eq!(
            shot.texts
                .iter()
                .filter(|d| d.text.contains(&report.detail))
                .count(),
            1
        );
        // E dice a parole che il recinto è un consiglio.
        assert!(has(&texts_of(&shot), FENCE_NOTE));
    }
}

#[test]
fn the_fence_note_says_it_in_words() {
    // Un consiglio fuori dal giudizio, il fatto di oggi e che cosa chiede la
    // scheda; nessuna promessa di cambiare.
    assert!(FENCE_NOTE.contains("è solo un consiglio e non entra nel giudizio del pezzo"));
    assert!(FENCE_NOTE.contains("Oggi il GPS della scheda non è affidabile"));
    assert!(FENCE_NOTE.contains("problema hardware noto, HW-13"));
    assert!(FENCE_NOTE.contains("un recinto a cerchio o a poligono"));
    assert!(FENCE_NOTE.contains("chiede la posizione per armare"));
    assert!(!FENCE_NOTE.contains("finché"), "{FENCE_NOTE}");
}

#[test]
fn unknown_fence_type_bits_are_shown_never_hidden() {
    for (v, expect) in [
        (16.0, vec!["bit 4 (non riconosciuto)"]),
        (17.0, vec!["quota massima", "bit 4 (non riconosciuto)"]),
        (15.0, vec![]),
    ] {
        let lines = mask_lines(&Ok(v), fence_types_text, fence_types_unknown);
        assert_ne!(lines, ["nessun bit acceso"], "FENCE_TYPE {v}");
        for e in expect {
            assert!(lines.iter().any(|l| l == e), "FENCE_TYPE {v}: {lines:?}");
        }
        // E la pagina intera lo dice.
        let s = snap(&owner().with("FENCE_TYPE", v), Some(3));
        let texts = texts_of(&page(&Bench::new(), &s, None));
        assert!(!has(&texts, "nessun bit acceso"), "FENCE_TYPE {v}");
        if v >= 16.0 {
            assert!(has(&texts, "bit 4 (non riconosciuto)"), "FENCE_TYPE {v}");
        }
    }
}

// ---- Righe, consigliati e proposte ----

#[test]
fn every_row_is_a_known_parameter_and_labelled() {
    let meta = MetaDb::embedded();
    for t in cards::ALL {
        assert!(!cards::rows(t).is_empty());
        for r in cards::rows(t) {
            assert!(meta.get(r.name).is_some(), "{} non è nei metadati", r.name);
            assert!(!r.label.is_empty());
        }
    }
    // Ogni nome dell'azione di un evento è una riga della sua scheda.
    for t in cards::ALL {
        let param = gc_core::failsafe::action_param(t);
        assert!(cards::rows(t).iter().any(|r| r.name == param), "{param}");
    }
}

#[test]
fn the_proposals_hold_only_what_the_page_owns() {
    let profile = Profile::embedded();
    let names = |t| -> Vec<String> {
        cards::wanted(&profile, t)
            .into_iter()
            .map(|w| w.0)
            .collect()
    };
    let radio = names(Trigger::Radio);
    assert!(radio.contains(&"FS_THR_ENABLE".to_string()));
    assert!(radio.contains(&"RC_FS_TIMEOUT".to_string()));
    // Il gas del failsafe radio è della pagina del joypad.
    assert!(!radio.contains(&"FS_THR_VALUE".to_string()));
    // Le soglie di tensione sono della pagina Batteria.
    let low = names(Trigger::BatteryLow);
    assert_eq!(low, ["BATT_FS_LOW_ACT"]);
    assert_eq!(names(Trigger::BatteryCritical), ["BATT_FS_CRT_ACT"]);
    assert_eq!(
        names(Trigger::Gcs),
        ["FS_GCS_ENABLE", "FS_GCS_TIMEOUT", "FS_OPTIONS"]
    );
    assert_eq!(names(Trigger::Ekf), ["FS_EKF_ACTION"]);
    assert!(names(Trigger::Crash).is_empty());
    assert_eq!(
        names(Trigger::Fence),
        [
            "FENCE_ENABLE",
            "FENCE_TYPE",
            "FENCE_ACTION",
            "FENCE_ALT_MAX",
            "FENCE_RADIUS"
        ]
    );
    // I valori sono quelli del profilo, mai ricalcolati qui.
    let fence: HashMap<String, f32> = cards::wanted(&profile, Trigger::Fence)
        .into_iter()
        .collect();
    assert_eq!(fence["FENCE_TYPE"], 7.0);
    assert_eq!(fence["FENCE_ALT_MAX"], 120.0);
}

#[test]
fn rows_show_the_recommended_with_the_to_verify_mark() {
    let s = snap(&owner().with("FENCE_ALT_MAX", 100.0), Some(3));
    let texts = texts_of(&page(&Bench::new(), &s, None));
    assert!(has(&texts, "consigliato da verificare"));
    assert!(has(&texts, "Mission Planner, impostazioni suggerite"));
    assert!(has(&texts, "BATT_FS_CRT_ACT"));
    // Un nome senza consigliato (le soglie della batteria) è solo letto.
    assert!(texts.iter().any(|t| t.eq_ignore_ascii_case("Letto")));
}

// ---- Consigli ----

#[test]
fn advice_lists_the_core_advice_and_the_battery_thresholds() {
    let p = owner().with("BATT_CRT_VOLT", 10.8);
    let s = snap(&p, Some(0));
    assert!(s.advice.len() >= 2, "{:?}", s.advice);
    let texts = texts_of(&page(&Bench::new(), &s, None));
    for a in &s.advice {
        let first = a.chars().next().unwrap().to_uppercase().to_string();
        let shown = format!("{first}{}", &a[a.chars().next().unwrap().len_utf8()..]);
        assert!(has(&texts, &shown), "{shown}");
    }
    assert!(texts
        .iter()
        .any(|t| t == "Consiglio" || t.eq_ignore_ascii_case("Consiglio")));
}

#[test]
fn no_advice_and_no_link_are_told_differently() {
    let bench = Bench::new();
    let calm = snap(&owner(), Some(3));
    assert!(calm.advice.is_empty());
    assert!(has(&texts_of(&page(&bench, &calm, None)), NO_ADVICE));
    let off = Snapshot::of(&Lookup::new(&[], false), false, None, 3, &BTreeSet::new());
    let texts = texts_of(&page(&bench, &off, None));
    assert!(has(&texts, NO_LINK));
    assert!(!has(&texts, NO_ADVICE));
}

// ---- Rimando al joypad ----

fn pointer(at: Pos2, pressed: bool) -> Event {
    Event::PointerButton {
        pos: at,
        button: PointerButton::Primary,
        pressed,
        modifiers: Modifiers::NONE,
    }
}

#[test]
fn the_radio_card_points_to_the_joypad_page_and_a_click_goes_there() {
    let bench = Bench::new();
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let s = snap(&owner(), Some(3));
    let mut p = Failsafe::new();
    let screen = Vec2::new(1360.0, 4000.0);
    let mut frame = |time: f64, events: Vec<Event>| {
        let mut shot = Vec::new();
        let mut goto = None;
        let input = RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, screen)),
            time: Some(time),
            events,
            ..Default::default()
        };
        let mut out = ctx.run_ui(input, |ui| {
            let (_, g) = bench.with_cx(ThemeKind::Dark, None, |cx| p.body(ui, cx, &s));
            goto = g;
        });
        out.textures_delta.clear();
        shot.extend(testkit::shapes(&out.shapes).texts);
        (shot, goto)
    };
    let (texts, _) = frame(0.0, Vec::new());
    let label = "Apri «Joypad e modi di volo»";
    assert!(
        texts.iter().any(|d| d.text.contains(label)),
        "il pulsante manca"
    );
    assert!(texts.iter().any(|d| d.text.contains(
        "La prova al banco di questo failsafe sta nella pagina «Joypad e modi di volo»"
    )));
    let at = texts
        .iter()
        .find(|d| d.text.contains(label))
        .map(|d| d.rect.center())
        .expect("pulsante");
    frame(0.1, vec![Event::PointerMoved(at)]);
    frame(0.2, vec![pointer(at, true)]);
    let (_, goto) = frame(0.25, vec![pointer(at, false)]);
    assert_eq!(goto.as_deref(), Some("joypad"));
}

// ---- Fotografie ----

/// I fatti che i pannelli delle proposte leggono dalla scheda (di solito dal
/// `Gcs`): i parametri, lo stato e l'identità.
#[derive(Clone)]
struct Wired {
    params: Lookup,
    state: BoardState,
    board: Option<BoardIdentity>,
    /// I parametri con cui si è già proposto, per tenere i valori di prima.
    primed: Option<Lookup>,
}

fn board(uid: u64) -> Option<BoardIdentity> {
    Some(BoardIdentity {
        system: 1,
        component: 1,
        uid: BoardUid::Known { uid, uid2: [0; 18] },
    })
}

fn ready(armed: Option<bool>) -> BoardState {
    BoardState {
        connected: true,
        identity_confirmed: true,
        heartbeat_age: Some(Duration::from_millis(100)),
        armed,
        writes_open: Some(false),
        props_removed: true,
        interlock: gc_core::calib::Interlock {
            pilot_stream: false,
            calib_busy: false,
        },
        mag_report: false,
    }
}

/// Un caso della spazzata: la fotografia delle schede, i parametri su cui si
/// giudica il pezzo, e se i pannelli delle proposte leggono una scheda.
struct Case {
    name: &'static str,
    snap: Snapshot,
    judged: Lookup,
    wired: Option<Wired>,
}

fn case(name: &'static str, snap: Snapshot, judged: Lookup, wired: Option<Wired>) -> Case {
    Case {
        name,
        snap,
        judged,
        wired,
    }
}

/// Ogni consigliato del profilo spostato di uno: tante modifiche, più di cinque.
fn all_different() -> Lookup {
    let mut l = owner();
    for r in &Profile::embedded().recommended {
        l = l.with(&r.param, r.value + 1.0);
    }
    l
}

/// Tutti i nomi che la pagina legge, in dubbio.
fn all_doubtful() -> Lookup {
    let mut l = owner();
    for n in cards::names() {
        l = l.doubting(n, Doubt::Uncertain);
    }
    l
}

/// Le fotografie del caso peggiore: consigliati scritti, la baseline del 18/11,
/// nulla letto, nulla di noto sulla scheda, valori in dubbio e non finiti,
/// azioni e bit che i testi non conoscono (anche `FENCE_TYPE` 17), tutti i bit
/// di `FS_OPTIONS` e di `FENCE_TYPE`, soglie fuori ordine senza fix; e, con la
/// scheda collegata ai pannelli delle proposte, le differenze dal consigliato,
/// più di cinque modifiche, i valori di prima cambiati altrove, il drone
/// armato, tutto in dubbio. Il giudizio del pezzo cambia con i parametri.
fn cases() -> Vec<Case> {
    let due: BTreeSet<String> = ["BATT_MONITOR", "FS_OPTIONS"].map(String::from).into();
    let odd = owner()
        .with("FS_GCS_ENABLE", 42.0)
        .with("FS_THR_ENABLE", 9.0)
        .with("FS_OPTIONS", 8.0 + 1_048_576.0 + 64.0)
        .with("FENCE_TYPE", 1.5)
        .with("BATT_CRT_VOLT", 11.0)
        .with("BATT_ARM_VOLT", 10.0);
    let doubtful = owner()
        .doubting("FS_GCS_ENABLE", Doubt::Writing)
        .doubting("FENCE_TYPE", Doubt::Uncertain)
        .doubting("BATT_FS_LOW_ACT", Doubt::Writing)
        .with("FS_OPTIONS", f32::NAN);
    let every_bit = owner().with("FS_OPTIONS", 63.0).with("FENCE_TYPE", 15.0);
    let unknown_type = owner()
        .with("FS_OPTIONS", 63.0 + 64.0)
        .with("FENCE_TYPE", 17.0);
    let unread = Lookup::new(&[], false);
    let wired = |params: Lookup, armed: Option<bool>, primed: Option<Lookup>| {
        Some(Wired {
            params,
            state: ready(armed),
            board: board(7),
            primed,
        })
    };
    let changed_elsewhere = baseline()
        .with("FS_THR_ENABLE", 3.0)
        .with("BATT_FS_LOW_ACT", 2.0);
    vec![
        case("consigliati", snap(&owner(), Some(3)), owner(), None),
        (case(
            "baseline del 18/11",
            snap(&baseline(), Some(0)),
            baseline(),
            None,
        )),
        case(
            "non letti",
            Snapshot::of(&unread, false, None, 3, &BTreeSet::new()),
            unread.clone(),
            None,
        ),
        case(
            "assenti",
            Snapshot::of(&Lookup::new(&[], true), true, Some(0), 3, &BTreeSet::new()),
            Lookup::new(&[], true),
            None,
        ),
        case(
            "sconosciuti",
            Snapshot::of(&odd, true, None, 3, &due),
            odd.clone(),
            None,
        ),
        case(
            "in dubbio",
            Snapshot::of(&doubtful, true, Some(1), 3, &due),
            doubtful.clone(),
            None,
        ),
        case(
            "recinto spento e batteria disattivata",
            snap(
                &owner().with("FENCE_ENABLE", 0.0).with("BATT_MONITOR", 0.0),
                Some(3),
            ),
            owner().with("FENCE_ENABLE", 0.0).with("BATT_MONITOR", 0.0),
            None,
        ),
        case(
            "tutti i bit accesi",
            Snapshot::of(&every_bit, true, Some(3), 3, &due),
            every_bit.clone(),
            None,
        ),
        case(
            "tipo di recinto sconosciuto",
            Snapshot::of(&unknown_type, true, Some(3), 3, &due),
            unknown_type.clone(),
            None,
        ),
        case(
            "collegata, differenze dal consigliato",
            snap(&baseline(), Some(0)),
            baseline(),
            wired(baseline(), Some(false), None),
        ),
        case(
            "collegata, più di cinque modifiche, armata",
            snap(&all_different(), Some(0)),
            all_different(),
            wired(all_different(), Some(true), None),
        ),
        case(
            "collegata, valori di prima cambiati altrove, armata",
            snap(&changed_elsewhere, Some(3)),
            changed_elsewhere.clone(),
            wired(changed_elsewhere.clone(), Some(true), Some(baseline())),
        ),
        case(
            "collegata, tutto in dubbio, senza armato",
            Snapshot::of(&all_doubtful(), true, None, 3, &due),
            all_doubtful(),
            wired(all_doubtful(), None, Some(baseline())),
        ),
        case(
            "collegata, tutto sconosciuto",
            Snapshot::of(&unknown_type, true, None, 3, &due),
            unknown_type.clone(),
            wired(unknown_type.clone(), Some(true), Some(all_different())),
        ),
    ]
}

/// Un frame della pagina con `case`: i pannelli delle proposte leggono i fatti
/// del caso (o, senza, la scheda ferma del banco, mai collegata).
/// L'ora dei pannelli: fissa, non conta.
fn at() -> SystemTime {
    SystemTime::UNIX_EPOCH + Duration::from_secs(3600)
}

/// Le proposte già mandate con i parametri `before` della scheda di `w`: restano
/// i valori di prima (`Proposer::propose_with`), senza disegnare il pannello.
struct Primed<'a> {
    w: &'a Wired,
    before: &'a Lookup,
}

impl Show for Primed<'_> {
    fn proposal(
        &mut self,
        proposer: &mut Proposer,
        _: &mut egui::Ui,
        cx: &mut PageCx,
        from: &str,
        wanted: &[(String, f32)],
    ) {
        proposer.propose_with(cx, from, wanted, self.before, self.w.board, at());
    }
}

/// Il pannello delle proposte con i fatti della scheda di un caso
/// (`Proposer::ui_with`).
struct Shown<'a>(&'a Wired);

impl Show for Shown<'_> {
    fn proposal(
        &mut self,
        proposer: &mut Proposer,
        ui: &mut egui::Ui,
        cx: &mut PageCx,
        from: &str,
        wanted: &[(String, f32)],
    ) {
        let w = self.0;
        proposer.ui_with(ui, cx, from, wanted, &w.params, w.board, &w.state, at());
    }
}

fn draw_case(
    ctx: &egui::Context,
    bench: &Bench,
    kind: ThemeKind,
    size: Vec2,
    c: &Case,
) -> testkit::Shot {
    let profile = Profile::embedded();
    let reports: Vec<PieceReport> = evaluate(
        &profile,
        &c.judged,
        &PilotFacts::default(),
        EscRegisterFact::Latest(None),
    )
    .into_iter()
    .filter(|r| r.id == "failsafe")
    .collect();
    let mut page = Failsafe::new();
    if let Some(w) = c.wired.as_ref().filter(|w| w.primed.is_some()) {
        // Si è già proposto con i parametri `primed`: restano i valori di prima.
        let before = w.primed.clone().unwrap_or_else(|| w.params.clone());
        testkit::draw(ctx, size, ScrollStyle::solid(), |ui| {
            bench.with_cx(kind, Some(&reports), |cx| {
                page.body_with(ui, cx, &c.snap, &mut Primed { w, before: &before });
            });
        });
    }
    testkit::draw(ctx, size, ScrollStyle::solid(), |ui| {
        bench.with_cx(kind, Some(&reports), |cx| match &c.wired {
            Some(w) => page.body_with(ui, cx, &c.snap, &mut Shown(w)),
            None => page.body(ui, cx, &c.snap),
        });
    })
}

/// La pagina intera, ogni caso, alle due finestre, nei temi e alle scale date,
/// con le regole di `testkit::check`.
fn sweep(kinds: &[ThemeKind], scales: &[f32]) {
    let bench = Bench::new();
    for &kind in kinds {
        for &ppp in scales {
            let ctx = testkit::context(kind, ppp);
            for size in SIZES {
                for c in cases() {
                    let shot = draw_case(&ctx, &bench, kind, size, &c);
                    testkit::check(&shot, &testkit::case(size, kind, ppp, c.name));
                }
            }
        }
    }
}

#[test]
fn failsafe_fits_light_at_100() {
    sweep(&[ThemeKind::Light], &[1.0]);
}

#[test]
fn the_worst_cases_really_reach_the_page() {
    // La spazzata non vale se i casi non arrivano a schermo: i pannelli delle
    // proposte mostrano differenze, l'avviso delle molte modifiche, i valori di
    // prima e l'armato; le schede i bit e il tipo sconosciuti.
    let bench = Bench::new();
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let size = SIZES[1];
    let by_name = |name: &str| {
        cases()
            .into_iter()
            .find(|c| c.name.starts_with(name))
            .expect(name)
    };
    let seen = |name: &str| {
        texts_of(&draw_case(
            &ctx,
            &bench,
            ThemeKind::Dark,
            size,
            &by_name(name),
        ))
    };

    let diff = seen("collegata, differenze");
    assert!(has(&diff, "Da cambiare: valore della scheda → proposto"));
    assert!(!has(&diff, "Armato"));
    let many = seen("collegata, più di cinque");
    assert!(has(&many, "Più di 5 modifiche"));
    assert!(has(&many, "Armato"));
    let before = seen("collegata, valori di prima");
    assert!(has(&before, "Riproponi i valori di prima"));
    let none = seen("collegata, tutto in dubbio");
    assert!(has(&none, "— (in dubbio)"));
    let bits = seen("tutti i bit");
    assert!(has(&bits, "quota minima") && has(&bits, "rilascia la pinza"));
    let unknown = seen("tipo di recinto");
    assert!(has(&unknown, "bit 4 (non riconosciuto)"));
    assert!(!has(&unknown, "nessun bit acceso"));
}

#[test]
fn the_piece_chip_changes_with_the_parameters() {
    // Il giudizio che la pagina mostra non è sempre quello del proprietario.
    let profile = Profile::embedded();
    let details: BTreeSet<String> = cases()
        .iter()
        .filter_map(|c| {
            evaluate(
                &profile,
                &c.judged,
                &PilotFacts::default(),
                EscRegisterFact::Latest(None),
            )
            .into_iter()
            .find(|r| r.id == "failsafe")
            .map(|r| r.detail)
        })
        .collect();
    assert!(details.len() >= 3, "{details:?}");
}

#[test]
#[ignore = "spazzata completa: 2 temi x 4 scale x 2 finestre x 14 casi"]
fn failsafe_fits() {
    sweep(&[ThemeKind::Dark, ThemeKind::Light], &testkit::SCALES);
}

/// La nota sopra le proposte degli eventi dice solo quello che è vero: i nomi del
/// joypad li controlla davvero la prova prima del volo del joypad
/// (`preflight::gate`: un valore che non va spegne una sua voce), e la nota non
/// promette che il consigliato sia lo stesso (il joypad non ha consigliati per
/// questi nomi, ma regole).
#[test]
fn the_shared_note_says_only_what_the_joypad_checks() {
    use gc_core::pilot::preflight::gate;
    assert!(!SHARED_NOTE.contains("lo stesso"), "{SHARED_NOTE}");
    let profile = Profile::embedded();
    let mut good: HashMap<String, f32> = gc_core::sim::baseline_params().into_iter().collect();
    for name in [
        "FS_GCS_ENABLE",
        "FS_OPTIONS",
        "FS_GCS_TIMEOUT",
        "RC_FS_TIMEOUT",
    ] {
        let rec = profile.recommended_for(name).expect(name);
        good.insert(name.to_string(), rec.value);
    }
    let ok = |p: &HashMap<String, f32>| gate(p).iter().filter(|i| i.ok).count();
    let all = ok(&good);
    for (name, bad) in [
        ("FS_GCS_ENABLE", 0.0),
        ("FS_OPTIONS", 16.0),
        ("FS_GCS_TIMEOUT", 60.0),
        ("RC_FS_TIMEOUT", 60.0),
    ] {
        assert!(SHARED_NOTE.contains(name), "{name}");
        let mut wrong = good.clone();
        wrong.insert(name.to_string(), bad);
        assert!(ok(&wrong) < all, "{name} non è controllato dal joypad");
    }
}
