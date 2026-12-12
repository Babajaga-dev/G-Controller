use std::collections::{BTreeSet, HashMap};
use std::time::{Duration, SystemTime};

use eframe::egui::style::ScrollStyle;
use eframe::egui::{self, Event, Modifiers, PointerButton, Pos2, RawInput, Rect, Vec2};
use gc_core::calc::initial::MIN_PROP_IN;
use gc_core::checks::{
    evaluate, Doubt, EscRegisterFact, ParamLookup, PieceReport, PieceStatus, PilotFacts,
};
use gc_core::link::{BoardIdentity, BoardUid, Gcs};
use gc_core::sim::baseline_params;
use mavlink::dialects::ardupilotmega::MavParamType;

use super::*;
use crate::calib_ui::{BoardState, ParamCopy, NEED_REBOOT};
use crate::config_ui::{rows_view, ParamRow, Show, ARMED_NOTE};
use crate::pages::Handoff;
use crate::testkit::{self, Drawn, SCALES, SIZES};
use crate::theme::{tokens, ThemeKind};

/// Tutti i valori del calcolo per un'elica di `prop_in` pollici.
fn list_for(prop_in: f32) -> Vec<InitialValue> {
    let mut a = Profile::embedded().airframe;
    a.prop_in = prop_in;
    compute(&a).unwrap()
}

/// I valori che la pagina propone (quelli che si giudicano).
fn proposed(list: &[InitialValue]) -> Vec<(String, f32)> {
    let judged: Vec<&InitialValue> = list.iter().filter(|v| v.judged).collect();
    wanted(&judged)
}

fn baseline() -> HashMap<String, f32> {
    baseline_params().into_iter().collect()
}

/// La baseline con alcuni valori cambiati.
fn with(items: &[(&str, f32)]) -> HashMap<String, f32> {
    let mut p = baseline();
    for (n, v) in items {
        p.insert(n.to_string(), *v);
    }
    p
}

/// La baseline con tutti i valori del calcolo per l'elica del profilo.
fn equal() -> HashMap<String, f32> {
    let mut p = baseline();
    for v in list_for(10.0) {
        p.insert(v.param.to_string(), v.value);
    }
    p
}

/// Ogni nome in dubbio: nessun valore noto.
struct AllInDoubt;

impl ParamLookup for AllInDoubt {
    fn value(&self, _: &str) -> Option<f32> {
        None
    }
    fn kind(&self, _: &str) -> Option<MavParamType> {
        None
    }
    fn all_read(&self) -> bool {
        true
    }
    fn doubt(&self, _: &str) -> Option<Doubt> {
        Some(Doubt::Uncertain)
    }
}

fn board() -> Option<BoardIdentity> {
    Some(BoardIdentity {
        system: 1,
        component: 1,
        uid: BoardUid::Known {
            uid: 7,
            uid2: [0; 18],
        },
    })
}

fn state(armed: Option<bool>) -> BoardState {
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

// ---- Un caso: quello che la pagina mette a schermo ----

/// Quello che un caso mette a schermo: i parametri della scheda, se armata,
/// l'elica e la fonte del profilo, e che cosa è già successo.
struct Case {
    name: &'static str,
    params: Box<dyn ParamLookup>,
    armed: Option<bool>,
    prop_in: f32,
    /// La fonte dei dati del profilo è vuota.
    source_empty: bool,
    /// Una proposta è già partita prima di questo giro (il pannello ha i
    /// «Valori di prima» e l'ultima proposta).
    used: bool,
    /// L'identità della scheda non è confermata.
    no_identity: bool,
}

impl Case {
    fn new(name: &'static str, params: impl ParamLookup + 'static) -> Case {
        Case {
            name,
            params: Box::new(params),
            armed: Some(false),
            prop_in: 10.0,
            source_empty: false,
            used: false,
            no_identity: false,
        }
    }

    fn armed(mut self, armed: Option<bool>) -> Case {
        self.armed = armed;
        self
    }

    fn prop(mut self, prop_in: f32) -> Case {
        self.prop_in = prop_in;
        self
    }

    fn without_source(mut self) -> Case {
        self.source_empty = true;
        self
    }

    fn used(mut self) -> Case {
        self.used = true;
        self
    }

    fn without_identity(mut self) -> Case {
        self.no_identity = true;
        self
    }
}

fn cases() -> Vec<Case> {
    vec![
        Case::new("baseline, armata", baseline()).armed(Some(true)),
        Case::new("tutto uguale", equal()),
        Case::new("non letti", ParamCopy::default()).armed(None),
        Case::new("tutto in dubbio", AllInDoubt),
        Case::new("elica fuori intervallo", baseline()).prop(0.5),
        Case::new("scheda senza identità, proposta già mandata", baseline())
            .used()
            .without_identity(),
        Case::new("proposta già mandata, fonte vuota", baseline())
            .used()
            .without_source(),
    ]
}

/// I pezzi comuni su parametri fissi (`rows_view`, `Proposer::ui_with`) invece che
/// sul collegamento.
struct Fixed<'a> {
    params: &'a dyn ParamLookup,
    due: &'a BTreeSet<String>,
    identity: Option<BoardIdentity>,
    state: &'a BoardState,
}

impl Show for Fixed<'_> {
    fn rows(&mut self, ui: &mut Ui, cx: &PageCx, rows: &[ParamRow]) {
        rows_view(ui, cx.tokens, cx.meta, self.params, self.due, rows);
    }

    fn proposal(
        &mut self,
        proposer: &mut Proposer,
        ui: &mut Ui,
        cx: &mut PageCx,
        from: &str,
        wanted: &[(String, f32)],
    ) {
        proposer.ui_with(
            ui,
            cx,
            from,
            wanted,
            self.params,
            self.identity,
            self.state,
            SystemTime::UNIX_EPOCH,
        );
    }
}

/// Un giro della pagina per `case` dentro `ui`, con i pezzi comuni su parametri
/// fissi invece che sul collegamento; `proposer` dura da un giro all'altro.
/// Dà la consegna lasciata ai Parametri.
fn draw_case(
    ui: &mut Ui,
    case: &Case,
    gcs: &Gcs,
    kind: ThemeKind,
    proposer: &mut Proposer,
) -> Option<Handoff> {
    let mut profile = Profile::embedded();
    profile.airframe.prop_in = case.prop_in;
    if case.source_empty {
        profile.airframe.source = String::new();
    }
    let params = &*case.params;
    let reports: Vec<PieceReport> = evaluate(
        &profile,
        params,
        &PilotFacts::default(),
        EscRegisterFact::Latest(None),
    );
    let mut map_key = crate::keystore::MapKey::user();
    let window = eframe::Frame::_new_kittest();
    let pilot = crate::banner::tests::stepped_pilot().0;
    let tk = tokens(kind);
    let status = pilot.status();
    let mut esc = crate::pages::EscStore::load(None);
    let mut cx = PageCx {
        board_video: None,
        gcs,
        profile: &profile,
        tokens: &tk,
        meta: MetaDb::embedded(),
        pieces: Some(&reports),
        sim: None,
        window: &window,
        goto: None,
        map_key: &mut map_key,
        esc: &mut esc,
        rail_settled: true,
        pilot: &pilot,
        pilot_status: &status,
        vehicle: None,
        fake_pad: None,
        handoff: None,
        now: std::time::Instant::now(),
        wall: std::time::SystemTime::now(),
    };
    let identity = if case.no_identity { None } else { board() };
    if case.used {
        let list = compute(&profile.airframe).unwrap_or_default();
        proposer.propose_with(
            &mut cx,
            FROM,
            &proposed(&list),
            params,
            identity,
            SystemTime::UNIX_EPOCH,
        );
        cx.handoff = None;
    }
    let due: BTreeSet<String> = ["INS_GYRO_FILTER".to_string()].into();
    let st = state(case.armed);
    draw(
        ui,
        &mut cx,
        proposer,
        &mut Fixed {
            params,
            due: &due,
            identity,
            state: &st,
        },
    );
    cx.handoff
}

// ---- Letture dello schermo ----

/// Il testo disegnato di `case` a `size`, con il suo posto.
fn shot_of(case: &Case, size: Vec2, kind: ThemeKind) -> Vec<Drawn> {
    let gcs = Gcs::start(Box::new(|| {}));
    let ctx = testkit::context(kind, 1.0);
    let mut proposer = new_proposer();
    testkit::draw(&ctx, size, ScrollStyle::solid(), |ui| {
        draw_case(ui, case, &gcs, kind, &mut proposer);
    })
    .texts
}

/// Un testo che si vede davvero: dentro il suo ritaglio.
fn visible(d: &Drawn) -> bool {
    let v = d.rect.intersect(d.clip);
    v.width() > 0.5 && v.height() > 0.5
}

/// I testi visibili di `case` alla finestra grande.
fn texts_of(case: &Case) -> Vec<String> {
    shot_of(case, SIZES[1], ThemeKind::Dark)
        .iter()
        .filter(|d| visible(d))
        .map(|d| d.text.clone())
        .collect()
}

fn count(texts: &[String], s: &str) -> usize {
    texts.iter().filter(|t| t.contains(s)).count()
}

fn count_exact(texts: &[String], s: &str) -> usize {
    texts.iter().filter(|t| t.as_str() == s).count()
}

fn has(texts: &[String], s: &str) -> bool {
    count(texts, s) > 0
}

// ---- Clic ----

/// Un'area alta abbastanza perché la pagina stia tutta senza scorrimento.
const TALL: Vec2 = egui::vec2(1360.0, 3200.0);

fn button(pos: Pos2, pressed: bool) -> Event {
    Event::PointerButton {
        pos,
        button: PointerButton::Primary,
        pressed,
        modifiers: Modifiers::NONE,
    }
}

/// La pagina nel tempo: lo stesso `Proposer` e lo stesso contesto fra un giro
/// e l'altro, con gli eventi del puntatore.
struct Run {
    ctx: egui::Context,
    gcs: Gcs,
    proposer: Proposer,
}

impl Run {
    fn new() -> Run {
        Run {
            ctx: testkit::context(ThemeKind::Dark, 1.0),
            gcs: Gcs::start(Box::new(|| {})),
            proposer: new_proposer(),
        }
    }

    /// Un giro al tempo `time` con gli eventi `events`: la consegna lasciata e i
    /// testi disegnati.
    fn frame(
        &mut self,
        case: &Case,
        time: f64,
        events: Vec<Event>,
    ) -> (Option<Handoff>, Vec<Drawn>) {
        let input = RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, TALL)),
            time: Some(time),
            events,
            ..Default::default()
        };
        let mut handoff = None;
        let mut out = self.ctx.run_ui(input, |ui| {
            handoff = draw_case(ui, case, &self.gcs, ThemeKind::Dark, &mut self.proposer);
        });
        out.textures_delta.clear();
        (handoff, testkit::shapes(&out.shapes).texts)
    }

    /// Un clic sul testo `label` e la consegna che lascia; `None` se il
    /// pulsante non c'è o è spento.
    fn click(&mut self, case: &Case, label: &str) -> Option<Handoff> {
        let (_, texts) = self.frame(case, 0.0, Vec::new());
        let at = texts
            .iter()
            .find(|d| d.text == label)
            .map(|d| d.rect.center())
            .unwrap_or_else(|| panic!("{}: manca «{label}»", case.name));
        self.frame(case, 0.1, vec![Event::PointerMoved(at)]);
        self.frame(case, 0.2, vec![button(at, true)]);
        self.frame(case, 0.25, vec![button(at, false)]).0
    }
}

// ---- Prove ----

/// Il clic su «Proponi i parametri iniziali» manda ai Parametri, firmato dalla
/// pagina, i soli valori che differiscono dalla scheda; `MOT_THST_HOVER` non
/// c'è mai, nemmeno con la scheda a 0,35 (può essere quello imparato in volo).
#[test]
fn the_button_sends_only_the_differing_values() {
    let case = Case::new("baseline", baseline());
    let handoff = Run::new().click(&case, PROPOSE_LABEL);
    // La baseline del 18/11 ha già, uguali al calcolo, ATC_ACC_Y_MAX, i due
    // FLTE di rollio e beccheggio, ATC_THR_MIX_MAN e MOT_THST_HOVER (0,35).
    let expected: Vec<(String, f32)> = [
        ("MOT_THST_EXPO", 0.60),
        ("INS_GYRO_FILTER", 42.0),
        ("ATC_RAT_RLL_FLTD", 21.0),
        ("ATC_RAT_RLL_FLTT", 21.0),
        ("ATC_RAT_PIT_FLTD", 21.0),
        ("ATC_RAT_PIT_FLTT", 21.0),
        ("ATC_RAT_YAW_FLTT", 21.0),
        ("ATC_RAT_YAW_FLTD", 0.0),
        ("ATC_RAT_YAW_FLTE", 2.0),
        ("ATC_ACC_R_MAX", 1167.0),
        ("ATC_ACC_P_MAX", 1167.0),
        ("INS_ACCEL_FILTER", 10.0),
    ]
    .iter()
    .map(|(n, v)| (n.to_string(), *v))
    .collect();
    let Some(Handoff::Edits { from, mut values }) = handoff else {
        panic!("nessuna consegna: {handoff:?}");
    };
    assert_eq!(from, "Parametri iniziali");
    let mut want = expected;
    values.sort_by(|a, b| a.0.cmp(&b.0));
    want.sort_by(|a, b| a.0.cmp(&b.0));
    assert_eq!(values, want);
}

/// Con la scheda al valore del calcolo non c'è niente da proporre: il pulsante
/// è spento, dice perché e il clic non manda niente.
#[test]
fn nothing_is_sent_when_the_board_equals_the_calculation() {
    let case = Case::new("tutto uguale", equal());
    let mut run = Run::new();
    assert_eq!(run.click(&case, PROPOSE_LABEL), None);
    let (_, texts) = run.frame(&case, 1.0, Vec::new());
    let texts: Vec<String> = texts.into_iter().map(|d| d.text).collect();
    assert!(has(
        &texts,
        "Niente da proporre: la scheda ha già i valori voluti"
    ));
}

/// Un hover imparato in volo non si riscrive: con la scheda a 0,35 il valore
/// non è nella proposta, la riga è «Letto» (mai «Diverso»), mostra 0,35 e dice
/// perché non si propone.
#[test]
fn a_learned_hover_is_read_never_proposed() {
    let case = Case::new("hover imparato", with(&[("MOT_THST_HOVER", 0.35)]));
    let texts = texts_of(&case);
    assert!(has(&texts, "Scheda 0,35"), "{texts:?}");
    // L'unica riga «Letto» è quella dell'hover: tutte le altre hanno un consigliato.
    let chips = |w: &str| texts.iter().filter(|t| t.as_str() == w).count();
    assert_eq!(chips("LETTO"), 1);
    let differing = proposed(&list_for(10.0))
        .iter()
        .filter(|(n, v)| baseline().get(n) != Some(v))
        .count();
    assert_eq!(chips("DIVERSO"), differing);
    assert!(has(&texts, "Mission Planner lo scrive sempre a 0,2"));
    assert!(has(&texts, HOVER_WHY));
    // Il danno di riscriverlo vale solo con l'imparato sopra 0,2: la frase lo dice.
    assert!(HOVER_WHY.contains("se l'imparato è più alto di 0,2"));
    // Nessun «consigliato 0,2» per l'hover, e nessuna riga «0,35 → 0,2» nella proposta.
    assert!(!has(&texts, "consigliato 0,2"));
    assert!(!texts
        .iter()
        .any(|t| t.starts_with("MOT_THST_HOVER") && t.contains('→')));
    // Nemmeno con il valore ignoto: solo dati veri, niente si propone.
    let unknown = texts_of(&Case::new("hover in dubbio", AllInDoubt));
    assert!(has(&unknown, "IN DUBBIO"));
    assert!(!has(&unknown, "consigliato 0,2"));
    let names: Vec<String> = proposed(&list_for(10.0))
        .into_iter()
        .map(|(n, _)| n)
        .collect();
    assert!(!names.contains(&"MOT_THST_HOVER".to_string()));
}

/// La riga dell'armato sta sempre sotto il pulsante e dice che cosa comporta;
/// con la scheda armata dice «Armato», senza stato «—».
#[test]
fn the_armed_row_says_what_it_means() {
    for (armed, word) in [
        (Some(true), "Armato"),
        (Some(false), "Disarmato"),
        (None, "—"),
    ] {
        let line = format!("{word} · HEARTBEAT, base_mode · {ARMED_NOTE}");
        let case = Case::new("armato", baseline()).armed(armed);
        let texts = texts_of(&case);
        assert!(has(&texts, "Drone disarmato"), "{armed:?}");
        assert!(has(&texts, &line), "{armed:?}: manca «{line}» in {texts:?}");
    }
}

/// Il pulsante porta il nome del brief, non quello comune.
#[test]
fn the_button_is_named_as_in_the_brief() {
    let texts = texts_of(&Case::new("baseline", baseline()));
    assert!(texts.iter().any(|t| t == "Proponi i parametri iniziali"));
    assert!(!has(&texts, "Proponi ai Parametri"));
}

/// Due colonne a finestra larga (i dati a destra, in alto come l'anteprima),
/// una a finestra stretta (i dati sopra l'anteprima, stessa x).
#[test]
fn the_columns_follow_the_window() {
    let case = Case::new("baseline", baseline());
    let place = |size: Vec2, title: &str| {
        let shot = shot_of(&case, size, ThemeKind::Dark);
        let d = shot.iter().find(|d| d.text == title).unwrap();
        d.rect.left_top()
    };
    let (preview, data) = ("Anteprima delle differenze", "Dati del calcolo");
    let wide = (place(SIZES[1], preview), place(SIZES[1], data));
    assert!(wide.1.x > wide.0.x + 300.0, "{wide:?}");
    assert!((wide.1.y - wide.0.y).abs() < 60.0, "{wide:?}");
    let narrow = (place(SIZES[0], preview), place(SIZES[0], data));
    assert!((narrow.1.x - narrow.0.x).abs() < 1.0, "{narrow:?}");
    assert!(narrow.1.y < narrow.0.y, "{narrow:?}");
}

/// Il giudizio del pezzo è quello di `checks`: la pagina mostra il suo
/// dettaglio vero, e la nota dell'AutoTune è quella che `checks` scrive.
#[test]
fn the_verdict_and_the_autotune_note_come_from_the_checks() {
    let case = Case::new("baseline", baseline());
    let texts = texts_of(&case);
    let report = evaluate(
        &Profile::embedded(),
        &*case.params,
        &PilotFacts::default(),
        EscRegisterFact::Latest(None),
    );
    let mine = report.iter().find(|r| r.id == "iniziali").unwrap();
    assert_eq!(mine.status, PieceStatus::Partial);
    // Il dettaglio vero del giudizio, per intero, nell'intestazione.
    assert!(
        texts.iter().any(|t| t == &mine.detail),
        "manca il dettaglio {:?}",
        mine.detail
    );
    // La nota che il giudizio aggiunge quando i valori differiscono è quella che
    // la pagina cita nel pannello dell'AutoTune.
    assert!(mine.detail.ends_with(AUTOTUNE_NOTE), "{}", mine.detail);
    assert!(has(&texts, &autotune_text()));
    assert!(has(&texts, &format!("«{AUTOTUNE_NOTE}»")));
    assert!(has(&texts, AUTOTUNE_WARNING));
    // Con la scheda uguale al calcolo il giudizio non porta la nota.
    let same = evaluate(
        &Profile::embedded(),
        &equal(),
        &PilotFacts::default(),
        EscRegisterFact::Latest(None),
    );
    let done = same.iter().find(|r| r.id == "iniziali").unwrap();
    assert_eq!(done.status, PieceStatus::Done);
    assert!(!done.detail.contains(AUTOTUNE_NOTE));
}

/// Ogni valore del calcolo ha la sua riga: nome, significato, scheda e
/// consigliato, la formula e la fonte; e i dati del profilo e le formule.
#[test]
fn the_page_shows_values_rules_and_data() {
    let case = Case::new("baseline", baseline());
    let texts = texts_of(&case);
    for v in list_for(10.0).iter().filter(|v| v.judged) {
        assert!(has(&texts, v.param), "{}: manca il nome", v.param);
        assert!(
            has(&texts, label(v.param)),
            "{}: manca il significato",
            v.param
        );
        assert!(
            texts.iter().any(|t| t.starts_with(v.rule)),
            "{}: manca la formula {:?}",
            v.param,
            v.rule
        );
    }
    assert!(has(&texts, "Scheda 0,65 · consigliato 0,6"), "{texts:?}");
    assert!(has(&texts, "Scheda 20 Hz · consigliato 42 Hz"), "{texts:?}");
    assert!(count(&texts, TUNE) >= 16);
    assert!(has(&texts, "10 pollici"));
    assert!(has(&texts, "3 celle LiPo"));
    assert!(has(&texts, &Profile::embedded().airframe.source));
    assert!(has(&texts, SOURCE));
    assert!(has(&texts, WHEN));
    // «Serve il riavvio» sul nome che aspetta (la prova lo segna in attesa).
    assert!(has(&texts, &NEED_REBOOT.to_uppercase()));
    // La proposta è sotto le righe e ha le sue differenze.
    assert!(has(&texts, "Da cambiare: valore della scheda → proposto"));
    // Più di 5 modifiche: il consiglio di salvare prima.
    assert!(has(&texts, "Più di 5 modifiche"));
}

/// I pannelli di destra: gli esclusi con i pezzi giusti, a parole.
#[test]
fn the_excluded_say_where_they_went() {
    let p = Profile::embedded();
    let texts = texts_of(&Case::new("baseline", baseline()));
    let battery = piece_ref(&p, "batteria");
    let failsafe = piece_ref(&p, "failsafe");
    assert!(battery.starts_with("pezzo "), "{battery}");
    assert!(has(
        &texts,
        &format!("Batteria e recinto: sono nel {battery} e nel {failsafe}.")
    ));
    assert!(has(
        &texts,
        "ACRO_YAW_P: non esiste su questo firmware (ArduCopter 4.8)."
    ));
    assert!(has(&texts, "Esclusi"));
}

/// I filtri dell'errore stanno fuori dall'intervallo dei metadati (che vengono
/// dal ramo elicottero): la riga lo dice. Nessun altro nome porta la nota.
#[test]
fn the_error_filters_explain_the_range_warning() {
    let meta = MetaDb::embedded();
    let list = list_for(10.0);
    let judged: Vec<&InitialValue> = list.iter().filter(|v| v.judged).collect();
    let recs = recommended(meta, &judged);
    let noted: Vec<&str> = recs
        .iter()
        .filter(|r| r.why.contains(HELI_RANGE))
        .map(|r| r.param.as_str())
        .collect();
    assert_eq!(
        noted,
        ["ATC_RAT_RLL_FLTE", "ATC_RAT_PIT_FLTE", "ATC_RAT_YAW_FLTE"]
    );
    for r in &recs {
        assert!(r
            .why
            .starts_with(list.iter().find(|v| v.param == r.param).unwrap().rule));
        assert_eq!(r.source, TUNE);
        assert!(!r.verify);
    }
    let yaw = recs.iter().find(|r| r.param == "ATC_RAT_YAW_FLTE").unwrap();
    assert!(yaw.why.ends_with("(metadati 5–50)"), "{}", yaw.why);
    // E la pagina lo mostra tre volte.
    let texts = texts_of(&Case::new("baseline", baseline()));
    assert_eq!(count(&texts, HELI_RANGE), 3);
}

/// La nota d'intervallo è solo dei filtri dell'errore e solo fuori intervallo:
/// per un altro nome, o dentro l'intervallo, niente (non si inventa un motivo).
#[test]
fn the_range_note_is_only_for_the_error_filters_outside_their_range() {
    let meta = MetaDb::embedded();
    let value = |param: &'static str, value: f32| InitialValue {
        param,
        value,
        rule: "prova",
        judged: true,
    };
    assert!(range_note(meta, &value("ATC_RAT_RLL_FLTE", 0.0)).is_some());
    assert!(range_note(meta, &value("ATC_RAT_RLL_FLTE", 20.0)).is_none());
    // MOT_THST_EXPO sta in 0–0,8: fuori intervallo, ma non è un filtro dell'errore.
    assert!(range_note(meta, &value("MOT_THST_EXPO", 5.0)).is_none());
    // Un nome senza metadati: nessuna nota.
    assert!(range_note(meta, &value("NON_ESISTE", 5.0)).is_none());
}

/// Il motivo dell'elica che non va sta a schermo una sola volta, con il limite
/// preso dalla costante; non ci sono righe né pulsante.
#[test]
fn an_unusable_prop_says_why_once_and_proposes_nothing() {
    let case = Case::new("elica fuori intervallo", baseline()).prop(0.5);
    let texts = texts_of(&case);
    let reason = InitialError::PropTooSmall.to_string();
    assert!(reason.contains(&it_num(MIN_PROP_IN)), "{reason}");
    // Il motivo sta una volta nella pagina; il giudizio di `checks` nell'intestazione
    // lo cita a modo suo, e non è un testo della pagina.
    let page_reason = error_text(&InitialError::PropTooSmall);
    assert_eq!(
        texts.iter().filter(|t| **t == page_reason).count(),
        1,
        "{texts:?}"
    );
    assert!(has(&texts, "NON CALCOLABILE"));
    assert!(has(&texts, NO_PROPOSAL));
    assert!(!has(&texts, "MOT_THST_EXPO"));
    assert!(!has(&texts, PROPOSE_LABEL));
    assert!(!has(&texts, "Non si propone"));
}

/// Con valori non letti o in dubbio ogni riga lo dice con le parole comuni
/// (pastiglia e «Scheda —»), ogni nome fermo ha la sua riga nella proposta con il
/// motivo, e la pagina non propone niente.
#[test]
fn unread_and_doubtful_boards_get_the_common_words() {
    let list = list_for(10.0);
    let judged: Vec<&InitialValue> = list.iter().filter(|v| v.judged).collect();
    for (case, chip) in [
        (
            Case::new("non letti", ParamCopy::default()).armed(None),
            "NON LETTO",
        ),
        (Case::new("in dubbio", AllInDoubt), "IN DUBBIO"),
    ] {
        let texts = texts_of(&case);
        // Una pastiglia per ogni riga (anche quella dell'hover, solo letto) e una
        // per ogni nome fermo della proposta.
        assert!(count_exact(&texts, chip) > judged.len(), "{}", case.name);
        assert_eq!(count(&texts, "Scheda —"), judged.len() + 1, "{}", case.name);
        for v in &judged {
            assert!(
                has(&texts, &format!("{}: ", v.param)),
                "{}: {}",
                case.name,
                v.param
            );
        }
        assert!(has(&texts, "Niente da proporre"), "{}", case.name);
        assert!(!has(&texts, "Da cambiare"), "{}", case.name);
    }
}

/// Una proposta già mandata lascia il suo pannello: l'ultima proposta e, senza
/// l'identità della scheda, il perché i valori di prima non ci sono.
#[test]
fn a_sent_proposal_leaves_its_notes() {
    let used = texts_of(&Case::new("già mandata", baseline()).used());
    assert!(has(
        &used,
        "Ultima proposta mandata ai Parametri: 12 modifiche"
    ));
    assert!(has(&used, "Riproponi i valori di prima"));
    assert!(has(&used, "Da cambiare: valore della scheda → proposto"));
    let unkept = texts_of(
        &Case::new("senza identità", baseline())
            .used()
            .without_identity(),
    );
    assert!(has(&unkept, "Valori di prima non presi"));
    // Con la fonte vuota la pagina scrive «—», non un testo inventato.
    let none = texts_of(&Case::new("fonte vuota", baseline()).without_source());
    assert!(has(&none, "Fonte dei dati del profilo"));
    assert!(none
        .iter()
        .any(|t| t.as_str() == "Fonte dei dati del profilo—"));
}

#[test]
fn every_name_is_on_the_firmware_and_has_words() {
    let meta = MetaDb::embedded();
    for v in list_for(10.0) {
        assert!(
            meta.get(v.param).is_some(),
            "{} non è nei metadati",
            v.param
        );
        assert_ne!(label(v.param), "parametro del calcolo", "{}", v.param);
    }
    assert!(meta.get("ACRO_YAW_P").is_none());
}

/// Tutti i valori del calcolo sono nella pagina: quelli che si giudicano nelle
/// righe e nella proposta, gli altri solo letti.
#[test]
fn judged_values_are_proposed_and_the_rest_only_read() {
    let list = list_for(10.0);
    let names: Vec<String> = proposed(&list).into_iter().map(|(n, _)| n).collect();
    assert_eq!(names.len(), list.len() - 1);
    for v in &list {
        assert_eq!(
            names.contains(&v.param.to_string()),
            v.judged,
            "{}",
            v.param
        );
    }
    assert_eq!(
        list.iter()
            .filter(|v| !v.judged)
            .map(|v| v.param)
            .collect::<Vec<_>>(),
        ["MOT_THST_HOVER"]
    );
}

// ---- Fotografie ----

fn sweep(kinds: &[ThemeKind], scales: &[f32]) {
    let gcs = Gcs::start(Box::new(|| {}));
    for &kind in kinds {
        for &ppp in scales {
            let ctx = testkit::context(kind, ppp);
            for size in SIZES {
                for case in cases() {
                    let mut proposer = new_proposer();
                    let shot = testkit::draw(&ctx, size, ScrollStyle::solid(), |ui| {
                        draw_case(ui, &case, &gcs, kind, &mut proposer);
                    });
                    let name = testkit::case(size, kind, ppp, case.name);
                    testkit::check(&shot, &name);
                    // Ogni pannello della pagina c'è: uno sparito non è un testo
                    // tagliato, e `check` non lo vedrebbe.
                    let shown: Vec<&str> = shot.texts.iter().map(|d| d.text.as_str()).collect();
                    let mut panels = vec!["Dati del calcolo", "Dopo l'AutoTune", "Esclusi"];
                    if case.prop_in > 1.0 {
                        panels.extend(["Anteprima delle differenze", "Non si propone", "Proposta"]);
                    } else {
                        panels.push("Proposta");
                    }
                    for panel in panels {
                        assert!(shown.contains(&panel), "{name}: manca il pannello {panel}");
                    }
                }
            }
        }
    }
}

#[test]
fn iniziali_fits() {
    sweep(&[ThemeKind::Light], &[1.0]);
}

#[test]
#[ignore = "spazzata completa: due temi, tutte le scale, tutti i casi"]
fn iniziali_fits_everywhere() {
    sweep(&[ThemeKind::Dark, ThemeKind::Light], &SCALES);
}

/// Con la finestra di 1720×1344 (la pagina è più bassa della finestra di quanto
/// prendono la barra in alto e quella in fondo) l'anteprima esce dal fondo: la
/// pagina scorre, e con la rotella «Proponi i parametri iniziali» entra nella
/// vista, intero.
#[test]
fn the_page_scrolls_to_the_propose_button() {
    use crate::shell::{BAR_HEIGHT, FOOTER_HEIGHT};
    let case = Case::new("diverse", baseline());
    let page = egui::vec2(1720.0, 1344.0 - BAR_HEIGHT - FOOTER_HEIGHT);
    let screen = Rect::from_min_size(Pos2::ZERO, page);
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let gcs = Gcs::start(Box::new(|| {}));
    let mut proposer = new_proposer();
    let mut frame = |k: u32, events: Vec<Event>| {
        let input = RawInput {
            screen_rect: Some(screen),
            time: Some(f64::from(k) / 60.0),
            events,
            ..Default::default()
        };
        let mut out = ctx.run_ui(input, |ui| {
            draw_case(ui, &case, &gcs, ThemeKind::Dark, &mut proposer);
        });
        out.textures_delta.clear();
        testkit::shapes(&out.shapes).texts
    };
    let button_in_view = |texts: &[Drawn]| {
        texts.iter().any(|d| {
            d.text == PROPOSE_LABEL && visible(d) && screen.contains_rect(d.rect.intersect(d.clip))
        })
    };
    let first = frame(0, Vec::new());
    assert!(
        !button_in_view(&first),
        "il pulsante si vede già senza scorrere"
    );
    let at = screen.center();
    let mut seen = false;
    for k in 1..200 {
        let texts = frame(
            k,
            vec![
                Event::PointerMoved(at),
                Event::MouseWheel {
                    unit: egui::MouseWheelUnit::Point,
                    delta: egui::vec2(0.0, -60.0),
                    phase: egui::TouchPhase::Move,
                    source: egui::MouseWheelSource::Unknown,
                    modifiers: Modifiers::NONE,
                },
            ],
        );
        // Intero dentro la vista, non solo un pezzo.
        if texts.iter().any(|d| {
            d.text == PROPOSE_LABEL && screen.contains_rect(d.rect) && d.clip.contains_rect(d.rect)
        }) {
            seen = true;
            break;
        }
    }
    assert!(seen, "«{PROPOSE_LABEL}» mai nella vista scorrendo");
}
