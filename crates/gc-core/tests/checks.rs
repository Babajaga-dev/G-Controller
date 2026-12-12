use std::cell::RefCell;
use std::collections::{BTreeSet, HashMap};
use std::time::{Duration, Instant};

use gc_core::calc::initial::compute;
use gc_core::calc::motors::EscRecord;
use gc_core::calib::esc_register::RegisterError;
use gc_core::checks::{
    evaluate, Doubt, EscRegisterFact, ParamLookup, PieceReport, PieceStatus, PilotFacts,
};
use gc_core::params::ParamStore;
use gc_core::pilot::preflight::{gate, EchoVerdict};
use gc_core::pilot::AuxPosition;
use gc_core::profile::{PieceKind, Profile};
use gc_core::sim::{baseline_params, bench_params, simulator_params};
use mavlink::dialects::ardupilotmega::{MavParamType, PARAM_VALUE_DATA};
use mavlink::types::CharArray;

fn baseline() -> HashMap<String, f32> {
    baseline_params().into_iter().collect()
}

fn piece<'a>(r: &'a [PieceReport], id: &str) -> &'a PieceReport {
    r.iter().find(|p| p.id == id).unwrap()
}

#[test]
fn embedded_profile_parses() {
    let p = Profile::embedded();
    assert_eq!(p.pieces.len(), 9);
    assert_eq!(p.sensors.len(), 6);
}

#[test]
fn every_piece_has_a_short_rail_title() {
    let p = Profile::embedded();
    for spec in &p.pieces {
        assert!(!spec.short.is_empty(), "{} senza titolo breve", spec.id);
        let fits = spec.short.chars().count() <= 18;
        assert!(fits, "{}: {}", spec.id, spec.short);
        // Il titolo del binario è l'inizio del titolo, a parole intere.
        assert!(spec.title.starts_with(&spec.short), "{}", spec.id);
        let rest = &spec.title[spec.short.len()..];
        assert!(rest.is_empty() || rest.starts_with(' '), "{}", spec.id);
        // Quello della barra in alto è a parole intere, senza punti; se non è fatto
        // con le parole del titolo, l'eccezione è scritta qui per nome.
        let bar = spec.bar_title();
        assert!(!bar.contains('.'), "{}", spec.id);
        assert!(bar.split(' ').all(|w| !w.is_empty()), "{}", spec.id);
        let own_words = bar
            .split(' ')
            .all(|w| spec.title.split(' ').any(|t| t == w));
        // "Parametri" da solo si confonderebbe con la pagina dei parametri.
        let named = spec.id == "iniziali" && bar == "Valori iniziali";
        assert!(own_words || named, "{}: {bar}", spec.id);
    }
    let telaio = p.pieces.iter().find(|s| s.id == "telaio").unwrap();
    assert_eq!(telaio.short, "Telaio e verso");
    assert_eq!(telaio.title, "Telaio e verso della scheda");
}

#[test]
fn baseline_statuses() {
    let p = Profile::embedded();
    let params = baseline();
    let r = evaluate(
        &p,
        &params,
        &PilotFacts::default(),
        EscRegisterFact::Latest(None),
    );
    assert_eq!(r.len(), 9);
    // Sulla baseline del 18/11 AHRS_ORIENTATION vale 0; il consigliato è 4 (01/12).
    let t = piece(&r, "telaio");
    assert_eq!(t.status, PieceStatus::Todo);
    assert!(
        t.detail.contains("AHRS_ORIENTATION 0 (consigliato 4)"),
        "{}",
        t.detail
    );
    assert_eq!(piece(&r, "accel").status, PieceStatus::Todo);
    assert_eq!(piece(&r, "bussola").status, PieceStatus::Todo);
    // La baseline del 18/11 ha FS_GCS_ENABLE 0: il cancello del joypad non passa.
    let j = piece(&r, "joypad");
    assert_eq!(j.status, PieceStatus::Todo);
    assert!(j.detail.starts_with("Da sistemare: "), "{}", j.detail);
    assert!(j.detail.contains("FS_GCS_ENABLE 0"), "{}", j.detail);
    assert_eq!(piece(&r, "esc").status, PieceStatus::Todo);
    let b = piece(&r, "batteria");
    assert_eq!(b.status, PieceStatus::Partial);
    assert!(
        b.detail.contains("BATT_CAPACITY 3300 (consigliato 5000)"),
        "{}",
        b.detail
    );
    assert_eq!(piece(&r, "failsafe").status, PieceStatus::Partial);
    // Alcuni valori della baseline (per esempio i filtri a 0) sono già quelli del calcolo.
    assert_eq!(piece(&r, "iniziali").status, PieceStatus::Partial);
    assert_eq!(piece(&r, "notch").status, PieceStatus::AfterFlight);
    let numbers: Vec<u8> = r.iter().map(|p| p.number).collect();
    assert_eq!(numbers, (1..=9).collect::<Vec<u8>>());
}

fn pieces_of(params: Vec<(String, f32)>) -> Vec<PieceReport> {
    let params: HashMap<String, f32> = params.into_iter().collect();
    evaluate(
        &Profile::embedded(),
        &params,
        &PilotFacts::default(),
        EscRegisterFact::Latest(None),
    )
}

/// La scheda nuova del simulatore dell'app (`simulator_params`) nasce calibrata nei
/// sensori fisici: accelerometri e bussola risultano fatti, giudicati dai parametri come per una scheda vera.
/// Il banco del 01/12 (`bench_params`) resta non calibrato, per le prove che
/// partono da lì. Tutti gli altri pezzi sono giudicati allo stesso modo.
#[test]
fn the_simulator_is_born_calibrated_and_the_bench_is_not() {
    let sim = pieces_of(simulator_params());
    let bench = pieces_of(bench_params());
    for id in ["accel", "bussola"] {
        assert_eq!(piece(&sim, id).status, PieceStatus::Done, "{id}");
        assert_eq!(piece(&bench, id).status, PieceStatus::Todo, "{id}");
    }
    assert_eq!(
        piece(&sim, "accel").detail,
        "Offset presenti su entrambi gli accelerometri"
    );
    for (a, b) in sim.iter().zip(&bench) {
        if a.id != "accel" && a.id != "bussola" {
            assert_eq!((&a.status, &a.detail), (&b.status, &b.detail), "{}", a.id);
        }
    }
}

/// I pezzi 8 e 9 sui parametri del banco: hanno il loro giudizio, non un
/// rimando a un pezzo ancora da scrivere.
#[test]
fn bench_state_pieces() {
    let bench: HashMap<String, f32> = bench_params().into_iter().collect();
    let r = evaluate(
        &Profile::embedded(),
        &bench,
        &PilotFacts::default(),
        EscRegisterFact::Latest(None),
    );
    let initial = piece(&r, "iniziali");
    assert_eq!(initial.number, 8);
    assert_eq!(initial.status, PieceStatus::Partial);
    assert!(
        initial.detail.contains("(calcolo "),
        "dice quali valori differiscono dal calcolo: {}",
        initial.detail
    );
    assert!(
        initial.detail.ends_with(gc_core::checks::AUTOTUNE_NOTE),
        "{}",
        initial.detail
    );
    let notch = piece(&r, "notch");
    assert_eq!(notch.number, 9);
    assert_eq!(notch.status, PieceStatus::AfterFlight);
    assert_eq!(
        notch.detail,
        "Si imposta dopo il primo volo, con i dati di vibrazione"
    );
    // Nessun pezzo rimanda a un pezzo o a una pagina che arriva dopo.
    for p in &r {
        assert!(!p.detail.contains("arriva"), "{}: {}", p.id, p.detail);
    }
}

/// Il notch acceso con tutti i difetti del giudizio: il dettaglio dice quali, per
/// intero. La Panoramica ne fotografa il caso (`piece_cases`).
#[test]
fn notch_detail_lists_every_fault() {
    let mut params: HashMap<String, f32> = bench_params().into_iter().collect();
    for (name, v) in [
        ("INS_HNTCH_ENABLE", 1.0),
        ("INS_HNTCH_MODE", 0.0),
        ("INS_HNTCH_FREQ", 80.0),
        ("INS_HNTCH_BW", 40.0),
        ("INS_HNTCH_REF", 0.0),
        ("INS_HNTCH_OPTS", 0.0),
    ] {
        params.insert(name.into(), v);
    }
    let r = evaluate(
        &Profile::embedded(),
        &params,
        &PilotFacts::default(),
        EscRegisterFact::Latest(None),
    );
    assert_eq!(
        piece(&r, "notch").detail,
        "INS_HNTCH_MODE 0 (consigliato 1, legato al gas); INS_HNTCH_REF 0: il notch non segue il gas; solo sull'IMU primaria"
    );
}

/// Il notch acceso su una scheda a cui mancano i suoi parametri: il dettaglio
/// dice che mancano.
#[test]
fn notch_detail_says_when_its_parameters_are_missing() {
    let mut params: HashMap<String, f32> = bench_params().into_iter().collect();
    params.insert("INS_HNTCH_ENABLE".into(), 1.0);
    let r = evaluate(
        &Profile::embedded(),
        &params,
        &PilotFacts::default(),
        EscRegisterFact::Latest(None),
    );
    assert!(
        piece(&r, "notch")
            .detail
            .starts_with("Notch acceso, ma mancano "),
        "{}",
        piece(&r, "notch").detail
    );
}

#[test]
fn other_rules() {
    let p = Profile::embedded();
    let mut params = baseline();
    params.insert("INS_ACCOFFS_X".into(), 0.1);
    let r = evaluate(
        &p,
        &params,
        &PilotFacts::default(),
        EscRegisterFact::Latest(None),
    );
    assert_eq!(piece(&r, "accel").status, PieceStatus::Partial);
    params.insert("INS_ACC2OFFS_Y".into(), -0.2);
    params.insert("COMPASS_OFS_Z".into(), 5.0);
    let r = evaluate(
        &p,
        &params,
        &PilotFacts::default(),
        EscRegisterFact::Latest(None),
    );
    assert_eq!(piece(&r, "accel").status, PieceStatus::Done);
    assert_eq!(piece(&r, "bussola").status, PieceStatus::Done);
    // Il notch ha il suo giudizio (prove `notch_*`): spento è da fare dopo il volo.
    assert_eq!(piece(&r, "notch").status, PieceStatus::AfterFlight);
}

/// La baseline del 18/11 con sopra tutti i consigliati del pezzo `joypad`.
fn joypad_proposals_applied(p: &Profile) -> HashMap<String, f32> {
    let mut params = baseline();
    let spec = p.pieces.iter().find(|s| s.id == "joypad").unwrap();
    for name in &spec.params {
        params.insert(name.clone(), p.recommended_for(name).unwrap().value);
    }
    params
}

/// Il dettaglio del pezzo con i consigliati «da verificare» del profilo uguali ai
/// valori della scheda.
const UNVERIFIED: &str =
    "MAV_GCS_SYSID_HI, RC_PROTOCOLS uguali al consigliato, ancora da verificare al banco";

/// Il profilo incorporato senza la scritta «da verificare» nelle fonti: come se ogni
/// consigliato fosse verificato.
fn verified_profile() -> Profile {
    let mut p = Profile::embedded();
    for rec in &mut p.recommended {
        rec.source = rec.source.replace(" · da verificare", "");
        rec.verify = false;
    }
    p
}

/// `verified_profile` con `verify` acceso sui consigliati `names`.
fn profile_to_verify(names: &[&str]) -> Profile {
    let mut p = verified_profile();
    for rec in &mut p.recommended {
        if names.contains(&rec.param.as_str()) {
            rec.verify = true;
        }
    }
    p
}

/// La baseline del 18/11 con sopra i consigliati del pezzo `id`.
fn piece_proposals_applied(p: &Profile, id: &str) -> HashMap<String, f32> {
    let mut params = baseline();
    let spec = p.pieces.iter().find(|s| s.id == id).unwrap();
    for name in &spec.params {
        params.insert(name.clone(), p.recommended_for(name).unwrap().value);
    }
    params
}

/// Ogni pezzo confrontato con il consigliato: con i valori uguali è «Fatto»; con un
/// consigliato ancora da verificare (`verify`) è «Parziale», con la stessa frase.
#[test]
fn a_value_still_to_verify_keeps_every_compared_piece_partial() {
    use PieceStatus::*;
    for (id, name) in [
        ("telaio", "AHRS_ORIENTATION"),
        ("batteria", "BATT_ARM_VOLT"),
        ("failsafe", "FS_EKF_ACTION"),
    ] {
        let verified = verified_profile();
        let params = piece_proposals_applied(&verified, id);
        let r = evaluate(
            &verified,
            &params,
            &all_good(),
            EscRegisterFact::Latest(None),
        );
        assert_eq!(
            (piece(&r, id).status, piece(&r, id).detail.as_str()),
            (Done, "Tutti i parametri uguali ai consigliati"),
            "{id}"
        );
        let flagged = profile_to_verify(&[name]);
        let r = evaluate(
            &flagged,
            &params,
            &all_good(),
            EscRegisterFact::Latest(None),
        );
        assert_eq!(
            (piece(&r, id).status, piece(&r, id).detail.clone()),
            (
                Partial,
                format!("{name} uguale al consigliato, ancora da verificare al banco")
            ),
            "{id}"
        );
    }
    // Il telaio è tutto o niente: con una differenza vera resta da fare, e il
    // dettaglio dice anche il valore da verificare.
    let flagged = profile_to_verify(&["FRAME_CLASS"]);
    let mut params = piece_proposals_applied(&flagged, "telaio");
    params.insert("AHRS_ORIENTATION".into(), 0.0);
    let r = evaluate(
        &flagged,
        &params,
        &all_good(),
        EscRegisterFact::Latest(None),
    );
    assert_eq!(
        (
            piece(&r, "telaio").status,
            piece(&r, "telaio").detail.as_str()
        ),
        (
            Todo,
            "AHRS_ORIENTATION 0 (consigliato 4); FRAME_CLASS uguale al consigliato, ancora \
             da verificare al banco"
        )
    );
    // Il joypad: un parametro fuori dal cancello.
    let flagged = profile_to_verify(&["PILOT_SPD_UP"]);
    let params = joypad_proposals_applied(&flagged);
    let r = evaluate(
        &flagged,
        &params,
        &all_good(),
        EscRegisterFact::Latest(None),
    );
    assert_eq!(
        (
            piece(&r, "joypad").status,
            piece(&r, "joypad").detail.as_str()
        ),
        (
            Partial,
            "PILOT_SPD_UP uguale al consigliato, ancora da verificare al banco"
        )
    );
}

/// I parametri del pezzo che il cancello non legge: si confrontano con il consigliato.
const OUTSIDE_THE_GATE: [&str; 6] = [
    "MAV_GCS_SYSID_HI",
    "RC_PROTOCOLS",
    "PILOT_SPD_UP",
    "PILOT_SPD_DN",
    "LOIT_SPEED_MS",
    "PILOT_TKO_ALT_M",
];

/// Prova al banco superata ed eco verificata.
fn all_good() -> PilotFacts {
    PilotFacts {
        bench_passed: Some(true),
        echo: EchoVerdict::Ok,
    }
}

/// Un `ParamLookup` che segna i nomi chiesti.
struct Asked<'a> {
    inner: &'a HashMap<String, f32>,
    names: RefCell<BTreeSet<String>>,
}

impl ParamLookup for Asked<'_> {
    fn value(&self, name: &str) -> Option<f32> {
        self.names.borrow_mut().insert(name.to_string());
        self.inner.value(name)
    }

    fn kind(&self, name: &str) -> Option<MavParamType> {
        self.names.borrow_mut().insert(name.to_string());
        self.inner.kind(name)
    }

    fn all_read(&self) -> bool {
        self.inner.all_read()
    }

    fn doubt(&self, name: &str) -> Option<Doubt> {
        self.names.borrow_mut().insert(name.to_string());
        self.inner.doubt(name)
    }
}

/// I nomi che il cancello legge.
fn gate_names(values: &HashMap<String, f32>) -> BTreeSet<String> {
    let asked = Asked {
        inner: values,
        names: RefCell::new(BTreeSet::new()),
    };
    gate(&asked);
    asked.names.into_inner()
}

/// L'insieme dei nomi che il cancello legge è fissato qui: se il cancello comincia
/// a leggere un nome in un altro modo il test lo dice, e il pezzo non resta
/// indietro in silenzio.
#[test]
fn the_gate_reads_exactly_these_names() {
    let mut wanted: Vec<String> = [
        "FS_THR_ENABLE",
        "FS_GCS_ENABLE",
        "FS_OPTIONS",
        "FS_GCS_TIMEOUT",
        "RC_FS_TIMEOUT",
        "RC_OVERRIDE_TIME",
        "RC_OPTIONS",
        "FLTMODE_CH",
        "MAV_GCS_SYSID",
        "PILOT_THR_BHV",
        "RCMAP_ROLL",
        "RCMAP_PITCH",
        "RCMAP_THROTTLE",
        "RCMAP_YAW",
        "THR_DZ",
        "FS_THR_VALUE",
        "ARMING_SKIPCHK",
        "ARMING_RUDDER",
    ]
    .map(String::from)
    .to_vec();
    for ch in 1..=4 {
        for field in ["MIN", "MAX", "TRIM", "DZ", "REVERSED"] {
            wanted.push(format!("RC{ch}_{field}"));
        }
    }
    wanted.extend((1..=16).map(|n| format!("RC{n}_OPTION")));
    let wanted: BTreeSet<String> = wanted.into_iter().collect();
    let p = Profile::embedded();
    assert_eq!(gate_names(&baseline()), wanted);
    assert_eq!(gate_names(&joypad_proposals_applied(&p)), wanted);
    // I nomi del pezzo fuori dal cancello sono proprio i sei confrontati con il
    // consigliato.
    let spec = p.pieces.iter().find(|s| s.id == "joypad").unwrap();
    let outside: Vec<&str> = spec
        .params
        .iter()
        .map(String::as_str)
        .filter(|n| !wanted.contains(*n))
        .collect();
    assert_eq!(outside, OUTSIDE_THE_GATE);
}

/// Ogni nome che il cancello legge, non letto o in dubbio, toglie il verdetto:
/// mai «Fatto».
#[test]
fn every_gate_name_unread_or_in_doubt_gives_no_verdict() {
    let p = Profile::embedded();
    let full = joypad_proposals_applied(&p);
    for name in gate_names(&full) {
        let mut values = full.clone();
        values.remove(&name);
        let unread = Lookup {
            values,
            all_read: false,
            doubts: Vec::new(),
        };
        let r = evaluate(&p, &unread, &all_good(), EscRegisterFact::Latest(None));
        let j = piece(&r, "joypad");
        assert_eq!(
            (j.status, j.detail.as_str()),
            (
                PieceStatus::Unknown,
                format!("Non letto dalla scheda: {name}").as_str()
            )
        );
        // `Lookup` vuole un `&'static str` per il nome in dubbio.
        let leaked: &'static str = Box::leak(name.clone().into_boxed_str());
        let writing = Lookup {
            values: full.clone(),
            all_read: true,
            doubts: vec![(leaked, Doubt::Writing)],
        };
        let r = evaluate(&p, &writing, &all_good(), EscRegisterFact::Latest(None));
        let j = piece(&r, "joypad");
        assert_eq!(j.status, PieceStatus::InDoubt, "{name}: {}", j.detail);
    }
}

/// I sei parametri che il cancello non legge: diversi, non letti, in dubbio o
/// assenti, il pezzo non è mai «Fatto»; tutti uguali, sì.
#[test]
fn joypad_compares_the_names_outside_the_gate_with_the_recommended() {
    use PieceStatus::*;
    let p = verified_profile();
    let full = joypad_proposals_applied(&p);
    let judged = |values: HashMap<String, f32>,
                  all_read: bool,
                  doubts: Vec<(&'static str, Doubt)>,
                  pilot: &PilotFacts| {
        let lookup = Lookup {
            values,
            all_read,
            doubts,
        };
        let r = evaluate(&p, &lookup, pilot, EscRegisterFact::Latest(None));
        let j = piece(&r, "joypad").clone();
        (j.status, j.detail)
    };
    assert_eq!(judged(full.clone(), true, Vec::new(), &all_good()).0, Done);
    for name in OUTSIDE_THE_GATE {
        let rec = p.recommended_for(name).unwrap().value;
        let mut wrong = full.clone();
        wrong.insert(name.to_string(), rec + 1.0);
        let (status, detail) = judged(wrong, true, Vec::new(), &all_good());
        assert_eq!(status, Partial, "{name}");
        assert!(
            detail.starts_with(&format!("Da completare: {name} ")),
            "{detail}"
        );
        assert!(detail.contains("(consigliato "), "{detail}");
        let mut gone = full.clone();
        gone.remove(name);
        assert_eq!(
            judged(gone.clone(), false, Vec::new(), &all_good()),
            (Unknown, format!("Non letto dalla scheda: {name}"))
        );
        let doubts = vec![(name, Doubt::Uncertain)];
        assert_eq!(
            judged(full.clone(), true, doubts, &all_good()).0,
            InDoubt,
            "{name}"
        );
        // Assente su questo firmware: una differenza, mai «non letto».
        let (status, detail) = judged(gone, true, Vec::new(), &all_good());
        assert_eq!(status, Partial, "{name}");
        assert!(
            detail.starts_with(&format!("Da completare: {name} assente sulla scheda")),
            "{detail}"
        );
        assert!(!detail.contains("non letto"), "{detail}");
    }
    // Con la prova al banco ancora da fare il dettaglio dice anche quella.
    let mut wrong = full.clone();
    wrong.insert("RC_PROTOCOLS".into(), 1.0);
    let pilot = PilotFacts {
        bench_passed: Some(false),
        echo: EchoVerdict::Ok,
    };
    assert_eq!(
        judged(wrong, true, Vec::new(), &pilot),
        (
            Partial,
            "Da completare: RC_PROTOCOLS 1 (consigliato 0); Prova al banco consigliata, non \
             fatta con questo joypad"
                .to_string()
        )
    );
}

/// MAV_GCS_SYSID_HI e RC_PROTOCOLS il cancello non li legge, e il profilo dice che il
/// loro consigliato è «da verificare»: uguali a quello non sono verificati, e il pezzo
/// non è «Fatto».
#[test]
fn a_recommended_value_still_to_verify_keeps_the_piece_partial() {
    use PieceStatus::*;
    // I due di oggi, scritti qui: il test resta vero quando la verifica li toglie dal
    // profilo (task 27).
    let p = profile_to_verify(&["MAV_GCS_SYSID_HI", "RC_PROTOCOLS"]);
    let params = joypad_proposals_applied(&p);
    let judged = |pilot: &PilotFacts| {
        let r = evaluate(&p, &params, pilot, EscRegisterFact::Latest(None));
        let j = piece(&r, "joypad");
        (j.status, j.detail.clone())
    };
    assert_eq!(judged(&all_good()), (Partial, UNVERIFIED.to_string()));
    let pilot = PilotFacts {
        bench_passed: Some(false),
        echo: EchoVerdict::Ok,
    };
    assert_eq!(
        judged(&pilot),
        (
            Partial,
            format!("{UNVERIFIED}; Prova al banco consigliata, non fatta con questo joypad")
        )
    );
    // Con una differenza vera, prima la differenza.
    let mut wrong = params.clone();
    wrong.insert("PILOT_SPD_UP".into(), 2.5);
    let r = evaluate(&p, &wrong, &all_good(), EscRegisterFact::Latest(None));
    assert_eq!(
        piece(&r, "joypad").detail,
        format!("Da completare: PILOT_SPD_UP 2,5 (consigliato 1,5); {UNVERIFIED}")
    );
}

/// Il testo del cancello per un parametro senza valore è vero nei tre casi e non ne
/// dice uno solo; il pezzo, che guarda i tre stati prima, dice quello preciso.
#[test]
fn the_gate_text_is_neutral_and_the_piece_is_precise() {
    let p = Profile::embedded();
    let mut values = joypad_proposals_applied(&p);
    values.remove("ARMING_RUDDER");
    let item = gate(&values)
        .into_iter()
        .find(|i| i.id == "ARMING_RUDDER")
        .unwrap();
    assert_eq!(
        item.text(),
        "ARMING_RUDDER: parametro senza valore (non letto, in dubbio o assente sulla \
         scheda), non verificato"
    );
    // Assente su questo firmware: «assente», mai «non letto».
    let absent = Lookup {
        values: values.clone(),
        all_read: true,
        doubts: Vec::new(),
    };
    let r = evaluate(&p, &absent, &all_good(), EscRegisterFact::Latest(None));
    let detail = &piece(&r, "joypad").detail;
    assert_eq!(
        detail,
        "Da sistemare: ARMING_RUDDER: parametro assente sulla scheda, non verificato"
    );
    assert!(!detail.contains("non letto"), "{detail}");
    // Non letto: «non letto», mai «assente».
    let unread = Lookup {
        values,
        all_read: false,
        doubts: Vec::new(),
    };
    let r = evaluate(&p, &unread, &all_good(), EscRegisterFact::Latest(None));
    let detail = &piece(&r, "joypad").detail;
    assert_eq!(detail, "Non letto dalla scheda: ARMING_RUDDER");
    assert!(!detail.contains("assente"), "{detail}");
    // Più nomi senza valore in una voce: «assenti».
    let mut values = joypad_proposals_applied(&p);
    values.remove("RCMAP_ROLL");
    values.remove("RCMAP_YAW");
    let absent = Lookup {
        values,
        all_read: true,
        doubts: Vec::new(),
    };
    let r = evaluate(&p, &absent, &all_good(), EscRegisterFact::Latest(None));
    let detail = &piece(&r, "joypad").detail;
    assert!(detail.contains("assent"), "{detail}");
    assert!(!detail.contains("non lett"), "{detail}");
    assert!(!detail.contains("in dubbio"), "{detail}");
}

#[test]
fn joypad_rules() {
    use PieceStatus::*;
    let p = verified_profile();
    let params = joypad_proposals_applied(&p);
    // I consigliati del pezzo bastano al cancello: ogni sua voce è Ok.
    let wrong: Vec<String> = gate(&params)
        .iter()
        .filter(|i| !i.ok)
        .map(|i| i.text())
        .collect();
    assert!(wrong.is_empty(), "{wrong:?}");
    let judged = |bench_passed: Option<bool>, echo: EchoVerdict| {
        let pilot = PilotFacts { bench_passed, echo };
        let r = evaluate(&p, &params, &pilot, EscRegisterFact::Latest(None));
        let j = piece(&r, "joypad");
        (j.status, j.detail.clone())
    };
    assert_eq!(
        judged(Some(true), EchoVerdict::Ok),
        (
            Done,
            "Parametri giusti e prova al banco superata; eco verificato".to_string()
        )
    );
    // Un'eco che non si può confrontare non smentisce l'uscita (decisione 21).
    assert_eq!(
        judged(
            Some(true),
            EchoVerdict::Unknown("RC_CHANNELS non recente".into())
        ),
        (
            Done,
            "Parametri giusti e prova al banco superata".to_string()
        )
    );
    let mismatch = EchoVerdict::Mismatch {
        channel: 3,
        expected: 1500,
        got: 1510,
    };
    assert_eq!(
        judged(Some(true), mismatch.clone()),
        (
            Partial,
            "Eco di RC_CHANNELS diverso dall'uscita: canale 3 atteso 1500 µs, letto 1510 µs"
                .to_string()
        )
    );
    assert_eq!(
        judged(Some(false), EchoVerdict::Ok),
        (
            Partial,
            "Prova al banco consigliata, non fatta con questo joypad".to_string()
        )
    );
    assert_eq!(
        judged(None, EchoVerdict::Ok),
        (
            Partial,
            "Nessun joypad scelto: la prova al banco si fa con il joypad".to_string()
        )
    );
    // Con una voce del cancello non Ok i fatti del pilota non contano: da sistemare,
    // con il testo della voce.
    let mut wrong = params.clone();
    wrong.insert("ARMING_RUDDER".into(), 1.0);
    let pilot = PilotFacts {
        bench_passed: Some(true),
        echo: EchoVerdict::Ok,
    };
    let r = evaluate(&p, &wrong, &pilot, EscRegisterFact::Latest(None));
    let j = piece(&r, "joypad");
    let item = gate(&wrong)
        .into_iter()
        .find(|i| i.id == "ARMING_RUDDER")
        .unwrap();
    assert_eq!(j.status, Todo);
    assert_eq!(j.detail, format!("Da sistemare: {}", item.text()));
    // Due voci: separate da «; », nell'ordine del cancello.
    wrong.insert("FS_GCS_ENABLE".into(), 0.0);
    let r = evaluate(&p, &wrong, &pilot, EscRegisterFact::Latest(None));
    assert_eq!(
        piece(&r, "joypad").detail,
        format!(
            "Da sistemare: FS_GCS_ENABLE 0 (serve 1, RTL); {}",
            item.text()
        )
    );
}

/// I tre stati di un parametro senza valore valgono anche per il pezzo del joypad:
/// i nomi sono quelli che il cancello legge.
#[test]
fn joypad_without_a_value_is_unread_in_doubt_or_judged() {
    use PieceStatus::*;
    let p = Profile::embedded();
    let pilot = PilotFacts {
        bench_passed: Some(true),
        echo: EchoVerdict::Ok,
    };
    let judged = |all_read: bool, missing: &[&str], doubts: Vec<(&'static str, Doubt)>| {
        let mut values = joypad_proposals_applied(&p);
        for name in missing {
            assert!(values.remove(*name).is_some(), "{name}");
        }
        let lookup = Lookup {
            values,
            all_read,
            doubts,
        };
        let r = evaluate(&p, &lookup, &pilot, EscRegisterFact::Latest(None));
        let j = piece(&r, "joypad").clone();
        (j.status, j.detail, j.reread)
    };
    // Un nome che solo il cancello legge (RC9_OPTION) e uno del profilo.
    assert_eq!(
        judged(false, &["RC9_OPTION"], Vec::new()),
        (
            Unknown,
            "Non letto dalla scheda: RC9_OPTION".to_string(),
            true
        )
    );
    assert_eq!(
        judged(true, &[], vec![("FS_THR_VALUE", Doubt::Writing)]),
        (
            InDoubt,
            "Scrittura in corso: FS_THR_VALUE (aspetta la risposta della scheda)".to_string(),
            false
        )
    );
    assert_eq!(
        judged(true, &[], vec![("RC_OPTIONS", Doubt::Uncertain)]),
        (
            InDoubt,
            "Valore incerto sulla scheda: RC_OPTIONS (rileggi i parametri)".to_string(),
            true
        )
    );
    // Scaricamento completo: assente su questo firmware, e il cancello non passa.
    let (status, detail, reread) = judged(true, &["ARMING_RUDDER"], Vec::new());
    assert_eq!(status, Todo);
    assert!(!reread);
    assert_eq!(
        detail,
        "Da sistemare: ARMING_RUDDER: parametro assente sulla scheda, non verificato"
    );
    assert!(!detail.contains("non letto"), "{detail}");
}

#[test]
fn joypad_piece_lists_the_proposals() {
    let p = Profile::embedded();
    let spec = p.pieces.iter().find(|s| s.id == "joypad").unwrap();
    assert_eq!(spec.number, 4);
    assert_eq!(spec.title, "Joypad e modi di volo");
    assert_eq!(spec.short, "Joypad e modi");
    // «Joypad e modi» non sta nella barra in alto a 1000 px.
    assert_eq!(spec.bar_title(), "Joypad");
    assert_eq!(spec.plan_ref, "9.3");
    let mut wanted: Vec<String> = [
        "MAV_GCS_SYSID",
        "MAV_GCS_SYSID_HI",
        "RC_OVERRIDE_TIME",
        "RC_FS_TIMEOUT",
        "RC_OPTIONS",
        "RC_PROTOCOLS",
        "FLTMODE_CH",
    ]
    .map(String::from)
    .to_vec();
    for field in ["MIN", "MAX", "TRIM", "REVERSED", "OPTION"] {
        wanted.extend((1..=4).map(|ch| format!("RC{ch}_{field}")));
    }
    wanted.extend(
        [
            "RCMAP_ROLL",
            "RCMAP_PITCH",
            "RCMAP_THROTTLE",
            "RCMAP_YAW",
            "ARMING_SKIPCHK",
            "ARMING_RUDDER",
            "FS_THR_VALUE",
            "FS_GCS_ENABLE",
            "FS_GCS_TIMEOUT",
            "FS_OPTIONS",
            "PILOT_THR_BHV",
            "THR_DZ",
            "PILOT_SPD_UP",
            "PILOT_SPD_DN",
            "LOIT_SPEED_MS",
            "PILOT_TKO_ALT_M",
        ]
        .map(String::from),
    );
    assert_eq!(spec.params, wanted);
    for name in &spec.params {
        let rec = p.recommended_for(name);
        assert!(rec.is_some(), "{name} senza consigliato");
        let rec = rec.unwrap();
        assert!(!rec.why.is_empty(), "{name}");
        assert!(rec.source.starts_with("Joypad_Sicurezza.md"), "{name}");
    }
    // MAV_OPTIONS non si propone (decisione 6).
    assert!(p.recommended_for("MAV_OPTIONS").is_none());
    // Il gruppo dei Parametri ha gli stessi nomi, dopo «Batteria».
    let names: Vec<&str> = p.groups.iter().map(|g| g.name.as_str()).collect();
    let at = names
        .iter()
        .position(|n| *n == "Joypad e modi di volo")
        .unwrap();
    assert_eq!(names[at - 1], "Batteria");
    assert_eq!(p.groups[at].params, spec.params);
    // Il failsafe riceve i quattro del failsafe del collegamento e della radio.
    let failsafe = p.pieces.iter().find(|s| s.id == "failsafe").unwrap();
    for name in [
        "FS_GCS_ENABLE",
        "FS_GCS_TIMEOUT",
        "FS_OPTIONS",
        "RC_FS_TIMEOUT",
    ] {
        assert!(failsafe.params.iter().any(|n| n == name), "{name}");
    }
}

#[test]
fn recommended_values_match_the_spec() {
    let p = Profile::embedded();
    let value = |name: &str| p.recommended_for(name).map(|r| r.value);
    for (name, wanted) in [
        ("FS_OPTIONS", 8.0),
        ("RC_OPTIONS", 33.0),
        ("FS_GCS_ENABLE", 1.0),
        ("PILOT_THR_BHV", 1.0),
        ("FLTMODE_CH", 0.0),
        ("RC_PROTOCOLS", 0.0),
        ("ARMING_RUDDER", 0.0),
        ("LOIT_SPEED_MS", 5.0),
        ("PILOT_SPD_UP", 1.5),
        ("PILOT_SPD_DN", 1.0),
        ("PILOT_TKO_ALT_M", 1.5),
        ("MAV_GCS_SYSID", 255.0),
        ("MAV_GCS_SYSID_HI", 0.0),
        ("RC_OVERRIDE_TIME", 3.0),
        ("RC_FS_TIMEOUT", 1.0),
        ("ARMING_SKIPCHK", 0.0),
        ("FS_THR_VALUE", 975.0),
        ("FS_GCS_TIMEOUT", 5.0),
        ("THR_DZ", 100.0),
        ("RCMAP_ROLL", 1.0),
        ("RCMAP_PITCH", 2.0),
        ("RCMAP_THROTTLE", 3.0),
        ("RCMAP_YAW", 4.0),
    ] {
        assert_eq!(value(name), Some(wanted), "{name}");
    }
    for ch in 1..=4 {
        for (field, wanted) in [
            ("MIN", 1100.0),
            ("MAX", 1900.0),
            ("TRIM", 1500.0),
            ("REVERSED", 0.0),
            ("OPTION", 0.0),
        ] {
            let name = format!("RC{ch}_{field}");
            assert_eq!(value(&name), Some(wanted), "{name}");
        }
    }
    // Le scelte della procedura e i valori da verificare lo dicono nella fonte.
    for name in [
        "PILOT_SPD_UP",
        "PILOT_SPD_DN",
        "LOIT_SPEED_MS",
        "PILOT_TKO_ALT_M",
    ] {
        let source = &p.recommended_for(name).unwrap().source;
        assert_eq!(
            source, "Joypad_Sicurezza.md · scelta della procedura",
            "{name}"
        );
    }
    let rec = p.recommended_for("FS_THR_VALUE").unwrap();
    assert_eq!(rec.source, "Joypad_Sicurezza.md · da verificare");
    assert!(rec.verify);
    // Nessun altro consigliato è da verificare, salvo il recinto.
    let flagged: Vec<&str> = p
        .recommended
        .iter()
        .filter(|r| r.verify)
        .map(|r| r.param.as_str())
        .collect();
    assert_eq!(
        flagged,
        [
            "FS_THR_VALUE",
            // Il recinto: le «impostazioni suggerite» di Mission Planner.
            "FENCE_ENABLE",
            "FENCE_TYPE",
            "FENCE_ACTION",
            "FENCE_ALT_MAX",
            "FENCE_RADIUS"
        ]
    );
}

#[test]
fn pilot_aux_is_empty_for_this_board() {
    // Nessuna fotocamera, pinza né relè (decisione 16).
    assert!(Profile::embedded().aux.is_empty());
    // Il formato di una voce, quello del commento nel profilo.
    let text = format!(
        "{PROFILE_TOML}\n[[pilot_aux]]\nfunction = 9\nlabel = \"Fotocamera\"\nposition = \"High\"\n"
    );
    let p = Profile::from_toml(&text).unwrap();
    assert_eq!(p.aux.len(), 1);
    assert_eq!(p.aux[0].function, 9);
    assert_eq!(p.aux[0].label, "Fotocamera");
    assert_eq!(p.aux[0].position, AuxPosition::High);
}

#[test]
fn lookup_on_hashmap() {
    let mut m = HashMap::new();
    m.insert("A".to_string(), 1.0f32);
    assert_eq!(m.value("A"), Some(1.0));
    assert_eq!(m.value("B"), None);
    // Un elenco intero di valori: chi manca è assente, non "non letto".
    assert!(m.all_read());
}

const PROFILE_TOML: &str = include_str!("../../../profile/seacontroller.toml");

/// Il profilo incorporato con `from` sostituito da `to`.
fn changed_profile(from: &str, to: &str) -> String {
    assert!(PROFILE_TOML.contains(from), "{from} non è nel profilo");
    PROFILE_TOML.replace(from, to)
}

#[test]
fn piece_param_without_recommended_is_refused() {
    let text = changed_profile(
        r#"params = ["FRAME_CLASS", "FRAME_TYPE", "AHRS_ORIENTATION"]"#,
        r#"params = ["FRAME_CLASS", "FRAME_TYPE", "AHRS_ORIENTATION", "MOT_SPIN_ARM"]"#,
    );
    let err = Profile::from_toml(&text).expect_err("profilo accettato");
    assert_eq!(
        err.to_string(),
        "Profilo non valido: il pezzo telaio controlla MOT_SPIN_ARM, che non ha un valore consigliato"
    );
}

#[test]
fn unknown_piece_is_refused() {
    let text = changed_profile(r#"id = "notch""#, r#"id = "volo""#);
    let err = Profile::from_toml(&text).expect_err("profilo accettato");
    assert_eq!(
        err.to_string(),
        "Profilo non valido: il pezzo volo non ha un controllo"
    );
}

#[test]
fn embedded_profile_is_consistent() {
    // Che ogni parametro di un pezzo abbia il suo consigliato e che ogni pezzo
    // abbia un controllo lo verifica `from_toml`: `embedded` andrebbe in
    // panico prima. Qui il resto.
    let p = Profile::embedded();
    let group = p.groups.iter().find(|g| g.name == "Batteria").unwrap();
    let battery = p.pieces.iter().find(|s| s.id == "batteria").unwrap();
    assert_eq!(group.params, battery.params);
    // Ci sono tutti i pezzi che `checks` sa controllare: i test sul profilo
    // incorporato passano da ogni controllo.
    let ids: Vec<&str> = p.pieces.iter().map(|s| s.id.as_str()).collect();
    let known: Vec<&str> = PieceKind::ALL.iter().map(|k| k.id()).collect();
    assert_eq!(ids, known);
}

#[test]
fn piece_ids_are_unique() {
    for kind in PieceKind::ALL {
        assert_eq!(PieceKind::from_id(kind.id()), Some(*kind), "{}", kind.id());
    }
    assert_eq!(PieceKind::from_id("volo"), None);
}

#[test]
fn lookup_kinds() {
    let mut m = HashMap::new();
    m.insert("A".to_string(), 1.0f32);
    assert_eq!(m.kind("A"), Some(MavParamType::MAV_PARAM_TYPE_REAL32));
    assert_eq!(m.kind("B"), None);
    // Da ParamStore il tipo è quello della scheda: il telaio si confronta da
    // intero.
    let mut store = ParamStore::new();
    let int8 = MavParamType::MAV_PARAM_TYPE_INT8;
    for (index, (name, value)) in [
        ("FRAME_CLASS", 1.0),
        ("FRAME_TYPE", 1.0),
        ("AHRS_ORIENTATION", 4.0),
    ]
    .into_iter()
    .enumerate()
    {
        store.on_param_value(
            &PARAM_VALUE_DATA {
                param_value: value,
                param_count: 3,
                param_index: index as u16,
                param_id: CharArray::from(name),
                param_type: int8,
            },
            Instant::now(),
        );
    }
    assert_eq!(store.kind("FRAME_CLASS"), Some(int8));
    let r = evaluate(
        &Profile::embedded(),
        &store,
        &PilotFacts::default(),
        EscRegisterFact::Latest(None),
    );
    assert_eq!(piece(&r, "telaio").status, PieceStatus::Done);
}

#[test]
fn a_recommended_param_missing_is_unread_or_absent_by_completeness() {
    let p = Profile::embedded();
    let mut values = baseline();
    values.remove("BATT_CAPACITY");
    // Scaricamento non completo: forse c'è, nessun verdetto.
    let unread = Lookup {
        values: values.clone(),
        all_read: false,
        doubts: Vec::new(),
    };
    let b = piece(
        &evaluate(
            &p,
            &unread,
            &PilotFacts::default(),
            EscRegisterFact::Latest(None),
        ),
        "batteria",
    )
    .clone();
    assert_eq!(b.status, PieceStatus::Unknown);
    assert!(
        b.detail
            .contains("BATT_CAPACITY non letto (consigliato 5000)"),
        "{}",
        b.detail
    );
    // Scaricamento completo: il firmware non lo ha. Si giudica come prima
    // (altri uguali ai consigliati: da completare), e il dettaglio lo dice.
    let absent = Lookup {
        values,
        all_read: true,
        doubts: Vec::new(),
    };
    let b = piece(
        &evaluate(
            &p,
            &absent,
            &PilotFacts::default(),
            EscRegisterFact::Latest(None),
        ),
        "batteria",
    )
    .clone();
    assert_eq!(b.status, PieceStatus::Partial);
    assert!(
        b.detail
            .contains("BATT_CAPACITY assente sulla scheda (consigliato 5000)"),
        "{}",
        b.detail
    );
    assert!(!b.detail.contains("non letto"), "{}", b.detail);
}

/// Valori con la completezza dello scaricamento e i dubbi scelti dal test: un
/// nome in dubbio non ha valore.
struct Lookup {
    values: HashMap<String, f32>,
    all_read: bool,
    doubts: Vec<(&'static str, Doubt)>,
}

impl ParamLookup for Lookup {
    fn value(&self, name: &str) -> Option<f32> {
        self.values
            .value(name)
            .filter(|_| self.doubt(name).is_none())
    }

    fn kind(&self, name: &str) -> Option<MavParamType> {
        self.values
            .kind(name)
            .filter(|_| self.doubt(name).is_none())
    }

    fn all_read(&self) -> bool {
        self.all_read
    }

    fn doubt(&self, name: &str) -> Option<Doubt> {
        self.doubts
            .iter()
            .find(|(n, _)| *n == name)
            .map(|(_, d)| *d)
    }
}

/// Lo stato e il dettaglio del pezzo `id` con la baseline meno `missing`, e
/// `set` scritti sopra; `all_read` dice se lo scaricamento è completo.
fn judged(
    all_read: bool,
    id: &str,
    missing: &[&str],
    set: &[(&str, f32)],
) -> (PieceStatus, String) {
    let mut params = baseline();
    for name in missing {
        assert!(
            params.remove(*name).is_some(),
            "{name} non è nella baseline"
        );
    }
    for (name, value) in set {
        params.insert(name.to_string(), *value);
    }
    let lookup = Lookup {
        values: params,
        all_read,
        doubts: Vec::new(),
    };
    let r = evaluate(
        &Profile::embedded(),
        &lookup,
        &PilotFacts::default(),
        EscRegisterFact::Latest(None),
    );
    let p = piece(&r, id);
    (p.status, p.detail.clone())
}

/// Con lo scaricamento non completo.
fn without(id: &str, missing: &[&str], set: &[(&str, f32)]) -> (PieceStatus, String) {
    judged(false, id, missing, set)
}

/// Con lo scaricamento completo: chi manca è assente sulla scheda.
fn absent(id: &str, missing: &[&str], set: &[(&str, f32)]) -> (PieceStatus, String) {
    judged(true, id, missing, set)
}

#[test]
fn a_piece_with_an_absent_input_is_judged_with_what_the_board_has() {
    use PieceStatus::*;
    // Gli stessi nomi del test "non letto", ma lo scaricamento è completo.
    assert_eq!(absent("accel", &[], &[]).0, Todo);
    // Una scheda senza secondo accelerometro: come prima, "solo sul primo".
    assert_eq!(
        absent(
            "accel",
            &["INS_ACC2OFFS_X", "INS_ACC2OFFS_Y", "INS_ACC2OFFS_Z"],
            &[("INS_ACCOFFS_X", 0.1)]
        ),
        (
            Partial,
            "Offset solo sul primo accelerometro; INS_ACC2OFFS_X, INS_ACC2OFFS_Y, \
             INS_ACC2OFFS_Z assenti sulla scheda"
                .to_string()
        )
    );
    assert_eq!(
        absent("accel", &["INS_ACCOFFS_Y"], &[]),
        (
            Todo,
            "Nessun offset: accelerometri non calibrati; INS_ACCOFFS_Y assente sulla scheda"
                .to_string()
        )
    );
    assert_eq!(
        absent("bussola", &["COMPASS_OFS_Z"], &[("COMPASS_OFS_X", 5.0)]),
        (
            Done,
            "Offset della bussola presenti; COMPASS_OFS_Z assente sulla scheda".to_string()
        )
    );
    assert_eq!(
        absent("notch", &["INS_HNTCH_ENABLE"], &[]),
        (
            AfterFlight,
            "Si imposta dopo il primo volo, con i dati di vibrazione; \
             INS_HNTCH_ENABLE assente sulla scheda"
                .to_string()
        )
    );
    // Un estremo assente: il cancello del joypad non lo verifica, e da sistemare.
    let (status, detail) = absent("joypad", &["RC3_MAX"], &[]);
    assert_eq!(status, Todo);
    assert!(detail.starts_with("Da sistemare: "), "{detail}");
    assert!(detail.contains("RC3_MAX assente sulla scheda"), "{detail}");
    assert!(!detail.contains("non letto"), "{detail}");
    let (status, detail) = absent("telaio", &["FRAME_TYPE"], &[]);
    assert_eq!(status, Todo);
    assert!(
        detail.starts_with("FRAME_TYPE assente sulla scheda"),
        "{detail}"
    );
}

/// Un valore non finito letto dalla scheda non è un valore (`config::known`):
/// nessun pezzo lo confronta, e ognuno lo dice con le parole comuni
/// (`Hold::BoardNotFinite`), in dubbio come un valore incerto: le righe delle
/// pagine e l'intestazione dicono la stessa cosa.
#[test]
fn a_board_value_that_is_not_finite_gives_no_verdict() {
    use gc_core::config::{hold_words, Hold};
    let one = capital(hold_words(Hold::BoardNotFinite, false));
    for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        for (id, name) in [
            ("telaio", "FRAME_TYPE"),
            ("accel", "INS_ACCOFFS_X"),
            ("bussola", "COMPASS_OFS_Z"),
            ("notch", "INS_HNTCH_ENABLE"),
            ("joypad", "RC3_MAX"),
            ("iniziali", "ATC_THR_MIX_MAN"),
        ] {
            let (status, detail) = absent(id, &[], &[(name, bad)]);
            assert_eq!(status, PieceStatus::InDoubt, "{id}: {detail}");
            if id == "telaio" {
                let said = format!("{name} {}", hold_words(Hold::BoardNotFinite, false));
                assert!(detail.starts_with(&said), "{id}: {detail}");
            } else {
                assert!(
                    detail.starts_with(&format!("{one}: {name}")),
                    "{id}: {detail}"
                );
            }
        }
    }
    // Due nomi insieme: il plurale.
    let (status, detail) = absent(
        "bussola",
        &[],
        &[("COMPASS_OFS_X", f32::NAN), ("COMPASS_OFS_Y", f32::NAN)],
    );
    assert_eq!(status, PieceStatus::InDoubt);
    let many = capital(hold_words(Hold::BoardNotFinite, true));
    assert_eq!(detail, format!("{many}: COMPASS_OFS_X, COMPASS_OFS_Y"));
}

/// `words` con la prima lettera maiuscola.
fn capital(words: &str) -> String {
    let mut c = words.chars();
    c.next()
        .map(|f| f.to_uppercase().chain(c).collect())
        .unwrap_or_default()
}

#[test]
fn the_store_is_all_read_only_with_nothing_missing() {
    let mut store = ParamStore::new();
    assert!(!store.all_read());
    store.set_target((1, 1));
    let t0 = Instant::now();
    store.start_download(t0);
    let value = |name: &str, index: u16| PARAM_VALUE_DATA {
        param_value: 0.0,
        param_count: 2,
        param_index: index,
        param_id: CharArray::from(name),
        param_type: MavParamType::MAV_PARAM_TYPE_REAL32,
    };
    store.on_param_value(&value("INS_ACCOFFS_X", 0), t0);
    assert!(!store.all_read());
    let r = evaluate(
        &Profile::embedded(),
        &store,
        &PilotFacts::default(),
        EscRegisterFact::Latest(None),
    );
    assert_eq!(piece(&r, "accel").status, PieceStatus::Unknown);
    store.on_param_value(&value("INS_ACCOFFS_Y", 1), t0);
    assert!(store.all_read());
    // Tutto arrivato: gli offset che la scheda non ha sono assenti.
    let r = evaluate(
        &Profile::embedded(),
        &store,
        &PilotFacts::default(),
        EscRegisterFact::Latest(None),
    );
    let accel = piece(&r, "accel");
    assert_eq!(accel.status, PieceStatus::Todo);
    assert!(
        accel.detail.contains("assenti sulla scheda"),
        "{}",
        accel.detail
    );
}

/// Un valore che lo store tiene in dubbio non è noto per i controlli: né
/// mentre la sua scrittura è aperta, né dopo una copia in ritardo che lo rende
/// incerto, finché uno scaricamento nuovo non lo rilegge. E intanto un nome
/// senza valore è "non letto", non "assente".
#[test]
fn a_value_in_doubt_is_unknown_to_the_checks() {
    let int8 = MavParamType::MAV_PARAM_TYPE_INT8;
    let value = |v: f32, index: u16| PARAM_VALUE_DATA {
        param_value: v,
        param_count: 1,
        param_index: index,
        param_id: CharArray::from("FS_THR_ENABLE"),
        param_type: int8,
    };
    let mut store = ParamStore::new();
    store.set_target((1, 1));
    let t0 = Instant::now();
    store.on_heartbeat(t0, false);
    store.start_download(t0);
    store.on_param_value(&value(1.0, 0), t0);
    assert_eq!(store.value("FS_THR_ENABLE"), Some(1.0));
    assert!(store.all_read());
    assert_eq!(store.doubt("FS_THR_ENABLE"), None);
    // A (0) resta senza risposta: mentre è aperta il valore è in dubbio. Lo
    // scaricamento resta completo: il dubbio dice il perché, non "non letto".
    store.begin_write("FS_THR_ENABLE", 0.0, false, t0).unwrap();
    assert_eq!(store.value("FS_THR_ENABLE"), None);
    assert_eq!(store.kind("FS_THR_ENABLE"), None);
    assert_eq!(store.doubt("FS_THR_ENABLE"), Some(Doubt::Writing));
    assert!(store.all_read());
    let mut t = t0;
    for _ in 0..4 {
        t += Duration::from_millis(1000);
        store.on_heartbeat(t, false);
        store.poll(t);
    }
    assert_eq!(store.pending().count(), 0);
    // B (1) confermata; poi arriva la copia della risposta ad A: incerto.
    store.begin_write("FS_THR_ENABLE", 1.0, false, t).unwrap();
    store.on_param_value(&value(1.0, u16::MAX), t);
    assert_eq!(store.value("FS_THR_ENABLE"), Some(1.0));
    store.on_param_value(&value(0.0, u16::MAX), t);
    assert!(store.unsettled("FS_THR_ENABLE"));
    assert!(store.get("FS_THR_ENABLE").is_some(), "l'elenco ha ancora 1");
    assert_eq!(store.value("FS_THR_ENABLE"), None);
    assert_eq!(store.kind("FS_THR_ENABLE"), None);
    assert_eq!(store.doubt("FS_THR_ENABLE"), Some(Doubt::Uncertain));
    assert!(store.all_read());
    // Uno scaricamento nuovo lo rilegge: di nuovo noto.
    store.start_download(t);
    store.on_param_value(&value(1.0, 0), t);
    assert_eq!(store.value("FS_THR_ENABLE"), Some(1.0));
    assert_eq!(store.doubt("FS_THR_ENABLE"), None);
    assert!(store.all_read());
}

/// Tre stati veri e distinti per un parametro senza valore: non letto, in
/// dubbio (scrittura in corso o valore incerto), assente su questo firmware. Un
/// dubbio su un nome non cambia quello che si dice degli altri.
#[test]
fn a_value_in_doubt_is_neither_unread_nor_absent() {
    use PieceStatus::*;
    let doubted = |all_read: bool, id: &str, missing: &[&str], doubts: &[(&'static str, Doubt)]| {
        let mut values = baseline();
        for name in missing {
            assert!(
                values.remove(*name).is_some(),
                "{name} non è nella baseline"
            );
        }
        let lookup = Lookup {
            values,
            all_read,
            doubts: doubts.to_vec(),
        };
        let r = evaluate(
            &Profile::embedded(),
            &lookup,
            &PilotFacts::default(),
            EscRegisterFact::Latest(None),
        );
        let p = piece(&r, id);
        (p.status, p.detail.clone())
    };
    let writing = [("INS_ACCOFFS_X", Doubt::Writing)];
    assert_eq!(
        doubted(true, "accel", &[], &writing),
        (
            InDoubt,
            "Scrittura in corso: INS_ACCOFFS_X (aspetta la risposta della scheda)".to_string()
        )
    );
    let uncertain = [
        ("COMPASS_OFS_X", Doubt::Uncertain),
        ("COMPASS_OFS_Y", Doubt::Uncertain),
    ];
    assert_eq!(
        doubted(true, "bussola", &[], &uncertain),
        (
            InDoubt,
            "Valori incerti sulla scheda: COMPASS_OFS_X, COMPASS_OFS_Y (rileggi i parametri)"
                .to_string()
        )
    );
    // I pezzi confrontati con il consigliato: il nome in dubbio dice perché.
    let (status, detail) = doubted(
        true,
        "failsafe",
        &[],
        &[("FS_THR_ENABLE", Doubt::Uncertain)],
    );
    assert_eq!(status, InDoubt);
    assert!(
        detail.contains("FS_THR_ENABLE valore incerto, rileggi i parametri"),
        "{detail}"
    );
    let (status, detail) = doubted(true, "failsafe", &[], &[("FS_THR_ENABLE", Doubt::Writing)]);
    assert_eq!(status, InDoubt);
    assert!(
        detail.contains("FS_THR_ENABLE scrittura in corso"),
        "{detail}"
    );
    assert!(!detail.contains("non letto"), "{detail}");
    // Un dubbio su un pezzo non cambia gli altri: un nome assente resta assente.
    let r = {
        let mut values = baseline();
        values.remove("INS_ACC2OFFS_X");
        let lookup = Lookup {
            values,
            all_read: true,
            doubts: writing.to_vec(),
        };
        evaluate(
            &Profile::embedded(),
            &lookup,
            &PilotFacts::default(),
            EscRegisterFact::Latest(None),
        )
    };
    assert_eq!(piece(&r, "bussola").status, absent("bussola", &[], &[]).0);
    let doubted_accel = piece(&r, "accel");
    assert_eq!(doubted_accel.status, InDoubt);
    // Il dubbio non nasconde un'assenza vera nello stesso pezzo.
    assert_eq!(
        doubted_accel.detail,
        "Scrittura in corso: INS_ACCOFFS_X (aspetta la risposta della scheda); INS_ACC2OFFS_X \
         assente sulla scheda"
    );
    // Un nome non letto e uno in dubbio nello stesso pezzo: non letto vince
    // (rileggere serve), e il dettaglio dice tutti e due.
    let (status, detail) = doubted(false, "accel", &["INS_ACC2OFFS_Y"], &writing);
    assert_eq!(status, Unknown);
    assert_eq!(
        detail,
        "Non letto dalla scheda: INS_ACC2OFFS_Y; Scrittura in corso: INS_ACCOFFS_X (aspetta la \
         risposta della scheda)"
    );
}

/// Rileggere serve a un pezzo non letto o con un valore incerto; non a uno
/// che aspetta solo una scrittura aperta, né a uno con un verdetto.
#[test]
fn reread_is_asked_for_unread_and_uncertain_pieces_only() {
    let evaluated = |all_read: bool, missing: &[&str], doubts: Vec<(&'static str, Doubt)>| {
        let mut values = baseline();
        for name in missing {
            values.remove(*name);
        }
        let lookup = Lookup {
            values,
            all_read,
            doubts,
        };
        evaluate(
            &Profile::embedded(),
            &lookup,
            &PilotFacts::default(),
            EscRegisterFact::Latest(None),
        )
    };
    let r = evaluated(true, &[], vec![("COMPASS_OFS_X", Doubt::Uncertain)]);
    assert!(piece(&r, "bussola").reread);
    let r = evaluated(true, &[], vec![("BATT_CAPACITY", Doubt::Uncertain)]);
    assert!(piece(&r, "batteria").reread);
    let r = evaluated(true, &[], vec![("COMPASS_OFS_X", Doubt::Writing)]);
    assert_eq!(piece(&r, "bussola").status, PieceStatus::InDoubt);
    assert!(!piece(&r, "bussola").reread);
    let r = evaluated(false, &["COMPASS_OFS_X"], Vec::new());
    assert!(piece(&r, "bussola").reread);
    let r = evaluated(true, &[], Vec::new());
    assert!(r.iter().all(|p| !p.reread));
}

#[test]
fn a_piece_with_an_unread_input_is_unknown_never_a_verdict() {
    use PieceStatus::Unknown;
    // Tutto letto: la baseline dà i verdetti di sempre.
    assert_eq!(without("accel", &[], &[]).0, PieceStatus::Todo);
    assert_eq!(without("bussola", &[], &[]).0, PieceStatus::Todo);
    assert_eq!(without("notch", &[], &[]).0, PieceStatus::AfterFlight);
    assert_eq!(without("joypad", &[], &[]).0, PieceStatus::Todo);
    // La baseline del 18/11 ha AHRS_ORIENTATION 0 e il profilo consiglia 4.
    assert_eq!(without("telaio", &[], &[]).0, PieceStatus::Todo);
    // Un solo ingresso non letto basta.
    assert_eq!(
        without("accel", &["INS_ACCOFFS_Y"], &[]),
        (Unknown, "Non letto dalla scheda: INS_ACCOFFS_Y".to_string())
    );
    // Anche con il primo accelerometro calibrato: il secondo non si sa.
    assert_eq!(
        without(
            "accel",
            &["INS_ACC2OFFS_X", "INS_ACC2OFFS_Z"],
            &[("INS_ACCOFFS_X", 0.1)]
        ),
        (
            Unknown,
            "Non letti dalla scheda: INS_ACC2OFFS_X, INS_ACC2OFFS_Z".to_string()
        )
    );
    assert_eq!(
        without("bussola", &["COMPASS_OFS_Z"], &[("COMPASS_OFS_X", 5.0)]),
        (Unknown, "Non letto dalla scheda: COMPASS_OFS_Z".to_string())
    );
    assert_eq!(
        without("notch", &["INS_HNTCH_ENABLE"], &[]),
        (
            Unknown,
            "Non letto dalla scheda: INS_HNTCH_ENABLE".to_string()
        )
    );
    assert_eq!(
        without("joypad", &["RC3_MAX"], &[("RC1_MIN", 1000.0)]),
        (Unknown, "Non letto dalla scheda: RC3_MAX".to_string())
    );
    let (status, detail) = without("telaio", &["FRAME_TYPE"], &[]);
    assert_eq!(status, Unknown);
    assert!(detail.starts_with("FRAME_TYPE non letto"), "{detail}");
    // Nessun dettaglio dice un verdetto su quello che non è stato letto.
    for id in ["accel", "bussola"] {
        let (_, detail) = without(id, &["INS_ACCOFFS_X", "COMPASS_OFS_X"], &[]);
        assert!(!detail.contains("calibrat"), "{id}: {detail}");
    }
}

#[test]
fn values_are_compared_exactly_as_f32() {
    let p = Profile::embedded();
    let mut params = baseline();
    // "10.5000001", letto come da un file, in f32 è già 10,5: uguale.
    let from_text: f32 = "10.5000001".parse().unwrap();
    assert_eq!(from_text, 10.5);
    params.insert("BATT_LOW_VOLT".into(), from_text);
    let r = evaluate(
        &p,
        &params,
        &PilotFacts::default(),
        EscRegisterFact::Latest(None),
    );
    assert!(!piece(&r, "batteria").detail.contains("BATT_LOW_VOLT"));
    // Il f32 accanto (un'unità nell'ultima cifra) è un altro valore: la scheda
    // rimanda esatto il f32 che ha, e qui si confronta quello.
    let next = f32::from_bits(10.5f32.to_bits() + 1);
    params.insert("BATT_LOW_VOLT".into(), next);
    let r = evaluate(
        &p,
        &params,
        &PilotFacts::default(),
        EscRegisterFact::Latest(None),
    );
    let b = piece(&r, "batteria");
    assert!(
        b.detail
            .contains("BATT_LOW_VOLT 10,500001 (consigliato 10,5)"),
        "{}",
        b.detail
    );
    // 1 mV su 11,4 V è una differenza vera.
    params.insert("BATT_ARM_VOLT".into(), 11.301);
    let r = evaluate(
        &p,
        &params,
        &PilotFacts::default(),
        EscRegisterFact::Latest(None),
    );
    let b = piece(&r, "batteria");
    assert!(
        b.detail.contains("BATT_ARM_VOLT 11,301 (consigliato 11,3)"),
        "{}",
        b.detail
    );
}

// `Profile` ha i campi pubblici: un profilo può non passare da `from_toml`.
// `evaluate` non va mai in panico, e dice che cosa non va.

fn unknown_piece_detail(r: &[PieceReport]) -> (PieceStatus, &str) {
    let volo = piece(r, "volo");
    (volo.status, volo.detail.as_str())
}

const UNKNOWN_PIECE: (PieceStatus, &str) = (
    PieceStatus::Blocked,
    "Nessun controllo per il pezzo volo: il profilo non è valido",
);

#[test]
fn evaluate_with_an_unknown_piece_read_by_toml_from_str() {
    let text = changed_profile(r#"id = "notch""#, r#"id = "volo""#);
    let p: Profile = toml::from_str(&text).unwrap();
    let r = evaluate(
        &p,
        &baseline(),
        &PilotFacts::default(),
        EscRegisterFact::Latest(None),
    );
    assert_eq!(unknown_piece_detail(&r), UNKNOWN_PIECE);
}

#[test]
fn evaluate_with_an_unknown_piece_edited_in() {
    let mut p = Profile::embedded();
    let notch = p.pieces.iter_mut().find(|s| s.id == "notch").unwrap();
    notch.id = "volo".into();
    let r = evaluate(
        &p,
        &baseline(),
        &PilotFacts::default(),
        EscRegisterFact::Latest(None),
    );
    assert_eq!(unknown_piece_detail(&r), UNKNOWN_PIECE);
}

#[test]
fn evaluate_with_a_profile_built_by_hand() {
    let embedded = Profile::embedded();
    let telaio = embedded.pieces.iter().find(|s| s.id == "telaio").unwrap();
    let mut volo = telaio.clone();
    volo.id = "volo".into();
    let mut telaio = telaio.clone();
    telaio.params.push("MOT_SPIN_ARM".into());
    let p = Profile {
        board: embedded.board.clone(),
        airframe: embedded.airframe.clone(),
        sensors: Vec::new(),
        recommended: embedded.recommended.clone(),
        groups: Vec::new(),
        pieces: vec![telaio, volo],
        group_labels: Vec::new(),
        aux: Vec::new(),
        sensor_offsets: None,
    };
    let r = evaluate(
        &p,
        &baseline(),
        &PilotFacts::default(),
        EscRegisterFact::Latest(None),
    );
    assert_eq!(unknown_piece_detail(&r), UNKNOWN_PIECE);
    let t = piece(&r, "telaio");
    assert_eq!(t.status, PieceStatus::Todo);
    // La baseline del 18/11 ha AHRS_ORIENTATION 0, il profilo consiglia 4.
    assert_eq!(
        t.detail,
        "AHRS_ORIENTATION 0 (consigliato 4); MOT_SPIN_ARM senza consigliato nel profilo"
    );
}

#[test]
fn evaluate_with_the_recommended_values_cleared() {
    let mut p = Profile::embedded();
    p.recommended.clear();
    let r = evaluate(
        &p,
        &baseline(),
        &PilotFacts::default(),
        EscRegisterFact::Latest(None),
    );
    let f = piece(&r, "failsafe");
    assert_eq!(f.status, PieceStatus::Todo);
    assert_eq!(
        f.detail,
        "FS_THR_ENABLE senza consigliato nel profilo; FS_EKF_ACTION senza consigliato nel profilo; \
         BATT_FS_LOW_ACT senza consigliato nel profilo; BATT_FS_CRT_ACT senza consigliato nel profilo; \
         FS_GCS_ENABLE senza consigliato nel profilo; FS_GCS_TIMEOUT senza consigliato nel profilo; \
         FS_OPTIONS senza consigliato nel profilo; RC_FS_TIMEOUT senza consigliato nel profilo"
    );
}

#[test]
fn recommended_values_are_the_f32_of_their_text() {
    // I consigliati si confrontano esatti con il f32 della scheda: il valore del
    // profilo deve essere il f32 del testo scritto nel file, senza un doppio
    // arrotondamento (testo → f64 → f32) che lo sposti.
    let table: toml::Table = toml::from_str(PROFILE_TOML).unwrap();
    let rows = table["recommended"].as_array().unwrap();
    let p = Profile::embedded();
    assert_eq!(rows.len(), p.recommended.len());
    for row in rows {
        let name = row["param"].as_str().unwrap();
        let text = match &row["value"] {
            toml::Value::Integer(i) => i.to_string(),
            toml::Value::Float(f) => f.to_string(),
            other => panic!("{name}: {other:?}"),
        };
        let direct: f32 = text.parse().unwrap();
        let rec = p.recommended_for(name).unwrap();
        assert_eq!(rec.value.to_bits(), direct.to_bits(), "{name} {text}");
    }
}

fn esc_record(params: &HashMap<String, f32>) -> EscRecord {
    let value = |name: &str| params[name];
    EscRecord {
        mot_pwm_type: value("MOT_PWM_TYPE"),
        rc_speed: value("RC_SPEED"),
        mot_pwm_min: value("MOT_PWM_MIN"),
        mot_pwm_max: value("MOT_PWM_MAX"),
        date: "2026-12-02".to_string(),
        board: Some("ab12".to_string()),
    }
}

fn esc_report(params: &HashMap<String, f32>, esc: EscRegisterFact<'_>) -> PieceReport {
    let r = evaluate(&Profile::embedded(), params, &PilotFacts::default(), esc);
    piece(&r, "esc").clone()
}

#[test]
fn esc_piece_follows_the_record() {
    let bench: HashMap<String, f32> = bench_params().into_iter().collect();
    let none = esc_report(&bench, EscRegisterFact::Latest(None));
    assert_eq!(none.status, PieceStatus::Todo);
    assert_eq!(
        none.detail,
        "Nessuna calibrazione degli ESC registrata da G-Controller"
    );
    let record = esc_record(&bench);
    let done = esc_report(&bench, EscRegisterFact::Latest(Some(&record)));
    assert_eq!(done.status, PieceStatus::Done);
    assert_eq!(done.detail, "ESC calibrati il 2026-12-02 su questa scheda");
    let old = EscRecord {
        mot_pwm_type: 0.0,
        ..record.clone()
    };
    let changed = esc_report(&bench, EscRegisterFact::Latest(Some(&old)));
    assert_eq!(changed.status, PieceStatus::Partial);
    assert!(
        changed.detail.contains("MOT_PWM_TYPE da 0 a 2"),
        "{}",
        changed.detail
    );
    let esc_lookup = |missing: &[&str], all_read: bool, doubts: Vec<(&'static str, Doubt)>| {
        let mut values = bench.clone();
        for name in missing {
            values.remove(*name);
        }
        Lookup {
            values,
            all_read,
            doubts,
        }
    };
    let report = |l: &Lookup| {
        let r = evaluate(
            &Profile::embedded(),
            l,
            &PilotFacts::default(),
            EscRegisterFact::Latest(Some(&record)),
        );
        piece(&r, "esc").clone()
    };
    // Scaricamento incompleto: non letto, e rileggere serve.
    let r = report(&esc_lookup(&["RC_SPEED"], false, Vec::new()));
    assert_eq!(r.detail, "Parametri degli ESC non letti: RC_SPEED");
    assert_eq!(r.status, PieceStatus::Unknown);
    assert!(r.reread);
    // Scaricamento completo: assente sulla scheda, senza verdetto.
    let r = report(&esc_lookup(&["RC_SPEED"], true, Vec::new()));
    assert_eq!(
        r.detail,
        "Parametri degli ESC assenti sulla scheda: RC_SPEED"
    );
    assert_eq!(r.status, PieceStatus::InDoubt);
    // In dubbio: mai «non letto»; Uncertain chiede di rileggere, Writing no.
    let r = report(&esc_lookup(&[], true, vec![("RC_SPEED", Doubt::Writing)]));
    assert_eq!(
        r.detail,
        "Scrittura in corso: RC_SPEED (aspetta la risposta della scheda)"
    );
    assert_eq!(r.status, PieceStatus::InDoubt);
    assert!(!r.reread);
    let r = report(&esc_lookup(
        &[],
        true,
        vec![
            ("MOT_PWM_MIN", Doubt::Uncertain),
            ("RC_SPEED", Doubt::Writing),
        ],
    ));
    assert!(
        r.detail
            .contains("Valore incerto sulla scheda: MOT_PWM_MIN"),
        "{}",
        r.detail
    );
    assert!(
        r.detail.contains("Scrittura in corso: RC_SPEED"),
        "{}",
        r.detail
    );
    assert!(!r.detail.contains("non lett"), "{}", r.detail);
    assert_eq!(r.status, PieceStatus::InDoubt);
    assert!(r.reread);
    // Il dubbio sul registro non si toglie rileggendo i parametri.
    let uncertain = esc_lookup(&[], true, vec![("RC_SPEED", Doubt::Uncertain)]);
    let r = evaluate(
        &Profile::embedded(),
        &uncertain,
        &PilotFacts::default(),
        EscRegisterFact::NotRead("Calibrazioni passate non lette: prova"),
    );
    let r = piece(&r, "esc");
    assert_eq!(r.status, PieceStatus::InDoubt);
    assert!(!r.reread);
}

#[test]
fn refused_register_is_not_no_record() {
    let bench: HashMap<String, f32> = bench_params().into_iter().collect();
    let corrupt = RegisterError::Corrupt("fine del file inattesa".to_string());
    let r = esc_report(&bench, EscRegisterFact::Refused(&corrupt));
    assert!(
        r.detail.starts_with("Registro degli ESC non leggibile: "),
        "{}",
        r.detail
    );
    assert!(r.detail.contains("fine del file inattesa"), "{}", r.detail);
    assert!(!matches!(
        r.status,
        PieceStatus::Done | PieceStatus::Partial | PieceStatus::Todo
    ));
}

#[test]
fn unread_register_says_so_and_is_no_verdict() {
    let bench: HashMap<String, f32> = bench_params().into_iter().collect();
    let why = "Calibrazioni passate non lette: l'identità della scheda non è confermata.";
    let r = esc_report(&bench, EscRegisterFact::NotRead(why));
    assert_eq!(r.detail, why);
    assert!(!matches!(
        r.status,
        PieceStatus::Done | PieceStatus::Partial | PieceStatus::Todo
    ));
}

/// La baseline con i parametri iniziali del calcolo per l'elica e la batteria del
/// profilo (`MOT_THST_HOVER` compreso: non si giudica).
fn initial_applied() -> HashMap<String, f32> {
    let mut params = baseline();
    for v in compute(&Profile::embedded().airframe).unwrap() {
        params.insert(v.param.to_string(), v.value);
    }
    params
}

fn initial_piece(params: &HashMap<String, f32>) -> (PieceStatus, String) {
    let r = evaluate(
        &Profile::embedded(),
        params,
        &PilotFacts::default(),
        EscRegisterFact::Latest(None),
    );
    let p = piece(&r, "iniziali");
    (p.status, p.detail.clone())
}

#[test]
fn initial_piece_equal_to_the_calculation_is_done() {
    let (status, detail) = initial_piece(&initial_applied());
    assert_eq!(status, PieceStatus::Done);
    assert_eq!(detail, "Valori uguali al calcolo per elica 10\" e 3S LiPo");
}

#[test]
fn initial_piece_after_autotune_is_partial() {
    let mut params = initial_applied();
    params.insert("ATC_ACC_R_MAX".into(), 1400.0);
    let (status, detail) = initial_piece(&params);
    assert_eq!(status, PieceStatus::Partial);
    assert!(
        detail.contains("ATC_ACC_R_MAX 1400 (calcolo 1167)"),
        "{detail}"
    );
    assert!(detail.contains("normale dopo la messa a punto"), "{detail}");
    // Un solo nome diverso: gli altri non compaiono.
    assert!(!detail.contains("ATC_ACC_P_MAX"), "{detail}");
}

#[test]
fn initial_piece_on_the_baseline_is_todo_or_partial() {
    let params = baseline();
    assert_eq!(params["MOT_THST_EXPO"], 0.65);
    assert_eq!(params["INS_GYRO_FILTER"], 20.0);
    let (status, detail) = initial_piece(&params);
    assert!(
        matches!(status, PieceStatus::Todo | PieceStatus::Partial),
        "{status:?}"
    );
    assert!(
        detail.contains("MOT_THST_EXPO 0,65 (calcolo 0,6)"),
        "{detail}"
    );
    assert!(
        detail.contains("INS_GYRO_FILTER 20 (calcolo 42)"),
        "{detail}"
    );
    // Il valore di hover non si giudica, nemmeno nell'elenco.
    assert!(!detail.contains("MOT_THST_HOVER"), "{detail}");
}

#[test]
fn nothing_equal_is_todo_without_the_after_tuning_note() {
    let mut params = initial_applied();
    for v in compute(&Profile::embedded().airframe).unwrap() {
        params.insert(v.param.to_string(), v.value + 1.0);
    }
    let (status, detail) = initial_piece(&params);
    assert_eq!(status, PieceStatus::Todo);
    assert!(detail.contains("(calcolo 1167)"), "{detail}");
    assert!(!detail.contains("normale dopo"), "{detail}");
}

#[test]
fn hover_thrust_is_not_judged() {
    let mut params = initial_applied();
    params.insert("MOT_THST_HOVER".into(), 0.35);
    assert_eq!(initial_piece(&params).0, PieceStatus::Done);
    params.remove("MOT_THST_HOVER");
    assert_eq!(initial_piece(&params).0, PieceStatus::Done);
}

#[test]
fn initial_piece_without_a_value_follows_the_other_pieces() {
    let applied = initial_applied();
    let judge = |all_read: bool, missing: &[&str], doubts: Vec<(&'static str, Doubt)>| {
        let mut values = applied.clone();
        for name in missing {
            values.remove(*name);
        }
        let lookup = Lookup {
            values,
            all_read,
            doubts,
        };
        let r = evaluate(
            &Profile::embedded(),
            &lookup,
            &PilotFacts::default(),
            EscRegisterFact::Latest(None),
        );
        let p = piece(&r, "iniziali");
        (p.status, p.detail.clone(), p.reread)
    };
    let (status, detail, reread) = judge(false, &["INS_GYRO_FILTER"], Vec::new());
    assert_eq!(status, PieceStatus::Unknown);
    assert_eq!(detail, "Non letto dalla scheda: INS_GYRO_FILTER");
    assert!(reread);
    let (status, detail, reread) = judge(true, &[], vec![("MOT_THST_EXPO", Doubt::Uncertain)]);
    assert_eq!(status, PieceStatus::InDoubt);
    assert!(detail.contains("MOT_THST_EXPO"), "{detail}");
    assert!(reread);
    let (status, _, reread) = judge(true, &[], vec![("MOT_THST_EXPO", Doubt::Writing)]);
    assert_eq!(status, PieceStatus::InDoubt);
    assert!(!reread);
    // Un nome assente a scaricamento completo: si giudica con gli altri e lo si dice.
    // Un valore assente non è «uguale al calcolo»: il pezzo non è «fatto».
    let (status, detail, _) = judge(true, &["ATC_THR_MIX_MAN"], Vec::new());
    assert_eq!(status, PieceStatus::Partial);
    assert_eq!(
        detail,
        "Valori presenti uguali al calcolo per elica 10\" e 3S LiPo; ATC_THR_MIX_MAN assente sulla scheda"
    );
    // Un nome in dubbio sul solo hover non cambia niente: non lo si legge.
    let (status, _, _) = judge(true, &[], vec![("MOT_THST_HOVER", Doubt::Uncertain)]);
    assert_eq!(status, PieceStatus::Done);
}

#[test]
fn a_profile_with_a_bad_airframe_blocks_the_initial_piece() {
    let mut profile = Profile::embedded();
    profile.airframe.cells = 0;
    let r = evaluate(
        &profile,
        &initial_applied(),
        &PilotFacts::default(),
        EscRegisterFact::Latest(None),
    );
    let p = piece(&r, "iniziali");
    assert_eq!(p.status, PieceStatus::Blocked);
    assert!(
        p.detail.contains("la batteria del profilo non ha celle"),
        "{}",
        p.detail
    );
    profile.airframe.cells = 3;
    profile.airframe.prop_in = 0.0;
    let r = evaluate(
        &profile,
        &initial_applied(),
        &PilotFacts::default(),
        EscRegisterFact::Latest(None),
    );
    assert_eq!(piece(&r, "iniziali").status, PieceStatus::Blocked);
}

#[test]
fn the_initial_piece_reads_the_judged_names_and_the_calculation_follows_the_profile() {
    let mut profile = Profile::embedded();
    profile.airframe.prop_in = 5.0;
    let (status, detail) = {
        let r = evaluate(
            &profile,
            &initial_applied(),
            &PilotFacts::default(),
            EscRegisterFact::Latest(None),
        );
        let p = piece(&r, "iniziali");
        (p.status, p.detail.clone())
    };
    assert_eq!(status, PieceStatus::Partial);
    assert!(
        detail.contains("MOT_THST_EXPO 0,6 (calcolo 0,49)"),
        "{detail}"
    );
}

/// La baseline con il notch acceso e i suoi parametri.
fn notch_params(mode: f32, reference: f32, opts: f32) -> HashMap<String, f32> {
    let mut params = baseline();
    for (name, value) in [
        ("INS_HNTCH_ENABLE", 1.0),
        ("INS_HNTCH_MODE", mode),
        ("INS_HNTCH_FREQ", 80.0),
        ("INS_HNTCH_BW", 40.0),
        ("INS_HNTCH_REF", reference),
        ("INS_HNTCH_OPTS", opts),
    ] {
        params.insert(name.into(), value);
    }
    params
}

fn notch_piece(params: &dyn ParamLookup) -> PieceReport {
    let r = evaluate(
        &Profile::embedded(),
        params,
        &PilotFacts::default(),
        EscRegisterFact::Latest(None),
    );
    piece(&r, "notch").clone()
}

#[test]
fn notch_off_is_after_flight() {
    let mut params = baseline();
    params.insert("INS_HNTCH_ENABLE".into(), 0.0);
    // Spento: gli altri parametri non contano, nemmeno se ci sono.
    params.insert("INS_HNTCH_MODE".into(), 1.0);
    let p = notch_piece(&params);
    assert_eq!(p.status, PieceStatus::AfterFlight);
    assert_eq!(
        p.detail,
        "Si imposta dopo il primo volo, con i dati di vibrazione"
    );
    assert!(!p.reread);
}

#[test]
fn notch_on_and_tracking_is_done() {
    let p = notch_piece(&notch_params(1.0, 0.35, 8.0));
    assert_eq!(p.status, PieceStatus::Done);
    assert_eq!(
        p.detail,
        "Filtro notch acceso, legato al gas, su tutte le IMU"
    );
    // Gli altri bit di OPTS non contano: il bit 3 c'è.
    let p = notch_piece(&notch_params(1.0, 0.35, 10.0));
    assert_eq!(p.status, PieceStatus::Done);
}

#[test]
fn notch_on_only_primary_imu_is_partial() {
    let p = notch_piece(&notch_params(1.0, 0.35, 0.0));
    assert_eq!(p.status, PieceStatus::Partial);
    assert_eq!(p.detail, "solo sull'IMU primaria");
    // Un altro bit acceso ma non il 3: ancora solo la primaria.
    let p = notch_piece(&notch_params(1.0, 0.35, 2.0));
    assert_eq!(p.status, PieceStatus::Partial);
    assert!(p.detail.contains("solo sull'IMU primaria"), "{}", p.detail);
    // Modo diverso da 1.
    let p = notch_piece(&notch_params(0.0, 0.35, 8.0));
    assert_eq!(p.status, PieceStatus::Partial);
    assert_eq!(p.detail, "INS_HNTCH_MODE 0 (consigliato 1, legato al gas)");
    // REF a zero: il notch non segue il gas.
    let p = notch_piece(&notch_params(1.0, 0.0, 8.0));
    assert_eq!(p.status, PieceStatus::Partial);
    assert_eq!(p.detail, "INS_HNTCH_REF 0: il notch non segue il gas");
    // Tutto insieme, nell'ordine modo, riferimento, IMU.
    let p = notch_piece(&notch_params(2.0, 0.0, 0.0));
    assert_eq!(p.status, PieceStatus::Partial);
    assert_eq!(
        p.detail,
        "INS_HNTCH_MODE 2 (consigliato 1, legato al gas); INS_HNTCH_REF 0: il notch non segue il gas; solo sull'IMU primaria"
    );
}

#[test]
fn enabled_notch_without_its_params_says_reboot() {
    // Scaricamento completo, notch acceso ma senza i suoi parametri: li nomina,
    // dice di rileggere e poi, se mancano ancora, di riavviare.
    let mut params = baseline();
    params.insert("INS_HNTCH_ENABLE".into(), 1.0);
    let p = notch_piece(&params);
    assert_eq!(p.status, PieceStatus::Partial);
    assert_eq!(
        p.detail,
        "Notch acceso, ma mancano INS_HNTCH_MODE, INS_HNTCH_FREQ, INS_HNTCH_BW, INS_HNTCH_REF, INS_HNTCH_OPTS: rileggi i parametri; se mancano ancora, riavvia la scheda"
    );
    assert!(!p.reread);
    // Ne manca uno solo: singolare.
    let mut one = notch_params(1.0, 0.35, 8.0);
    one.remove("INS_HNTCH_BW");
    let p = notch_piece(&one);
    assert_eq!(p.status, PieceStatus::Partial);
    assert_eq!(
        p.detail,
        "Notch acceso, ma manca INS_HNTCH_BW: rileggi i parametri; se manca ancora, riavvia la scheda"
    );
    // Scaricamento incompleto: non si sa, e rileggere serve.
    let mut values = notch_params(1.0, 0.35, 8.0);
    values.remove("INS_HNTCH_MODE");
    let lookup = Lookup {
        values,
        all_read: false,
        doubts: Vec::new(),
    };
    let p = notch_piece(&lookup);
    assert_eq!(p.status, PieceStatus::Unknown);
    assert_eq!(p.detail, "Non letto dalla scheda: INS_HNTCH_MODE");
    assert!(p.reread);
    // Un valore incerto fra i parametri del notch acceso: nessun verdetto, e
    // rileggere serve.
    let lookup = Lookup {
        values: notch_params(1.0, 0.35, 8.0),
        all_read: true,
        doubts: vec![("INS_HNTCH_REF", Doubt::Uncertain)],
    };
    let p = notch_piece(&lookup);
    assert_eq!(p.status, PieceStatus::InDoubt);
    assert!(p.detail.contains("INS_HNTCH_REF"), "{}", p.detail);
    assert!(p.reread);
}

/// Il tipo di ogni consigliato del pezzo «joypad» nel profilo (`kind`) è quello della
/// colonna «Tipo» della tabella «Parametri della scheda proposti» di Joypad_Sicurezza.md,
/// e ogni parametro del pezzo ha la sua riga.
#[test]
fn joypad_kinds_match_the_spec_table() {
    use gc_core::profile::ProposalKind;
    let spec = include_str!("../../../Docs/Joypad_Sicurezza.md");
    let table = spec
        .split("## Parametri della scheda proposti")
        .nth(1)
        .and_then(|rest| rest.split("\n## ").next())
        .expect("la sezione della tabella");
    let mut kinds: HashMap<String, Option<ProposalKind>> = HashMap::new();
    for row in table.lines().filter(|l| l.starts_with("| `")) {
        let cells: Vec<&str> = row.split('|').map(str::trim).collect();
        let tipo = cells[cells.len() - 2];
        let kind = if tipo.starts_with("sicurezza") {
            Some(ProposalKind::Safety)
        } else if tipo.starts_with("scelta della procedura") {
            Some(ProposalKind::Procedure)
        } else if tipo.starts_with("da verificare") {
            Some(ProposalKind::ToVerify)
        } else if tipo == "—" {
            Some(ProposalKind::NotProposed)
        } else {
            None
        };
        for name in cells[1].split('`').skip(1).step_by(2) {
            match name.strip_prefix("RC1..4_") {
                Some(fields) => {
                    for ch in 1..=4 {
                        for f in fields.split('/') {
                            kinds.insert(format!("RC{ch}_{f}"), kind);
                        }
                    }
                }
                None => {
                    kinds.insert(name.to_string(), kind);
                }
            }
        }
    }
    let p = Profile::embedded();
    let piece = p.pieces.iter().find(|s| s.id == "joypad").unwrap();
    for name in &piece.params {
        let want = kinds.get(name).copied().flatten();
        assert!(want.is_some(), "{name} senza tipo nella tabella della spec");
        let got = p.recommended_for(name).and_then(|r| r.kind);
        assert_eq!(got, want, "{name}");
    }
}
