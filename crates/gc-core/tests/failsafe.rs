use std::collections::HashMap;

use gc_core::config::Hold;
use gc_core::failsafe::{
    action_param, action_text, advice, fence_types_text, fence_types_unknown, lines, not_a_mask,
    options_text, Trigger,
};
use gc_core::params::meta::MetaDb;
use gc_core::profile::Profile;

const TRIGGERS: [Trigger; 7] = [
    Trigger::Radio,
    Trigger::BatteryLow,
    Trigger::BatteryCritical,
    Trigger::Gcs,
    Trigger::Ekf,
    Trigger::Fence,
    Trigger::Crash,
];

/// Tutti i consigliati del profilo come elenco della scheda.
fn recommended() -> HashMap<String, f32> {
    Profile::embedded()
        .recommended
        .iter()
        .map(|r| (r.param.clone(), r.value))
        .collect()
}

/// I consigliati più i valori della scheda del proprietario fuori dal profilo
/// (elenco del 18/11): timer, soglie a mAh, sorgente della tensione, soglia
/// dell'EKF, quota minima del recinto, controllo d'urto.
fn board() -> HashMap<String, f32> {
    let mut p = recommended();
    for (n, v) in [
        ("BATT_LOW_TIMER", 10.0),
        ("BATT_LOW_MAH", 0.0),
        ("BATT_CRT_MAH", 0.0),
        ("BATT_FS_VOLTSRC", 0.0),
        ("FS_EKF_THRESH", 0.8),
        ("FENCE_ALT_MIN", -10.0),
        ("FS_CRASH_CHECK", 1.0),
    ] {
        p.insert(n.into(), v);
    }
    p
}

fn find(ls: &[gc_core::failsafe::Line], t: Trigger) -> &gc_core::failsafe::Line {
    ls.iter()
        .find(|l| l.trigger == t)
        .expect("riga del failsafe")
}

#[test]
fn action_params_are_the_seven_names() {
    let names: Vec<_> = TRIGGERS.iter().map(|t| action_param(*t)).collect();
    assert_eq!(
        names,
        [
            "FS_THR_ENABLE",
            "BATT_FS_LOW_ACT",
            "BATT_FS_CRT_ACT",
            "FS_GCS_ENABLE",
            "FS_EKF_ACTION",
            "FENCE_ACTION",
            "FS_CRASH_CHECK"
        ]
    );
    assert_eq!(Trigger::Ekf.title(), "Stima della posizione (EKF)");
    assert_eq!(Trigger::Radio.title(), "Joypad perso (radio)");
    assert_eq!(Trigger::Crash.title(), "Urto rilevato");
}

#[test]
fn every_metadata_value_has_italian_text() {
    let db = MetaDb::embedded();
    for t in TRIGGERS {
        let name = action_param(t);
        let meta = db.get(name).expect("parametro nei metadati");
        assert!(!meta.values.is_empty(), "{name}");
        for (v, _) in &meta.values {
            let text = action_text(name, *v as f32);
            assert!(text.is_some_and(|s| !s.is_empty()), "{name} = {v}");
        }
    }
    for (name, f) in [
        ("FS_OPTIONS", options_text as fn(f32) -> Vec<&'static str>),
        ("FENCE_TYPE", fence_types_text),
    ] {
        let meta = db.get(name).expect("parametro nei metadati");
        assert!(!meta.bitmask.is_empty());
        for (bit, _) in &meta.bitmask {
            let v = (1u32 << bit) as f32;
            assert_eq!(f(v).len(), 1, "{name} bit {bit}");
        }
    }
}

#[test]
fn unknown_action_uses_the_metadata_name() {
    assert_eq!(action_text("FS_GCS_ENABLE", 42.0), None);
    assert_eq!(action_text("FS_GCS_ENABLE", 1.5), None);
    assert_eq!(action_text("NO_SUCH_PARAM", 1.0), None);
    assert_eq!(
        action_text("BATT_FS_LOW_ACT", 2.0),
        Some("rientra al punto di decollo e atterra (RTL)")
    );
}

#[test]
fn lines_on_the_owner_profile() {
    let ls = lines(&board());
    assert_eq!(ls.len(), 7);
    let radio = find(&ls, Trigger::Radio);
    assert_eq!(
        radio.when,
        "nessun comando dal joypad per 1 s (RC_FS_TIMEOUT), oppure gas a 975 µs o meno per 3 letture di fila (FS_THR_VALUE)"
    );
    assert_eq!(
        radio.then.as_deref(),
        Some("rientra al punto di decollo e atterra (RTL)")
    );
    assert_eq!(radio.active, Some(true));
    let low = find(&ls, Trigger::BatteryLow);
    assert_eq!(
        low.when,
        "tensione sotto 10,5 V per più di 10 s (BATT_LOW_VOLT, BATT_LOW_TIMER); soglia disattivata (BATT_LOW_MAH = 0)"
    );
    let then = low.then.as_deref().expect("azione");
    assert!(then.contains("rientra") && then.contains("(RTL)"), "{then}");
    assert_eq!(low.active, Some(true));
    let crt = find(&ls, Trigger::BatteryCritical);
    assert!(
        crt.when
            .starts_with("tensione sotto 10,2 V per più di 10 s"),
        "{}",
        crt.when
    );
    assert!(crt.then.as_deref().unwrap().contains("atterra (Land)"));
    let gcs = find(&ls, Trigger::Gcs);
    assert_eq!(
        gcs.when,
        "nessun messaggio di G-Controller (heartbeat o comandi del joypad) per più di 5 s (FS_GCS_TIMEOUT)"
    );
    assert_eq!(gcs.active, Some(true));
    let ekf = find(&ls, Trigger::Ekf);
    assert_eq!(
        ekf.when,
        "per circa 1 s almeno due varianze fra bussola, velocità e posizione raggiungono 0,8 (la velocità da sola se raggiunge 1,6, senza flusso ottico), oppure la stima perde la posizione (FS_EKF_THRESH); non conta finché la stima non ha un'origine"
    );
    assert_eq!(
        ekf.then.as_deref(),
        Some("atterra (Land) se il modo in uso richiede la posizione")
    );
    assert_eq!(ekf.active, Some(true));
    let fence = find(&ls, Trigger::Fence);
    assert_eq!(
        fence.when,
        "esce dal recinto: quota massima 120 m (FENCE_ALT_MAX); cerchio attorno al punto di decollo, raggio 150 m (FENCE_RADIUS); cerchi e poligoni di inclusione ed esclusione"
    );
    assert_eq!(
        fence.then.as_deref(),
        Some("rientra per la stessa strada (SmartRTL); se non può, rientra al punto di decollo e atterra (RTL); oltre 100 m fuori dal recinto atterra (Land)")
    );
    assert_eq!(fence.active, Some(true));
    let crash = find(&ls, Trigger::Crash);
    assert_eq!(
        crash.when,
        "in volo (non in Acro né in Flip), per 2 s inclinato oltre 15° e più di 30° fuori dall'assetto voluto, con accelerazione sotto 3 m/s² e velocità sotto 10 m/s"
    );
    assert_eq!(crash.then.as_deref(), Some("spegne i motori (disarma)"));
    assert_eq!(crash.active, Some(true));
}

#[test]
fn lines_with_unread_param_have_no_action() {
    let mut p = recommended();
    p.remove("BATT_FS_LOW_ACT");
    p.remove("BATT_LOW_VOLT");
    let ls = lines(&p);
    let low = find(&ls, Trigger::BatteryLow);
    assert_eq!(low.then, None);
    assert_eq!(low.action, Err(Hold::Absent));
    assert_eq!(low.active, None);
    assert!(low.when.contains("assente sulla scheda"), "{}", low.when);
    assert!(!low.when.contains("10,5"));
}

#[test]
fn unknown_value_has_no_text_but_is_active() {
    let mut p = board();
    p.insert("FS_GCS_ENABLE".into(), 42.0);
    let ls = lines(&p);
    let gcs = find(&ls, Trigger::Gcs);
    assert_eq!(gcs.then, None);
    assert_eq!(gcs.action, Ok(42.0));
    assert_eq!(gcs.active, Some(true));
}

#[test]
fn fence_advice_without_fix() {
    let p = recommended();
    let a = advice(&p, Some(0), 3);
    assert!(
        a.contains(
            &"il recinto con un cerchio o un poligono chiede la posizione per armare".to_string()
        ),
        "{a:?}"
    );
    let ok = advice(&p, Some(3), 3);
    assert!(!ok.iter().any(|s| s.contains("recinto")), "{ok:?}");
    let mut off = recommended();
    off.insert("FENCE_ENABLE".into(), 0.0);
    assert!(!advice(&off, Some(0), 3)
        .iter()
        .any(|s| s.contains("recinto")));
    let mut alt_only = recommended();
    alt_only.insert("FENCE_TYPE".into(), 1.0);
    assert!(!advice(&alt_only, Some(0), 3)
        .iter()
        .any(|s| s.contains("recinto")));
    let mut unread = recommended();
    unread.remove("FENCE_TYPE");
    assert!(advice(&unread, Some(0), 3).contains(
        &"se il recinto ha un cerchio o un poligono chiede la posizione per armare (FENCE_TYPE non noto)"
            .to_string()
    ));
    let mut auto = recommended();
    auto.insert("FENCE_ENABLE".into(), 0.0);
    auto.insert("FENCE_AUTOENABLE".into(), 3.0);
    assert!(advice(&auto, Some(0), 3)
        .iter()
        .any(|s| s.contains("recinto")));
}

#[test]
fn battery_thresholds_out_of_order_are_advice_too() {
    let mut p = recommended();
    p.insert("BATT_CRT_VOLT".into(), 10.8);
    let expected = gc_core::calc::battery::threshold_advice(&p, 3);
    assert!(!expected.is_empty());
    let a = advice(&p, Some(3), 3);
    for line in &expected {
        assert!(a.contains(line), "{a:?}");
    }
    // Le celle contano: la stessa lista, calcolata con le celle date.
    assert_eq!(
        advice(&p, Some(3), 4),
        gc_core::calc::battery::threshold_advice(&p, 4)
    );
}

#[test]
fn warn_only_advice() {
    let mut p = recommended();
    p.insert("BATT_FS_LOW_ACT".into(), 0.0);
    p.insert("FS_GCS_ENABLE".into(), 0.0);
    let a = advice(&p, Some(3), 3);
    assert!(a.contains(&"con batteria bassa la scheda avvisa soltanto".to_string()));
    assert!(a.contains(&"se G-Controller si perde la scheda non fa niente".to_string()));
    assert!(advice(&recommended(), Some(3), 3).is_empty());
}

#[test]
fn position_fallback_is_told_without_fix() {
    let a = advice(&board(), Some(1), 3);
    let line = a.iter().find(|s| s.contains("ripiega")).expect("ripiego");
    assert!(line.contains("Batteria bassa"), "{line}");
    assert!(line.contains("atterra (Land)"));
    assert!(!advice(&board(), Some(3), 3)
        .iter()
        .any(|s| s.contains("ripiega")));
}

#[test]
fn fs_options_eight_is_continue_landing() {
    assert_eq!(
        options_text(8.0),
        ["continua un atterraggio in corso, qualunque failsafe"]
    );
    assert!(options_text(0.0).is_empty());
    assert!(options_text(1.5).is_empty());
    assert_eq!(fence_types_text(7.0).len(), 3);
}

#[test]
fn a_value_that_is_not_a_mask_is_told() {
    for v in [1.5, -8.0, f32::NAN, f32::INFINITY] {
        assert_eq!(not_a_mask(v), Some("valore non scomponibile in bit"), "{v}");
    }
    assert_eq!(not_a_mask(0.0), None);
    assert_eq!(not_a_mask(8.0), None);
}

#[test]
fn ekf_with_threshold_zero_is_not_active() {
    let mut p = board();
    p.insert("FS_EKF_THRESH".into(), 0.0);
    let ekf = find(&lines(&p), Trigger::Ekf).clone();
    assert_eq!(ekf.active, Some(false));
    assert_eq!(ekf.when, "soglia disattivata (FS_EKF_THRESH = 0)");
    p.insert("FS_EKF_THRESH".into(), -0.5);
    assert_eq!(find(&lines(&p), Trigger::Ekf).active, Some(false));
    p.remove("FS_EKF_THRESH");
    let ekf = find(&lines(&p), Trigger::Ekf).clone();
    assert_eq!(ekf.active, None);
    assert!(
        ekf.when.contains("— (assente sulla scheda)"),
        "{}",
        ekf.when
    );
}

#[test]
fn unknown_option_bits_are_named_not_hidden() {
    assert_eq!(gc_core::failsafe::options_unknown(64.0 + 8.0), [6]);
    assert!(gc_core::failsafe::options_unknown(8.0).is_empty());
}

#[test]
fn unknown_fence_type_bits_are_named_not_hidden() {
    assert_eq!(fence_types_unknown(16.0), [4]);
    assert_eq!(fence_types_unknown(17.0), [4]);
    assert_eq!(fence_types_text(17.0).len(), 1);
    assert_eq!(fence_types_unknown(16.0 + 32.0), [4, 5]);
    assert!(fence_types_unknown(15.0).is_empty());
    assert!(fence_types_unknown(0.0).is_empty());
    assert!(fence_types_unknown(1.5).is_empty());
}

#[test]
fn battery_threshold_zero_is_disabled_not_zero_volts() {
    let mut p = board();
    p.insert("BATT_LOW_VOLT".into(), 0.0);
    let low = find(&lines(&p), Trigger::BatteryLow).clone();
    assert_eq!(
        low.when,
        "soglia disattivata (BATT_LOW_VOLT = 0, BATT_LOW_MAH = 0)"
    );
    assert!(!low.when.contains("0 V"));
    assert_eq!(low.active, Some(false));
    p.insert("BATT_CRT_VOLT".into(), 0.0);
    let crt = find(&lines(&p), Trigger::BatteryCritical).clone();
    assert_eq!(
        crt.when,
        "soglia disattivata (BATT_CRT_VOLT = 0, BATT_CRT_MAH = 0)"
    );
    assert_eq!(crt.active, Some(false));
    // Timer a 0: il firmware non fa mai scattare i failsafe di tensione.
    let mut t = board();
    t.insert("BATT_LOW_TIMER".into(), 0.0);
    let ls = lines(&t);
    for tr in [Trigger::BatteryLow, Trigger::BatteryCritical] {
        let l = find(&ls, tr);
        assert!(
            l.when
                .starts_with("soglia disattivata (BATT_LOW_TIMER = 0, "),
            "{}",
            l.when
        );
        assert_eq!(l.active, Some(false));
    }
    // Soglia non letta: non si sa.
    let mut u = board();
    u.remove("BATT_LOW_VOLT");
    let low = find(&lines(&u), Trigger::BatteryLow).clone();
    assert_eq!(low.active, None);
    assert!(
        low.when.contains("sotto — (assente sulla scheda)"),
        "{}",
        low.when
    );
}

#[test]
fn battery_capacity_limit_is_a_cause_too() {
    let mut p = board();
    p.insert("BATT_LOW_VOLT".into(), 0.0);
    p.insert("BATT_LOW_MAH".into(), 1000.0);
    let low = find(&lines(&p), Trigger::BatteryLow).clone();
    assert_eq!(
        low.when,
        "carica residua sotto 1000 mAh (BATT_LOW_MAH; solo se la scheda misura la corrente); soglia disattivata (BATT_LOW_VOLT = 0)"
    );
    // Che la scheda misuri la corrente non si sa dai parametri.
    assert_eq!(low.active, None);
    let mut both = board();
    both.insert("BATT_LOW_MAH".into(), 1000.0);
    let low = find(&lines(&both), Trigger::BatteryLow).clone();
    assert!(
        low.when
            .contains("10 s (BATT_LOW_VOLT, BATT_LOW_TIMER), oppure carica residua"),
        "{}",
        low.when
    );
    assert_eq!(low.active, Some(true));
}

#[test]
fn battery_voltage_source_is_told() {
    let mut p = board();
    p.insert("BATT_FS_VOLTSRC".into(), 1.0);
    let low = find(&lines(&p), Trigger::BatteryLow).clone();
    assert!(
        low.when
            .starts_with("tensione stimata a riposo (BATT_FS_VOLTSRC = 1) sotto 10,5 V"),
        "{}",
        low.when
    );
    p.remove("BATT_FS_VOLTSRC");
    let low = find(&lines(&p), Trigger::BatteryLow).clone();
    assert!(
        low.when.starts_with(
            "tensione misurata o stimata a riposo (BATT_FS_VOLTSRC assente sulla scheda) sotto"
        ),
        "{}",
        low.when
    );
}

#[test]
fn battery_monitor_off_means_no_battery_failsafe() {
    let mut p = board();
    p.insert("BATT_MONITOR".into(), 0.0);
    let ls = lines(&p);
    for tr in [Trigger::BatteryLow, Trigger::BatteryCritical] {
        let l = find(&ls, tr);
        assert_eq!(
            l.when,
            "sensore della batteria disattivato (BATT_MONITOR = 0)"
        );
        assert_eq!(l.active, Some(false));
    }
}

#[test]
fn read_value_not_finite_says_why() {
    let mut p = board();
    p.insert("FS_GCS_TIMEOUT".into(), f32::NAN);
    let gcs = find(&lines(&p), Trigger::Gcs).clone();
    assert!(
        gcs.when
            .contains("per più di — (valore della scheda non finito)"),
        "{}",
        gcs.when
    );
}

#[test]
fn fence_when_one_entry_per_type() {
    let cases: [(f32, &str); 9] = [
        (1.0, "esce dal recinto: quota massima 120 m (FENCE_ALT_MAX)"),
        (2.0, "esce dal recinto: cerchio attorno al punto di decollo, raggio 150 m (FENCE_RADIUS)"),
        (4.0, "esce dal recinto: cerchi e poligoni di inclusione ed esclusione"),
        (8.0, "esce dal recinto: quota minima −10 m (FENCE_ALT_MIN), attiva solo dopo averla raggiunta"),
        (3.0, "esce dal recinto: quota massima 120 m (FENCE_ALT_MAX); cerchio attorno al punto di decollo, raggio 150 m (FENCE_RADIUS)"),
        (9.0, "esce dal recinto: quota massima 120 m (FENCE_ALT_MAX); quota minima −10 m (FENCE_ALT_MIN), attiva solo dopo averla raggiunta"),
        (15.0, "esce dal recinto: quota massima 120 m (FENCE_ALT_MAX); cerchio attorno al punto di decollo, raggio 150 m (FENCE_RADIUS); cerchi e poligoni di inclusione ed esclusione; quota minima −10 m (FENCE_ALT_MIN), attiva solo dopo averla raggiunta"),
        (18.0, "esce dal recinto: cerchio attorno al punto di decollo, raggio 150 m (FENCE_RADIUS); tipo 4 (non riconosciuto)"),
        (0.0, "nessun recinto scelto (FENCE_TYPE = 0)"),
    ];
    for (v, want) in cases {
        let mut p = board();
        p.insert("FENCE_TYPE".into(), v);
        let f = find(&lines(&p), Trigger::Fence).clone();
        assert_eq!(f.when, want, "FENCE_TYPE = {v}");
        assert_eq!(f.when.matches("((").count(), 0);
        assert_eq!(f.when.matches("))").count(), 0);
        assert_eq!(f.active, Some(v != 0.0), "FENCE_TYPE = {v}");
    }
    let mut p = board();
    p.insert("FENCE_TYPE".into(), 2.5);
    let f = find(&lines(&p), Trigger::Fence).clone();
    assert_eq!(
        f.when,
        "esce dal recinto; tipo 2,5: valore non scomponibile in bit (FENCE_TYPE)"
    );
    p.remove("FENCE_TYPE");
    let f = find(&lines(&p), Trigger::Fence).clone();
    assert_eq!(
        f.when,
        "esce dal recinto; tipo — (assente sulla scheda) (FENCE_TYPE)"
    );
    assert_eq!(f.active, None);
    let mut r = board();
    r.remove("FENCE_RADIUS");
    r.insert("FENCE_TYPE".into(), 2.0);
    let f = find(&lines(&r), Trigger::Fence).clone();
    assert_eq!(
        f.when,
        "esce dal recinto: cerchio attorno al punto di decollo, raggio — (assente sulla scheda) (FENCE_RADIUS)"
    );
}

#[test]
fn fence_report_only_or_off_is_not_active() {
    let mut p = board();
    p.insert("FENCE_ACTION".into(), 0.0);
    assert_eq!(find(&lines(&p), Trigger::Fence).active, Some(false));
    let mut off = board();
    off.insert("FENCE_ENABLE".into(), 0.0);
    off.insert("FENCE_AUTOENABLE".into(), 0.0);
    let l = find(&lines(&off), Trigger::Fence).clone();
    assert_eq!(l.active, Some(false));
    assert!(!l.when.contains("si accende da solo"), "{}", l.when);
    let mut land = board();
    land.insert("FENCE_ACTION".into(), 2.0);
    assert_eq!(
        find(&lines(&land), Trigger::Fence).then.as_deref(),
        Some("atterra (Land)")
    );
}

/// `AC_Fence::auto_enable_fence_after_takeoff` e `auto_enable_fence_on_arming`
/// non guardano `FENCE_ENABLE`: con l'auto-accensione il recinto scatta anche
/// con `FENCE_ENABLE` 0, quindi non è mai «non attivo».
#[test]
fn fence_enable_off_with_autoenable_is_not_off() {
    let fence = |enable: f32, auto: Option<f32>| {
        let mut p = board();
        p.insert("FENCE_ENABLE".into(), enable);
        match auto {
            Some(a) => p.insert("FENCE_AUTOENABLE".into(), a),
            None => p.remove("FENCE_AUTOENABLE"),
        };
        find(&lines(&p), Trigger::Fence).clone()
    };
    for (auto, when) in [
        (1.0, "con FENCE_ENABLE = 0 si accende da solo a fine decollo automatico (FENCE_AUTOENABLE = 1)"),
        (2.0, "con FENCE_ENABLE = 0 si accende da solo a fine decollo automatico (FENCE_AUTOENABLE = 2)"),
        (3.0, "con FENCE_ENABLE = 0 si accende da solo all'armamento (FENCE_AUTOENABLE = 3)"),
    ] {
        let l = fence(0.0, Some(auto));
        assert_eq!(l.active, Some(true), "FENCE_AUTOENABLE = {auto}");
        assert!(l.when.ends_with(when), "{}", l.when);
    }
    let unknown = fence(0.0, Some(7.0));
    assert_eq!(unknown.active, None);
    assert!(
        unknown
            .when
            .contains("FENCE_AUTOENABLE = 7: valore non riconosciuto"),
        "{}",
        unknown.when
    );
    let unread = fence(0.0, None);
    assert_eq!(unread.active, None);
    assert!(
        unread
            .when
            .contains("FENCE_AUTOENABLE — (assente sulla scheda)"),
        "{}",
        unread.when
    );
    // Con il recinto acceso l'auto-accensione non cambia niente.
    let on = fence(1.0, Some(3.0));
    assert_eq!(on.active, Some(true));
    assert!(!on.when.contains("si accende da solo"), "{}", on.when);
    // Senza tipo o senza azione non c'è niente da accendere.
    let mut none = board();
    none.insert("FENCE_ENABLE".into(), 0.0);
    none.insert("FENCE_AUTOENABLE".into(), 3.0);
    none.insert("FENCE_TYPE".into(), 0.0);
    assert_eq!(find(&lines(&none), Trigger::Fence).active, Some(false));
    let mut no_action = board();
    no_action.insert("FENCE_ENABLE".into(), 0.0);
    no_action.insert("FENCE_AUTOENABLE".into(), 3.0);
    no_action.insert("FENCE_ACTION".into(), 0.0);
    assert_eq!(find(&lines(&no_action), Trigger::Fence).active, Some(false));
}

#[test]
fn radio_retired_value_points_to_fs_options() {
    let t = action_text("FS_THR_ENABLE", 2.0).expect("testo");
    assert!(t.contains("FS_OPTIONS"), "{t}");
    assert!(!t.contains("non continua"), "{t}");
    assert_eq!(Some(t), action_text("FS_GCS_ENABLE", 2.0));
}

#[test]
fn crash_check_off_and_unknown() {
    let mut p = board();
    p.insert("FS_CRASH_CHECK".into(), 0.0);
    let c = find(&lines(&p), Trigger::Crash).clone();
    assert_eq!(
        c.then.as_deref(),
        Some("non fa niente (controllo disattivato)")
    );
    assert_eq!(c.active, Some(false));
    p.insert("FS_CRASH_CHECK".into(), 2.0);
    let c = find(&lines(&p), Trigger::Crash).clone();
    assert_eq!(c.then, None);
    assert_eq!(c.active, Some(true));
}

#[test]
fn terminate_is_marked_when_the_build_may_have_afs() {
    let mut p = board();
    p.insert("BATT_FS_CRT_ACT".into(), 5.0);
    assert_eq!(
        find(&lines(&p), Trigger::BatteryCritical).then.as_deref(),
        Some("spegne subito i motori, anche in volo (Terminate)")
    );
    p.insert("AFS_ENABLE".into(), 0.0);
    let then = find(&lines(&p), Trigger::BatteryCritical)
        .then
        .clone()
        .expect("azione");
    assert_eq!(
        then,
        "spegne subito i motori, anche in volo (Terminate); con l'Advanced Failsafe nella build decidono AFS_ENABLE e AFS_TERM_ACTION (da verificare al banco)"
    );
}

#[test]
fn ekf_althold_falls_back_to_land() {
    let t = action_text("FS_EKF_ACTION", 2.0).expect("testo");
    assert_eq!(
        t,
        "passa ad AltHold se il modo in uso richiede la posizione; con il joypad perso, o se AltHold non entra, atterra (Land)"
    );
}

/// Ogni valore dei metadati con la parola dell'azione del firmware
/// (`FailsafeAction`, `FS_THR_Action`, `FS_GCS_Action`, `FS_EKF_Action`,
/// `AC_Fence::Action` su ArduPilot master).
#[test]
fn every_action_text_is_the_firmware_action() {
    let expect: &[(&str, &[(i32, &str)])] = &[
        (
            "FS_THR_ENABLE",
            &[
                (0, "non fa niente"),
                (1, "(RTL)"),
                (2, "come RTL"),
                (3, "atterra (Land)"),
                (4, "(SmartRTL); se non può, rientra"),
                (5, "(SmartRTL); se non può, atterra"),
                (6, "DO_LAND_START"),
                (7, "(Brake)"),
            ],
        ),
        (
            "FS_GCS_ENABLE",
            &[
                (0, "non fa niente"),
                (1, "(RTL)"),
                (2, "come RTL"),
                (3, "(SmartRTL); se non può, rientra"),
                (4, "(SmartRTL); se non può, atterra"),
                (5, "atterra (Land)"),
                (6, "DO_LAND_START"),
                (7, "(Brake)"),
            ],
        ),
        (
            "BATT_FS_LOW_ACT",
            &[
                (0, "avvisa soltanto"),
                (1, "atterra (Land)"),
                (2, "(RTL)"),
                (3, "(SmartRTL); se non può, rientra"),
                (4, "(SmartRTL); se non può, atterra"),
                (5, "(Terminate)"),
                (6, "DO_LAND_START"),
                (7, "(Brake)"),
            ],
        ),
        (
            "FS_EKF_ACTION",
            &[
                (0, "segnala soltanto"),
                (1, "atterra (Land) se il modo"),
                (2, "AltHold"),
                (3, "da qualunque modo"),
            ],
        ),
        (
            "FENCE_ACTION",
            &[
                (0, "segnala soltanto"),
                (1, "(RTL)"),
                (2, "atterra (Land)"),
                (3, "(SmartRTL); se non può, rientra"),
                (4, "(Brake)"),
                (5, "(SmartRTL); se non può, atterra"),
            ],
        ),
        (
            "FS_CRASH_CHECK",
            &[(0, "non fa niente"), (1, "spegne i motori")],
        ),
    ];
    for (name, values) in expect {
        for (v, word) in *values {
            let t = action_text(name, *v as f32).unwrap_or_default();
            assert!(t.starts_with(word) || t.contains(word), "{name} = {v}: {t}");
        }
    }
    assert_eq!(
        action_text("BATT_FS_CRT_ACT", 5.0),
        action_text("BATT_FS_LOW_ACT", 5.0)
    );
}
