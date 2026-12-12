//! Il profilo della scheda contro i metadati di ArduCopter incorporati: ogni valore
//! consigliato deve essere un valore che il firmware conosce, e il suo testo non
//! deve dargli il nome di un altro valore.

use gc_core::params::meta::{MetaDb, ParamMeta};
use gc_core::profile::{Profile, Recommended};

/// Consigliati fuori dall'intervallo dei metadati per scelta, con il motivo.
const OUTSIDE_RANGE_ON_PURPOSE: &[&str] = &[
    // 1600 Hz contro 50-490: nessun servo sul PCA9685, il chip va al massimo
    // (1587 Hz reali) con gli ESC OneShot125 (Prestazioni_FC_RPi3.md §4, 29/11).
    "RC_SPEED",
];

/// `true` se `phrase` compare in `text` come parole intere.
fn names(text: &str, phrase: &str) -> bool {
    let is_word = |c: Option<char>| c.is_some_and(|c| c.is_alphanumeric());
    text.match_indices(phrase).any(|(at, _)| {
        let before = text[..at].chars().next_back();
        let after = text[at + phrase.len()..].chars().next();
        !is_word(before) && !is_word(after)
    })
}

/// Quello che non va in un consigliato, rispetto ai suoi metadati.
fn problems(rec: &Recommended, meta: Option<&ParamMeta>) -> Vec<String> {
    let Some(meta) = meta else {
        return vec![format!("{}: non è nei metadati", rec.param)];
    };
    let value = f64::from(rec.value);
    let mut out = Vec::new();
    // Con un intervallo i valori dei metadati sono suggerimenti (GPS1_RATE_MS: 50-200,
    // con 100, 125 e 200 nominati): vale l'intervallo. Senza, sono gli unici codici.
    let listed = meta.values.iter().find(|(v, _)| *v == value);
    if listed.is_none() && !meta.values.is_empty() && meta.range.is_none() {
        out.push(format!(
            "{} {}: non è tra i valori dei metadati",
            rec.param, rec.value
        ));
    }
    // Il testo non deve dare al valore il nome di un altro valore.
    if let Some((_, label)) = listed {
        for (other, other_label) in &meta.values {
            if *other != value && other_label != label && names(&rec.why, other_label) {
                out.push(format!(
                    "{} {} ({label}): il testo «{}» nomina «{other_label}», che è il valore {other}",
                    rec.param, rec.value, rec.why
                ));
            }
        }
    }
    if let Some((low, high)) = meta.range {
        let outside = value < low || value > high;
        if outside && !OUTSIDE_RANGE_ON_PURPOSE.contains(&rec.param.as_str()) {
            out.push(format!(
                "{} {}: fuori da {low}-{high}",
                rec.param, rec.value
            ));
        }
    }
    out
}

fn all_problems(profile: &Profile) -> Vec<String> {
    let meta = MetaDb::embedded();
    profile
        .recommended
        .iter()
        .flat_map(|rec| problems(rec, meta.get(&rec.param)))
        .collect()
}

#[test]
fn recommended_values_match_the_metadata() {
    let found = all_problems(&Profile::embedded());
    assert!(found.is_empty(), "{found:#?}");
}

/// I nomi del profilo sono quelli della scheda (ArduCopter V4.8.0-dev):
/// ognuno è nell'elenco che la scheda ha mandato (il file del 18/11 della
/// baseline del finto), non solo nei metadati. Un nome rinominato su master
/// (per esempio le unità SI, `_M`, `_MS`) e scritto alla vecchia qui non
/// passa.
#[test]
fn recommended_names_are_in_the_board_list() {
    let board: Vec<String> = gc_core::sim::baseline_params()
        .into_iter()
        .map(|(name, _)| name)
        .collect();
    let missing: Vec<String> = Profile::embedded()
        .recommended
        .into_iter()
        .map(|rec| rec.param)
        .filter(|name| !board.contains(name))
        .collect();
    assert!(missing.is_empty(), "{missing:?}");
}

#[test]
fn the_exceptions_are_really_outside_the_range() {
    let profile = Profile::embedded();
    let meta = MetaDb::embedded();
    for name in OUTSIDE_RANGE_ON_PURPOSE {
        let rec = profile
            .recommended
            .iter()
            .find(|r| r.param == *name)
            .unwrap();
        let (low, high) = meta.get(name).and_then(|m| m.range).unwrap();
        let value = f64::from(rec.value);
        assert!(
            value < low || value > high,
            "{name}: l'eccezione non serve più"
        );
    }
}

#[test]
fn the_old_profile_mistakes_are_caught() {
    let mut profile = Profile::embedded();
    let pwm = profile
        .recommended
        .iter_mut()
        .find(|r| r.param == "MOT_PWM_TYPE")
        .unwrap();
    // Il testo di prima: 2 è OneShot125, DShot300 è 5.
    pwm.why = "Uscite ESC DShot300".into();
    let mut gyro = profile
        .recommended
        .iter()
        .find(|r| r.param == "INS_GYRO_RATE")
        .unwrap()
        .clone();
    gyro.value = 7.0;
    profile.recommended.push(gyro);
    let mut speed = profile
        .recommended
        .iter()
        .find(|r| r.param == "GPS1_RATE_MS")
        .unwrap()
        .clone();
    speed.value = 20.0;
    profile.recommended.push(speed);
    let mut unknown = profile.recommended[0].clone();
    unknown.param = "AHRS_ORIENTAZIONE".into();
    profile.recommended.push(unknown);
    let found = all_problems(&profile);
    let expected = [
        "MOT_PWM_TYPE 2 (OneShot125): il testo «Uscite ESC DShot300» nomina «DShot300», che è il valore 5",
        "INS_GYRO_RATE 7: non è tra i valori dei metadati",
        "GPS1_RATE_MS 20: fuori da 50-200",
        "AHRS_ORIENTAZIONE: non è nei metadati",
    ];
    assert_eq!(found, expected);
}

#[test]
fn whole_words_only() {
    assert!(names("Configurazione a X (F450)", "X"));
    assert!(!names("Uscite ESC", "ESC2"));
    assert!(!names("Yaw180: freccia", "Yaw18"));
    assert!(names("rientro (RTL), Land", "Land"));
}

/// Ogni nome dei gruppi del profilo e dei consigliati esiste nei metadati: un
/// nome scritto male non filtra niente in silenzio.
#[test]
fn every_group_and_recommended_name_is_in_the_metadata() {
    let profile = Profile::embedded();
    let meta = MetaDb::embedded();
    let unknown: Vec<String> = profile
        .groups
        .iter()
        .flat_map(|g| g.params.iter().map(move |p| (g.name.as_str(), p)))
        .filter(|(_, p)| meta.get(p).is_none())
        .map(|(g, p)| format!("{g}: {p}"))
        .chain(
            profile
                .recommended
                .iter()
                .filter(|r| meta.get(&r.param).is_none())
                .map(|r| format!("consigliato: {}", r.param)),
        )
        .collect();
    assert!(unknown.is_empty(), "{unknown:#?}");
    for name in [
        "Telaio e verso",
        "Failsafe",
        "Parametri iniziali",
        "Filtro notch",
    ] {
        let group = profile.groups.iter().find(|g| g.name == name);
        assert!(group.is_some_and(|g| !g.params.is_empty()), "{name}");
    }
    let failsafe_piece = profile.pieces.iter().find(|p| p.id == "failsafe").unwrap();
    let failsafe_group = profile
        .groups
        .iter()
        .find(|g| g.name == "Failsafe")
        .unwrap();
    for name in &failsafe_piece.params {
        assert!(
            failsafe_group.params.contains(name),
            "Failsafe senza {name}"
        );
    }
    for group in &profile.groups {
        let mut seen = std::collections::HashSet::new();
        for name in &group.params {
            assert!(seen.insert(name), "{}: {name} due volte", group.name);
        }
    }
}

/// Il recinto ha i suoi consigliati, da verificare, ma nessun pezzo lo giudica:
/// il pannello li propone, lo stato del pezzo «Failsafe» non ne dipende.
#[test]
fn fence_is_recommended_but_not_judged() {
    let profile = Profile::embedded();
    for (name, value) in [
        ("FENCE_ENABLE", 1.0),
        ("FENCE_TYPE", 7.0),
        ("FENCE_ACTION", 3.0),
        ("FENCE_ALT_MAX", 120.0),
        ("FENCE_RADIUS", 150.0),
    ] {
        let rec = profile.recommended_for(name).unwrap();
        assert_eq!(rec.value, value, "{name}");
        assert!(rec.verify, "{name}");
        assert!(
            rec.source
                .starts_with("Mission Planner, impostazioni suggerite (ConfigInitialParams.cs)"),
            "{name}"
        );
        assert!(
            profile
                .pieces
                .iter()
                .all(|p| !p.params.iter().any(|n| n == name)),
            "{name} è nei params di un pezzo"
        );
    }
}
