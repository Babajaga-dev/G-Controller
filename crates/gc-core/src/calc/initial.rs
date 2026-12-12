//! I parametri iniziali del pezzo 8: le formule dell'Initial Tune di Mission
//! Planner (`ConfigInitialParams.cs`, `calc_values`), con gli stessi
//! arrotondamenti. Senza stato e senza I/O.
//!
//! Esclusi di proposito (decisioni 3 e 4 del piano della Configurazione):
//! batteria e recinto (pezzi 6 e 7), le soglie di Mission Planner e
//! `ACRO_YAW_P`, che nel firmware 4.8 non esiste più.

use std::fmt;

use crate::profile::Airframe;
use crate::text::it_num;

/// La fonte delle formule.
pub const SOURCE: &str = "Mission Planner, Initial Parameter Setup (ConfigInitialParams.cs)";

/// L'elica più piccola per cui tutti i valori che dipendono dall'elica (EXPO,
/// filtro del giroscopio, filtri dei giri, accelerazioni) stanno dentro gli
/// intervalli dei metadati 4.8, in pollici. Il limite vero è a 4,06": sotto,
/// `ATC_ACC_R_MAX`/`ATC_ACC_P_MAX` superano 1800 °/s² e i filtri dei giri i
/// 50 Hz; 4,1 è il primo valore tondo sopra. La prova `small_props_stay_in_range`
/// lo verifica contro `apm.pdef.json`.
pub const MIN_PROP_IN: f32 = 4.1;

/// Un parametro calcolato.
#[derive(Debug, Clone, PartialEq)]
pub struct InitialValue {
    pub param: &'static str,
    pub value: f32,
    /// La formula in italiano, per la pagina.
    pub rule: &'static str,
    /// Il pezzo lo giudica. `MOT_THST_HOVER` no: è un valore di partenza che
    /// la scheda impara in volo.
    pub judged: bool,
}

/// Perché il calcolo non si può fare: un profilo scritto a mano.
#[derive(Debug, Clone, PartialEq)]
pub enum InitialError {
    /// Il diametro dell'elica non è un numero maggiore di zero.
    BadProp,
    /// L'elica è sotto `MIN_PROP_IN`: il calcolo darebbe valori fuori dagli
    /// intervalli del firmware (accelerazioni oltre 1800 °/s², filtri oltre 50 Hz).
    PropTooSmall,
    /// La batteria non ha celle.
    NoCells,
}

impl fmt::Display for InitialError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            InitialError::BadProp => {
                f.write_str("il diametro dell'elica del profilo non è maggiore di zero")
            }
            InitialError::PropTooSmall => write!(
                f,
                "l'elica del profilo è sotto {} pollici: sotto questa misura il calcolo \
                 dà valori fuori dagli intervalli del firmware",
                it_num(MIN_PROP_IN)
            ),
            InitialError::NoCells => f.write_str("la batteria del profilo non ha celle"),
        }
    }
}

impl std::error::Error for InitialError {}

/// `Math.Round(x, 2)` di C#: sui mezzi esatti al pari.
fn round_2(x: f64) -> f64 {
    (x * 100.0).round_ties_even() / 100.0
}

/// `RoundTo(value, -2)` di Mission Planner: alle centinaia.
fn round_hundreds(value: f64) -> f64 {
    let shifted = value + 50.0;
    (shifted - shifted % 100.0).round_ties_even()
}

/// I parametri iniziali per `a`, nell'ordine della tabella delle formule.
pub fn compute(a: &Airframe) -> Result<Vec<InitialValue>, InitialError> {
    if !a.prop_in.is_finite() || a.prop_in <= 0.0 {
        return Err(InitialError::BadProp);
    }
    if a.prop_in < MIN_PROP_IN {
        return Err(InitialError::PropTooSmall);
    }
    if a.cells == 0 {
        return Err(InitialError::NoCells);
    }
    Ok(values(f64::from(a.prop_in)))
}

/// I valori per un'elica di `p` pollici, senza i controlli di `compute`.
fn values(p: f64) -> Vec<InitialValue> {
    let expo = round_2(0.15686 * p.ln() + 0.23693).min(0.80);
    let gyro = (289.22 * p.powf(-0.838)).round_ties_even().max(20.0);
    let filter = (gyro / 2.0).max(10.0);
    let accel_rp =
        round_hundreds(-2.613267 * p.powi(3) + 343.39216 * p * p - 15083.7121 * p + 235771.0)
            .max(10000.0)
            / 100.0;
    let accel_y = round_hundreds(-900.0 * p + 36000.0).max(8000.0) / 100.0;

    const RATE_FILTER: &str = "max(10; filtro del giroscopio / 2)";
    const ACCEL_RP: &str = "max(10000; −2,613267 × elica³ + 343,39216 × elica² − 15083,7121 × elica + 235771, arrotondato alle centinaia) / 100";
    let judged = |param, value: f64, rule| InitialValue {
        param,
        value: value as f32,
        rule,
        judged: true,
    };
    vec![
        judged(
            "MOT_THST_EXPO",
            expo,
            "min(0,15686 × ln(elica) + 0,23693, arrotondato a due decimali; 0,80)",
        ),
        judged(
            "INS_GYRO_FILTER",
            gyro,
            "max(20; 289,22 × elica^−0,838, arrotondato all'intero)",
        ),
        judged("ATC_RAT_RLL_FLTD", filter, RATE_FILTER),
        judged("ATC_RAT_RLL_FLTT", filter, RATE_FILTER),
        judged("ATC_RAT_PIT_FLTD", filter, RATE_FILTER),
        judged("ATC_RAT_PIT_FLTT", filter, RATE_FILTER),
        judged("ATC_RAT_YAW_FLTT", filter, RATE_FILTER),
        judged("ATC_RAT_RLL_FLTE", 0.0, "sempre 0"),
        judged("ATC_RAT_PIT_FLTE", 0.0, "sempre 0"),
        judged("ATC_RAT_YAW_FLTD", 0.0, "sempre 0"),
        judged("ATC_RAT_YAW_FLTE", 2.0, "sempre 2"),
        judged("ATC_ACC_R_MAX", accel_rp, ACCEL_RP),
        judged("ATC_ACC_P_MAX", accel_rp, ACCEL_RP),
        judged(
            "ATC_ACC_Y_MAX",
            accel_y,
            "max(8000; −900 × elica + 36000, arrotondato alle centinaia) / 100",
        ),
        judged("INS_ACCEL_FILTER", 10.0, "sempre 10"),
        judged("ATC_THR_MIX_MAN", 0.1, "sempre 0,1"),
        InitialValue {
            param: "MOT_THST_HOVER",
            value: 0.2,
            rule: "sempre 0,2: valore di partenza, la scheda lo impara in volo",
            judged: false,
        },
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::profile::Chemistry;

    fn airframe(prop_in: f32, cells: u8) -> Airframe {
        Airframe {
            prop_in,
            cells,
            chemistry: Chemistry::LiPo,
            source: String::new(),
        }
    }

    fn value(list: &[InitialValue], name: &str) -> f32 {
        list.iter()
            .find(|v| v.param == name)
            .unwrap_or_else(|| panic!("{name} manca"))
            .value
    }

    #[test]
    fn ten_inch_three_cell_lipo() {
        let list = compute(&airframe(10.0, 3)).unwrap();
        let expected: [(&str, f32); 17] = [
            ("MOT_THST_EXPO", 0.60),
            ("INS_GYRO_FILTER", 42.0),
            ("ATC_RAT_RLL_FLTD", 21.0),
            ("ATC_RAT_RLL_FLTT", 21.0),
            ("ATC_RAT_PIT_FLTD", 21.0),
            ("ATC_RAT_PIT_FLTT", 21.0),
            ("ATC_RAT_YAW_FLTT", 21.0),
            ("ATC_RAT_RLL_FLTE", 0.0),
            ("ATC_RAT_PIT_FLTE", 0.0),
            ("ATC_RAT_YAW_FLTD", 0.0),
            ("ATC_RAT_YAW_FLTE", 2.0),
            ("ATC_ACC_R_MAX", 1167.0),
            ("ATC_ACC_P_MAX", 1167.0),
            ("ATC_ACC_Y_MAX", 270.0),
            ("INS_ACCEL_FILTER", 10.0),
            ("ATC_THR_MIX_MAN", 0.1),
            ("MOT_THST_HOVER", 0.2),
        ];
        let names: Vec<&str> = list.iter().map(|v| v.param).collect();
        let wanted: Vec<&str> = expected.iter().map(|(n, _)| *n).collect();
        assert_eq!(names, wanted, "nomi e ordine");
        for (name, v) in expected {
            assert_eq!(value(&list, name), v, "{name}");
        }
        // Solo MOT_THST_HOVER non si giudica; ogni voce ha la sua formula.
        for v in &list {
            assert_eq!(v.judged, v.param != "MOT_THST_HOVER", "{}", v.param);
            assert!(!v.rule.is_empty(), "{}", v.param);
        }
    }

    #[test]
    fn five_inch() {
        let list = compute(&airframe(5.0, 4)).unwrap();
        assert_eq!(value(&list, "MOT_THST_EXPO"), 0.49);
        assert_eq!(value(&list, "INS_GYRO_FILTER"), 75.0);
        // 75 / 2: la metà non si arrotonda.
        assert_eq!(value(&list, "ATC_RAT_RLL_FLTD"), 37.5);
    }

    #[test]
    fn thirty_inch_clamps() {
        let list = compute(&airframe(30.0, 6)).unwrap();
        assert_eq!(value(&list, "INS_GYRO_FILTER"), 20.0);
        assert_eq!(value(&list, "ATC_RAT_PIT_FLTT"), 10.0);
        assert_eq!(value(&list, "MOT_THST_EXPO"), 0.77);
        assert_eq!(value(&list, "ATC_ACC_Y_MAX"), 90.0);
        assert_eq!(value(&list, "ATC_ACC_P_MAX"), 218.0);
    }

    #[test]
    fn forty_inch_clamps() {
        let list = compute(&airframe(40.0, 6)).unwrap();
        // La formula darebbe 0,82: il limite è 0,80.
        assert_eq!(value(&list, "MOT_THST_EXPO"), 0.80);
        // −900 × 40 + 36000 = 0: vale il minimo di 8000 (80 °/s²).
        assert_eq!(value(&list, "ATC_ACC_Y_MAX"), 80.0);
    }

    #[test]
    fn no_battery_or_acro_yaw() {
        let list = compute(&airframe(10.0, 3)).unwrap();
        for v in &list {
            for prefix in ["BATT_", "MOT_BAT_", "FENCE_", "ACRO_"] {
                assert!(!v.param.starts_with(prefix), "{}", v.param);
            }
        }
    }

    #[test]
    fn bad_inputs() {
        assert_eq!(compute(&airframe(0.0, 3)), Err(InitialError::BadProp));
        assert_eq!(compute(&airframe(-5.0, 3)), Err(InitialError::BadProp));
        assert_eq!(compute(&airframe(f32::NAN, 3)), Err(InitialError::BadProp));
        assert_eq!(
            compute(&airframe(f32::INFINITY, 3)),
            Err(InitialError::BadProp)
        );
        assert_eq!(
            compute(&airframe(0.001, 3)),
            Err(InitialError::PropTooSmall)
        );
        assert_eq!(compute(&airframe(4.09, 3)), Err(InitialError::PropTooSmall));
        assert!(compute(&airframe(4.1, 3)).is_ok());
        assert_eq!(
            InitialError::PropTooSmall.to_string(),
            "l'elica del profilo è sotto 4,1 pollici: sotto questa misura il calcolo \
             dà valori fuori dagli intervalli del firmware"
        );
        assert_eq!(compute(&airframe(10.0, 0)), Err(InitialError::NoCells));
        assert_eq!(
            InitialError::NoCells.to_string(),
            "la batteria del profilo non ha celle"
        );
    }

    /// Le voci che dipendono dall'elica.
    const PROP_DEPENDENT: [&str; 10] = [
        "MOT_THST_EXPO",
        "INS_GYRO_FILTER",
        "ATC_RAT_RLL_FLTD",
        "ATC_RAT_RLL_FLTT",
        "ATC_RAT_PIT_FLTD",
        "ATC_RAT_PIT_FLTT",
        "ATC_RAT_YAW_FLTT",
        "ATC_ACC_R_MAX",
        "ATC_ACC_P_MAX",
        "ATC_ACC_Y_MAX",
    ];

    /// Le voci del calcolo il cui valore sta fuori dall'intervallo dei metadati:
    /// quelle dei filtri dell'errore, che i metadati danno a 5–50 Hz perché
    /// vengono dal ramo elicottero (`AC_AttitudeControl_Heli`) mentre Mission
    /// Planner scrive 0 e 2.
    const FLTE_OUT_OF_RANGE: [&str; 3] =
        ["ATC_RAT_RLL_FLTE", "ATC_RAT_PIT_FLTE", "ATC_RAT_YAW_FLTE"];

    /// I nomi di `names` il cui valore in `list` sta fuori dall'intervallo dei
    /// metadati.
    fn outside_range(list: &[InitialValue], names: &[&'static str]) -> Vec<&'static str> {
        let db = crate::params::meta::MetaDb::embedded();
        names
            .iter()
            .filter(|name| {
                let (low, high) = db
                    .get(name)
                    .and_then(|m| m.range)
                    .unwrap_or_else(|| panic!("{name}: intervallo mancante nei metadati"));
                let v = f64::from(value(list, name));
                !(low..=high).contains(&v)
            })
            .copied()
            .collect()
    }

    /// Da `MIN_PROP_IN` in su ogni valore che dipende dall'elica sta nel suo
    /// intervallo dei metadati (sotto, `bad_inputs` rifiuta il calcolo).
    #[test]
    fn small_props_stay_in_range() {
        let mut p = MIN_PROP_IN;
        while p <= 40.0 {
            let list = compute(&airframe(p, 3)).unwrap();
            assert_eq!(
                outside_range(&list, &PROP_DEPENDENT),
                Vec::<&str>::new(),
                "elica {p}"
            );
            p += 0.1;
        }
    }

    /// Il limite non è più alto del necessario: a 4,05" (appena sotto il limite
    /// vero, 4,06") qualcosa esce davvero dall'intervallo, a 4,07" no. Il calcolo
    /// si fa senza i controlli di `compute`, che sotto `MIN_PROP_IN` lo rifiutano.
    #[test]
    fn the_prop_limit_is_tight() {
        assert!(!outside_range(&values(4.0), &PROP_DEPENDENT).is_empty());
        assert!(!outside_range(&values(4.05), &PROP_DEPENDENT).is_empty());
        assert!(outside_range(&values(4.07), &PROP_DEPENDENT).is_empty());
        // E il limite scelto sta subito sopra: 4,2" si calcola, 4,07" no.
        assert!(compute(&airframe(4.2, 3)).is_ok());
        assert!(compute(&airframe(4.07, 3)).is_err());
    }

    /// I soli valori del calcolo fuori intervallo, a ogni elica ammessa, sono i
    /// tre filtri dell'errore: il resto sta sempre dentro.
    #[test]
    fn only_the_error_filters_leave_the_metadata_range() {
        let mut p = MIN_PROP_IN;
        while p <= 40.0 {
            let list = compute(&airframe(p, 3)).unwrap();
            let names: Vec<&'static str> = list.iter().map(|v| v.param).collect();
            assert_eq!(
                outside_range(&list, &names),
                FLTE_OUT_OF_RANGE.to_vec(),
                "elica {p}"
            );
            p += 0.1;
        }
    }

    #[test]
    fn rounding_follows_csharp() {
        // Math.Round(0,625; 2) = 0,62 e Math.Round(0,875; 2) = 0,88: al pari sui mezzi.
        assert_eq!(round_2(0.625), 0.62);
        assert_eq!(round_2(0.875), 0.88);
        // RoundTo(x, −2): 150 sale a 200, 149,9 scende a 100.
        assert_eq!(round_hundreds(150.0), 200.0);
        assert_eq!(round_hundreds(149.9), 100.0);
    }
}
