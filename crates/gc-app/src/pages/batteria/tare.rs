//! I calcoli della taratura col multimetro (prove 4.2 e 4.3 del piano): dal
//! valore del multimetro e dalla media della scheda ai moltiplicatori nuovi,
//! con il motivo a parole di ogni cosa che manca o non torna. Niente qui
//! disegna o scrive: il calcolo è di `gc_core::calc::battery`, qui si decide
//! che cosa passargli e che cosa dire.

use gc_core::calc::battery::{amp_scale, amp_two_point, volt_mult, Mean};
use gc_core::config::{hold_words, Hold};
use gc_core::text::it_num;

/// I valori che il multimetro può dare sui pad della batteria, in volt.
/// È una tolleranza della pagina, non un fatto della scheda: un valore fuori è
/// quasi certamente un errore di battitura o di scala del multimetro. Il
/// minimo è lo stesso `MIN_BOARD_V` che il calcolo del core chiede alla
/// lettura della scheda.
pub const VOLT_RANGE: (f32, f32) = (1.0, 60.0);
/// Le correnti che il multimetro può dare in serie, in ampere. Tolleranza
/// della pagina, non un fatto della scheda: oltre è quasi certamente un errore
/// di battitura o di scala del multimetro.
pub const AMP_RANGE: (f32, f32) = (0.0, 100.0);
/// Di quanto il moltiplicatore nuovo può discostarsi dal vecchio prima che la
/// pagina consigli di rifare la misura (consiglio, non blocco).
pub const BIG_CHANGE: f32 = 0.3;

/// Un punto di taratura: la media presa e il valore scritto dal multimetro.
#[derive(Debug, Clone, Default)]
pub struct Point {
    pub taken: Option<Mean>,
    pub meter: String,
}

impl Point {
    pub fn is_empty(&self) -> bool {
        self.taken.is_none() && self.meter.trim().is_empty()
    }
}

/// Il valore scritto nel campo del multimetro: virgola o punto per i decimali.
/// `Ok(None)` se il campo è vuoto (mai un calcolo con un campo vuoto), `Err`
/// con il motivo a parole se non è un numero o è fuori dall'intervallo
/// sensato `range`.
pub fn parse_meter(text: &str, unit: &str, range: (f32, f32)) -> Result<Option<f32>, String> {
    let clean = text.trim().replace(',', ".").replace('−', "-");
    if clean.is_empty() {
        return Ok(None);
    }
    let value: f32 = clean
        .parse()
        .ok()
        .filter(|v: &f32| v.is_finite())
        .ok_or_else(|| {
            format!(
                "«{}» non è un numero: scrivilo con la virgola o il punto, per esempio 12,02",
                text.trim()
            )
        })?;
    if value < range.0 || value > range.1 {
        return Err(format!(
            "{} {unit} è fuori dall'intervallo sensato, da {} a {} {unit}: controlla la misura \
             del multimetro",
            it_num(value),
            it_num(range.0),
            it_num(range.1)
        ));
    }
    Ok(Some(value))
}

/// Un numero con `decimals` cifre, all'italiana.
pub fn digits(v: f32, decimals: i32) -> String {
    let k = 10f32.powi(decimals);
    it_num((v * k).round() / k)
}

/// Il valore che la scheda riceve: quattro cifre decimali bastano (il
/// moltiplicatore è un float, l'errore è sotto 0,01 %).
fn written(v: f32) -> f32 {
    (v * 10_000.0).round() / 10_000.0
}

/// Quello che il calcolo di una taratura dà in un giro.
#[derive(Debug, Clone, PartialEq)]
pub enum Calc {
    /// Manca ancora qualcosa: che cosa, a parole.
    Waiting(String),
    /// Non si può calcolare con queste letture: il perché a parole.
    Failed(String),
    Ready(Ready),
}

#[derive(Debug, Clone, PartialEq)]
pub struct Ready {
    /// I valori da proporre ai Parametri.
    pub edits: Vec<(&'static str, f32)>,
    /// La formula con i numeri.
    pub formula: String,
    /// Un consiglio sul risultato, mai un blocco.
    pub advice: Option<String>,
}

impl Calc {
    pub fn ready(&self) -> Option<&Ready> {
        match self {
            Calc::Ready(r) => Some(r),
            _ => None,
        }
    }
}

/// Il valore di prima di un parametro, o «NOME non letto» e simili.
fn old_value(name: &str, old: Result<f32, Hold>) -> Result<f32, Calc> {
    old.map_err(|h| Calc::Waiting(format!("{name} {} sulla scheda", hold_words(h, false))))
}

/// Il campo del multimetro dice da sé che cosa non va: il calcolo aspetta.
const BAD_METER: &str = "correggi il valore del multimetro";

const STOPPED: &str = "la lettura della scheda si è fermata: aspetta che riprenda";

/// Il consiglio se il valore nuovo si discosta molto dal vecchio. Con due punti
/// guarda solo `BATT_AMP_PERVLT`: `BATT_AMP_OFFSET` è spesso 0, e senza una
/// scala nota di quel parametro un cambio relativo non direbbe niente.
fn big_change(name: &str, old: f32, new: f32) -> Option<String> {
    let change = (new / old - 1.0).abs();
    (change > BIG_CHANGE).then(|| {
        format!(
            "{name} cambia del {} %: controlla il multimetro e i collegamenti prima di proporlo",
            digits(change * 100.0, 0)
        )
    })
}

/// La taratura della tensione (prova 4.2): `old` è `BATT_VOLT_MULT` della
/// scheda, `taken` la media presa, `meter` il campo del multimetro.
pub fn volt_calc(fresh: bool, old: Result<f32, Hold>, taken: Option<&Mean>, meter: &str) -> Calc {
    if !fresh {
        return Calc::Waiting(STOPPED.to_string());
    }
    let old = match old_value("BATT_VOLT_MULT", old) {
        Ok(v) => v,
        Err(wait) => return wait,
    };
    let Some(taken) = taken else {
        return Calc::Waiting("prendi la media della scheda".to_string());
    };
    let meter = match parse_meter(meter, "V", VOLT_RANGE) {
        Ok(Some(v)) => v,
        Ok(None) => return Calc::Waiting("scrivi il valore del multimetro".to_string()),
        Err(_) => return Calc::Waiting(BAD_METER.to_string()),
    };
    match volt_mult(old, taken.value, meter) {
        Ok(new) => Calc::Ready(Ready {
            edits: vec![("BATT_VOLT_MULT", written(new))],
            formula: format!(
                "BATT_VOLT_MULT nuovo = vecchio × multimetro ÷ scheda = {} × {} ÷ {} = {}",
                digits(old, 3),
                digits(meter, 3),
                digits(taken.value, 3),
                digits(new, 3)
            ),
            advice: big_change("BATT_VOLT_MULT", old, new),
        }),
        Err(e) => Calc::Failed(e.to_string()),
    }
}

/// La taratura della corrente (prova 4.3): `k` e `off` sono `BATT_AMP_PERVLT`
/// e `BATT_AMP_OFFSET` della scheda. Con il solo punto 1 cambia
/// `BATT_AMP_PERVLT`; con il punto 2 preso, anche `BATT_AMP_OFFSET`.
pub fn amp_calc(
    fresh: bool,
    k: Result<f32, Hold>,
    off: Result<f32, Hold>,
    p1: &Point,
    p2: &Point,
) -> Calc {
    if !fresh {
        return Calc::Waiting(STOPPED.to_string());
    }
    let (k, off) = match (
        old_value("BATT_AMP_PERVLT", k),
        old_value("BATT_AMP_OFFSET", off),
    ) {
        (Ok(k), Ok(off)) => (k, off),
        (Err(wait), _) | (_, Err(wait)) => return wait,
    };
    let Some(m1) = &p1.taken else {
        return Calc::Waiting("prendi la media della scheda nel punto 1".to_string());
    };
    let meter1 = match parse_meter(&p1.meter, "A", AMP_RANGE) {
        Ok(Some(v)) => v,
        Ok(None) => {
            return Calc::Waiting("scrivi il valore del multimetro nel punto 1".to_string())
        }
        Err(_) => return Calc::Waiting(format!("{BAD_METER} (punto 1)")),
    };
    let Some(m2) = &p2.taken else {
        return match amp_scale(k, off, m1.value, meter1) {
            Ok(new) => Calc::Ready(Ready {
                edits: vec![("BATT_AMP_PERVLT", written(new))],
                formula: format!(
                    "BATT_AMP_PERVLT nuovo = vecchio × multimetro ÷ scheda = {} × {} ÷ {} = {}",
                    digits(k, 3),
                    digits(meter1, 3),
                    digits(m1.value, 3),
                    digits(new, 3)
                ),
                advice: big_change("BATT_AMP_PERVLT", k, new),
            }),
            Err(e) => Calc::Failed(e.to_string()),
        };
    };
    let meter2 = match parse_meter(&p2.meter, "A", AMP_RANGE) {
        Ok(Some(v)) => v,
        Ok(None) => {
            return Calc::Waiting(
                "scrivi il valore del multimetro nel punto 2, o togli il punto 2".to_string(),
            )
        }
        Err(_) => return Calc::Waiting(format!("{BAD_METER} (punto 2)")),
    };
    match amp_two_point(k, off, (m1.value, meter1), (m2.value, meter2)) {
        Ok((new_k, new_off)) => Calc::Ready(Ready {
            edits: vec![
                ("BATT_AMP_PERVLT", written(new_k)),
                ("BATT_AMP_OFFSET", written(new_off)),
            ],
            formula: format!(
                "La retta per i due punti (scheda → multimetro): {} → {} A e {} → {} A, con \
                 BATT_AMP_PERVLT {} e BATT_AMP_OFFSET {} di adesso: nuovo BATT_AMP_PERVLT {}, \
                 nuovo BATT_AMP_OFFSET {}",
                digits(m1.value, 3),
                digits(meter1, 3),
                digits(m2.value, 3),
                digits(meter2, 3),
                digits(k, 3),
                digits(off, 4),
                digits(new_k, 3),
                digits(new_off, 4)
            ),
            advice: big_change("BATT_AMP_PERVLT", k, new_k),
        }),
        Err(e) => Calc::Failed(e.to_string()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn mean(value: f32) -> Mean {
        Mean {
            value,
            spread: 0.02,
            samples: 10,
        }
    }

    fn point(board: f32, meter: &str) -> Point {
        Point {
            taken: Some(mean(board)),
            meter: meter.to_string(),
        }
    }

    #[test]
    fn the_meter_field_takes_comma_or_dot_and_never_an_empty_field() {
        assert_eq!(parse_meter("12,02", "V", VOLT_RANGE), Ok(Some(12.02)));
        assert_eq!(parse_meter(" 12.02 ", "V", VOLT_RANGE), Ok(Some(12.02)));
        assert_eq!(parse_meter("", "V", VOLT_RANGE), Ok(None));
        assert_eq!(parse_meter(&" ".repeat(3), "V", VOLT_RANGE), Ok(None));
        for bad in ["abc", "12,0,2", "inf", "NaN", "12 V"] {
            let why = parse_meter(bad, "V", VOLT_RANGE).unwrap_err();
            assert!(why.contains("non è un numero"), "{bad}: {why}");
        }
        let why = parse_meter("1202", "V", VOLT_RANGE).unwrap_err();
        assert!(
            why.contains("fuori dall'intervallo sensato, da 1 a 60 V"),
            "{why}"
        );
        assert!(parse_meter("0,5", "V", VOLT_RANGE).is_err());
        assert_eq!(parse_meter("0", "A", AMP_RANGE), Ok(Some(0.0)));
        assert!(parse_meter("−1", "A", AMP_RANGE).is_err());
    }

    #[test]
    fn the_voltage_calc_says_what_is_missing_before_it_computes() {
        let m = mean(11.9);
        let waits = |c: Calc| match c {
            Calc::Waiting(w) => w,
            other => panic!("{other:?}"),
        };
        assert!(waits(volt_calc(false, Ok(15.7), Some(&m), "12,02")).contains("si è fermata"));
        assert_eq!(
            waits(volt_calc(true, Err(Hold::NotRead), Some(&m), "12,02")),
            "BATT_VOLT_MULT non letto sulla scheda"
        );
        assert!(waits(volt_calc(true, Ok(15.7), None, "12,02")).contains("prendi la media"));
        assert!(waits(volt_calc(true, Ok(15.7), Some(&m), " ")).contains("scrivi il valore"));
        assert!(waits(volt_calc(true, Ok(15.7), Some(&m), "dodici")).contains("correggi"));
    }

    #[test]
    fn the_voltage_calc_gives_the_multiplier_and_the_core_errors_in_words() {
        let ready = volt_calc(true, Ok(15.7), Some(&mean(11.9)), "12,02");
        let r = ready.ready().expect("pronto");
        assert_eq!(r.edits.len(), 1);
        assert_eq!(r.edits[0].0, "BATT_VOLT_MULT");
        assert!((r.edits[0].1 - 15.858).abs() < 0.001, "{:?}", r.edits);
        assert!(
            r.formula.contains("15,7 × 12,02 ÷ 11,9 = 15,858"),
            "{}",
            r.formula
        );
        assert_eq!(r.advice, None);
        // Una media nulla: la parola del core.
        let Calc::Failed(why) = volt_calc(true, Ok(15.7), Some(&mean(0.2)), "12,02") else {
            panic!("doveva fallire");
        };
        assert!(why.contains("nulla o troppo piccola"), "{why}");
        // Un cambio grande è un consiglio, non un blocco.
        let big = volt_calc(true, Ok(15.7), Some(&mean(8.0)), "12,02");
        let advice = big
            .ready()
            .and_then(|r| r.advice.as_deref())
            .expect("consiglio");
        assert!(advice.contains("cambia del 50 %"), "{advice}");
    }

    #[test]
    fn the_current_calc_refuses_a_null_reading_with_the_fc_alone() {
        // La sola FC: la scheda legge circa 0,04 A (rapporto del 01/12).
        let one = amp_calc(
            true,
            Ok(27.32),
            Ok(0.0),
            &point(0.04, "8"),
            &Point::default(),
        );
        let Calc::Failed(why) = one else {
            panic!("doveva fallire")
        };
        assert!(why.contains("corrente letta dalla scheda è nulla"), "{why}");
        // Con un carico vero un punto basta, e cambia solo BATT_AMP_PERVLT.
        let ok = amp_calc(
            true,
            Ok(27.32),
            Ok(0.0),
            &point(7.95, "8"),
            &Point::default(),
        );
        let r = ok.ready().expect("pronto");
        assert_eq!(r.edits.len(), 1);
        assert_eq!(r.edits[0].0, "BATT_AMP_PERVLT");
        assert!(
            (r.edits[0].1 - 27.32 * 8.0 / 7.95).abs() < 0.001,
            "{:?}",
            r.edits
        );
    }

    #[test]
    fn two_current_points_give_the_slope_and_the_offset() {
        // Una scheda che legge 0,04 A a vuoto (multimetro 0) e 7,95 A a 8 A.
        let both = amp_calc(
            true,
            Ok(27.32),
            Ok(0.0),
            &point(0.04, "0"),
            &point(7.95, "8"),
        );
        let r = both.ready().expect("pronto");
        let names: Vec<&str> = r.edits.iter().map(|e| e.0).collect();
        assert_eq!(names, ["BATT_AMP_PERVLT", "BATT_AMP_OFFSET"]);
        assert!(r.edits[0].1 > 27.32 * 0.9 && r.edits[0].1 < 27.32 * 1.1);
        // Il punto 2 preso senza il suo valore: aspetta, non calcola.
        let half = amp_calc(
            true,
            Ok(27.32),
            Ok(0.0),
            &point(0.04, "0"),
            &Point {
                taken: Some(mean(7.95)),
                meter: String::new(),
            },
        );
        assert!(
            matches!(&half, Calc::Waiting(w) if w.contains("punto 2")),
            "{half:?}"
        );
        // Due punti con la stessa corrente della scheda: la parola del core.
        let same = amp_calc(
            true,
            Ok(27.32),
            Ok(0.0),
            &point(5.0, "5"),
            &point(5.02, "8"),
        );
        let Calc::Failed(why) = same else {
            panic!("doveva fallire")
        };
        assert!(why.contains("quasi la stessa corrente"), "{why}");
        // Due carichi vicini sul multimetro.
        let close = amp_calc(
            true,
            Ok(27.32),
            Ok(0.0),
            &point(5.0, "5"),
            &point(5.5, "5,2"),
        );
        let Calc::Failed(why) = close else {
            panic!("doveva fallire")
        };
        assert!(why.contains("distano meno di"), "{why}");
    }
}
