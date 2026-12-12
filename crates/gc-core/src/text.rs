//! Testi per l'interfaccia, in italiano.

/// Numero all'italiana: rappresentazione più breve di f32, virgola decimale,
/// niente decimali sugli interi, meno tipografico. −0 si scrive 0; un valore
/// non finito (NaN, ±∞) non è un numero da mostrare e si scrive "—", come un
/// valore che manca.
pub fn it_num(v: f32) -> String {
    if !v.is_finite() {
        return "—".to_string();
    }
    // −0 e 0 sono lo stesso valore.
    let v = if v == 0.0 { 0.0 } else { v };
    v.to_string().replace('.', ",").replace('-', "−")
}

/// Un numero con `decimals` cifre decimali fisse, all'italiana: virgola
/// decimale e vero segno meno. `None` e i valori non finiti (NaN, ±∞) sono
/// "—", come un dato che manca; uno zero negativo dopo l'arrotondamento non
/// porta il segno ("−0,001" con due decimali è "0,00").
pub fn it_fixed(v: Option<f64>, decimals: usize) -> String {
    let Some(v) = v.filter(|v| v.is_finite()) else {
        return "—".to_string();
    };
    let text = format!("{v:.decimals$}");
    let unsigned = text.trim_start_matches('-');
    let text = if unsigned.chars().all(|c| matches!(c, '0' | '.')) {
        unsigned.to_string()
    } else {
        text
    };
    text.replace('.', ",").replace('-', "−")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn it_num_format() {
        assert_eq!(it_num(11.4), "11,4");
        assert_eq!(it_num(3300.0), "3300");
        assert_eq!(it_num(-0.2), "−0,2");
        assert_eq!(it_num(10.5), "10,5");
    }

    #[test]
    fn it_num_edge_cases() {
        assert_eq!(it_num(10.2), "10,2");
        assert_eq!(it_num(-0.5), "−0,5");
        assert_eq!(it_num(-0.0), "0");
        assert_eq!(it_num(f32::NAN), "—");
        assert_eq!(it_num(f32::INFINITY), "—");
        assert_eq!(it_num(f32::NEG_INFINITY), "—");
    }

    #[test]
    fn it_fixed_uses_comma_and_the_true_minus() {
        assert_eq!(it_fixed(Some(-0.42), 2), "−0,42");
        assert_eq!(it_fixed(Some(-12.5), 1), "−12,5");
        assert_eq!(it_fixed(Some(1005.03), 2), "1005,03");
        assert_eq!(it_fixed(Some(12.0), 0), "12");
        assert_eq!(it_fixed(Some(2.0), 1), "2,0");
        assert_eq!(it_fixed(Some(-0.06), 1), "−0,1");
    }

    #[test]
    fn it_fixed_has_no_negative_zero_and_hides_non_finite() {
        assert_eq!(it_fixed(Some(-0.001), 2), "0,00");
        assert_eq!(it_fixed(Some(-0.04), 1), "0,0");
        assert_eq!(it_fixed(Some(-0.0), 1), "0,0");
        assert_eq!(it_fixed(Some(-0.4), 0), "0");
        assert_eq!(it_fixed(None, 1), "—");
        assert_eq!(it_fixed(Some(f64::NAN), 1), "—");
        assert_eq!(it_fixed(Some(f64::INFINITY), 1), "—");
        assert_eq!(it_fixed(Some(f64::NEG_INFINITY), 1), "—");
    }
}
