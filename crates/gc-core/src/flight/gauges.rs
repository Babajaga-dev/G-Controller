//! Scala della quota, angoli delle lancette e tacche dei nastri (task 4 del piano).
//!
//! Solo numeri, niente disegno: i quadranti e i nastri li disegnano i task 12
//! (HUD) e 13 (gli otto strumenti). Le regole vengono dalla spec del volo (§5.2,
//! §5.3, §6) e da `DESIGN.md` («Quadrante della quota a scala automatica»).
//!
//! Una lancetta non indica mai un valore che la scheda non ha mandato: dove
//! il valore non è un numero, o la scala non esiste, la risposta è `None` (o
//! una lista vuota) e il quadrante resta senza lancetta. Un valore oltre il
//! fondo scala, infinito compreso, lascia la lancetta a fondo corsa (spec §6,
//! regole comuni).
//!
//! La scala della quota qui è solo automatica: l'obiettivo di quota (fondo
//! scala 2 × obiettivo, il campo `auto` di `AltDial`, `has_alt_target`) lo
//! aggiunge il task 20, dopo la verifica del segno di `alt_error` (spec §3.4).

/// Margine relativo per l'arrotondamento dei numeri a virgola mobile: un
/// valore entro un miliardesimo sopra un passo della serie vale quel passo
/// (un 2 che arriva da un conto con un ulp in più dà 2, non 2,5).
const ROUNDING: f64 = 1e-9;

/// Il primo passo «tondo» della serie 1, 2, 2,5, 5, 10 × 10^n che è ≥ `x`,
/// a meno di un miliardesimo relativo (`ROUNDING`).
///
/// `None` se `x` non è un numero positivo e finito, o se il passo non è
/// rappresentabile (oltre f64::MAX, o sotto i numeri normali). La serie è
/// diversa da quella della barra di scala della mappa (`geo::scale_bar`:
/// 1, 2, 5 e la lunghezza più lunga che sta, non il passo più piccolo che
/// copre), quindi le due funzioni restano separate. Consumatori: le scale
/// automatiche qui (`AUTO_DIALS`, verificata dalle prove) e il task 13 (tacche
/// dei quadranti).
pub fn nice_step(x: f64) -> Option<f64> {
    if !(x > 0.0 && x.is_finite()) {
        return None;
    }
    // log10 può sbagliare di uno vicino alle potenze di 10: si prova anche la
    // decade sotto e quella sopra, dalla più piccola.
    let decade = x.log10().floor() as i32;
    for exp in [decade - 1, decade, decade + 1] {
        for mult in [1.0, 2.0, 2.5, 5.0] {
            let step = mult * 10f64.powi(exp);
            if step.is_finite() && step > 0.0 && step >= x * (1.0 - ROUNDING) {
                return Some(step);
            }
        }
    }
    None
}

/// La scala di un quadrante della quota: fondo scala, tacche maggiori e
/// minori, in metri. Il campo `auto` (scala automatica o dall'obiettivo) lo
/// aggiunge il task 20. Consumatore: task 13 (quadrante della quota).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AltDial {
    pub full_scale: f64,
    pub major: f64,
    pub minor: f64,
}

/// Le scale automatiche della quota, dalla più piccola: 10, 20, 50, 100, 200,
/// 500 m (`DESIGN.md`), con le maggiori a `nice_step(fondo scala / 6)` e le
/// minori a un quinto (le prove lo verificano su tutte e sei).
const AUTO_DIALS: [AltDial; 6] = [
    AltDial {
        full_scale: 10.0,
        major: 2.0,
        minor: 0.4,
    },
    AltDial {
        full_scale: 20.0,
        major: 5.0,
        minor: 1.0,
    },
    AltDial {
        full_scale: 50.0,
        major: 10.0,
        minor: 2.0,
    },
    AltDial {
        full_scale: 100.0,
        major: 20.0,
        minor: 4.0,
    },
    AltDial {
        full_scale: 200.0,
        major: 50.0,
        minor: 10.0,
    },
    AltDial {
        full_scale: 500.0,
        major: 100.0,
        minor: 20.0,
    },
];
/// La scala di partenza: 20 m.
const START_DIAL: AltDial = AUTO_DIALS[1];
/// La scala più grande, anche per le quote che la superano: la lancetta sta
/// a fondo corsa e la finestrella dice il numero vero.
const LARGEST_DIAL: AltDial = AUTO_DIALS[5];
/// La fascia, in frazione del fondo scala, in cui la quota non cambia la
/// scala: dal 30 all'85 %, bordi compresi (`DESIGN.md`).
const BAND_LOW: f64 = 0.3;
const BAND_HIGH: f64 = 0.85;
/// Fuori dalla fascia la nuova scala è la prima ≥ quota × 1,6 (`DESIGN.md`).
const HEADROOM: f64 = 1.6;

/// La scala automatica del quadrante della quota, che dura fra un disegno e
/// l'altro. Consumatori: task 11c (campo `alt` di `Volo`) e 13 (quadrante
/// della quota).
#[derive(Debug, Clone)]
pub struct AltScale {
    dial: AltDial,
}

impl AltScale {
    /// Parte dalla scala di 20 m.
    pub fn new() -> AltScale {
        AltScale { dial: START_DIAL }
    }

    /// La scala per la quota `alt_m` sopra casa, sempre automatica
    /// (l'obiettivo, parametro `target_m`, lo aggiunge il task 20).
    ///
    /// La scala cambia solo quando la quota esce dal 30-85 % del fondo scala
    /// e allora diventa la prima fra 10, 20, 50, 100, 200, 500 m che è
    /// ≥ max(10, quota × 1,6), o 500 m se nessuna basta. Una quota negativa
    /// (sotto casa) dà 10 m. Una quota che non è un numero, o è infinita, non
    /// è una quota: la scala resta quella di prima.
    pub fn update(&mut self, alt_m: f64) -> AltDial {
        if alt_m.is_finite() {
            let ratio = alt_m / self.dial.full_scale;
            if !(BAND_LOW..=BAND_HIGH).contains(&ratio) {
                // La serie parte da 10: il max(10, …) è già nella ricerca.
                let need = alt_m * HEADROOM;
                self.dial = AUTO_DIALS
                    .into_iter()
                    .find(|d| d.full_scale >= need)
                    .unwrap_or(LARGEST_DIAL);
            }
        }
        self.dial
    }
}

impl Default for AltScale {
    fn default() -> AltScale {
        AltScale::new()
    }
}

/// L'angolo sullo schermo, in gradi, dello zero dei quadranti da 270°.
///
/// Tutti gli angoli di questo modulo sono «gradi sullo schermo»: 0° = a
/// destra (+x), crescenti in senso orario perché y va in basso, quindi 90° è
/// in basso, 180° a sinistra e 270° in alto. Consumatore: task 13 (disegno
/// dei quadranti).
pub const DIAL_START_DEG: f32 = 135.0;
/// L'ampiezza dei quadranti, in gradi: da 135° a 405°. Consumatore: task 13.
pub const DIAL_SWEEP_DEG: f32 = 270.0;

/// L'angolo della lancetta, in gradi sullo schermo (da `DIAL_START_DEG` a
/// `DIAL_START_DEG` + `DIAL_SWEEP_DEG`), per `value` su una scala da `min` a
/// `max`.
///
/// Il valore si limita alla scala: oltre il fondo, infinito compreso, la
/// lancetta resta a fondo corsa (spec §6). `None`, cioè nessuna lancetta, se
/// il valore non è un numero o la scala non esiste (estremi non finiti,
/// `max` ≤ `min`, ampiezza non rappresentabile). Consumatore: task 13.
pub fn dial_angle(value: f64, min: f64, max: f64) -> Option<f32> {
    let span = max - min;
    if value.is_nan() || !(min.is_finite() && max.is_finite() && span > 0.0 && span.is_finite()) {
        return None;
    }
    let frac = (value.clamp(min, max) - min) / span;
    Some(DIAL_START_DEG + DIAL_SWEEP_DEG * frac as f32)
}

/// Il variometro arriva a ±5 m/s (spec §6).
const VARIO_LIMIT_MS: f64 = 5.0;
/// L'angolo della lancetta a zero: orizzontale verso sinistra.
const VARIO_ZERO_DEG: f64 = 180.0;
/// Lo scarto a fondo scala: 5 m/s × 32,4 °/(m/s) = 162°.
const VARIO_HALF_SWEEP_DEG: f64 = 162.0;

/// L'angolo della lancetta del variometro, in gradi sullo schermo:
/// 180 + v × 32,4, con v limitata a ±5 m/s (+5 → 342°, sale; −5 → 18°,
/// scende). `None` se la velocità non è un numero; infinita resta a fondo
/// corsa. Consumatore: task 13.
pub fn vario_angle(v_ms: f64) -> Option<f32> {
    if v_ms.is_nan() {
        return None;
    }
    let v = v_ms.clamp(-VARIO_LIMIT_MS, VARIO_LIMIT_MS);
    Some((VARIO_ZERO_DEG + v / VARIO_LIMIT_MS * VARIO_HALF_SWEEP_DEG) as f32)
}

/// Il valore più lontano da zero che un nastro segna: oltre (un milione di
/// metri o di m/s) non è una misura del mezzo, e gli interi restano esatti.
const MAX_TAPE_VALUE: f64 = 1_000_000.0;
/// La mezza ampiezza più grande di un nastro, in unità: il nastro ne mostra
/// qualche decina; il limite tiene corta la lista anche con un errore.
const MAX_TAPE_HALF_SPAN: f64 = 1_000.0;

/// Le tacche di un nastro centrato su `value` che ne mostra `half_span` unità
/// per parte: (valore intero, maggiore), dal più basso; maggiore = multiplo
/// di 5 (spec §5.3: una tacca per unità, numeri ogni 5).
///
/// I bordi sono compresi. Con `floor` nessuna tacca sotto il pavimento (la
/// velocità al suolo non scende sotto zero; la quota non ha pavimento).
/// Lista vuota, cioè nessuna tacca, se il valore non è un numero finito entro
/// ±1 000 000, se la mezza ampiezza non è un numero fra 0 e 1000 o se il
/// pavimento non è un numero (−∞ vale come nessun pavimento). Consumatore:
/// task 12 (nastri dell'HUD).
pub fn tape_marks(value: f64, half_span: f64, floor: Option<f64>) -> Vec<(i64, bool)> {
    let value_ok = value.is_finite() && value.abs() <= MAX_TAPE_VALUE;
    let span_ok = (0.0..=MAX_TAPE_HALF_SPAN).contains(&half_span);
    if !value_ok || !span_ok {
        return Vec::new();
    }
    let mut low = (value - half_span).ceil();
    let high = (value + half_span).floor();
    if let Some(f) = floor {
        if f.is_nan() {
            return Vec::new();
        }
        low = low.max(f.ceil());
    }
    if low > high {
        return Vec::new();
    }
    // Estremi interi entro ±1 001 000: le conversioni sono esatte.
    (low as i64..=high as i64)
        .map(|v| (v, v.rem_euclid(5) == 0))
        .collect()
}

/// Metà dei 70° che mostra il nastro della rotta (spec §5.2).
const HEADING_HALF_SPAN_DEG: f64 = 35.0;

/// Le tacche del nastro della rotta per la prua `heading_deg`: (gradi da 0 a
/// 359 multipli di 5, scarto dalla prua in gradi da −35 a +35, maggiore =
/// multiplo di 30), dalla più a sinistra (spec §5.2: una tacca ogni 5°, una
/// scritta ogni 30°).
///
/// Una prua fuori da 0-360 vale come la stessa direzione. Lista vuota se la
/// prua non è un numero finito. Consumatore: task 12.
pub fn heading_marks(heading_deg: f64) -> Vec<(i32, f32, bool)> {
    if !heading_deg.is_finite() {
        return Vec::new();
    }
    let mut marks: Vec<(i32, f32, bool)> = (0..360)
        .step_by(5)
        .filter_map(|deg: i32| {
            let off = wrap180(f64::from(deg) - heading_deg);
            (off.abs() <= HEADING_HALF_SPAN_DEG).then_some((deg, off as f32, deg % 30 == 0))
        })
        .collect();
    marks.sort_by(|a, b| a.1.total_cmp(&b.1));
    marks
}

/// La lettera del punto cardinale a `deg` gradi: 0 N, 90 E, 180 S, 270 O
/// (ovest in italiano); `None` per gli altri. I gradi si leggono modulo 360.
/// Consumatori: task 12 (nastro della rotta) e 13 (rosa della rotta).
pub fn cardinal(deg: i32) -> Option<&'static str> {
    match deg.rem_euclid(360) {
        0 => Some("N"),
        90 => Some("E"),
        180 => Some("S"),
        270 => Some("O"),
        _ => None,
    }
}

/// L'angolo `deg` riportato in −180 … meno di 180 gradi. Un angolo che non è
/// un numero o è infinito dà NaN, che non passa nessun confronto (un indice
/// con scarto NaN non si disegna). Consumatori: `heading_marks` e il task 12
/// (indice di casa entro ±35° dalla prua).
pub fn wrap180(deg: f64) -> f64 {
    let w = (deg + 180.0).rem_euclid(360.0) - 180.0;
    // rem_euclid di un negativo minuscolo dà 360 per arrotondamento.
    if w >= 180.0 {
        w - 360.0
    } else {
        w
    }
}

/// La frazione della barra di un motore, da 0 a 1, per l'uscita `us` in µs
/// fra `MOT_PWM_MIN` e `MOT_PWM_MAX`; fuori dall'intervallo si limita.
///
/// `None`, cioè nessuna barra (spec §6), se manca un parametro, se uno non è
/// un numero finito, o se min < 1 o min ≥ max. Questi ultimi sono i valori
/// che `AP_MotorsMulticopter::check_mot_pwm_params` rifiuta (la scheda non si
/// arma: «Check MOT_PWM_MIN and MOT_PWM_MAX»): non c'è un intervallo delle
/// uscite da mostrare. Su master (4.8.0-dev, letto il 01/12/2026)
/// `get_pwm_output_min`/`max` restituiscono `MOT_PWM_MIN`/`MAX` così come sono,
/// senza ripiego. L'unico altro valore entra all'avvio, in
/// `AP_MotorsMulticopter::convert_pwm_min_max_param` (chiamata da
/// `Copter::init_rc_out`, `ArduCopter/radio.cpp`), e solo se nessuno dei due
/// parametri è configurato (`configured()`): allora scrive e salva dentro i
/// parametri `RC3_MIN`/`RC3_MAX` del canale del gas se il canale è
/// configurato, altrimenti 1000/2000. Quindi i parametri letti sono
/// l'intervallo in uso. Consumatore: task 13.
pub fn motor_fraction(us: u16, pwm_min: Option<f32>, pwm_max: Option<f32>) -> Option<f32> {
    let (min, max) = (pwm_min?, pwm_max?);
    if !(min.is_finite() && max.is_finite() && min >= 1.0 && max > min) {
        return None;
    }
    Some(((f32::from(us) - min) / (max - min)).clamp(0.0, 1.0))
}

/// La velocità al suolo in m/s dalle componenti nord ed est in cm/s di
/// GLOBAL_POSITION_INT: l'ipotenusa. Consumatore: task 6 (`FlightData`).
pub fn ground_speed(vx_cms: i16, vy_cms: i16) -> f32 {
    f32::from(vx_cms).hypot(f32::from(vy_cms)) / 100.0
}

#[cfg(test)]
mod tests {
    use super::*;

    fn near(a: f64, b: f64, tol: f64) -> bool {
        (a - b).abs() <= tol
    }

    #[test]
    fn nice_steps() {
        assert_eq!(nice_step(8.33), Some(10.0));
        assert_eq!(nice_step(3.3), Some(5.0));
        assert_eq!(nice_step(1.7), Some(2.0));
        assert_eq!(nice_step(0.3), Some(0.5));
        assert_eq!(nice_step(16.7), Some(20.0));
        assert_eq!(nice_step(2.2), Some(2.5));
    }

    #[test]
    fn a_nice_step_equal_to_the_series_is_itself() {
        assert_eq!(nice_step(1.0), Some(1.0));
        assert_eq!(nice_step(2.0), Some(2.0));
        assert_eq!(nice_step(2.5), Some(2.5));
        assert_eq!(nice_step(5.0), Some(5.0));
        assert_eq!(nice_step(10.0), Some(10.0));
        assert_eq!(nice_step(100.0), Some(100.0));
        // Un ulp sopra 2 (il resto di un conto) vale ancora 2: è il margine
        // `ROUNDING`; un cento milionesimo sopra non è più arrotondamento.
        assert_eq!(nice_step(f64::from_bits(2.0_f64.to_bits() + 1)), Some(2.0));
        assert_eq!(nice_step(2.0 * (1.0 + 1e-8)), Some(2.5));
        // Lontano da 1 il passo è la potenza di 10 (a meno dell'ultima cifra
        // di 10^n calcolata).
        let rel = |got: Option<f64>, want: f64| got.is_some_and(|g| near(g / want, 1.0, 1e-12));
        assert!(rel(nice_step(1e-3), 1e-3));
        assert!(rel(nice_step(0.0021), 0.0025));
        assert!(rel(nice_step(1e300), 1e300));
        assert!(rel(nice_step(4e300), 5e300));
    }

    #[test]
    fn a_nice_step_needs_a_positive_finite_number() {
        assert_eq!(nice_step(0.0), None);
        assert_eq!(nice_step(-0.0), None);
        assert_eq!(nice_step(-3.0), None);
        assert_eq!(nice_step(f64::NAN), None);
        assert_eq!(nice_step(f64::INFINITY), None);
        assert_eq!(nice_step(f64::NEG_INFINITY), None);
        // 2 × 10³⁰⁸ non è un f64: non c'è un passo da dare.
        assert_eq!(nice_step(f64::MAX), None);
        // Sotto i numeri normali 10^n non è rappresentabile: o nessun passo,
        // o un passo che copre davvero x, mai uno più piccolo.
        let tiny = f64::from_bits(1);
        assert!(!matches!(nice_step(tiny), Some(s) if s < tiny));
    }

    #[test]
    fn auto_dials_follow_the_nice_step() {
        // major = nice_step(fondo scala / 6), minor = major / 5.
        let want = [
            (10.0, 2.0),
            (20.0, 5.0),
            (50.0, 10.0),
            (100.0, 20.0),
            (200.0, 50.0),
            (500.0, 100.0),
        ];
        assert_eq!(AUTO_DIALS.len(), want.len());
        for (d, (full_scale, major)) in AUTO_DIALS.iter().zip(want) {
            assert_eq!(d.full_scale, full_scale);
            assert_eq!(Some(d.major), nice_step(full_scale / 6.0));
            assert_eq!(d.major, major);
            assert_eq!(d.minor, major / 5.0);
        }
    }

    #[test]
    fn the_scale_starts_at_twenty() {
        // 10 m è dentro il 30-85 % di 20 m: la scala di partenza resta.
        assert_eq!(AltScale::new().update(10.0), START_DIAL);
        assert_eq!(START_DIAL.full_scale, 20.0);
        assert_eq!(AltScale::default().update(10.0), START_DIAL);
    }

    #[test]
    fn auto_scale_changes_only_outside_the_band() {
        let mut s = AltScale::new();
        assert_eq!(s.update(16.0).full_scale, 20.0);
        assert_eq!(s.update(18.0).full_scale, 50.0);
        assert_eq!(s.update(14.0).full_scale, 50.0);
        assert_eq!(s.update(12.0).full_scale, 20.0);
        assert_eq!(s.update(5.0).full_scale, 10.0);
        assert_eq!(s.update(400.0).full_scale, 500.0);
        assert_eq!(s.update(900.0).full_scale, 500.0);
    }

    #[test]
    fn the_whole_dial_comes_with_the_scale() {
        let mut s = AltScale::new();
        assert_eq!(
            s.update(18.0),
            AltDial {
                full_scale: 50.0,
                major: 10.0,
                minor: 2.0
            }
        );
    }

    #[test]
    fn the_band_edges_belong_to_the_band() {
        // 30 % e 85 % di 20 m sono 6 e 17 m: dentro, la scala resta.
        let mut s = AltScale::new();
        assert_eq!(s.update(6.0).full_scale, 20.0);
        assert_eq!(s.update(17.0).full_scale, 20.0);
        assert_eq!(s.update(17.01).full_scale, 50.0);
    }

    #[test]
    fn no_chatter_around_a_threshold() {
        // Avanti e indietro attorno all'85 % di 20 m: un solo cambio, poi
        // 16,99 e 17,01 stanno tutti e due nel 30-85 % di 50 m.
        let mut s = AltScale::new();
        let seen: Vec<f64> = [16.99, 17.01, 16.99, 17.01, 16.99, 17.01]
            .iter()
            .map(|&alt| s.update(alt).full_scale)
            .collect();
        assert_eq!(seen, vec![20.0, 50.0, 50.0, 50.0, 50.0, 50.0]);

        // Attorno al 30 % di 50 m (15 m): sotto, la scala ricalcolata è
        // ancora 50 (14,99 × 1,6 = 23,98): nessun cambio.
        let seen: Vec<f64> = [15.01, 14.99, 15.01, 14.99]
            .iter()
            .map(|&alt| s.update(alt).full_scale)
            .collect();
        assert_eq!(seen, vec![50.0; 4]);

        // A 12,6 m da 50 m la quota è fuori dalla fascia (25 %), ma la scala
        // ricalcolata è di nuovo 50 (20,16 > 20): resta ferma, ogni volta.
        let seen: Vec<f64> = [12.6, 12.6, 12.6]
            .iter()
            .map(|&alt| s.update(alt).full_scale)
            .collect();
        assert_eq!(seen, vec![50.0; 3]);
    }

    #[test]
    fn below_home_the_scale_is_the_smallest() {
        // Quota negativa (sotto casa): fuori dalla fascia, scala di 10 m; la
        // lancetta la ferma a 0 `dial_angle`.
        let mut s = AltScale::new();
        assert_eq!(s.update(-3.0).full_scale, 10.0);
        assert_eq!(s.update(-1e300).full_scale, 10.0);
    }

    #[test]
    fn a_huge_altitude_stays_at_the_largest_scale() {
        let mut s = AltScale::new();
        assert_eq!(s.update(1e300).full_scale, 500.0);
        assert_eq!(s.update(f64::MAX).full_scale, 500.0);
    }

    #[test]
    fn an_altitude_that_is_not_a_number_keeps_the_scale() {
        let mut s = AltScale::new();
        assert_eq!(s.update(18.0).full_scale, 50.0);
        assert_eq!(s.update(f64::NAN).full_scale, 50.0);
        assert_eq!(s.update(f64::INFINITY).full_scale, 50.0);
        assert_eq!(s.update(f64::NEG_INFINITY).full_scale, 50.0);
        // Dopo, una quota vera nella fascia di 50 m la trova ancora lì.
        assert_eq!(s.update(20.0).full_scale, 50.0);
    }

    #[test]
    fn dial_angles() {
        assert_eq!(dial_angle(0.0, 0.0, 20.0), Some(135.0));
        assert_eq!(dial_angle(10.0, 0.0, 20.0), Some(270.0));
        assert_eq!(dial_angle(25.0, 0.0, 20.0), Some(405.0));
        assert_eq!(dial_angle(-3.0, 0.0, 20.0), Some(135.0));
        let a = dial_angle(11.1, 9.6, 12.6).expect("scala valida");
        assert!((a - 270.0).abs() < 1e-4, "{a}");
    }

    #[test]
    fn a_dial_angle_needs_a_number_and_a_scale() {
        // Nessuna lancetta su un valore che non è un numero.
        assert_eq!(dial_angle(f64::NAN, 0.0, 20.0), None);
        // Oltre il fondo scala la lancetta resta a fondo corsa.
        assert_eq!(dial_angle(f64::INFINITY, 0.0, 20.0), Some(405.0));
        assert_eq!(dial_angle(f64::NEG_INFINITY, 0.0, 20.0), Some(135.0));
        assert_eq!(dial_angle(1e300, 0.0, 20.0), Some(405.0));
        // Una scala vuota, rovesciata o non finita non ha angoli.
        assert_eq!(dial_angle(5.0, 20.0, 20.0), None);
        assert_eq!(dial_angle(5.0, 20.0, 0.0), None);
        assert_eq!(dial_angle(5.0, f64::NAN, 20.0), None);
        assert_eq!(dial_angle(5.0, 0.0, f64::INFINITY), None);
        assert_eq!(dial_angle(5.0, f64::NEG_INFINITY, 20.0), None);
        // Estremi enormi ma finiti: max − min sarebbe infinito.
        assert_eq!(dial_angle(0.0, -f64::MAX, f64::MAX), None);
    }

    #[test]
    fn vario_angles() {
        assert_eq!(vario_angle(0.0), Some(180.0));
        assert_eq!(vario_angle(5.0), Some(342.0));
        assert_eq!(vario_angle(-5.0), Some(18.0));
        assert_eq!(vario_angle(9.0), Some(342.0));
    }

    #[test]
    fn a_vario_angle_needs_a_number() {
        assert_eq!(vario_angle(f64::NAN), None);
        assert_eq!(vario_angle(f64::INFINITY), Some(342.0));
        assert_eq!(vario_angle(f64::NEG_INFINITY), Some(18.0));
        assert_eq!(vario_angle(-1e300), Some(18.0));
    }

    fn values(marks: &[(i64, bool)]) -> Vec<i64> {
        marks.iter().map(|m| m.0).collect()
    }

    #[test]
    fn tape_marks_stop_at_the_floor() {
        let with_floor = tape_marks(3.2, 9.0, Some(0.0));
        assert_eq!(values(&with_floor), (0..=12).collect::<Vec<_>>());
        let free = tape_marks(3.2, 9.0, None);
        assert_eq!(values(&free), (-5..=12).collect::<Vec<_>>());
    }

    #[test]
    fn tape_majors_are_multiples_of_five() {
        let marks = tape_marks(3.2, 9.0, None);
        let majors: Vec<i64> = marks.iter().filter(|m| m.1).map(|m| m.0).collect();
        assert_eq!(majors, vec![-5, 0, 5, 10]);
    }

    #[test]
    fn tape_edges_are_included() {
        // Da 1 a 9 esatti: le due tacche ai bordi ci sono.
        assert_eq!(
            values(&tape_marks(5.0, 4.0, None)),
            (1..=9).collect::<Vec<_>>()
        );
        // Mezza ampiezza nulla su un intero: una tacca sola.
        assert_eq!(tape_marks(5.0, 0.0, None), vec![(5, true)]);
        // Un pavimento non intero parte dall'intero sopra.
        assert_eq!(
            values(&tape_marks(3.0, 3.0, Some(0.5))),
            (1..=6).collect::<Vec<_>>()
        );
        // Tutto sotto il pavimento: nessuna tacca.
        assert!(tape_marks(-20.0, 9.0, Some(0.0)).is_empty());
        assert_eq!(
            values(&tape_marks(0.0, 2.0, Some(f64::NEG_INFINITY))),
            vec![-2, -1, 0, 1, 2]
        );
        assert!(tape_marks(0.0, 2.0, Some(f64::INFINITY)).is_empty());
    }

    #[test]
    fn a_tape_needs_real_numbers() {
        assert!(tape_marks(f64::NAN, 9.0, None).is_empty());
        assert!(tape_marks(f64::INFINITY, 9.0, None).is_empty());
        assert!(tape_marks(3.0, f64::NAN, None).is_empty());
        assert!(tape_marks(3.0, -1.0, None).is_empty());
        assert!(tape_marks(3.0, f64::INFINITY, None).is_empty());
        assert!(tape_marks(3.0, 9.0, Some(f64::NAN)).is_empty());
        // Oltre i limiti del nastro nessuna tacca (la finestrella dice il
        // numero vero).
        assert!(tape_marks(MAX_TAPE_VALUE + 10.0, 9.0, None).is_empty());
        assert!(tape_marks(-1e300, 9.0, None).is_empty());
        assert!(tape_marks(0.0, MAX_TAPE_HALF_SPAN + 1.0, None).is_empty());
        // Ai limiti, sì.
        assert_eq!(tape_marks(MAX_TAPE_VALUE, 1.0, None).len(), 3);
        assert_eq!(
            tape_marks(0.0, MAX_TAPE_HALF_SPAN, None).len(),
            2 * MAX_TAPE_HALF_SPAN as usize + 1
        );
    }

    #[test]
    fn heading_marks_wrap() {
        let marks = heading_marks(358.0);
        assert!(marks.contains(&(0, 2.0, true)), "{marks:?}");
        assert!(marks.contains(&(355, -3.0, false)), "{marks:?}");
    }

    #[test]
    fn heading_marks_cover_seventy_degrees_in_order() {
        // Prua 0: da 325 (−35) a 35 (+35), una tacca ogni 5°, i bordi compresi.
        let marks = heading_marks(0.0);
        let degs: Vec<i32> = marks.iter().map(|m| m.0).collect();
        assert_eq!(
            degs,
            vec![325, 330, 335, 340, 345, 350, 355, 0, 5, 10, 15, 20, 25, 30, 35]
        );
        for pair in marks.windows(2) {
            assert!(pair[0].1 < pair[1].1, "{pair:?}");
        }
        let majors: Vec<i32> = marks.iter().filter(|m| m.2).map(|m| m.0).collect();
        assert_eq!(majors, vec![330, 0, 30]);
        // Prua 92,5: da 57,5 a 127,5, cioè da 60 a 125.
        let marks = heading_marks(92.5);
        assert_eq!(marks.first(), Some(&(60, -32.5, true)));
        assert_eq!(marks.last(), Some(&(125, 32.5, false)));
        // Una prua fuori da 0-360 vale come la stessa direzione.
        assert_eq!(heading_marks(-2.0), heading_marks(358.0));
        assert_eq!(heading_marks(718.0), heading_marks(358.0));
    }

    #[test]
    fn heading_marks_need_a_heading() {
        assert!(heading_marks(f64::NAN).is_empty());
        assert!(heading_marks(f64::INFINITY).is_empty());
        assert!(heading_marks(f64::NEG_INFINITY).is_empty());
    }

    #[test]
    fn cardinals() {
        assert_eq!(cardinal(0), Some("N"));
        assert_eq!(cardinal(90), Some("E"));
        assert_eq!(cardinal(180), Some("S"));
        assert_eq!(cardinal(270), Some("O"));
        assert_eq!(cardinal(30), None);
        assert_eq!(cardinal(45), None);
        assert_eq!(cardinal(360), Some("N"));
        assert_eq!(cardinal(-90), Some("O"));
        assert_eq!(cardinal(i32::MIN), None);
    }

    #[test]
    fn wrap180_folds_into_a_half_turn_each_side() {
        assert_eq!(wrap180(0.0), 0.0);
        assert_eq!(wrap180(190.0), -170.0);
        assert_eq!(wrap180(-190.0), 170.0);
        assert_eq!(wrap180(180.0), -180.0);
        assert_eq!(wrap180(-180.0), -180.0);
        assert_eq!(wrap180(720.0 + 35.0), 35.0);
        // Il primo f64 sotto −180: deg + 180 è un negativo minuscolo e
        // rem_euclid lo arrotonda a 360, che non deve diventare +180.
        let below = f64::from_bits((-180.0_f64).to_bits() + 1);
        let w = wrap180(below);
        assert!((-180.0..180.0).contains(&w), "{w}");
        assert!(near(w.abs(), 180.0, 1e-9), "{w}");
        assert!(wrap180(f64::NAN).is_nan());
        assert!(wrap180(f64::INFINITY).is_nan());
    }

    #[test]
    fn motor_fractions() {
        assert_eq!(motor_fraction(1500, Some(1000.0), Some(2000.0)), Some(0.5));
        assert_eq!(motor_fraction(900, Some(1000.0), Some(2000.0)), Some(0.0));
        assert_eq!(motor_fraction(2100, Some(1000.0), Some(2000.0)), Some(1.0));
        assert_eq!(motor_fraction(1500, None, Some(2000.0)), None);
        assert_eq!(motor_fraction(1500, Some(1000.0), None), None);
        assert_eq!(motor_fraction(1500, None, None), None);
        assert_eq!(motor_fraction(1500, Some(1000.0), Some(1000.0)), None);
        assert_eq!(motor_fraction(1500, Some(2000.0), Some(1000.0)), None);
    }

    #[test]
    fn motor_limits_must_be_real_pwm() {
        // min < 1 o min ≥ max: `check_mot_pwm_params` di ArduCopter (master
        // 4.8.0-dev) li rifiuta e la scheda non si arma; nessun intervallo.
        assert_eq!(motor_fraction(1500, Some(0.0), Some(2000.0)), None);
        assert_eq!(motor_fraction(1500, Some(0.5), Some(2000.0)), None);
        assert_eq!(motor_fraction(1500, Some(0.99), Some(2000.0)), None);
        assert_eq!(motor_fraction(1, Some(1.0), Some(1.0)), None);
        assert_eq!(motor_fraction(1, Some(1.0), Some(2.0)), Some(0.0));
        assert_eq!(motor_fraction(1500, Some(-5.0), Some(2000.0)), None);
        assert_eq!(motor_fraction(1500, Some(f32::NAN), Some(2000.0)), None);
        assert_eq!(
            motor_fraction(1500, Some(1000.0), Some(f32::INFINITY)),
            None
        );
        // Il valore che manda la scheda è sempre un numero: 0 µs è barra vuota.
        assert_eq!(motor_fraction(0, Some(1000.0), Some(2000.0)), Some(0.0));
        assert_eq!(
            motor_fraction(u16::MAX, Some(1000.0), Some(2000.0)),
            Some(1.0)
        );
    }

    #[test]
    fn ground_speed_is_the_hypotenuse() {
        assert_eq!(ground_speed(300, -400), 5.0);
        assert_eq!(ground_speed(0, 0), 0.0);
        let top = ground_speed(i16::MIN, i16::MIN);
        assert!((top - 463.4).abs() < 0.1, "{top}");
    }
}
