//! La batteria: la media delle letture della scheda, la taratura di tensione e
//! corrente con il multimetro (scelta S2 del piano) e i consigli sulle soglie.
//!
//! Il firmware (`AP_BattMonitor_Analog::read`, master) calcola dal pin:
//! V = (Vpin − `BATT_VLT_OFFSET`) × `BATT_VOLT_MULT` e
//! I = (Vpin − `BATT_AMP_OFFSET`) × `BATT_AMP_PERVLT`, senza limiti sul
//! risultato. Da queste due formule vengono i calcoli della taratura.
//!
//! Sulla scheda il sensore di corrente vede solo il ramo della FC, non quello
//! degli ESC (Report_Prove, 01/12): corrente e mAh non sono il consumo dei
//! motori, e i consigli non parlano di soglie sui mAh.

use std::collections::VecDeque;
use std::fmt;
use std::time::{Duration, Instant};

use crate::checks::ParamLookup;
use crate::text::it_num;

/// La finestra della media (scelta della procedura).
pub const WINDOW: Duration = Duration::from_secs(5);

/// I campioni freschi che servono nella finestra (scelta della procedura): a
/// 2 Hz, BATTERY_STATUS ne dà 10 in 5 s.
pub const MIN_SAMPLES: usize = 8;

/// L'età massima dell'ultimo campione e il buco massimo fra due campioni
/// (scelta della procedura): oltre, la lettura si è fermata.
pub const MAX_AGE: Duration = Duration::from_secs(1);

/// La distanza minima fra le due correnti del multimetro nella taratura a due
/// punti (tolleranza della procedura).
pub const TWO_POINT_MIN_A: f32 = 0.5;

/// Sotto questa tensione la lettura della scheda è nulla o quasi
/// (tolleranza della procedura): il rapporto con il multimetro sarebbe
/// assurdo.
pub const MIN_BOARD_V: f32 = 1.0;

/// Sotto questa corrente la lettura della scheda è nulla o quasi
/// (tolleranza della procedura). Con la sola FC la scheda legge 0,04 A
/// (Report_Prove, 01/12): non basta per tarare.
pub const MIN_BOARD_A: f32 = 0.1;

/// La media di una finestra.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Mean {
    pub value: f32,
    /// L'escursione dei campioni: il più alto meno il più basso.
    pub spread: f32,
    pub samples: usize,
}

/// Perché la media non c'è.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AverageError {
    /// Troppo pochi campioni nella finestra.
    TooFew { have: usize, need: usize },
    /// L'ultimo campione è più vecchio di `MAX_AGE`: i messaggi si sono
    /// fermati, anche se chi disegna continua a chiedere la media.
    Stale,
    /// I campioni non coprono abbastanza la finestra: la media è appena
    /// partita, o è ripartita dopo un buco della lettura. `covered` è il tempo
    /// coperto, `needed` quello che serve (la finestra meno `MAX_AGE`).
    Short { covered: Duration, needed: Duration },
}

/// Secondi all'italiana, troncati al decimo: «3,2».
fn secs(d: Duration) -> String {
    it_num((d.as_secs_f32() * 10.0).floor() / 10.0)
}

impl fmt::Display for AverageError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            AverageError::TooFew { have, need } => write!(
                f,
                "letture insufficienti: {have} su {need} nella finestra della media"
            ),
            AverageError::Stale => write!(
                f,
                "la lettura della scheda si è fermata (nessun dato da più di {} s)",
                secs(MAX_AGE)
            ),
            AverageError::Short { covered, needed } => write!(
                f,
                "letture continue solo da {} s: la media ne vuole almeno {}",
                secs(*covered),
                secs(*needed)
            ),
        }
    }
}

/// La media mobile di una lettura della scheda.
///
/// Un campione porta l'istante del messaggio che l'ha portato: `push` accetta
/// solo un messaggio più nuovo dell'ultimo visto e scarta i ripetuti, così
/// chiedere la media a ogni fotogramma non conta due volte la stessa lettura
/// né tiene fresca una lettura ferma. Un `None` (lettura assente) o un valore
/// non finito vuota la finestra, e così un buco più lungo di `MAX_AGE` fra due
/// campioni: la media si fa solo su letture continue.
#[derive(Debug, Clone)]
pub struct Averager {
    window: Duration,
    min_samples: usize,
    /// L'istante del messaggio più nuovo visto, anche se non finito: niente
    /// che sia più vecchio o uguale rientra.
    newest: Option<Instant>,
    samples: VecDeque<(Instant, f32)>,
}

impl Averager {
    pub fn new(window: Duration, min_samples: usize) -> Averager {
        Averager {
            window,
            min_samples,
            newest: None,
            samples: VecDeque::new(),
        }
    }

    /// Una lettura con l'istante del suo messaggio (`Battery::volt_sample` e
    /// `Battery::current_sample`), o `None` se non c'è: vuota la finestra.
    pub fn push(&mut self, reading: Option<(Instant, f32)>) {
        let Some((at, v)) = reading else {
            self.samples.clear();
            return;
        };
        if self.newest.is_some_and(|newest| at <= newest) {
            return;
        }
        self.newest = Some(at);
        if !v.is_finite() {
            self.samples.clear();
            return;
        }
        if self
            .samples
            .back()
            .is_some_and(|&(last, _)| at.saturating_duration_since(last) > MAX_AGE)
        {
            self.samples.clear();
        }
        self.samples.push_back((at, v));
        while self
            .samples
            .front()
            .is_some_and(|&(t, _)| at.saturating_duration_since(t) > self.window)
        {
            self.samples.pop_front();
        }
    }

    /// La media dei campioni con età da 0 alla finestra, a `now`.
    pub fn mean(&self, now: Instant) -> Result<Mean, AverageError> {
        let too_few = |have| AverageError::TooFew {
            have,
            need: self.min_samples,
        };
        let Some(&(last, _)) = self.samples.back() else {
            return Err(too_few(0));
        };
        if now.saturating_duration_since(last) > MAX_AGE {
            return Err(AverageError::Stale);
        }
        let inside: Vec<(Instant, f32)> = self
            .samples
            .iter()
            .copied()
            .filter(|&(t, _)| now.saturating_duration_since(t) <= self.window)
            .collect();
        let Some(&(first, _)) = inside.first() else {
            return Err(too_few(0));
        };
        if inside.len() < self.min_samples {
            return Err(too_few(inside.len()));
        }
        let covered = now.saturating_duration_since(first);
        let needed = self.window.saturating_sub(MAX_AGE);
        if covered < needed {
            return Err(AverageError::Short { covered, needed });
        }
        let values = inside.iter().map(|&(_, v)| v);
        let lo = values.clone().fold(f32::INFINITY, f32::min);
        let hi = values.clone().fold(f32::NEG_INFINITY, f32::max);
        let sum: f64 = values.map(f64::from).sum();
        Ok(Mean {
            value: (sum / inside.len() as f64) as f32,
            spread: hi - lo,
            samples: inside.len(),
        })
    }
}

/// Perché una taratura non dà un valore.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum TareError {
    /// La tensione della scheda è nulla, quasi nulla (meno di `MIN_BOARD_V`)
    /// o non finita: il rapporto con il multimetro sarebbe assurdo.
    ZeroVoltage,
    /// La corrente della scheda è nulla, quasi nulla (meno di `MIN_BOARD_A`)
    /// o non finita.
    ZeroCurrent,
    /// A due punti la scheda non vede la differenza fra le due correnti (meno
    /// di `MIN_BOARD_A`).
    NoCurrentChange,
    /// Le due correnti del multimetro distano meno di `TWO_POINT_MIN_A`.
    PointsTooClose,
    /// Il risultato (o il valore di prima che serve al calcolo) è fuori da
    /// quello che il firmware accetta.
    OutOfRange { param: &'static str, value: f32 },
}

impl fmt::Display for TareError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            TareError::ZeroVoltage => write!(
                f,
                "la tensione letta dalla scheda è nulla o troppo piccola (meno di {} V): \
                 il calcolo darebbe un valore assurdo",
                it_num(MIN_BOARD_V)
            ),
            TareError::ZeroCurrent => write!(
                f,
                "la corrente letta dalla scheda è nulla o troppo piccola (meno di {} A): \
                 il calcolo darebbe un valore assurdo",
                it_num(MIN_BOARD_A)
            ),
            TareError::NoCurrentChange => write!(
                f,
                "la scheda legge quasi la stessa corrente nei due punti (differenza sotto {} A): \
                 servono due carichi più diversi",
                it_num(MIN_BOARD_A)
            ),
            TareError::PointsTooClose => write!(
                f,
                "le due correnti del multimetro distano meno di {} A: servono due carichi più diversi",
                it_num(TWO_POINT_MIN_A)
            ),
            TareError::OutOfRange { param, value } if value.is_finite() => {
                write!(f, "{param} verrebbe {}: non è un valore valido", it_num(*value))
            }
            TareError::OutOfRange { param, .. } => {
                write!(f, "{param} non si può calcolare con queste letture")
            }
        }
    }
}

/// Un valore che deve essere finito e maggiore di zero (i metadati di
/// `BATT_VOLT_MULT` e `BATT_AMP_PERVLT` non danno un intervallo).
fn positive(param: &'static str, value: f32) -> Result<f32, TareError> {
    if value.is_finite() && value > 0.0 {
        Ok(value)
    } else {
        Err(TareError::OutOfRange { param, value })
    }
}

/// Un valore che deve essere solo finito (`BATT_AMP_OFFSET` non ha un
/// intervallo nei metadati).
fn finite(param: &'static str, value: f32) -> Result<f32, TareError> {
    if value.is_finite() {
        Ok(value)
    } else {
        Err(TareError::OutOfRange { param, value })
    }
}

/// Il nuovo `BATT_VOLT_MULT` da un punto: V(scheda) = (Vpin − offset) × mult,
/// quindi il nuovo è il vecchio × V(multimetro) / V(scheda), qualunque sia
/// `BATT_VLT_OFFSET`.
pub fn volt_mult(old: f32, board_v: f32, meter_v: f32) -> Result<f32, TareError> {
    if !board_v.is_finite() || board_v.abs() < MIN_BOARD_V {
        return Err(TareError::ZeroVoltage);
    }
    positive("BATT_VOLT_MULT", old * meter_v / board_v)
}

/// La tensione del pin della corrente che dà `board_a` con k₀ e offset₀:
/// Vpin = I(scheda) / k₀ + offset₀.
fn amp_pin(old_k: f32, old_off: f32, board_a: f32) -> Result<f32, TareError> {
    let k = positive("BATT_AMP_PERVLT", old_k)?;
    let off = finite("BATT_AMP_OFFSET", old_off)?;
    if !board_a.is_finite() {
        return Err(TareError::ZeroCurrent);
    }
    Ok(board_a / k + off)
}

/// Il nuovo `BATT_AMP_PERVLT` da un punto, con `BATT_AMP_OFFSET` lasciato
/// com'è: k = I(multimetro) / (Vpin − offset₀).
pub fn amp_scale(old_k: f32, old_off: f32, board_a: f32, meter_a: f32) -> Result<f32, TareError> {
    let pin = amp_pin(old_k, old_off, board_a)?;
    if board_a.abs() < MIN_BOARD_A {
        return Err(TareError::ZeroCurrent);
    }
    positive("BATT_AMP_PERVLT", meter_a / (pin - old_off))
}

/// Il nuovo (`BATT_AMP_PERVLT`, `BATT_AMP_OFFSET`) da due punti (scheda,
/// multimetro): la retta per (Vpin₁, I₁) e (Vpin₂, I₂). Un punto può avere
/// corrente nulla; serve che le due correnti del multimetro distino almeno
/// `TWO_POINT_MIN_A` e che la scheda veda la differenza.
pub fn amp_two_point(
    old_k: f32,
    old_off: f32,
    p1: (f32, f32),
    p2: (f32, f32),
) -> Result<(f32, f32), TareError> {
    let (pin1, pin2) = (
        amp_pin(old_k, old_off, p1.0)?,
        amp_pin(old_k, old_off, p2.0)?,
    );
    let meter_gap = p2.1 - p1.1;
    if !meter_gap.is_finite() || meter_gap.abs() < TWO_POINT_MIN_A {
        return Err(TareError::PointsTooClose);
    }
    if (p2.0 - p1.0).abs() < MIN_BOARD_A {
        return Err(TareError::NoCurrentChange);
    }
    let k = positive("BATT_AMP_PERVLT", meter_gap / (pin2 - pin1))?;
    let off = finite("BATT_AMP_OFFSET", pin1 - p1.1 / k)?;
    Ok((k, off))
}

/// La tensione per cella; senza celle (0) non c'è.
pub fn per_cell(v: f32, cells: u8) -> Option<f32> {
    (cells > 0).then(|| v / f32::from(cells))
}

/// Una tensione con quella per cella, all'italiana: «10,6 V (3,53 V per
/// cella)».
fn volt_text(v: f32, cells: u8) -> String {
    if let Some(c) = per_cell(v, cells).filter(|c| c.is_finite()) {
        format!(
            "{} V ({} V per cella)",
            it_num(v),
            it_num((c * 100.0).round() / 100.0)
        )
    } else {
        format!("{} V", it_num(v))
    }
}

/// Una soglia accesa: letta e maggiore di zero (0 la spegne).
fn on(p: &dyn ParamLookup, name: &'static str) -> Option<(&'static str, f32)> {
    p.value(name).filter(|v| *v > 0.0).map(|v| (name, v))
}

/// Quanto è forte un'azione di failsafe della batteria (scelta della
/// procedura): 0 solo avviso; 1 ritorno (2 RTL, 3 SmartRTL o RTL, 4 SmartRTL o
/// Land, 6 DO_LAND_START o RTL); 2 atterraggio sul posto (1 Land, 7 Brake o
/// Land); 3 Terminate (5). Un valore che i metadati non hanno non si giudica.
fn action_strength(v: f32) -> Option<(u8, &'static str)> {
    if v.fract() != 0.0 || !(0.0..=7.0).contains(&v) {
        return None;
    }
    match v as u8 {
        0 => Some((0, "solo avviso")),
        2 | 3 | 4 | 6 => Some((1, "ritorno")),
        1 | 7 => Some((2, "atterraggio sul posto")),
        5 => Some((3, "spegnimento dei motori")),
        _ => None,
    }
}

/// I consigli sulle soglie della batteria: l'ordine
/// `BATT_ARM_VOLT` > `BATT_LOW_VOLT` > `BATT_CRT_VOLT` ≥ `MOT_BAT_VOLT_MIN`
/// fra le soglie accese, e l'azione critica non più debole della bassa. Sono
/// consigli, non blocchi; un valore non letto non dà consigli.
pub fn threshold_advice(p: &dyn ParamLookup, cells: u8) -> Vec<String> {
    let mut out = Vec::new();
    let chain: Vec<(&str, f32)> = ["BATT_ARM_VOLT", "BATT_LOW_VOLT", "BATT_CRT_VOLT"]
        .into_iter()
        .filter_map(|n| on(p, n))
        .collect();
    for pair in chain.windows(2) {
        let [(hi, hv), (lo, lv)] = pair else { continue };
        if hv < lv {
            out.push(format!(
                "{lo} sopra {hi}: {} contro {}. Le soglie vanno in ordine \
                 BATT_ARM_VOLT > BATT_LOW_VOLT > BATT_CRT_VOLT.",
                volt_text(*lv, cells),
                volt_text(*hv, cells)
            ));
        } else if hv == lv {
            out.push(format!(
                "{hi} uguale a {lo}: {}. Le soglie vanno in ordine \
                 BATT_ARM_VOLT > BATT_LOW_VOLT > BATT_CRT_VOLT.",
                volt_text(*hv, cells)
            ));
        }
    }
    if let (Some((_, crt)), Some((_, min))) = (on(p, "BATT_CRT_VOLT"), on(p, "MOT_BAT_VOLT_MIN")) {
        if crt < min {
            out.push(format!(
                "BATT_CRT_VOLT sotto MOT_BAT_VOLT_MIN: {} contro {}. Sotto MOT_BAT_VOLT_MIN \
                 la compensazione della tensione dei motori non segue più la batteria.",
                volt_text(crt, cells),
                volt_text(min, cells)
            ));
        }
    }
    let action = |n| p.value(n).and_then(action_strength);
    if let (Some((low, low_name)), Some((crt, crt_name))) =
        (action("BATT_FS_LOW_ACT"), action("BATT_FS_CRT_ACT"))
    {
        if crt < low {
            out.push(format!(
                "BATT_FS_CRT_ACT più debole di BATT_FS_LOW_ACT: la critica fa «{crt_name}», \
                 la bassa «{low_name}». La critica dovrebbe fare almeno quanto la bassa."
            ));
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashMap;
    use std::time::Instant;

    fn close(a: f32, b: f32, tol: f32) -> bool {
        (a - b).abs() <= tol
    }

    /// Un messaggio che porta `v` (o niente) all'istante `at`.
    fn put(a: &mut Averager, at: Instant, v: Option<f32>) {
        a.push(v.map(|v| (at, v)));
    }

    #[test]
    fn volt_mult_one_point() {
        let k = volt_mult(15.7, 11.90, 12.02).unwrap();
        assert!(close(k, 15.858, 1e-3), "{k}");
    }

    #[test]
    fn amp_scale_one_point() {
        let k = amp_scale(27.32, 0.0, 0.50, 0.55).unwrap();
        assert!(close(k, 30.052, 1e-3), "{k}");
    }

    #[test]
    fn amp_two_point_gives_scale_and_offset() {
        let (k, off) = amp_two_point(27.32, 0.0, (0.50, 0.55), (2.50, 2.60)).unwrap();
        assert!(close(k, 28.003, 1e-3), "{k}");
        assert!(close(off, -0.00134, 1e-5), "{off}");
        // Con l'offset di prima non nullo il punto della scheda torna al pin.
        let (k2, off2) = amp_two_point(k, off, (0.55, 0.55), (2.60, 2.60)).unwrap();
        assert!(close(k2, k, 1e-2), "{k2}");
        assert!(close(off2, off, 1e-5), "{off2}");
    }

    #[test]
    fn zero_board_reading_is_refused() {
        assert_eq!(volt_mult(15.7, 0.0, 12.0), Err(TareError::ZeroVoltage));
        assert_eq!(volt_mult(15.7, 0.2, 12.0), Err(TareError::ZeroVoltage));
        assert_eq!(volt_mult(15.7, f32::NAN, 12.0), Err(TareError::ZeroVoltage));
        assert_eq!(
            amp_scale(27.32, 0.0, 0.0, 0.55),
            Err(TareError::ZeroCurrent)
        );
        assert_eq!(
            amp_scale(27.32, 0.0, 0.04, 0.55),
            Err(TareError::ZeroCurrent)
        );
        // Il multimetro a zero darebbe un moltiplicatore nullo: fuori.
        assert_eq!(
            volt_mult(15.7, 11.9, 0.0),
            Err(TareError::OutOfRange {
                param: "BATT_VOLT_MULT",
                value: 0.0
            })
        );
        // La scheda non vede il cambio di carico fra i due punti.
        assert_eq!(
            amp_two_point(27.32, 0.0, (0.50, 0.55), (0.52, 2.60)),
            Err(TareError::NoCurrentChange)
        );
        // Un moltiplicatore di prima non valido non dà la tensione del pin.
        assert!(matches!(
            amp_scale(0.0, 0.0, 0.5, 0.55),
            Err(TareError::OutOfRange {
                param: "BATT_AMP_PERVLT",
                ..
            })
        ));
        // Ogni errore dice la sua soglia e il suo caso, non un elenco di tutte.
        let v = TareError::ZeroVoltage.to_string();
        assert!(
            v.contains("tensione") && v.contains("1 V") && !v.contains("0,1 A"),
            "{v}"
        );
        let a = TareError::ZeroCurrent.to_string();
        assert!(
            a.contains("corrente") && a.contains("0,1 A") && !a.contains("1 V"),
            "{a}"
        );
        let c = TareError::NoCurrentChange.to_string();
        assert!(c.contains("due punti") || c.contains("nei due"), "{c}");
        // Un risultato non finito non si scrive «verrebbe —».
        let nan = TareError::OutOfRange {
            param: "BATT_VOLT_MULT",
            value: f32::NAN,
        }
        .to_string();
        assert!(
            !nan.contains("verrebbe") && nan.contains("BATT_VOLT_MULT"),
            "{nan}"
        );
        let neg = TareError::OutOfRange {
            param: "BATT_VOLT_MULT",
            value: -3.5,
        }
        .to_string();
        assert!(neg.contains("verrebbe −3,5"), "{neg}");
    }

    #[test]
    fn points_too_close() {
        assert_eq!(
            amp_two_point(27.32, 0.0, (0.50, 0.55), (0.80, 0.85)),
            Err(TareError::PointsTooClose)
        );
        assert!(TareError::PointsTooClose.to_string().contains("0,5 A"));
    }

    #[test]
    fn stale_or_missing_samples_do_not_average() {
        let t0 = Instant::now();
        let ms = |n: u64| t0 + Duration::from_millis(n);
        // 7 campioni a 2 Hz: troppo pochi.
        let mut a = Averager::new(WINDOW, MIN_SAMPLES);
        for i in 0..7 {
            put(&mut a, ms(i * 500), Some(12.0));
        }
        assert_eq!(
            a.mean(ms(3000)),
            Err(AverageError::TooFew { have: 7, need: 8 })
        );
        // Un `None` in mezzo vuota la finestra.
        let mut a = Averager::new(WINDOW, MIN_SAMPLES);
        for i in 0..11 {
            let v = if i == 5 { None } else { Some(12.0) };
            put(&mut a, ms(i * 500), v);
        }
        assert_eq!(
            a.mean(ms(5000)),
            Err(AverageError::TooFew { have: 5, need: 8 })
        );
        // Una finestra piena e buona dà la media.
        let mut a = Averager::new(WINDOW, MIN_SAMPLES);
        for i in 0..11 {
            put(
                &mut a,
                ms(i * 500),
                Some(if i % 2 == 0 { 11.9 } else { 12.1 }),
            );
        }
        let m = a.mean(ms(5000)).unwrap();
        assert_eq!(m.samples, 11);
        assert!(close(m.value, 11.9 + 0.2 * 5.0 / 11.0, 1e-4), "{}", m.value);
        assert!(close(m.spread, 0.2, 1e-4), "{}", m.spread);
        // L'ultimo campione più vecchio di 1 s: scaduta.
        assert_eq!(a.mean(ms(6001)), Err(AverageError::Stale));
        // Un buco di più di 1 s fra due campioni: la lettura si è fermata e
        // quello che c'era prima non vale.
        let mut a = Averager::new(WINDOW, MIN_SAMPLES);
        for n in [
            0, 500, 1000, 1500, 2000, 3200, 3400, 3600, 3800, 4000, 4200, 4400, 4600, 4800, 5000,
        ] {
            put(&mut a, ms(n), Some(12.0));
        }
        assert!(matches!(a.mean(ms(5000)), Err(AverageError::Short { .. })));
        // Campioni fitti ma solo nell'ultimo secondo: la finestra non è coperta.
        let mut a = Averager::new(WINDOW, MIN_SAMPLES);
        for i in 0..10 {
            put(&mut a, ms(4000 + i * 100), Some(12.0));
        }
        assert!(matches!(a.mean(ms(4900)), Err(AverageError::Short { .. })));
        // Un valore non finito è come un `None`.
        let mut a = Averager::new(WINDOW, MIN_SAMPLES);
        for i in 0..11 {
            let v = if i == 9 { Some(f32::NAN) } else { Some(12.0) };
            put(&mut a, ms(i * 500), v);
        }
        assert_eq!(
            a.mean(ms(5000)),
            Err(AverageError::TooFew { have: 1, need: 8 })
        );
        // Nessun campione.
        let a = Averager::new(WINDOW, MIN_SAMPLES);
        assert_eq!(
            a.mean(ms(0)),
            Err(AverageError::TooFew { have: 0, need: 8 })
        );
    }

    #[test]
    fn the_same_message_counts_once() {
        let t0 = Instant::now();
        let ms = |n: u64| t0 + Duration::from_millis(n);
        // Lo stesso messaggio chiesto a ogni fotogramma: un campione solo.
        let mut a = Averager::new(Duration::from_secs(1), 1);
        for _ in 0..100 {
            a.push(Some((ms(0), 12.0)));
        }
        assert_eq!(a.mean(ms(0)).map(|m| m.samples), Ok(1));
        // Un messaggio più vecchio dell'ultimo non rientra, nemmeno dopo un
        // buco della lettura.
        put(&mut a, ms(500), Some(13.0));
        put(&mut a, ms(0), Some(99.0));
        put(&mut a, ms(500), Some(99.0));
        assert_eq!(a.mean(ms(500)).map(|m| m.samples), Ok(2));
        a.push(None);
        a.push(Some((ms(500), 13.0)));
        assert_eq!(
            a.mean(ms(500)),
            Err(AverageError::TooFew { have: 0, need: 1 })
        );
    }

    #[test]
    fn a_stopped_flow_goes_stale_while_the_page_keeps_asking() {
        let t0 = Instant::now();
        let ms = |n: u64| t0 + Duration::from_millis(n);
        let mut a = Averager::new(WINDOW, MIN_SAMPLES);
        for i in 0..11 {
            put(&mut a, ms(i * 500), Some(12.0));
        }
        assert!(a.mean(ms(5000)).is_ok());
        // Il messaggio non arriva più; a ogni fotogramma si rimette lo stesso.
        for frame in (5100..=9000).step_by(100) {
            a.push(Some((ms(5000), 12.0)));
            let r = a.mean(ms(frame));
            if frame <= 6000 {
                assert!(r.is_ok(), "{frame}: {r:?}");
            } else {
                assert_eq!(r, Err(AverageError::Stale), "{frame}");
            }
        }
        // Passata la finestra intera resta «ferma», non «0 su 8».
        assert_eq!(a.mean(ms(30_000)), Err(AverageError::Stale));
    }

    #[test]
    fn average_errors_say_what_is_wrong() {
        let few = AverageError::TooFew { have: 5, need: 8 }.to_string();
        assert!(few.contains("5 su 8"), "{few}");
        let stale = AverageError::Stale.to_string();
        assert!(
            stale.contains("si è fermata") && stale.contains("1 s"),
            "{stale}"
        );
        let short = AverageError::Short {
            covered: Duration::from_millis(3290),
            needed: Duration::from_secs(4),
        }
        .to_string();
        assert!(
            short.contains("3,2 s") && short.contains("almeno 4"),
            "{short}"
        );
        // Il tempo che serve è quello della finestra dell'istanza.
        let t0 = Instant::now();
        let mut a = Averager::new(Duration::from_secs(10), 1);
        put(&mut a, t0, Some(1.0));
        assert_eq!(
            a.mean(t0),
            Err(AverageError::Short {
                covered: Duration::ZERO,
                needed: Duration::from_secs(9)
            })
        );
    }

    #[test]
    fn old_samples_leave_the_window() {
        let t0 = Instant::now();
        let ms = |n: u64| t0 + Duration::from_millis(n);
        let mut a = Averager::new(WINDOW, MIN_SAMPLES);
        for i in 0..21 {
            put(&mut a, ms(i * 500), Some(if i <= 10 { 10.0 } else { 12.0 }));
        }
        // A 10,25 s la finestra è [5,25 s, 10,25 s]: restano i 10 campioni a 12 V.
        let m = a.mean(ms(10_250)).unwrap();
        assert_eq!(m.samples, 10);
        assert!(close(m.value, 12.0, 1e-6));
    }

    #[test]
    fn per_cell_divides() {
        assert!(per_cell(11.1, 3).is_some_and(|c| close(c, 3.7, 1e-6)));
        assert_eq!(per_cell(11.1, 0), None);
    }

    fn owner() -> HashMap<String, f32> {
        [
            ("BATT_ARM_VOLT", 11.3),
            ("BATT_LOW_VOLT", 10.5),
            ("BATT_CRT_VOLT", 10.2),
            ("MOT_BAT_VOLT_MIN", 9.9),
            ("BATT_FS_LOW_ACT", 2.0),
            ("BATT_FS_CRT_ACT", 1.0),
        ]
        .into_iter()
        .map(|(n, v)| (n.to_string(), v))
        .collect()
    }

    #[test]
    fn threshold_advice_on_the_owner_values() {
        assert_eq!(threshold_advice(&owner(), 3), Vec::<String>::new());
        let mut p = owner();
        p.insert("BATT_CRT_VOLT".into(), 10.6);
        let a = threshold_advice(&p, 3);
        assert_eq!(a.len(), 1, "{a:?}");
        assert!(a[0].contains("BATT_CRT_VOLT sopra BATT_LOW_VOLT"), "{a:?}");
        assert!(a[0].contains("10,6 V"), "{a:?}");
    }

    #[test]
    fn threshold_advice_on_order_and_actions() {
        let mut p = owner();
        p.insert("BATT_ARM_VOLT".into(), 10.5);
        p.insert("MOT_BAT_VOLT_MIN".into(), 10.4);
        p.insert("BATT_FS_CRT_ACT".into(), 2.0);
        p.insert("BATT_FS_LOW_ACT".into(), 1.0);
        let a = threshold_advice(&p, 3);
        assert_eq!(a.len(), 3, "{a:?}");
        assert!(
            a[0].contains("BATT_ARM_VOLT uguale a BATT_LOW_VOLT"),
            "{a:?}"
        );
        assert!(
            a[1].contains("BATT_CRT_VOLT sotto MOT_BAT_VOLT_MIN"),
            "{a:?}"
        );
        assert!(a[2].contains("BATT_FS_CRT_ACT"), "{a:?}");
        // Le soglie a 0 sono spente: non si confrontano.
        let mut p = owner();
        p.insert("BATT_ARM_VOLT".into(), 0.0);
        p.insert("MOT_BAT_VOLT_MIN".into(), 0.0);
        assert_eq!(threshold_advice(&p, 3), Vec::<String>::new());
        // Una critica che solo avvisa con la bassa che fa qualcosa.
        let mut p = owner();
        p.insert("BATT_FS_CRT_ACT".into(), 0.0);
        assert_eq!(threshold_advice(&p, 3).len(), 1);
        // Senza valori letti nessun consiglio, e nessuna azione sconosciuta
        // giudicata.
        assert_eq!(threshold_advice(&HashMap::new(), 3), Vec::<String>::new());
        let mut p = owner();
        p.insert("BATT_FS_CRT_ACT".into(), 9.0);
        assert_eq!(threshold_advice(&p, 3), Vec::<String>::new());
    }
}
