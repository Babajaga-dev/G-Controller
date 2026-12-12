//! La proposta del filtro notch armonico (`INS_HNTCH_*`), decisione 10 del piano
//! della Configurazione, impostato a mano con l'aiuto della pagina: l'utente
//! scrive la frequenza in hover letta dal log, G-Controller ricava i parametri
//! dalla frequenza e dalla spinta in hover imparata dalla scheda. Senza stato e
//! senza I/O; senza analisi automatica del log.
//!
//! Il firmware (ArduPilot master, `AP_Vehicle::update_throttle_notch`, letto il 03/12):
//! con `INS_HNTCH_MODE` 1 il centro del notch è
//! `FREQ × √(gas / REF)`, con `REF` 0 il notch resta fisso. Il centro non
//! scende sotto `FREQ × FM_RAT` (`HarmonicNotchFilter::set_center_frequency`: un
//! centro più basso si porta al minimo, con l'attenuazione che sfuma). Perciò, con una frequenza minima da coprire,
//! `FREQ` è la minima e `REF` = spinta in hover × (minima / hover)²: a gas di
//! hover il centro torna sulla frequenza in hover. `FM_RAT` resta al suo valore
//! (1,0 di fabbrica: il centro non scende sotto `FREQ`).
//!
//! Gli intervalli sono i metadati della 4.8 (`apm.pdef.json`): `FREQ` 10–495 Hz,
//! `BW` 5–250 Hz, `MOT_THST_HOVER` 0,125–0,6875, `OPTS` a 7 bit.

use std::fmt;

/// Il bit di `INS_HNTCH_OPTS` «EnableOnAllIMUs» (valore `1 << 3`,
/// `HarmonicNotchFilterParams::Options`).
pub const ALL_IMUS_BIT: u8 = 3;

/// `INS_HNTCH_FREQ`: intervallo dei metadati, in Hz.
const FREQ_MIN: f32 = 10.0;
const FREQ_MAX: f32 = 495.0;
/// `MOT_THST_HOVER`: intervallo dei metadati.
const THRUST_MIN: f32 = 0.125;
const THRUST_MAX: f32 = 0.6875;
/// Il firmware tiene il centro del notch ad almeno questa parte della banda
/// (`bandwidth_limit = bandwidth_hz * 0.52` in `HarmonicNotchFilter::init`, usato
/// per il calcolo di A e Q).
const BAND_CENTER_LIMIT: f64 = 0.52;
/// `INS_HNTCH_OPTS` ha sette bit (0–6).
const OPTS_MAX: f32 = 127.0;

/// I dati della proposta.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NotchInputs {
    /// La frequenza del rumore dei motori in hover, in Hz, letta dal log.
    pub hover_hz: f32,
    /// La frequenza più bassa da coprire, in Hz, se l'utente la scrive.
    pub min_hz: Option<f32>,
    /// La spinta in hover imparata dalla scheda (`MOT_THST_HOVER`): una frazione
    /// della spinta massima, senza unità, da 0,125 a 0,6875 (fuori: `ThrustOutOfRange`).
    /// Il tipo non sa se il numero è stato imparato: il chiamante non passa mai una
    /// spinta non letta, in dubbio o di cui l'operatore non ha confermato l'hover
    /// (la pagina del notch lo prova dal suo lato, `thrust_for_notch`).
    pub hover_thrust: f32,
    /// Il valore attuale di `INS_HNTCH_OPTS`.
    pub opts: f32,
}

/// Perché la proposta non si può fare.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NotchError {
    /// La frequenza in hover non è nell'intervallo di `INS_HNTCH_FREQ`.
    HoverOutOfRange,
    /// La frequenza minima supera quella in hover.
    MinAboveHover,
    /// La frequenza minima non è nell'intervallo di `INS_HNTCH_FREQ`.
    MinOutOfRange,
    /// La banda (metà dell'hover) è troppo larga per la frequenza minima.
    BandOutOfRange,
    /// La spinta in hover non è nell'intervallo di `MOT_THST_HOVER`.
    ThrustOutOfRange,
    /// `INS_HNTCH_OPTS` attuale non è un intero da 0 a 127.
    OptsOutOfRange,
}

impl fmt::Display for NotchError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            NotchError::HoverOutOfRange => f.write_str(
                "la frequenza in hover deve stare fra 10 e 495 Hz (intervallo di INS_HNTCH_FREQ)",
            ),
            NotchError::MinAboveHover => {
                f.write_str("la frequenza minima non può superare quella in hover")
            }
            NotchError::MinOutOfRange => f.write_str(
                "la frequenza minima deve stare fra 10 e 495 Hz (intervallo di INS_HNTCH_FREQ)",
            ),
            NotchError::BandOutOfRange => f.write_str(
                "la banda del notch (INS_HNTCH_BW, da 5 a 250 Hz, metà della frequenza in hover) \
                 è troppo larga per questa frequenza minima: il firmware tiene il centro del \
                 notch ad almeno 0,52 volte la banda, quindi la minima deve essere almeno 0,26 \
                 volte la frequenza in hover",
            ),
            NotchError::ThrustOutOfRange => f.write_str(
                "la spinta in hover deve stare fra 0,125 e 0,6875 (intervallo di MOT_THST_HOVER)",
            ),
            NotchError::OptsOutOfRange => f.write_str(
                "INS_HNTCH_OPTS sulla scheda non è un intero da 0 a 127: non si può accendere il bit",
            ),
        }
    }
}

impl std::error::Error for NotchError {}

fn in_range(x: f32, low: f32, high: f32) -> bool {
    x.is_finite() && (low..=high).contains(&x)
}

/// I parametri da scrivere, nell'ordine: frequenza, banda, riferimento di gas,
/// modo (1, legato al gas), accensione e opzioni con il bit «tutte le IMU» in
/// più. `HMNCS`, `ATT` e `FM_RAT` non si toccano.
pub fn proposal(i: &NotchInputs) -> Result<Vec<(String, f32)>, NotchError> {
    if !in_range(i.hover_hz, FREQ_MIN, FREQ_MAX) {
        return Err(NotchError::HoverOutOfRange);
    }
    if !in_range(i.hover_thrust, THRUST_MIN, THRUST_MAX) {
        return Err(NotchError::ThrustOutOfRange);
    }
    if !(i.opts.is_finite() && i.opts.fract() == 0.0 && (0.0..=OPTS_MAX).contains(&i.opts)) {
        return Err(NotchError::OptsOutOfRange);
    }
    let hover = f64::from(i.hover_hz);
    let bandwidth = hover / 2.0;
    let (freq, reference) = match i.min_hz {
        None => (hover, f64::from(i.hover_thrust)),
        Some(min) => {
            if !in_range(min, FREQ_MIN, FREQ_MAX) {
                return Err(NotchError::MinOutOfRange);
            }
            if min > i.hover_hz {
                return Err(NotchError::MinAboveHover);
            }
            let min = f64::from(min);
            if min < BAND_CENTER_LIMIT * bandwidth {
                return Err(NotchError::BandOutOfRange);
            }
            let ratio = min / hover;
            (min, f64::from(i.hover_thrust) * ratio * ratio)
        }
    };
    // `opts` è un intero da 0 a 127: il cast non perde niente.
    let opts = (i.opts as u8) | (1 << ALL_IMUS_BIT);
    Ok(vec![
        ("INS_HNTCH_FREQ".to_string(), freq as f32),
        ("INS_HNTCH_BW".to_string(), bandwidth as f32),
        ("INS_HNTCH_REF".to_string(), reference as f32),
        ("INS_HNTCH_MODE".to_string(), 1.0),
        ("INS_HNTCH_ENABLE".to_string(), 1.0),
        ("INS_HNTCH_OPTS".to_string(), f32::from(opts)),
    ])
}

/// Il primo passo: i parametri `INS_HNTCH_*` oltre all'accensione compaiono
/// alla rilettura o, se no, solo dopo il riavvio della scheda.
pub fn enable_step() -> Vec<(String, f32)> {
    vec![("INS_HNTCH_ENABLE".to_string(), 1.0)]
}

/// La registrazione dei campioni grezzi della IMU 1, per la prova 11.4.
/// `INS_LOG_BAT_OPT` non si tocca.
pub fn log_step() -> Vec<(String, f32)> {
    vec![("INS_LOG_BAT_MASK".to_string(), 1.0)]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn inputs(hover_hz: f32, min_hz: Option<f32>, hover_thrust: f32, opts: f32) -> NotchInputs {
        NotchInputs {
            hover_hz,
            min_hz,
            hover_thrust,
            opts,
        }
    }

    fn get(list: &[(String, f32)], name: &str) -> f32 {
        list.iter()
            .find(|(n, _)| n == name)
            .unwrap_or_else(|| panic!("{name} non proposto"))
            .1
    }

    #[test]
    fn hover_only() {
        let p = proposal(&inputs(80.0, None, 0.35, 0.0)).unwrap();
        assert_eq!(get(&p, "INS_HNTCH_FREQ"), 80.0);
        assert_eq!(get(&p, "INS_HNTCH_BW"), 40.0);
        assert_eq!(get(&p, "INS_HNTCH_REF"), 0.35);
        assert_eq!(get(&p, "INS_HNTCH_MODE"), 1.0);
        assert_eq!(get(&p, "INS_HNTCH_ENABLE"), 1.0);
        assert_eq!(get(&p, "INS_HNTCH_OPTS"), 8.0);
        // Nessun nome fuori dal brief: HMNCS, ATT e FM_RAT non si toccano.
        assert_eq!(p.len(), 6);
    }

    #[test]
    fn with_min_frequency() {
        let p = proposal(&inputs(80.0, Some(60.0), 0.35, 0.0)).unwrap();
        assert_eq!(get(&p, "INS_HNTCH_FREQ"), 60.0);
        assert_eq!(get(&p, "INS_HNTCH_BW"), 40.0);
        let r = get(&p, "INS_HNTCH_REF");
        assert!((r - 0.196_875).abs() < 1e-6, "{r}");
        // A gas di hover il notch cade sulla frequenza in hover:
        // FREQ × √(spinta / REF) = 60 × √(0,35 / 0,196875) = 80.
        let at_hover = 60.0 * (0.35_f64 / f64::from(r)).sqrt();
        assert!((at_hover - 80.0).abs() < 1e-3, "{at_hover}");
    }

    #[test]
    fn keeps_other_option_bits() {
        let p = proposal(&inputs(80.0, None, 0.35, 2.0)).unwrap();
        assert_eq!(get(&p, "INS_HNTCH_OPTS"), 10.0);
        // Il bit c'è già: il valore non cambia.
        let p = proposal(&inputs(80.0, None, 0.35, 10.0)).unwrap();
        assert_eq!(get(&p, "INS_HNTCH_OPTS"), 10.0);
    }

    #[test]
    fn out_of_range() {
        assert_eq!(
            proposal(&inputs(5.0, None, 0.35, 0.0)),
            Err(NotchError::HoverOutOfRange)
        );
        assert_eq!(
            proposal(&inputs(500.0, None, 0.35, 0.0)),
            Err(NotchError::HoverOutOfRange)
        );
        assert_eq!(
            proposal(&inputs(f32::NAN, None, 0.35, 0.0)),
            Err(NotchError::HoverOutOfRange)
        );
        assert_eq!(
            proposal(&inputs(80.0, Some(90.0), 0.35, 0.0)),
            Err(NotchError::MinAboveHover)
        );
        assert_eq!(
            proposal(&inputs(80.0, Some(8.0), 0.35, 0.0)),
            Err(NotchError::MinOutOfRange)
        );
        assert_eq!(
            proposal(&inputs(80.0, Some(f32::NAN), 0.35, 0.0)),
            Err(NotchError::MinOutOfRange)
        );
        assert_eq!(
            proposal(&inputs(80.0, None, 0.9, 0.0)),
            Err(NotchError::ThrustOutOfRange)
        );
        assert_eq!(
            proposal(&inputs(80.0, None, 0.1, 0.0)),
            Err(NotchError::ThrustOutOfRange)
        );
        assert_eq!(
            proposal(&inputs(80.0, None, f32::NAN, 0.0)),
            Err(NotchError::ThrustOutOfRange)
        );
    }

    #[test]
    fn range_edges_are_accepted() {
        assert!(proposal(&inputs(10.0, None, 0.125, 0.0)).is_ok());
        assert!(proposal(&inputs(495.0, None, 0.6875, 0.0)).is_ok());
        // Minima uguale all'hover: stessa proposta di «solo hover».
        let p = proposal(&inputs(80.0, Some(80.0), 0.35, 0.0)).unwrap();
        assert_eq!(get(&p, "INS_HNTCH_REF"), 0.35);
    }

    /// Il firmware tiene il centro del notch ad almeno 0,52 volte la banda
    /// (`HarmonicNotchFilter::init`): con la banda a metà dell'hover, la minima
    /// non può scendere sotto 0,26 volte l'hover.
    #[test]
    fn band_too_wide_for_the_minimum() {
        assert_eq!(
            proposal(&inputs(100.0, Some(20.0), 0.35, 0.0)),
            Err(NotchError::BandOutOfRange)
        );
        assert!(proposal(&inputs(100.0, Some(26.0), 0.35, 0.0)).is_ok());
    }

    #[test]
    fn unusable_options_are_refused() {
        for bad in [f32::NAN, f32::INFINITY, -1.0, 2.5, 128.0] {
            assert_eq!(
                proposal(&inputs(80.0, None, 0.35, bad)),
                Err(NotchError::OptsOutOfRange),
                "{bad}"
            );
        }
        assert!(proposal(&inputs(80.0, None, 0.35, 127.0)).is_ok());
    }

    #[test]
    fn steps_and_bit() {
        assert_eq!(enable_step(), vec![("INS_HNTCH_ENABLE".to_string(), 1.0)]);
        assert_eq!(log_step(), vec![("INS_LOG_BAT_MASK".to_string(), 1.0)]);
        assert_eq!(ALL_IMUS_BIT, 3);
    }

    #[test]
    fn errors_name_the_metadata_range() {
        let text = |e: NotchError| e.to_string();
        assert!(text(NotchError::HoverOutOfRange).contains("10 e 495 Hz"));
        assert!(text(NotchError::MinOutOfRange).contains("10 e 495 Hz"));
        assert!(text(NotchError::ThrustOutOfRange).contains("0,125 e 0,6875"));
        assert!(text(NotchError::BandOutOfRange).contains("da 5 a 250 Hz"));
        assert!(text(NotchError::OptsOutOfRange).contains("INS_HNTCH_OPTS"));
        assert!(text(NotchError::MinAboveHover).contains("hover"));
    }
}
