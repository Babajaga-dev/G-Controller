//! Verifica della bussola dopo il riavvio, con i soli dati della scheda.
//!
//! La scheda monta ArduCopter V4.8.0-dev, una versione di sviluppo di
//! `master` (detto dal proprietario il 01/12/2026). Ogni regola del firmware
//! qui sotto è letta sul sorgente di ArduPilot `master` il 03/12/2026, con il
//! file da cui viene.
//!
//! Due provenienze, sempre separate come in `accel_check`:
//! - quello che dice la scheda: i testi PreArm della bussola (`MagPrearm`, il
//!   verdetto);
//! - quello che calcola G-Controller (`COMPUTED_SOURCE`) sui valori letti
//!   dalla scheda: il campo contro la fascia dell'armamento
//!   (`ARMING_FIELD_MG`), l'accordo fra le bussole con i limiti di
//!   `Compass::consistent` (`CONSISTENCY`), l'inclinazione misurata, il giro
//!   lento (`SpinCheck`) e la prua contro la rotta del GPS (`HeadingCheck`),
//!   con le tolleranze della procedura (`POST_CAL`).
//!
//! Le verifiche che vogliono il modello magnetico (l'inclinazione e
//! l'intensità attese alla posizione del GPS) stanno in `calc::wmm`, sopra
//! le stesse tolleranze (`POST_CAL.inclination_deg`).

use super::{angle_deg, norm, wrap_deg, V3};

pub use super::accel_check::COMPUTED_SOURCE;

/// La fascia del campo della bussola principale per l'armamento, in mG:
/// `AP_ARMING_COMPASS_MAGFIELD_MIN` 185 e `AP_ARMING_COMPASS_MAGFIELD_MAX`
/// 875 (`libraries/AP_Arming/AP_Arming.cpp`, `compass_checks`, master letto
/// il 03/12/2026). Il controllo fallisce sotto il minimo o sopra il massimo:
/// gli estremi passano.
pub const ARMING_FIELD_MG: (f64, f64) = (185.0, 875.0);

/// L'intensità di un campo in mG e se sta nella fascia dell'armamento.
pub fn arming_field(field_mg: V3) -> (f64, bool) {
    let len = norm(field_mg);
    (len, len >= ARMING_FIELD_MG.0 && len <= ARMING_FIELD_MG.1)
}

/// I limiti di `Compass::consistent`, che la scheda usa per «Compasses
/// inconsistent»: `AP_COMPASS_MAX_XYZ_ANG_DIFF` 90°,
/// `AP_COMPASS_MAX_XY_ANG_DIFF` 60° e `AP_COMPASS_MAX_XY_LENGTH_DIFF` 200
/// (`libraries/AP_Compass/AP_Compass.h`, master letto il 03/12/2026; il file
/// non dà l'unità, che è quella dei campi della bussola, mG).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ConsistencyLimits {
    pub xyz_deg: f64,
    pub xy_deg: f64,
    pub xy_length_mg: f64,
}

pub const CONSISTENCY: ConsistencyLimits = ConsistencyLimits {
    xyz_deg: 90.0,
    xy_deg: 60.0,
    xy_length_mg: 200.0,
};

/// Il confronto di una bussola con la principale, come in
/// `Compass::consistent` (`AP_Compass.cpp`, master letto il 03/12/2026):
/// l'angolo fra i due campi, l'angolo fra le loro parti orizzontali (la
/// prua) e la lunghezza della differenza delle parti orizzontali.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Consistency {
    /// `None` se uno dei campi è nullo.
    pub xyz_deg: Option<f64>,
    /// `None` se una delle parti orizzontali è nulla: per il firmware una
    /// parte orizzontale nulla della bussola confrontata è già un disaccordo.
    pub xy_deg: Option<f64>,
    pub xy_length_mg: f64,
}

impl Consistency {
    /// Ogni confronto entro `CONSISTENCY`; falso anche con una parte
    /// orizzontale nulla, come nel firmware.
    pub fn ok(&self) -> bool {
        self.xyz_deg.is_some_and(|a| a <= CONSISTENCY.xyz_deg)
            && self.xy_deg.is_some_and(|a| a <= CONSISTENCY.xy_deg)
            && self.xy_length_mg <= CONSISTENCY.xy_length_mg
    }
}

/// `other` confrontata con la bussola principale `primary`, tutti e due in mG
/// nel riferimento del corpo (RAW_IMU e SCALED_IMU2 portano `get_field` di
/// ogni bussola, già corretto).
pub fn consistency(primary: V3, other: V3) -> Consistency {
    let flat = |v: V3| [v[0], v[1], 0.0];
    let d = [primary[0] - other[0], primary[1] - other[1], 0.0];
    Consistency {
        xyz_deg: angle_deg(other, primary),
        xy_deg: angle_deg(flat(other), flat(primary)),
        xy_length_mg: norm(d),
    }
}

/// L'inclinazione del campo in gradi, positiva verso il basso: il campo
/// portato nel piano orizzontale con rollio e beccheggio, senza l'imbardata
/// (formula del piano, task 8, `level_field`). `None` con un campo nullo o un
/// ingresso che non è un numero.
pub fn measured_inclination_deg(mag_body: V3, roll_rad: f64, pitch_rad: f64) -> Option<f64> {
    let level = level_field(mag_body, roll_rad, pitch_rad)?;
    Some(level[2].atan2(level[0].hypot(level[1])).to_degrees())
}

/// Il campo del drone `b` (assi del corpo) riportato in orizzontale con
/// rollio φ e beccheggio θ, senza l'imbardata:
/// - x = bx·cosθ + (by·sinφ + bz·cosφ)·sinθ;
/// - y = by·cosφ − bz·sinφ;
/// - z = −bx·sinθ + (by·sinφ + bz·cosφ)·cosθ.
///
/// `None` per un campo nullo o un ingresso che non è un numero.
pub(super) fn level_field(b: V3, roll: f64, pitch: f64) -> Option<V3> {
    let n = norm(b);
    if !(n.is_finite() && roll.is_finite() && pitch.is_finite()) || n < 1e-9 {
        return None;
    }
    let (sr, cr) = roll.sin_cos();
    let (sp, cp) = pitch.sin_cos();
    let yz = b[1] * sr + b[2] * cr;
    Some([
        b[0] * cp + yz * sp,
        b[1] * cr - b[2] * sr,
        -b[0] * sp + yz * cp,
    ])
}

/// Le tolleranze delle verifiche dopo il riavvio (decisione 14 del piano,
/// tolleranze della procedura, da tarare al banco).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PostCalTolerances {
    /// |ΔI| fra l'inclinazione misurata e quella del modello WMM2025, in
    /// gradi (`calc::wmm::inclination_check`).
    pub inclination_deg: f64,
    /// Dispersione di |B| nel giro lento, in % della media.
    pub b_spread_pct: f64,
    /// Dispersione dell'inclinazione nel giro lento, in gradi.
    pub i_spread_deg: f64,
    /// Errore medio della prua contro la rotta del GPS, in gradi.
    pub heading_deg: f64,
    /// La velocità minima per un campione della prua, in m/s.
    pub walk_speed_m_s: f64,
    /// I campioni che servono per un giudizio del giro lento (2 s a 25 Hz).
    pub spin_samples: usize,
    /// I campioni che servono per un giudizio della prua (10 s a 5 Hz).
    pub walk_samples: usize,
}

pub const POST_CAL: PostCalTolerances = PostCalTolerances {
    inclination_deg: 3.0,
    b_spread_pct: 10.0,
    i_spread_deg: 6.0,
    heading_deg: 10.0,
    walk_speed_m_s: 1.0,
    spin_samples: 50,
    walk_samples: 50,
};

/// Il giro lento: |B| e inclinazione di ogni campione, tenuti come minimo,
/// massimo e somma (la memoria non cresce con il giro).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct SpinCheck {
    samples: usize,
    b: Span,
    i: Span,
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
struct Span {
    min: f64,
    max: f64,
    sum: f64,
}

impl Span {
    fn push(&mut self, v: f64, first: bool) {
        if first {
            *self = Span {
                min: v,
                max: v,
                sum: 0.0,
            };
        }
        self.min = self.min.min(v);
        self.max = self.max.max(v);
        self.sum += v;
    }
}

/// Il riassunto del giro lento.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SpinStats {
    pub samples: usize,
    pub b_mean_mg: f64,
    /// (max − min) di |B| / media × 100.
    pub b_spread_pct: f64,
    pub i_mean_deg: f64,
    /// max − min dell'inclinazione.
    pub i_spread_deg: f64,
}

impl SpinStats {
    /// Abbastanza campioni per un giudizio (`POST_CAL.spin_samples`).
    pub fn enough(&self) -> bool {
        self.samples >= POST_CAL.spin_samples
    }

    pub fn b_ok(&self) -> bool {
        self.b_spread_pct <= POST_CAL.b_spread_pct
    }

    pub fn i_ok(&self) -> bool {
        self.i_spread_deg <= POST_CAL.i_spread_deg
    }
}

impl SpinCheck {
    /// Un campione: il campo in mG nel riferimento del corpo, rollio e
    /// beccheggio di ATTITUDE. Un campo nullo non conta.
    pub fn push(&mut self, mag_body: V3, roll_rad: f64, pitch_rad: f64) {
        let Some(i) = measured_inclination_deg(mag_body, roll_rad, pitch_rad) else {
            return;
        };
        let first = self.samples == 0;
        self.b.push(norm(mag_body), first);
        self.i.push(i, first);
        self.samples += 1;
    }

    /// `None` senza campioni o con |B| medio nullo.
    pub fn stats(&self) -> Option<SpinStats> {
        if self.samples == 0 {
            return None;
        }
        let n = self.samples as f64;
        let b_mean = self.b.sum / n;
        (b_mean > 0.0).then(|| SpinStats {
            samples: self.samples,
            b_mean_mg: b_mean,
            b_spread_pct: (self.b.max - self.b.min) / b_mean * 100.0,
            i_mean_deg: self.i.sum / n,
            i_spread_deg: self.i.max - self.i.min,
        })
    }
}

/// La prua contro la rotta del GPS camminando dritto: la media circolare di
/// `wrap_deg(yaw − cog)` dei campioni ad almeno `POST_CAL.walk_speed_m_s`.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct HeadingCheck {
    samples: usize,
    sin: f64,
    cos: f64,
}

impl HeadingCheck {
    /// Un campione: la prua di ATTITUDE e la rotta di GPS_RAW_INT in gradi,
    /// la velocità al suolo in m/s; sotto la velocità minima non conta.
    pub fn push(&mut self, yaw_deg: f64, cog_deg: f64, speed_m_s: f64) {
        if speed_m_s < POST_CAL.walk_speed_m_s {
            return;
        }
        let e = wrap_deg(yaw_deg - cog_deg).to_radians();
        self.sin += e.sin();
        self.cos += e.cos();
        self.samples += 1;
    }

    /// L'errore medio con il segno, in gradi; `None` senza campioni o con
    /// errori che si annullano.
    pub fn mean_error_deg(&self) -> Option<f64> {
        (self.samples > 0 && self.sin.hypot(self.cos) > 1e-9)
            .then(|| self.sin.atan2(self.cos).to_degrees())
    }

    pub fn samples(&self) -> usize {
        self.samples
    }
}

/// I testi PreArm della scheda sulla bussola: quello che dice la scheda, il
/// verdetto. Da `compass_checks` (`libraries/AP_Arming/AP_Arming.cpp`) e
/// `Compass::configured` (`libraries/AP_Compass/AP_Compass.cpp`), master
/// letto il 03/12/2026, con il prefisso «PreArm: » o, armando, «Arm: ».
/// **Nessun testo ricevuto non vuol dire «ok»**: `compass_checks` si ferma
/// al primo controllo fallito, salta tutto senza la bussola principale per la
/// prua (`use_for_yaw(0)`) o con il bit della bussola di `ARMING_SKIPCHK`, e
/// i PreArm si mostrano ogni 30 s.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MagPrearm {
    /// «Compass calibration running».
    CalibrationRunning,
    /// «Compass calibrated requires reboot».
    RequiresReboot,
    /// «Compass N not healthy».
    NotHealthy,
    /// «Compass N not found» (`configured`).
    NotFound,
    /// «Compass order change requires reboot» (`configured`).
    OrderChanged,
    /// «Compass not calibrated» (`configured`): offset nulli o
    /// `COMPASS_DEV_ID*` diverso dal sensore trovato.
    NotCalibrated,
    /// «Compass offsets too high».
    OffsetsTooHigh,
    /// «Check mag field: …»: fuori da `ARMING_FIELD_MG`.
    FieldRange,
    /// «Compasses inconsistent» (`CONSISTENCY`).
    Inconsistent,
    /// «Check mag field (xy diff…» o «(z diff…»: il campo contro il modello
    /// della scheda alla sua posizione.
    EarthField,
}

impl MagPrearm {
    pub const ALL: [MagPrearm; 10] = [
        MagPrearm::CalibrationRunning,
        MagPrearm::RequiresReboot,
        MagPrearm::NotHealthy,
        MagPrearm::NotFound,
        MagPrearm::OrderChanged,
        MagPrearm::NotCalibrated,
        MagPrearm::OffsetsTooHigh,
        MagPrearm::FieldRange,
        MagPrearm::Inconsistent,
        MagPrearm::EarthField,
    ];

    /// Il testo di uno STATUSTEXT; `None` per ogni altro testo.
    pub fn from_statustext(text: &str) -> Option<MagPrearm> {
        let numbered = |tail: &str| {
            text.split("Compass ")
                .skip(1)
                .any(|rest| match rest.split_once(' ') {
                    Some((n, after)) => {
                        !n.is_empty()
                            && n.chars().all(|c| c.is_ascii_digit())
                            && after.starts_with(tail)
                    }
                    None => false,
                })
        };
        let found = |part: &str| text.contains(part);
        Some(if found("Compass calibration running") {
            MagPrearm::CalibrationRunning
        } else if found("Compass calibrated requires reboot") {
            MagPrearm::RequiresReboot
        } else if numbered("not healthy") {
            MagPrearm::NotHealthy
        } else if numbered("not found") {
            MagPrearm::NotFound
        } else if found("Compass order change requires reboot") {
            MagPrearm::OrderChanged
        } else if found("Compass not calibrated") {
            MagPrearm::NotCalibrated
        } else if found("Compass offsets too high") {
            MagPrearm::OffsetsTooHigh
        } else if found("Check mag field:") {
            MagPrearm::FieldRange
        } else if found("Compasses inconsistent") {
            MagPrearm::Inconsistent
        } else if found("Check mag field (") {
            MagPrearm::EarthField
        } else {
            return None;
        })
    }

    /// Che cosa vuol dire per il pilota.
    pub fn sentence(self) -> &'static str {
        match self {
            MagPrearm::CalibrationRunning => "La scheda sta ancora calibrando la bussola.",
            MagPrearm::RequiresReboot => "La scheda chiede un riavvio per usare la calibrazione.",
            MagPrearm::NotHealthy => "La scheda dice che una bussola non risponde bene.",
            MagPrearm::NotFound => "La scheda non trova una bussola del suo elenco.",
            MagPrearm::OrderChanged => {
                "L'ordine delle bussole è cambiato: la scheda chiede un riavvio."
            }
            MagPrearm::NotCalibrated => {
                "La scheda non trova la calibrazione di una bussola usata: rifalla."
            }
            MagPrearm::OffsetsTooHigh => {
                "Gli offset superano COMPASS_OFFS_MAX: c'è un disturbo vicino alla bussola."
            }
            MagPrearm::FieldRange => {
                "Il campo della bussola principale è fuori dalla fascia dell'armamento."
            }
            MagPrearm::Inconsistent => "Le bussole non sono d'accordo fra loro.",
            MagPrearm::EarthField => {
                "Il campo non coincide con quello atteso dalla scheda alla sua posizione."
            }
        }
    }

    /// La calibrazione non vale finché la scheda lo dice: tutti tranne la
    /// calibrazione ancora in corso e le richieste di riavvio.
    pub fn is_wrong(self) -> bool {
        !matches!(
            self,
            MagPrearm::CalibrationRunning | MagPrearm::RequiresReboot | MagPrearm::OrderChanged
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: f64, b: f64, tol: f64) -> bool {
        (a - b).abs() <= tol
    }

    /// Il campo di `Pose::mag_mgauss` del finto: un campo della terra di
    /// `total` mG con inclinazione `incl`, visto con rollio, beccheggio e
    /// imbardata (NED → corpo, ZYX).
    fn body_field(total: f64, incl: f64, roll: f64, pitch: f64, yaw: f64) -> V3 {
        let (i, r, p, y) = (
            incl.to_radians(),
            roll.to_radians(),
            pitch.to_radians(),
            yaw.to_radians(),
        );
        let ned = [total * i.cos(), 0.0, total * i.sin()];
        // Imbardata, poi beccheggio, poi rollio (terra → corpo).
        let (sy, cy) = y.sin_cos();
        let a = [
            cy * ned[0] + sy * ned[1],
            -sy * ned[0] + cy * ned[1],
            ned[2],
        ];
        let (sp, cp) = p.sin_cos();
        let b = [cp * a[0] - sp * a[2], a[1], sp * a[0] + cp * a[2]];
        let (sr, cr) = r.sin_cos();
        [b[0], cr * b[1] + sr * b[2], -sr * b[1] + cr * b[2]]
    }

    #[test]
    fn inclination_ignores_heading() {
        let b = body_field(476.0, 61.2, 20.0, -10.0, 130.0);
        let i = measured_inclination_deg(b, 20f64.to_radians(), (-10f64).to_radians()).unwrap();
        assert!(close(i, 61.2, 0.01), "{i}");
        assert_eq!(measured_inclination_deg([0.0; 3], 0.0, 0.0), None);
        assert_eq!(
            measured_inclination_deg([f64::NAN, 1.0, 1.0], 0.0, 0.0),
            None
        );
    }

    #[test]
    fn spin_spread() {
        let mut s = SpinCheck::default();
        assert_eq!(s.stats(), None);
        for (b, i) in [(470.0, 60.0), (480.0, 62.0), (490.0, 61.0)] {
            s.push(body_field(b, i, 0.0, 0.0, 0.0), 0.0, 0.0);
        }
        s.push([0.0; 3], 0.0, 0.0);
        let st = s.stats().unwrap();
        assert_eq!(st.samples, 3);
        assert!(close(st.b_spread_pct, 4.167, 0.01), "{st:?}");
        assert!(close(st.i_spread_deg, 2.0, 1e-9), "{st:?}");
        assert!(close(st.b_mean_mg, 480.0, 1e-9), "{st:?}");
        assert!(st.b_ok() && st.i_ok() && !st.enough());
    }

    #[test]
    fn heading_needs_walking() {
        let mut h = HeadingCheck::default();
        h.push(40.0, 0.0, 0.5);
        assert_eq!((h.samples(), h.mean_error_deg()), (0, None));
        h.push(10.0, 355.0, 1.4);
        h.push(5.0, 0.0, 1.2);
        let e = h.mean_error_deg().unwrap();
        assert!(close(e, 10.0, 0.01), "{e}");
        assert_eq!(h.samples(), 2);
    }

    #[test]
    fn arming_field_edges_pass() {
        assert_eq!(arming_field([185.0, 0.0, 0.0]), (185.0, true));
        assert_eq!(arming_field([0.0, 0.0, -875.0]), (875.0, true));
        assert!(!arming_field([184.9, 0.0, 0.0]).1);
        assert!(!arming_field([875.1, 0.0, 0.0]).1);
    }

    #[test]
    fn consistency_follows_the_firmware() {
        // Stesso campo: d'accordo.
        let p = [200.0, 0.0, 400.0];
        let c = consistency(p, p);
        assert!(c.ok(), "{c:?}");
        assert!(close(c.xy_length_mg, 0.0, 1e-9));
        // La prua a 70°: fuori dai 60° del piano.
        let r = 70f64.to_radians();
        let c = consistency(p, [200.0 * r.cos(), 200.0 * r.sin(), 400.0]);
        assert!(close(c.xy_deg.unwrap(), 70.0, 1e-9), "{c:?}");
        assert!(!c.ok());
        // Parte orizzontale lunga il doppio: 200 mG di differenza passa, 201 no.
        assert!(consistency(p, [400.0, 0.0, 400.0]).ok());
        assert!(!consistency(p, [401.0, 0.0, 400.0]).ok());
        // Una parte orizzontale nulla non è d'accordo.
        let c = consistency(p, [0.0, 0.0, 400.0]);
        assert_eq!(c.xy_deg, None);
        assert!(!c.ok());
    }

    #[test]
    fn prearm_texts_of_the_firmware() {
        let cases = [
            (
                "PreArm: Compass calibration running",
                MagPrearm::CalibrationRunning,
            ),
            (
                "PreArm: Compass calibrated requires reboot",
                MagPrearm::RequiresReboot,
            ),
            ("PreArm: Compass 2 not healthy", MagPrearm::NotHealthy),
            ("PreArm: Compass 1 not found", MagPrearm::NotFound),
            (
                "PreArm: Compass order change requires reboot",
                MagPrearm::OrderChanged,
            ),
            ("PreArm: Compass not calibrated", MagPrearm::NotCalibrated),
            ("Arm: Compass offsets too high", MagPrearm::OffsetsTooHigh),
            (
                "PreArm: Check mag field: 912, max 875, min 185",
                MagPrearm::FieldRange,
            ),
            ("PreArm: Compasses inconsistent", MagPrearm::Inconsistent),
            (
                "PreArm: Check mag field (xy diff:120>100)",
                MagPrearm::EarthField,
            ),
        ];
        for (text, want) in cases {
            assert_eq!(MagPrearm::from_statustext(text), Some(want), "{text}");
        }
        for other in [
            "PreArm: 3D Accel calibration needed",
            "PreArm: Compass x not healthy",
            "PreArm: Compass  not found",
        ] {
            assert_eq!(MagPrearm::from_statustext(other), None, "{other}");
        }
        assert!(MagPrearm::NotCalibrated.is_wrong());
        assert!(!MagPrearm::RequiresReboot.is_wrong());
    }
}
