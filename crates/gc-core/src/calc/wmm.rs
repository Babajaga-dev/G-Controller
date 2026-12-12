//! Modello magnetico WMM2025 e verifiche della bussola dopo il riavvio.
//!
//! **Il modello.** Il World Magnetic Model 2025 di NOAA NCEI e del British
//! Geological Survey, calcolato qui dai coefficienti ufficiali
//! (`data/wmm/WMM2025.COF`, incorporato con `include_str!`; provenienza,
//! impronta e condizioni d'uso in `data/wmm/LEGGIMI.md`). Le equazioni sono
//! quelle del rapporto tecnico «The US/UK World Magnetic Model for
//! 2025-2030» (Chulliat e altri, 2025, §1.2, https://doi.org/10.25923/prbc-s316):
//! 1. coordinate geodetiche WGS 84 → sferiche geocentriche;
//! 2. coefficienti di Gauss all'anno chiesto, con la variazione secolare
//!    lineare dall'epoca 2025,0;
//! 3. sintesi in armoniche sferiche fino al grado 12, con le funzioni di
//!    Legendre associate semi-normalizzate di Schmidt;
//! 4. componenti riportate dal riferimento geocentrico a quello geodetico;
//! 5. i sette elementi X, Y, Z, H, F, I, D.
//!
//! Il programma non usa la rete: il modello vale dal 2025,0 al 2030,0
//! escluso e fuori da quella finestra lo dice (`OutOfModel`), senza
//! estrapolare. Le prove sono le due tabelle di valori di prova ufficiali di
//! NOAA (i test in fondo al file).
//!
//! **I confronti con il modello** stanno sopra il modello: inclinazione
//! misurata contro quella attesa e campo contro il modello come nel
//! controllo prima dell'armamento del firmware. Le verifiche che non vogliono
//! il modello (inclinazione misurata, giro lento, prua contro la rotta GPS,
//! intensità contro il limite dell'armamento) e le tolleranze stanno in
//! `calc::mag_check`. Regola del
//! proprietario, «precisa ma non paranoica»: `Verdict::Wrong` solo quando la
//! scheda stessa rifiuterebbe; una tolleranza della procedura superata è un
//! consiglio (`Verdict::Advice`).
//!
//! Unità nei nomi: `_nt` nanotesla, `_mgauss` milligauss (1 mG = 100 nT,
//! `NT_PER_MGAUSS`; il firmware e RAW_IMU parlano in milligauss).

use super::mag_check::{level_field, POST_CAL};
use super::V3;
use std::sync::OnceLock;
use std::time::{SystemTime, UNIX_EPOCH};

/// Il grado massimo del WMM.
const MAX_DEGREE: usize = 12;

/// Le coppie (grado, ordine) da 1 a 12: 2 + 3 + … + 13 = 90 righe del file.
const COEFFICIENT_LINES: usize = 90;

/// La durata di validità del modello dall'epoca, in anni: «WMM is valid for
/// five years from the "Model Epoch"» (pagina del modello, formato di
/// `WMM.COF`); il rapporto tecnico: «valid from 2025.0 to 2030.0».
const VALID_YEARS: f64 = 5.0;

/// Il raggio di riferimento geomagnetico, in km (rapporto tecnico, §1.2).
const REFERENCE_RADIUS_KM: f64 = 6371.2;

/// Il semiasse maggiore dell'ellissoide WGS 84, in km.
const WGS84_A_KM: f64 = 6378.137;

/// Lo schiacciamento dell'ellissoide WGS 84 (1/f = 298,257223563).
const WGS84_F: f64 = 1.0 / 298.257_223_563;

/// La quota più bassa e quella più alta del modello, in km sull'ellissoide:
/// «from 1 km below the World Geodetic System 1984 (WGS 84) ellipsoid
/// surface to at least 850 km above it» (rapporto tecnico, introduzione e
/// §3, dalla specifica MIL-PRF-89500B).
pub const ALTITUDE_RANGE_KM: (f64, f64) = (-1.0, 850.0);

/// La latitudine oltre cui NOAA non garantisce i numeri: le tolleranze del
/// rapporto tecnico (§1.10) valgono «between latitudes 89.992°S and
/// 89.992°N»; ai poli la declinazione non è definita.
pub const POLE_LIMIT_DEG: f64 = 89.992;

/// Sotto questa intensità orizzontale, in nT, si è nella zona nera intorno
/// al polo magnetico (rapporto tecnico, §1.8: «horizontal intensity (H) is
/// less than 2000 nT»).
pub const BLACKOUT_H_NT: f64 = 2000.0;

/// Sotto questa intensità orizzontale, in nT, si è nella zona di cautela
/// che circonda la zona nera (rapporto tecnico, §1.8: «less than 6000 nT»).
pub const CAUTION_H_NT: f64 = 6000.0;

/// Nanotesla in un milligauss.
pub const NT_PER_MGAUSS: f64 = 100.0;

/// Perché il modello non dà un campo.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OutOfModel {
    /// La data è prima dell'epoca del modello (2025,0).
    BeforeEpoch,
    /// La data è dal 2030,0 in poi: il modello è scaduto.
    Expired,
    /// La quota è fuori da `ALTITUDE_RANGE_KM`.
    Altitude,
    /// La latitudine è oltre `POLE_LIMIT_DEG`.
    Pole,
    /// Un ingresso non è un numero, o la latitudine è oltre ±90°.
    Invalid,
    /// Il file dei coefficienti incorporato non si legge (i test lo
    /// escludono; si dice invece di andare in panico).
    Unavailable,
}

impl OutOfModel {
    /// Il motivo a parole, per la pagina.
    pub fn text(self) -> &'static str {
        match self {
            OutOfModel::BeforeEpoch => {
                "data prima del 2025,0: il WMM2025 non vale (controlla l'orologio del PC)"
            }
            OutOfModel::Expired => "modello scaduto: il WMM2025 vale fino al 2030,0",
            OutOfModel::Altitude => "quota fuori dal modello (da −1 a 850 km)",
            OutOfModel::Pole => "troppo vicino al polo: il modello non è garantito",
            OutOfModel::Invalid => "posizione o data non valida",
            OutOfModel::Unavailable => "coefficienti del WMM2025 illeggibili",
        }
    }
}

/// Dove si è rispetto alle zone intorno ai poli magnetici, dall'intensità
/// orizzontale (rapporto tecnico WMM2025, §1.8).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PolarZone {
    /// H da 6000 nT in su: la bussola funziona.
    Normal,
    /// H da 2000 a 6000 nT: la precisione della bussola può peggiorare.
    Caution,
    /// H sotto 2000 nT: la bussola non è affidabile.
    Blackout,
}

impl PolarZone {
    /// La zona di un'intensità orizzontale in nT.
    pub fn from_horizontal_nt(h_nt: f64) -> PolarZone {
        if h_nt < BLACKOUT_H_NT {
            PolarZone::Blackout
        } else if h_nt < CAUTION_H_NT {
            PolarZone::Caution
        } else {
            PolarZone::Normal
        }
    }

    /// L'avviso a parole (dagli avvisi di NCEI citati nel rapporto tecnico),
    /// `None` fuori dalle zone.
    pub fn text(self) -> Option<&'static str> {
        match self {
            PolarZone::Normal => None,
            PolarZone::Caution => Some(
                "vicino alla zona nera del polo magnetico: la precisione della bussola può peggiorare",
            ),
            PolarZone::Blackout => Some(
                "nella zona nera del polo magnetico: la bussola non è affidabile",
            ),
        }
    }
}

/// Il campo magnetico terrestre in un punto, nel riferimento geodetico
/// locale (nord, est, giù).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MagneticField {
    /// X, componente verso il nord geografico, nT.
    pub north_nt: f64,
    /// Y, componente verso est, nT.
    pub east_nt: f64,
    /// Z, componente verso il basso, nT.
    pub down_nt: f64,
    /// H, intensità orizzontale, nT.
    pub horizontal_nt: f64,
    /// F, intensità totale, nT.
    pub total_nt: f64,
    /// I, inclinazione: positiva quando il campo scende sotto l'orizzonte
    /// (emisfero nord), gradi da −90 a 90.
    pub inclination_deg: f64,
    /// D, declinazione: positiva a est del nord geografico, gradi da −180
    /// a 180.
    pub declination_deg: f64,
    /// La zona intorno al polo magnetico.
    pub zone: PolarZone,
}

impl MagneticField {
    fn from_components(north_nt: f64, east_nt: f64, down_nt: f64) -> MagneticField {
        let horizontal_nt = north_nt.hypot(east_nt);
        MagneticField {
            north_nt,
            east_nt,
            down_nt,
            horizontal_nt,
            total_nt: horizontal_nt.hypot(down_nt),
            inclination_deg: down_nt.atan2(horizontal_nt).to_degrees(),
            declination_deg: east_nt.atan2(north_nt).to_degrees(),
            zone: PolarZone::from_horizontal_nt(horizontal_nt),
        }
    }

    /// F in milligauss.
    pub fn total_mgauss(&self) -> f64 {
        self.total_nt / NT_PER_MGAUSS
    }

    /// Il campo (nord, est, giù) in milligauss.
    pub fn ned_mgauss(&self) -> V3 {
        [
            self.north_nt / NT_PER_MGAUSS,
            self.east_nt / NT_PER_MGAUSS,
            self.down_nt / NT_PER_MGAUSS,
        ]
    }
}

/// I coefficienti di Gauss di un grado e un ordine: g, h in nT e le loro
/// variazioni annue in nT/anno.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
struct Gauss {
    g: f64,
    h: f64,
    g_dot: f64,
    h_dot: f64,
}

/// Un modello WMM letto da un file `WMM.COF`.
#[derive(Debug, Clone, PartialEq)]
pub struct Wmm {
    epoch: f64,
    model_name: String,
    release_date: String,
    /// Le righe di coefficienti lette (sempre 90: `from_cof` rifiuta le
    /// altre).
    count: usize,
    /// `[n][m]`, n da 1 a 12, m da 0 a n; il resto vale zero.
    coef: [[Gauss; MAX_DEGREE + 1]; MAX_DEGREE + 1],
}

impl Wmm {
    /// Legge un file nel formato `WMM.COF` di NOAA: l'intestazione (epoca,
    /// nome del modello, data di uscita), 90 righe «n m g h ġ ḣ» per i gradi
    /// da 1 a 12 e una riga di soli 9 che chiude. Rifiuta, con il motivo,
    /// ogni file che non ha esattamente queste righe.
    pub fn from_cof(text: &str) -> Result<Wmm, String> {
        let mut lines = text.lines();
        let header = lines.next().ok_or("file vuoto")?;
        let mut fields = header.split_whitespace();
        let epoch: f64 = fields
            .next()
            .and_then(|v| v.parse().ok())
            .filter(|e: &f64| e.is_finite())
            .ok_or_else(|| format!("intestazione senza epoca: {header:?}"))?;
        let model_name = fields
            .next()
            .ok_or("intestazione senza il nome del modello")?
            .to_string();
        let release_date = fields
            .next()
            .ok_or("intestazione senza la data di uscita")?
            .to_string();

        let mut coef = [[Gauss::default(); MAX_DEGREE + 1]; MAX_DEGREE + 1];
        let mut seen = [[false; MAX_DEGREE + 1]; MAX_DEGREE + 1];
        let mut count = 0;
        let mut closed = false;
        for (k, line) in lines.enumerate() {
            let row = k + 2;
            if line.trim_start().starts_with("9999") {
                closed = true;
                break;
            }
            let v: Vec<&str> = line.split_whitespace().collect();
            let [n, m, g, h, g_dot, h_dot] = v[..] else {
                return Err(format!(
                    "riga {row}: servono 6 campi, ce ne sono {}",
                    v.len()
                ));
            };
            let index = |s: &str| s.parse::<usize>().ok();
            let value = |s: &str| s.parse::<f64>().ok().filter(|x| x.is_finite());
            let (Some(n), Some(m)) = (index(n), index(m)) else {
                return Err(format!("riga {row}: grado o ordine illeggibile"));
            };
            if !(1..=MAX_DEGREE).contains(&n) || m > n {
                return Err(format!(
                    "riga {row}: grado {n} e ordine {m} fuori dal modello"
                ));
            }
            let (Some(g), Some(h), Some(g_dot), Some(h_dot)) =
                (value(g), value(h), value(g_dot), value(h_dot))
            else {
                return Err(format!("riga {row}: coefficiente illeggibile"));
            };
            if seen[n][m] {
                return Err(format!("riga {row}: grado {n} e ordine {m} ripetuti"));
            }
            seen[n][m] = true;
            coef[n][m] = Gauss { g, h, g_dot, h_dot };
            count += 1;
        }
        if !closed {
            return Err("manca la riga di chiusura (999…)".to_string());
        }
        if count != COEFFICIENT_LINES {
            return Err(format!(
                "{count} righe di coefficienti invece di {COEFFICIENT_LINES}"
            ));
        }
        Ok(Wmm {
            epoch,
            model_name,
            release_date,
            count,
            coef,
        })
    }

    /// Il WMM2025 incorporato nel programma, letto una volta sola. `None`
    /// solo se il file incorporato non si leggesse, cosa che i test escludono.
    pub fn embedded() -> Option<&'static Wmm> {
        static MODEL: OnceLock<Option<Wmm>> = OnceLock::new();
        MODEL
            .get_or_init(|| Wmm::from_cof(include_str!("../../data/wmm/WMM2025.COF")).ok())
            .as_ref()
    }

    /// L'epoca del modello, anno decimale (2025,0).
    pub fn epoch(&self) -> f64 {
        self.epoch
    }

    /// Il primo anno decimale in cui il modello non vale più (2030,0).
    pub fn valid_until(&self) -> f64 {
        self.epoch + VALID_YEARS
    }

    /// Il nome del modello nell'intestazione («WMM-2025»).
    pub fn model_name(&self) -> &str {
        &self.model_name
    }

    /// La data di uscita nell'intestazione, all'americana («11/13/2024»).
    pub fn release_date(&self) -> &str {
        &self.release_date
    }

    /// Quante righe di coefficienti (grado, ordine) ha il file: 90, dal
    /// grado 1 al 12.
    pub fn coefficient_count(&self) -> usize {
        self.count
    }

    /// I coefficienti [g, h, ġ, ḣ] di grado `n` e ordine `m`, come nel file;
    /// `None` fuori dal modello.
    pub fn coefficients(&self, n: usize, m: usize) -> Option<[f64; 4]> {
        ((1..=MAX_DEGREE).contains(&n) && m <= n).then(|| {
            let c = self.coef[n][m];
            [c.g, c.h, c.g_dot, c.h_dot]
        })
    }

    /// Il campo in un punto e in una data.
    /// - `lat_deg`, `lon_deg`: latitudine e longitudine geodetiche WGS 84;
    /// - `height_km`: quota sull'ellissoide. La quota di GPS_RAW_INT è sul
    ///   livello del mare: la differenza con l'ellissoide è di decine di metri
    ///   (sotto 200 m nel mondo) e vale circa 1-3 nT secondo NOAA (pagina del
    ///   modello, «Geoid Implementation»), trascurabile qui;
    /// - `year`: anno decimale (`decimal_year`).
    ///
    /// Fuori dalla finestra [2025,0, 2030,0), dalle quote del modello o
    /// troppo vicino al polo dà il motivo, mai un valore estrapolato.
    pub fn field(
        &self,
        lat_deg: f64,
        lon_deg: f64,
        height_km: f64,
        year: f64,
    ) -> Result<MagneticField, OutOfModel> {
        if ![lat_deg, lon_deg, height_km, year]
            .iter()
            .all(|v| v.is_finite())
            || lat_deg.abs() > 90.0
        {
            return Err(OutOfModel::Invalid);
        }
        if year < self.epoch {
            return Err(OutOfModel::BeforeEpoch);
        }
        if year >= self.valid_until() {
            return Err(OutOfModel::Expired);
        }
        if !(ALTITUDE_RANGE_KM.0..=ALTITUDE_RANGE_KM.1).contains(&height_km) {
            return Err(OutOfModel::Altitude);
        }
        if lat_deg.abs() > POLE_LIMIT_DEG {
            return Err(OutOfModel::Pole);
        }
        Ok(self.synthesis(lat_deg, lon_deg, height_km, year - self.epoch))
    }

    /// La sintesi del campo `dt` anni dopo l'epoca, senza controlli: chi la
    /// chiama ha già controllato gli ingressi (`field`). Latitudine entro
    /// `POLE_LIMIT_DEG`, così il seno della colatitudine non è mai nullo.
    fn synthesis(&self, lat_deg: f64, lon_deg: f64, height_km: f64, dt: f64) -> MagneticField {
        // 1. Geodetiche → sferiche geocentriche (rapporto tecnico, §1.2).
        let lat = lat_deg.to_radians();
        let (sin_lat, cos_lat) = lat.sin_cos();
        let e2 = WGS84_F * (2.0 - WGS84_F);
        let rc = WGS84_A_KM / (1.0 - e2 * sin_lat * sin_lat).sqrt();
        let p = (rc + height_km) * cos_lat;
        let z = (rc * (1.0 - e2) + height_km) * sin_lat;
        let r = p.hypot(z);
        let lat_gc = (z / r).asin();
        // Coseno e seno della colatitudine geocentrica.
        let (cos_t, sin_t) = lat_gc.sin_cos();

        // 3. Funzioni di Legendre di Schmidt e loro derivate rispetto alla
        // colatitudine.
        let (pnm, dpnm) = schmidt_legendre(cos_t, sin_t);

        // Seno e coseno di m·λ.
        let lon = lon_deg.to_radians();
        let mut cos_ml = [0.0; MAX_DEGREE + 1];
        let mut sin_ml = [0.0; MAX_DEGREE + 1];
        for (m, (c, s)) in cos_ml.iter_mut().zip(sin_ml.iter_mut()).enumerate() {
            (*s, *c) = (m as f64 * lon).sin_cos();
        }

        // Componenti geocentriche: nord X', est Y', giù Z'.
        let ratio = REFERENCE_RADIUS_KM / r;
        let mut power = ratio * ratio; // (a/r)^(n+2), da n = 1
        let (mut x, mut y, mut zc) = (0.0, 0.0, 0.0);
        for n in 1..=MAX_DEGREE {
            power *= ratio;
            for m in 0..=n {
                // 2. Coefficienti all'anno chiesto.
                let c = self.coef[n][m];
                let g = c.g + dt * c.g_dot;
                let h = c.h + dt * c.h_dot;
                let gh_cos = g * cos_ml[m] + h * sin_ml[m];
                let gh_sin = g * sin_ml[m] - h * cos_ml[m];
                x += power * gh_cos * dpnm[n][m];
                y += power * m as f64 * gh_sin * pnm[n][m];
                zc -= power * (n as f64 + 1.0) * gh_cos * pnm[n][m];
            }
        }
        y /= sin_t;

        // 4. Dal riferimento geocentrico a quello geodetico.
        let (sin_d, cos_d) = (lat_gc - lat).sin_cos();
        let north = x * cos_d - zc * sin_d;
        let down = x * sin_d + zc * cos_d;
        // 5. Gli elementi.
        MagneticField::from_components(north, y, down)
    }
}

/// Le funzioni di Legendre associate semi-normalizzate di Schmidt
/// P(n, m)(cos θ) fino al grado 12 e le loro derivate dP/dθ, con θ la
/// colatitudine geocentrica. Ricorrenze:
/// - P(0,0) = 1; P(1,1) = sin θ;
///   P(n,n) = √((2n − 1)/(2n)) · sin θ · P(n−1,n−1) per n ≥ 2;
/// - P(n,m) = [(2n − 1) · cos θ · P(n−1,m) − √((n−1)² − m²) · P(n−2,m)] / √(n² − m²)
///   per n > m, con P(n−2,m) = 0 quando n − 2 < m;
/// - le derivate dalle stesse ricorrenze derivate rispetto a θ.
fn schmidt_legendre(
    cos_t: f64,
    sin_t: f64,
) -> (
    [[f64; MAX_DEGREE + 1]; MAX_DEGREE + 1],
    [[f64; MAX_DEGREE + 1]; MAX_DEGREE + 1],
) {
    let mut p = [[0.0; MAX_DEGREE + 1]; MAX_DEGREE + 1];
    let mut dp = [[0.0; MAX_DEGREE + 1]; MAX_DEGREE + 1];
    p[0][0] = 1.0;
    for n in 1..=MAX_DEGREE {
        // La diagonale.
        if n == 1 {
            p[1][1] = sin_t;
            dp[1][1] = cos_t;
        } else {
            let k = ((2 * n - 1) as f64 / (2 * n) as f64).sqrt();
            p[n][n] = k * sin_t * p[n - 1][n - 1];
            dp[n][n] = k * (sin_t * dp[n - 1][n - 1] + cos_t * p[n - 1][n - 1]);
        }
        // Sotto la diagonale.
        for m in 0..n {
            let nf = n as f64;
            let mf = m as f64;
            let den = (nf * nf - mf * mf).sqrt();
            let a = (2 * n - 1) as f64;
            let (p2, dp2, b) = if n >= m + 2 {
                let b = ((nf - 1.0) * (nf - 1.0) - mf * mf).sqrt();
                (p[n - 2][m], dp[n - 2][m], b)
            } else {
                (0.0, 0.0, 0.0)
            };
            p[n][m] = (a * cos_t * p[n - 1][m] - b * p2) / den;
            dp[n][m] = (a * (cos_t * dp[n - 1][m] - sin_t * p[n - 1][m]) - b * dp2) / den;
        }
    }
    (p, dp)
}

/// Il campo atteso dal WMM2025 incorporato (vedi `Wmm::field`).
pub fn expected_field(
    lat_deg: f64,
    lon_deg: f64,
    height_km: f64,
    year: f64,
) -> Result<MagneticField, OutOfModel> {
    Wmm::embedded()
        .ok_or(OutOfModel::Unavailable)?
        .field(lat_deg, lon_deg, height_km, year)
}

/// L'anno decimale di un istante in UTC: l'anno più la frazione dei giorni
/// passati (ora compresa) sui giorni dell'anno, 365 o 366. Il 1° dicembre
/// 2026 alle 00:00 è 2026 + 334/365 = 2026,91507.
pub fn decimal_year(t: SystemTime) -> f64 {
    let secs = match t.duration_since(UNIX_EPOCH) {
        Ok(d) => d.as_secs_f64(),
        Err(e) => -e.duration().as_secs_f64(),
    };
    let days = (secs / 86_400.0).floor();
    let day_fraction = secs / 86_400.0 - days;
    let (year, day_of_year) = year_and_day(days as i64);
    let length = if is_leap(year) { 366.0 } else { 365.0 };
    year as f64 + (day_of_year as f64 + day_fraction) / length
}

fn is_leap(y: i64) -> bool {
    (y % 4 == 0 && y % 100 != 0) || y % 400 == 0
}

/// L'anno e il giorno dell'anno (da 0) del giorno `days` dal 1970-01-01, nel
/// calendario gregoriano.
fn year_and_day(days: i64) -> (i64, i64) {
    let mut year = 1970 + days.div_euclid(366);
    let start = |y: i64| -> i64 {
        // I giorni dal 1970-01-01 al 1° gennaio dell'anno y.
        let p = y - 1;
        365 * (y - 1970) + (p.div_euclid(4) - p.div_euclid(100) + p.div_euclid(400)) - 477
    };
    while start(year + 1) <= days {
        year += 1;
    }
    (year, days - start(year))
}

/// Il giudizio di una verifica.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Verdict {
    /// Dentro la soglia.
    Ok,
    /// Fuori dalla tolleranza della procedura: un consiglio da ricontrollare,
    /// non un errore (la scheda non lo rifiuta).
    Advice,
    /// Fuori da un limite con cui la scheda rifiuta l'armamento.
    Wrong,
}

/// Una verifica: il valore confrontato e il giudizio. La soglia è la
/// costante citata dalla funzione che la produce.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Check {
    pub value: f64,
    pub verdict: Verdict,
}

/// `Ok` se `value` sta entro `limit`, altrimenti `Advice` (anche per un
/// valore che non è un numero).
fn tolerance(value: f64, limit: f64) -> Check {
    let verdict = if value <= limit {
        Verdict::Ok
    } else {
        Verdict::Advice
    };
    Check { value, verdict }
}

/// |ΔI| fra l'inclinazione misurata e quella del modello, contro
/// `POST_CAL.inclination_deg` (tolleranza della procedura).
pub fn inclination_check(expected: &MagneticField, measured_deg: f64) -> Check {
    tolerance(
        (measured_deg - expected.inclination_deg).abs(),
        POST_CAL.inclination_deg,
    )
}

/// Il confronto del campo misurato con il modello nel riferimento terrestre,
/// come il controllo prima dell'armamento del firmware.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MagthreshCheck {
    /// La differenza più grande fra nord ed est, mG.
    pub xy_mgauss: f64,
    /// La differenza in verticale, mG.
    pub z_mgauss: f64,
    pub verdict: Verdict,
}

/// Il campo del drone (`mag_body`, mG) ruotato nel riferimento nord-est-giù
/// con rollio, beccheggio e imbardata di ATTITUDE, meno il campo del
/// modello: come il controllo della bussola prima dell'armamento di
/// `libraries/AP_Arming/AP_Arming.cpp` (nome della funzione, soglia
/// `ARMING_MAGTHRESH` e doppio in z non verificati su master), nord ed est
/// contro `ARMING_MAGTHRESH` (mG, 100 di fabbrica) e la verticale contro il
/// doppio.
///
/// Oltre la soglia il giudizio è `Advice`, non `Wrong`: la scheda confronta
/// con le sue tabelle (`AP_Declination`), più grossolane del WMM2025 di
/// qui, e chi decide è il suo PreArm «Check mag field (xy diff…)». `None`
/// con la soglia 0 (il firmware non fa il controllo) o non valida, e con un
/// ingresso che non è un numero.
pub fn magthresh_check(
    mag_body: V3,
    roll_rad: f64,
    pitch_rad: f64,
    yaw_rad: f64,
    expected: &MagneticField,
    magthresh_mgauss: f64,
) -> Option<MagthreshCheck> {
    if !(magthresh_mgauss > 0.0 && yaw_rad.is_finite()) {
        return None;
    }
    // In orizzontale, poi l'imbardata: nord = x·cosψ − y·sinψ,
    // est = x·sinψ + y·cosψ.
    let level = level_field(mag_body, roll_rad, pitch_rad)?;
    let (sy, cy) = yaw_rad.sin_cos();
    let ned = [
        level[0] * cy - level[1] * sy,
        level[0] * sy + level[1] * cy,
        level[2],
    ];
    let want = expected.ned_mgauss();
    let xy_mgauss = (ned[0] - want[0]).abs().max((ned[1] - want[1]).abs());
    let z_mgauss = (ned[2] - want[2]).abs();
    let verdict = if xy_mgauss <= magthresh_mgauss && z_mgauss <= 2.0 * magthresh_mgauss {
        Verdict::Ok
    } else {
        Verdict::Advice
    };
    Some(MagthreshCheck {
        xy_mgauss,
        z_mgauss,
        verdict,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::{Duration, UNIX_EPOCH};

    /// I valori di prova ufficiali della pagina del modello, 12 righe:
    /// https://www.ncei.noaa.gov/sites/default/files/2025-02/WMM2025_TEST_VALUES.txt
    /// (gli stessi della tabella 6 del rapporto tecnico WMM2025 e di
    /// https://www.ncei.noaa.gov/sites/default/files/2025-02/WMM2025testvalues.pdf).
    const TABLE: &str = include_str!("../../data/wmm/WMM2025_TEST_VALUES.txt");
    /// I valori di prova del pacchetto dei coefficienti, 100 righe con sei
    /// decimali: `WMM2025_TestValues.txt` dentro
    /// https://www.ncei.noaa.gov/sites/default/files/2024-12/WMM2025COF.zip
    const ZIP_TABLE: &str = include_str!("../../data/wmm/WMM2025_TestValues.txt");

    /// Tolleranza di NOAA per le grandezze in nT e in nT/anno (rapporto
    /// tecnico WMM2025, §1.10: «correct to within 0.1 nT» fra 89,992° S e
    /// 89,992° N).
    const NT_TOL: f64 = 0.1;
    /// Per gli angoli NOAA non dà una tolleranza: la tabella li stampa al
    /// centesimo di grado, e il centesimo è la tolleranza (task 8).
    const DEG_TOL: f64 = 0.01;

    /// Una riga di valori di prova, con le colonne nell'ordine di NOAA già
    /// riportate ai nomi.
    struct Row {
        year: f64,
        height_km: f64,
        lat: f64,
        lon: f64,
        /// X, Y, Z, H, F in nT; I, D in gradi.
        x: f64,
        y: f64,
        z: f64,
        h: f64,
        f: f64,
        i: f64,
        d: f64,
        /// Le variazioni annue: nT/anno e gradi/anno.
        xdot: f64,
        ydot: f64,
        zdot: f64,
        hdot: f64,
        fdot: f64,
        idot: f64,
        ddot: f64,
    }

    fn numbers(text: &str) -> Vec<Vec<f64>> {
        text.lines()
            .map(str::trim)
            .filter(|l| !l.is_empty() && !l.starts_with('#'))
            .map(|l| l.split_whitespace().map(|v| v.parse().unwrap()).collect())
            .collect()
    }

    /// La tabella della pagina: data, quota, lat, lon, X, Y, Z, H, F, I, D,
    /// GV, Xdot, Ydot, Zdot, Hdot, Fdot, Idot, Ddot.
    fn table_rows() -> Vec<Row> {
        numbers(TABLE)
            .into_iter()
            .map(|v| {
                assert_eq!(v.len(), 19);
                Row {
                    year: v[0],
                    height_km: v[1],
                    lat: v[2],
                    lon: v[3],
                    x: v[4],
                    y: v[5],
                    z: v[6],
                    h: v[7],
                    f: v[8],
                    i: v[9],
                    d: v[10],
                    xdot: v[12],
                    ydot: v[13],
                    zdot: v[14],
                    hdot: v[15],
                    fdot: v[16],
                    idot: v[17],
                    ddot: v[18],
                }
            })
            .collect()
    }

    /// La tabella del pacchetto: anno, quota, lat, lon, D, I, H, X, Y, Z, F,
    /// Ddot, Idot, Hdot, Xdot, Ydot, Zdot, Fdot.
    fn zip_rows() -> Vec<Row> {
        numbers(ZIP_TABLE)
            .into_iter()
            .map(|v| {
                assert_eq!(v.len(), 18);
                Row {
                    year: v[0],
                    height_km: v[1],
                    lat: v[2],
                    lon: v[3],
                    d: v[4],
                    i: v[5],
                    h: v[6],
                    x: v[7],
                    y: v[8],
                    z: v[9],
                    f: v[10],
                    ddot: v[11],
                    idot: v[12],
                    hdot: v[13],
                    xdot: v[14],
                    ydot: v[15],
                    zdot: v[16],
                    fdot: v[17],
                }
            })
            .collect()
    }

    /// Confronta ogni riga con il modello incorporato e restituisce il
    /// numero di righe e lo scarto massimo in nT, nT/anno, gradi e
    /// gradi/anno; ogni valore fuori tolleranza è un errore con la riga.
    fn check_rows(name: &str, rows: &[Row]) -> (usize, [f64; 4]) {
        let wmm = Wmm::embedded().unwrap();
        let mut worst = [0.0f64; 4];
        let mut bad = Vec::new();
        for r in rows {
            let now = wmm.field(r.lat, r.lon, r.height_km, r.year).unwrap();
            // X, Y e Z sono lineari nel tempo: la variazione annua è la
            // differenza esatta fra un anno dopo e adesso (anche oltre il
            // 2030, per questo si chiama la sintesi senza la finestra).
            let dt = r.year - wmm.epoch();
            let later = wmm.synthesis(r.lat, r.lon, r.height_km, dt + 1.0);
            let (xd, yd, zd) = (
                later.north_nt - now.north_nt,
                later.east_nt - now.east_nt,
                later.down_nt - now.down_nt,
            );
            let (x, y, z, h, f) = (
                now.north_nt,
                now.east_nt,
                now.down_nt,
                now.horizontal_nt,
                now.total_nt,
            );
            // Le formule degli elementi derivati del rapporto tecnico (§1.2).
            let hd = (x * xd + y * yd) / h;
            let fd = (x * xd + y * yd + z * zd) / f;
            let dd = ((x * yd - y * xd) / (h * h)).to_degrees();
            let id = ((h * zd - z * hd) / (f * f)).to_degrees();
            let nt = [
                ("X", x, r.x),
                ("Y", y, r.y),
                ("Z", z, r.z),
                ("H", h, r.h),
                ("F", f, r.f),
            ];
            let nt_dot = [
                ("Xdot", xd, r.xdot),
                ("Ydot", yd, r.ydot),
                ("Zdot", zd, r.zdot),
                ("Hdot", hd, r.hdot),
                ("Fdot", fd, r.fdot),
            ];
            let deg = [
                ("I", now.inclination_deg, r.i),
                ("D", now.declination_deg, r.d),
            ];
            let deg_dot = [("Idot", id, r.idot), ("Ddot", dd, r.ddot)];
            for (k, group, tol) in [
                (0, &nt[..], NT_TOL),
                (1, &nt_dot[..], NT_TOL),
                (2, &deg[..], DEG_TOL),
                (3, &deg_dot[..], DEG_TOL),
            ] {
                for &(what, got, want) in group {
                    let err = (got - want).abs();
                    worst[k] = worst[k].max(err);
                    if err.is_nan() || err > tol {
                        bad.push(format!(
                            "{name} {} {} {} {}: {what} {got} contro {want}",
                            r.year, r.height_km, r.lat, r.lon
                        ));
                    }
                }
            }
        }
        assert!(bad.is_empty(), "{}", bad.join("\n"));
        (rows.len(), worst)
    }

    #[test]
    fn cof_parses() {
        let wmm = Wmm::from_cof(include_str!("../../data/wmm/WMM2025.COF")).unwrap();
        assert_eq!(wmm.epoch(), 2025.0);
        assert_eq!(wmm.model_name(), "WMM-2025");
        assert_eq!(wmm.release_date(), "11/13/2024");
        assert_eq!(wmm.coefficient_count(), 90);
        // La prima e l'ultima riga del file.
        assert_eq!(wmm.coefficients(1, 0), Some([-29351.8, 0.0, 12.0, 0.0]));
        assert_eq!(wmm.coefficients(12, 12), Some([-0.7, 0.2, -0.1, -0.1]));
        assert_eq!(wmm.coefficients(13, 0), None);
        assert_eq!(wmm.coefficients(2, 3), None);
        assert!(std::ptr::eq(
            Wmm::embedded().unwrap(),
            Wmm::embedded().unwrap()
        ));
        assert_eq!(Wmm::embedded().unwrap().epoch(), 2025.0);
        // Con le fine riga di Windows il file vale lo stesso.
        let crlf = include_str!("../../data/wmm/WMM2025.COF").replace('\n', "\r\n");
        assert_eq!(Wmm::from_cof(&crlf).unwrap().coefficient_count(), 90);
    }

    #[test]
    fn broken_cof_is_refused() {
        let good = include_str!("../../data/wmm/WMM2025.COF");
        let lines: Vec<&str> = good.lines().collect();
        let join = |l: &[&str]| l.join("\n");
        // Senza le righe di chiusura.
        assert!(Wmm::from_cof(&join(&lines[..91])).is_err());
        // Una riga di coefficienti in meno.
        let mut short = lines.clone();
        short.remove(5);
        assert!(Wmm::from_cof(&join(&short)).is_err());
        // Una riga doppia al posto di un'altra.
        let mut dup = lines.clone();
        dup[6] = dup[5];
        assert!(Wmm::from_cof(&join(&dup)).is_err());
        // Un numero illeggibile.
        let mut garbled = lines.clone();
        let broken = lines[3].replace('.', ",");
        garbled[3] = &broken;
        assert!(Wmm::from_cof(&join(&garbled)).is_err());
        // Un'intestazione senza epoca.
        let mut headless = lines.clone();
        headless[0] = "WMM-2025 11/13/2024";
        assert!(Wmm::from_cof(&join(&headless)).is_err());
        // Un grado oltre il 12 o un ordine oltre il grado.
        let mut deep = lines.clone();
        deep[1] = " 13  0  -29351.8       0.0       12.0        0.0";
        assert!(Wmm::from_cof(&join(&deep)).is_err());
        let mut order = lines.clone();
        order[1] = "  1  2  -29351.8       0.0       12.0        0.0";
        assert!(Wmm::from_cof(&join(&order)).is_err());
        assert!(Wmm::from_cof("").is_err());
    }

    #[test]
    fn official_test_values() {
        let (n, worst) = check_rows("pagina", &table_rows());
        assert_eq!(n, 12);
        eprintln!("tabella della pagina: {n} righe, scarti massimi {worst:?}");
    }

    #[test]
    fn official_test_values_of_the_coefficient_package() {
        let (n, worst) = check_rows("pacchetto", &zip_rows());
        assert_eq!(n, 100);
        eprintln!("tabella del pacchetto: {n} righe, scarti massimi {worst:?}");
    }

    #[test]
    fn outside_validity_is_refused() {
        let wmm = Wmm::embedded().unwrap();
        assert_eq!(
            wmm.field(45.0, 11.0, 0.1, 2024.9),
            Err(OutOfModel::BeforeEpoch)
        );
        assert_eq!(wmm.field(45.0, 11.0, 0.1, 2030.0), Err(OutOfModel::Expired));
        assert!(wmm.field(45.0, 11.0, 0.1, 2025.0).is_ok());
        assert!(wmm.field(45.0, 11.0, 0.1, 2029.999).is_ok());
        assert_eq!(wmm.valid_until(), 2030.0);
        assert_eq!(
            OutOfModel::Expired.text(),
            "modello scaduto: il WMM2025 vale fino al 2030,0"
        );
        // Ogni motivo si dice a parole.
        for e in [
            OutOfModel::BeforeEpoch,
            OutOfModel::Expired,
            OutOfModel::Altitude,
            OutOfModel::Pole,
            OutOfModel::Invalid,
        ] {
            assert!(!e.text().is_empty());
        }
    }

    #[test]
    fn altitude_range() {
        let wmm = Wmm::embedded().unwrap();
        assert!(wmm.field(45.0, 11.0, -1.0, 2026.9).is_ok());
        assert!(wmm.field(45.0, 11.0, 850.0, 2026.9).is_ok());
        assert_eq!(
            wmm.field(45.0, 11.0, -1.01, 2026.9),
            Err(OutOfModel::Altitude)
        );
        assert_eq!(
            wmm.field(45.0, 11.0, 850.1, 2026.9),
            Err(OutOfModel::Altitude)
        );
    }

    #[test]
    fn poles_and_bad_input() {
        let wmm = Wmm::embedded().unwrap();
        // Prima riga del pacchetto: H 1504 nT, dentro la zona nera.
        let f = wmm.field(89.0, -121.0, 28.0, 2025.0).unwrap();
        assert_eq!(f.zone, PolarZone::Blackout);
        // Seconda riga: H 2164 nT, zona di cautela.
        let f = wmm.field(80.0, -96.0, 48.0, 2025.0).unwrap();
        assert_eq!(f.zone, PolarZone::Caution);
        let f = wmm.field(45.0, 11.0, 0.1, 2026.9).unwrap();
        assert_eq!(f.zone, PolarZone::Normal);
        assert_eq!(PolarZone::from_horizontal_nt(1999.9), PolarZone::Blackout);
        assert_eq!(PolarZone::from_horizontal_nt(2000.0), PolarZone::Caution);
        assert_eq!(PolarZone::from_horizontal_nt(5999.9), PolarZone::Caution);
        assert_eq!(PolarZone::from_horizontal_nt(6000.0), PolarZone::Normal);
        assert!(PolarZone::Blackout.text().is_some());
        assert!(PolarZone::Caution.text().is_some());
        assert_eq!(PolarZone::Normal.text(), None);
        // Oltre 89,992° NOAA non garantisce i numeri.
        assert!(wmm.field(89.992, 0.0, 0.0, 2026.0).is_ok());
        assert_eq!(wmm.field(89.995, 0.0, 0.0, 2026.0), Err(OutOfModel::Pole));
        assert_eq!(wmm.field(-90.0, 0.0, 0.0, 2026.0), Err(OutOfModel::Pole));
        assert_eq!(wmm.field(91.0, 0.0, 0.0, 2026.0), Err(OutOfModel::Invalid));
        assert_eq!(
            wmm.field(f64::NAN, 0.0, 0.0, 2026.0),
            Err(OutOfModel::Invalid)
        );
        assert_eq!(
            wmm.field(45.0, f64::INFINITY, 0.0, 2026.0),
            Err(OutOfModel::Invalid)
        );
        assert_eq!(
            wmm.field(45.0, 11.0, f64::NAN, 2026.0),
            Err(OutOfModel::Invalid)
        );
        assert_eq!(
            wmm.field(45.0, 11.0, 0.0, f64::NAN),
            Err(OutOfModel::Invalid)
        );
        // La longitudine vale anche fuori da ±180.
        let a = wmm.field(45.0, 11.0, 0.1, 2026.9).unwrap();
        let b = wmm.field(45.0, 371.0, 0.1, 2026.9).unwrap();
        assert!((a.declination_deg - b.declination_deg).abs() < 1e-9);
    }

    #[test]
    fn expected_field_uses_the_embedded_model() {
        let f = expected_field(45.0, 11.0, 0.1, 2026.9).unwrap();
        assert!((f.total_mgauss() - f.total_nt / 100.0).abs() < 1e-12);
        assert_eq!(
            f,
            Wmm::embedded()
                .unwrap()
                .field(45.0, 11.0, 0.1, 2026.9)
                .unwrap()
        );
        assert_eq!(
            expected_field(45.0, 11.0, 0.1, 2031.0),
            Err(OutOfModel::Expired)
        );
    }

    #[test]
    fn decimal_year_of_december_first() {
        // 2026-12-01T00:00:00Z.
        let t = UNIX_EPOCH + Duration::from_secs(1_796_083_200);
        assert!(
            (decimal_year(t) - 2026.91507).abs() < 1e-5,
            "{}",
            decimal_year(t)
        );
        // Un anno bisestile: 2028-07-01T12:00:00Z è il giorno 183 di 366.
        let t = UNIX_EPOCH + Duration::from_secs(1_846_065_600);
        let want = 2028.0 + (182.0 + 0.5) / 366.0;
        assert!((decimal_year(t) - want).abs() < 1e-9, "{}", decimal_year(t));
        assert_eq!(decimal_year(UNIX_EPOCH), 1970.0);
        // Prima del 1970: 1969-12-31T00:00:00Z.
        let t = UNIX_EPOCH - Duration::from_secs(86_400);
        assert!((decimal_year(t) - (1969.0 + 364.0 / 365.0)).abs() < 1e-9);
    }

    /// Il campo visto dal drone con rollio, beccheggio e imbardata: la
    /// formula di `Pose::mag_mgauss` del veicolo finto (`sim/telemetry.rs`).
    fn body_field(total: f64, dip_deg: f64, roll: f64, pitch: f64, yaw: f64) -> V3 {
        let dip = dip_deg.to_radians();
        let (n, d) = (total * dip.cos(), total * dip.sin());
        let (sr, cr) = roll.sin_cos();
        let (sp, cp) = pitch.sin_cos();
        let (sy, cy) = yaw.sin_cos();
        [
            cp * cy * n - sp * d,
            (sr * sp * cy - cr * sy) * n + sr * cp * d,
            (cr * sp * cy + sr * sy) * n + cr * cp * d,
        ]
    }

    #[test]
    fn inclination_check_against_the_model() {
        let wmm = Wmm::embedded().unwrap();
        let f = wmm.field(45.0, 11.0, 0.1, 2026.9).unwrap();
        let ok = inclination_check(&f, f.inclination_deg + 1.3);
        assert!((ok.value - 1.3).abs() < 1e-9);
        assert_eq!(ok.verdict, Verdict::Ok);
        let off = inclination_check(&f, f.inclination_deg - 3.3);
        assert!((off.value - 3.3).abs() < 1e-9);
        assert_eq!(off.verdict, Verdict::Advice);
    }

    #[test]
    fn earth_field_difference_against_magthresh() {
        let wmm = Wmm::embedded().unwrap();
        let f = wmm.field(45.0, 11.0, 0.1, 2026.9).unwrap();
        let (roll, pitch, yaw) = (0.2, -0.1, 2.0);
        let total = f.total_mgauss();
        let b = body_field(
            total,
            f.inclination_deg,
            roll,
            pitch,
            yaw - f.declination_deg.to_radians(),
        );
        // Lo stesso campo del modello: differenza nulla.
        let c = magthresh_check(b, roll, pitch, yaw, &f, 100.0).unwrap();
        assert!(c.xy_mgauss < 1e-6 && c.z_mgauss < 1e-6, "{c:?}");
        assert_eq!(c.verdict, Verdict::Ok);
        // Una prua sbagliata di 40° sposta il campo orizzontale oltre la soglia
        // (con 20° no: H·sin 20° vale circa 77 mG).
        let b = body_field(
            total,
            f.inclination_deg,
            roll,
            pitch,
            yaw - f.declination_deg.to_radians() + 0.7,
        );
        let c = magthresh_check(b, roll, pitch, yaw, &f, 100.0).unwrap();
        assert!(c.xy_mgauss > 100.0, "{c:?}");
        assert_eq!(c.verdict, Verdict::Advice);
        // Z contro il doppio della soglia.
        let b = body_field(
            total * 1.2,
            f.inclination_deg,
            0.0,
            0.0,
            -f.declination_deg.to_radians(),
        );
        let c = magthresh_check(b, 0.0, 0.0, 0.0, &f, 100.0).unwrap();
        assert!(
            c.z_mgauss > 70.0 && c.z_mgauss < 200.0 && c.xy_mgauss < 100.0,
            "{c:?}"
        );
        assert_eq!(c.verdict, Verdict::Ok);
        // Soglia 0: il firmware non fa il controllo.
        assert_eq!(magthresh_check(b, 0.0, 0.0, 0.0, &f, 0.0), None);
        assert_eq!(
            magthresh_check([0.0; 3], 0.0, 0.0, f64::NAN, &f, 100.0),
            None
        );
    }

    #[test]
    fn tolerances_of_the_procedure() {
        assert_eq!(POST_CAL.inclination_deg, 3.0);
        assert_eq!(NT_PER_MGAUSS, 100.0);
    }
}
