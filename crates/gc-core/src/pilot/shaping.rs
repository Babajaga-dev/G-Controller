//! Forma delle levette: calibrazione, zone morte, expo, Cine/Normale e compensazione delle
//! zone morte della scheda.
//!
//! Solo conti puri: lo stato (rampa Cine/Normale e passa-basso) sta in [`Shaper`], il tempo
//! arriva dal chiamante. Un ingresso non finito (asse del joypad, levetta, calibrazione) porta
//! l'asse al neutro; una zona morta o un'expo non finite valgono il loro limite più prudente.
//! Così un joypad o un file guasti non comandano mai il veicolo. Il neutro però non dice al
//! supervisore che il joypad è guasto: per questo c'è [`axes_finite`].

use std::time::{Duration, Instant};

use serde::{Deserialize, Serialize};

use super::board::FirstLive;
use super::{DriveMode, ManualControl, PadAxis, Sticks, AXES, DRIVE_RAMP};

/// Zona morta interna minima (scelta della procedura).
pub const DZ_INNER_MIN: f32 = 0.05;
/// Zona morta interna massima (scelta della procedura).
pub const DZ_INNER_MAX: f32 = 0.25;
/// Zona morta interna prima della calibrazione (scelta della procedura, decisione 23).
pub const DZ_INNER_DEFAULT: f32 = 0.15;
/// Zona morta esterna minima (scelta della procedura).
pub const DZ_OUTER_MIN: f32 = 0.02;
/// Zona morta esterna massima (scelta della procedura).
pub const DZ_OUTER_MAX: f32 = 0.05;
/// Zona morta esterna predefinita (scelta della procedura).
pub const DZ_OUTER_DEFAULT: f32 = 0.03;
/// Expo massima (scelta della procedura): oltre 1 la curva cubica non sarebbe monotona.
pub const EXPO_MAX: f32 = 0.7;
/// Margine della zona morta interna sul rumore a riposo misurato (scelta della procedura).
pub const NOISE_MARGIN: f32 = 1.3;
/// Scala di rollio, beccheggio e imbardata in Cine (scelta della procedura; decisione 22:
/// la salita resta piena).
pub const CINE_SCALE: f32 = 0.5;
/// Costante di tempo del passa-basso del primo ordine (decisione 28).
pub const LOWPASS_TAU: Duration = Duration::from_millis(30);

/// Scrive un `f32` con le cifre più corte che lo ridanno (0,45 e non 0,449999988…), così il
/// file della configurazione si legge a mano. Il valore riletto è lo stesso: `PadStore::save`
/// lo verifica.
fn short_f32<S: serde::Serializer>(v: &f32, s: S) -> Result<S::Ok, S::Error> {
    s.serialize_f64(v.to_string().parse::<f64>().unwrap_or(f64::from(*v)))
}

/// Calibrazione di un asse: centro a riposo ed estremi misurati.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AxisCal {
    #[serde(serialize_with = "short_f32")]
    pub center: f32,
    #[serde(serialize_with = "short_f32")]
    pub min: f32,
    #[serde(serialize_with = "short_f32")]
    pub max: f32,
}

impl Default for AxisCal {
    fn default() -> Self {
        Self {
            center: 0.0,
            min: -1.0,
            max: 1.0,
        }
    }
}

/// Asse del joypad che comanda un asse del veicolo, con l'eventuale inversione.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AxisSource {
    pub axis: PadAxis,
    pub invert: bool,
}

/// Assegnazione degli assi del joypad ai quattro comandi.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AxisMap {
    pub pitch: AxisSource,
    pub roll: AxisSource,
    pub climb: AxisSource,
    pub yaw: AxisSource,
}

/// Zona morta interna (attorno al centro) ed esterna (in fondo corsa).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Deadzone {
    #[serde(serialize_with = "short_f32")]
    pub inner: f32,
    #[serde(serialize_with = "short_f32")]
    pub outer: f32,
}

/// Curva di un asse: zona morta ed expo in Normale e in Cine.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Curve {
    pub dz: Deadzone,
    #[serde(serialize_with = "short_f32")]
    pub expo_normal: f32,
    #[serde(serialize_with = "short_f32")]
    pub expo_cine: f32,
}

/// Configurazione della forma delle levette.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ShapingConfig {
    pub map: AxisMap,
    /// Calibrazione di LeftX, LeftY, RightX e RightY, nell'ordine di `PadAxis`.
    pub cal: [AxisCal; 4],
    pub pitch: Curve,
    pub roll: Curve,
    /// Solo la zona morta: niente expo sulla salita.
    pub climb: Deadzone,
    pub yaw: Curve,
    /// Passa-basso del primo ordine (decisione 28).
    pub lowpass: bool,
    /// Rumore a riposo misurato dalla calibrazione (il massimo |valore − media| delle
    /// quattro levette nei 2 s ferme, in unità grezze di SDL); `None` senza calibrazione.
    /// Non entra nella forma: lo usano la prova al banco (`BenchSetup.rest_noise`) e il
    /// runtime per la soglia delle voci `Raw` della cronologia. Lo scrive la calibrazione
    /// della scheda «Curve» (task 22). Senza valore il campo non va nel file, che resta
    /// quello di prima; un file senza il campo si legge con `None`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rest_noise: Option<f32>,
}

impl Default for ShapingConfig {
    /// Valori predefiniti (scelte della procedura): beccheggio da RightY invertito, rollio da
    /// RightX, salita da LeftY invertito, imbardata da LeftX; zone morte 0,15 e 0,03; expo
    /// 0,3/0,5 su beccheggio e rollio, 0,3/0,3 sull'imbardata.
    fn default() -> Self {
        let dz = Deadzone {
            inner: DZ_INNER_DEFAULT,
            outer: DZ_OUTER_DEFAULT,
        };
        let attitude = Curve {
            dz,
            expo_normal: 0.3,
            expo_cine: 0.5,
        };
        Self {
            map: AxisMap {
                pitch: AxisSource {
                    axis: PadAxis::RightY,
                    invert: true,
                },
                roll: AxisSource {
                    axis: PadAxis::RightX,
                    invert: false,
                },
                climb: AxisSource {
                    axis: PadAxis::LeftY,
                    invert: true,
                },
                yaw: AxisSource {
                    axis: PadAxis::LeftX,
                    invert: false,
                },
            },
            cal: [AxisCal::default(); 4],
            pitch: attitude,
            roll: attitude,
            climb: dz,
            yaw: Curve {
                dz,
                expo_normal: 0.3,
                expo_cine: 0.3,
            },
            lowpass: false,
            rest_noise: None,
        }
    }
}

/// Il valore se è finito, altrimenti 0 (il neutro).
fn finite_or_zero(v: f32) -> f32 {
    if v.is_finite() {
        v
    } else {
        0.0
    }
}

/// Porta `v` fra `lo` e `hi`; un valore NaN vale `nan_to`.
fn limit(v: f32, lo: f32, hi: f32, nan_to: f32) -> f32 {
    if v.is_nan() {
        nan_to
    } else {
        v.clamp(lo, hi)
    }
}

/// Zone morte nei loro limiti; una zona interna NaN vale la più larga, la più prudente.
fn sane_deadzone(inner: f32, outer: f32) -> (f32, f32) {
    (
        limit(inner, DZ_INNER_MIN, DZ_INNER_MAX, DZ_INNER_MAX),
        limit(outer, DZ_OUTER_MIN, DZ_OUTER_MAX, DZ_OUTER_MAX),
    )
}

/// Modulo dopo la zona morta scalata: 0 fino a `inner`, 1 da `1 − outer`, retta in mezzo.
/// I limiti delle zone morte tengono il divisore almeno a 0,7.
fn scaled(m: f32, inner: f32, outer: f32) -> f32 {
    ((m - inner) / (1.0 - outer - inner)).clamp(0.0, 1.0)
}

/// Vero se tutti gli assi letti sono finiti. Il lettore e il runtime la devono chiamare su
/// ogni lettura: una lettura con un asse non finito non vale come segno di vita del joypad.
/// `Shaper::shape` porta comunque quegli assi al neutro, ma da solo non lo segnala.
pub fn axes_finite(raw: &[f32; AXES]) -> bool {
    raw.iter().all(|v| v.is_finite())
}

/// Passa-basso del primo ordine: `prev + (x − prev)·(1 − e^(−dt/τ))`. Un valore non finito
/// vale il neutro, così il filtro non resta mai avvelenato.
pub fn lowpass(prev: f32, x: f32, dt: Duration) -> f32 {
    let prev = finite_or_zero(prev);
    let x = finite_or_zero(x);
    let k = 1.0 - (-dt.as_secs_f32() / LOWPASS_TAU.as_secs_f32()).exp();
    prev + (x - prev) * k
}

/// Calibrazione a due tratti: `(raw − center)/(max − center)` sopra il centro,
/// `(raw − center)/(center − min)` sotto, fra −1 e 1. Il centro dà esattamente 0. Un lato con
/// corsa nulla o rovesciata resta fermo, e una lettura o una calibrazione non finite danno 0.
pub fn calibrate(raw: f32, cal: &AxisCal) -> f32 {
    if ![raw, cal.center, cal.min, cal.max]
        .iter()
        .all(|v| v.is_finite())
    {
        return 0.0;
    }
    let d = raw - cal.center;
    let travel = if d > 0.0 {
        cal.max - cal.center
    } else {
        cal.center - cal.min
    };
    if d == 0.0 || travel <= 0.0 {
        return 0.0;
    }
    (d / travel).clamp(-1.0, 1.0)
}

/// Zona morta radiale scalata di una levetta: il modulo passa per la zona morta, la direzione
/// si conserva. Un ingresso non finito dà (0, 0).
pub fn radial(x: f32, y: f32, inner: f32, outer: f32) -> (f32, f32) {
    if !(x.is_finite() && y.is_finite()) {
        return (0.0, 0.0);
    }
    let (inner, outer) = sane_deadzone(inner, outer);
    let m = x.hypot(y);
    if m <= inner {
        return (0.0, 0.0);
    }
    let k = scaled(m, inner, outer) / m;
    (x * k, y * k)
}

/// Fascia attorno agli assi dopo la zona morta radiale: ciascun asse perde `inner` volte il
/// modulo dell'altro, scalato, così con una levetta in fondo l'altro asse resta zero finché
/// non esce dal rumore (senza la fascia la compensazione della scheda porterebbe un rollio di
/// 0,001 alla sua prima unità viva). Con l'altro asse a zero non cambia niente; altrove la
/// curva resta continua e monotona, e le diagonali restano uguali.
fn to_the_axes(x: f32, y: f32, inner: f32) -> (f32, f32) {
    let band = |v: f32, other: f32| {
        let cut = inner * other.abs();
        let m = ((v.abs() - cut) / (1.0 - cut)).clamp(0.0, 1.0);
        if m == 0.0 {
            0.0
        } else {
            m.copysign(v)
        }
    };
    (band(x, y), band(y, x))
}

/// Zona morta assiale scalata di un asse solo, con il segno conservato.
pub fn axial(v: f32, inner: f32, outer: f32) -> f32 {
    if !v.is_finite() {
        return 0.0;
    }
    let (inner, outer) = sane_deadzone(inner, outer);
    let m = scaled(v.abs(), inner, outer);
    if m == 0.0 {
        0.0
    } else {
        m.copysign(v)
    }
}

/// Expo cubica `(1 − e)·x + e·x³`, con `x` fra −1 e 1 ed `e` fra 0 ed [`EXPO_MAX`]
/// (un'expo NaN vale la più morbida).
pub fn expo(x: f32, e: f32) -> f32 {
    let x = finite_or_zero(x).clamp(-1.0, 1.0);
    let e = limit(e, 0.0, EXPO_MAX, EXPO_MAX);
    (1.0 - e) * x + e * x * x * x
}

/// Zona morta interna dal rumore a riposo: rumore × 1,3, fra 0,05 e 0,25. Un rumore non
/// misurabile dà la zona più larga.
pub fn inner_from_noise(max_noise: f32) -> f32 {
    if max_noise.is_finite() {
        (max_noise * NOISE_MARGIN).clamp(DZ_INNER_MIN, DZ_INNER_MAX)
    } else {
        DZ_INNER_MAX
    }
}

/// Unità di un asse d'angolo (±1000) con la compensazione: lo zero resta zero, ogni altro
/// valore parte dalla prima unità viva della scheda nel suo verso.
fn angle_units(v: f32, (pos, neg): (i16, i16)) -> i32 {
    let v = finite_or_zero(v).clamp(-1.0, 1.0);
    if v > 0.0 {
        let start = i32::from(pos);
        start + ((1000 - start) as f32 * v).round() as i32
    } else if v < 0.0 {
        let start = i32::from(neg);
        -(start + ((1000 - start) as f32 * -v).round() as i32)
    } else {
        0
    }
}

/// z della salita (0..=1000, 500 a riposo) con la compensazione della banda della scheda.
/// Fra la prima unità viva e l'ultimo z che non è ancora salita (o discesa) piena la corsa è
/// lineare; la salita e la discesa piene (z 1000 e 0) arrivano solo in fondo corsa, così la
/// levetta non ha un tratto piatto in fondo e i due versi hanno lo stesso andamento.
fn climb_units(v: f32, f: &FirstLive) -> i32 {
    let v = finite_or_zero(v).clamp(-1.0, 1.0);
    let (up, down) = (i32::from(f.climb_up), i32::from(f.climb_down));
    // Un fondo che cadesse dentro la banda farebbe tornare indietro la corsa: non oltre.
    let top = i32::from(f.climb_end).max(up);
    let bottom = i32::from(f.descent_end).min(down);
    if v >= 1.0 {
        1000
    } else if v <= -1.0 {
        0
    } else if v > 0.0 {
        up + ((top - up) as f32 * v).round() as i32
    } else if v < 0.0 {
        down - ((down - bottom) as f32 * -v).round() as i32
    } else {
        i32::from(ManualControl::NEUTRAL.z())
    }
}

/// Levette in unità di MANUAL_CONTROL, compensando le zone morte della scheda: beccheggio in
/// x (avanti positivo), rollio in y, salita in z, imbardata in r. Le levette ferme danno
/// esattamente [`ManualControl::NEUTRAL`].
pub fn to_units(s: &Sticks, first: &FirstLive) -> ManualControl {
    ManualControl::new(
        angle_units(s.pitch, first.pitch),
        angle_units(s.roll, first.roll),
        climb_units(s.climb, first),
        angle_units(s.yaw, first.yaw),
    )
}

/// Interpolazione lineare da `a` (t = 0) a `b` (t = 1).
fn lerp(a: f32, b: f32, t: f32) -> f32 {
    a + (b - a) * t
}

/// Rampa fra Normale (0) e Cine (1): parte da `from` all'istante `at`.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Ramp {
    from: f32,
    at: Instant,
}

/// Stato della forma: modo di guida con la sua rampa e memoria del passa-basso.
#[derive(Debug, Clone, PartialEq)]
pub struct Shaper {
    drive: DriveMode,
    ramp: Option<Ramp>,
    /// Beccheggio, rollio, salita e imbardata calibrati all'ultimo giro.
    filtered: [f32; 4],
    last: Option<Instant>,
}

impl Default for Shaper {
    fn default() -> Self {
        Self::new()
    }
}

impl Shaper {
    /// In Normale, con il passa-basso fermo al neutro.
    pub fn new() -> Shaper {
        Shaper {
            drive: DriveMode::Normal,
            ramp: None,
            filtered: [0.0; 4],
            last: None,
        }
    }

    /// Modo di guida chiesto (la rampa può essere ancora in corso).
    pub fn drive(&self) -> DriveMode {
        self.drive
    }

    /// Passa da Normale a Cine o viceversa, con una rampa che parte dal valore attuale.
    pub fn toggle(&mut self, now: Instant) {
        let from = self.blend(now);
        self.drive = match self.drive {
            DriveMode::Normal => DriveMode::Cine,
            DriveMode::Cine => DriveMode::Normal,
        };
        self.ramp = Some(Ramp { from, at: now });
    }

    /// 0 in Normale, 1 in Cine; in mezzo durante la rampa, che percorre l'intera corsa in
    /// [`DRIVE_RAMP`].
    pub fn blend(&self, now: Instant) -> f32 {
        let target = match self.drive {
            DriveMode::Normal => 0.0,
            DriveMode::Cine => 1.0,
        };
        let Some(r) = self.ramp else {
            return target;
        };
        let step = now.saturating_duration_since(r.at).as_secs_f32() / DRIVE_RAMP.as_secs_f32();
        if target > r.from {
            (r.from + step).min(target)
        } else {
            (r.from - step).max(target)
        }
    }

    /// Forma delle levette per un giro: lettura e calibrazione, passa-basso facoltativo,
    /// zone morte, expo e scala di Cine. `board_yaw_expo` toglie l'expo dall'imbardata,
    /// perché la scheda ne applica già una.
    pub fn shape(
        &mut self,
        axes: &[f32; AXES],
        cfg: &ShapingConfig,
        board_yaw_expo: bool,
        now: Instant,
    ) -> Sticks {
        let raw = cfg.read(axes);
        let dt = self
            .last
            .map_or(Duration::ZERO, |t| now.saturating_duration_since(t));
        for (f, x) in self.filtered.iter_mut().zip(raw) {
            *f = match x {
                // Un asse che non può comandare va al neutro subito, senza la coda del filtro.
                None => 0.0,
                Some(x) if cfg.lowpass => lowpass(*f, x, dt),
                // Spento, lo stato segue l'ingresso: accenderlo non fa saltare l'uscita.
                Some(x) => x,
            };
        }
        self.last = Some(self.last.map_or(now, |t| t.max(now)));
        cfg.shape_read(self.filtered, board_yaw_expo, self.blend(now))
    }
}

impl ShapingConfig {
    /// Beccheggio, rollio, salita e imbardata letti, calibrati e con l'inversione della
    /// mappa; `None` per un asse che non può comandare (lettura non finita o grilletto).
    pub fn read(&self, axes: &[f32; AXES]) -> [Option<f32>; 4] {
        let read = |src: &AxisSource| {
            // Solo le levette comandano: un grilletto assegnato a un asse lo lascia al neutro.
            let i = src.axis.index();
            let v = match (self.cal.get(i), axes.get(i)) {
                (Some(cal), Some(&raw)) if src.axis.is_stick() && raw.is_finite() => {
                    calibrate(raw, cal)
                }
                _ => return None,
            };
            // L'inversione dopo la calibrazione, che è dell'asse fisico.
            Some(if src.invert { -v } else { v })
        };
        let m = &self.map;
        [read(&m.pitch), read(&m.roll), read(&m.climb), read(&m.yaw)]
    }

    /// La forma senza stato: dai quattro assi letti (beccheggio, rollio, salita, imbardata,
    /// già calibrati e invertiti) le zone morte, l'expo e la scala di Cine con il miscuglio
    /// `blend` fra Normale (0) e Cine (1). È la coda di `Shaper::shape`, e la usa
    /// l'anteprima della scheda «Curve».
    pub fn shape_read(&self, read: [f32; 4], board_yaw_expo: bool, blend: f32) -> Sticks {
        let m = &self.map;
        let [pitch, roll, climb, yaw] = read;
        let (pitch, roll) = if same_stick(m.pitch.axis, m.roll.axis) {
            let (inner, outer) = radial_deadzone(self);
            let (pitch, roll) = radial(pitch, roll, inner, outer);
            to_the_axes(pitch, roll, inner)
        } else {
            (
                axial(pitch, self.pitch.dz.inner, self.pitch.dz.outer),
                axial(roll, self.roll.dz.inner, self.roll.dz.outer),
            )
        };
        let climb = axial(climb, self.climb.inner, self.climb.outer);
        let yaw = axial(yaw, self.yaw.dz.inner, self.yaw.dz.outer);

        let b = finite_or_zero(blend).clamp(0.0, 1.0);
        let curve = |v: f32, c: &Curve| expo(v, lerp(c.expo_normal, c.expo_cine, b));
        let scale = lerp(1.0, CINE_SCALE, b);
        let yaw = if board_yaw_expo {
            expo(yaw, 0.0)
        } else {
            curve(yaw, &self.yaw)
        };
        Sticks {
            pitch: curve(pitch, &self.pitch) * scale,
            roll: curve(roll, &self.roll) * scale,
            climb,
            yaw: yaw * scale,
        }
    }

    /// L'anteprima della forma di una lettura `axes`: `read` e poi `shape_read`, senza il
    /// passa-basso (che ha uno stato e 30 ms di coda) e con il miscuglio `blend`. Un asse
    /// che non può comandare vale il neutro, come in `Shaper::shape`.
    pub fn preview(&self, axes: &[f32; AXES], board_yaw_expo: bool, blend: f32) -> Sticks {
        let read = self.read(axes).map(|v| v.unwrap_or(0.0));
        self.shape_read(read, board_yaw_expo, blend)
    }
}

/// Zona morta radiale di beccheggio e rollio da una levetta sola: la più larga delle due
/// curve, la più prudente. Ciascuna passa prima dai limiti: `f32::max` scarterebbe un NaN e
/// terrebbe l'altra.
fn radial_deadzone(cfg: &ShapingConfig) -> (f32, f32) {
    let (pi, po) = sane_deadzone(cfg.pitch.dz.inner, cfg.pitch.dz.outer);
    let (ri, ro) = sane_deadzone(cfg.roll.dz.inner, cfg.roll.dz.outer);
    (pi.max(ri), po.max(ro))
}

/// La forma della zona morta interna di beccheggio e rollio.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum AttitudeDead {
    /// Un cerchio di questo raggio: X e Y della stessa levetta.
    Radial(f32),
    /// Una fascia per asse: il raggio sul beccheggio e sul rollio.
    Axial { pitch: f32, roll: f32 },
}

impl ShapingConfig {
    /// La zona morta interna di beccheggio e rollio, come la applica `Shaper::shape`.
    pub fn attitude_dead(&self) -> AttitudeDead {
        if same_stick(self.map.pitch.axis, self.map.roll.axis) {
            AttitudeDead::Radial(radial_deadzone(self).0)
        } else {
            AttitudeDead::Axial {
                pitch: sane_deadzone(self.pitch.dz.inner, self.pitch.dz.outer).0,
                roll: sane_deadzone(self.roll.dz.inner, self.roll.dz.outer).0,
            }
        }
    }

    /// La zona morta interna della salita (sempre per asse).
    pub fn climb_dead(&self) -> f32 {
        sane_deadzone(self.climb.inner, self.climb.outer).0
    }

    /// La zona morta interna dell'imbardata (sempre per asse).
    pub fn yaw_dead(&self) -> f32 {
        sane_deadzone(self.yaw.dz.inner, self.yaw.dz.outer).0
    }
}

/// Vero se i due assi sono X e Y della stessa levetta.
fn same_stick(a: PadAxis, b: PadAxis) -> bool {
    use PadAxis::*;
    matches!(
        (a, b),
        (LeftX, LeftY) | (LeftY, LeftX) | (RightX, RightY) | (RightY, RightX)
    )
}

#[cfg(test)]
mod tests {
    use std::time::{Duration, Instant};

    use super::*;
    use crate::pilot::board::{BoardModel, Ch, Channel, FirstLive};
    use crate::pilot::{DriveMode, ManualControl, PadAxis, Sticks, AXES, DRIVE_RAMP};

    fn close(a: f32, b: f32) {
        assert!((a - b).abs() < 1e-4, "{a} ≠ {b}");
    }

    fn ms(v: u64) -> Duration {
        Duration::from_millis(v)
    }

    fn t0() -> Instant {
        Instant::now() + Duration::from_secs(10)
    }

    /// L'anteprima senza stato dà quello che dà la forma del runtime con il passa-basso
    /// spento, in Normale, in Cine e con l'expo della scheda sull'imbardata, anche con
    /// beccheggio e rollio su levette diverse e un asse non finito.
    #[test]
    fn the_preview_is_the_shaper_without_state() {
        let mut cfg = ShapingConfig::default();
        cfg.roll.expo_normal = 0.6;
        let axes = [0.4, -0.7, 0.55, -0.9, 0.3, 0.0];
        for (cfg, yaw_expo) in [
            (cfg.clone(), false),
            (cfg.clone(), true),
            (
                ShapingConfig {
                    map: AxisMap {
                        roll: AxisSource {
                            axis: PadAxis::LeftX,
                            invert: true,
                        },
                        yaw: AxisSource {
                            axis: PadAxis::RightX,
                            invert: false,
                        },
                        ..cfg.map
                    },
                    ..cfg.clone()
                },
                false,
            ),
        ] {
            let now = t0();
            let mut normal = Shaper::new();
            assert_eq!(
                cfg.preview(&axes, yaw_expo, 0.0),
                normal.shape(&axes, &cfg, yaw_expo, now)
            );
            let mut cine = Shaper::new();
            cine.toggle(now);
            let later = now + DRIVE_RAMP;
            assert_eq!(
                cfg.preview(&axes, yaw_expo, 1.0),
                cine.shape(&axes, &cfg, yaw_expo, later)
            );
        }
        let mut broken = axes;
        broken[PadAxis::RightY.index()] = f32::NAN;
        assert_eq!(cfg.preview(&broken, false, 0.0).pitch, 0.0);
    }

    /// Prime unità vive con i parametri della scheda (vedi `board::first_live_on_the_board`).
    fn board_first() -> FirstLive {
        FirstLive {
            roll: (53, 51),
            pitch: (51, 53),
            yaw: (53, 51),
            climb_up: 598,
            climb_down: 403,
            descent_end: 39,
            climb_end: 999,
        }
    }

    /// Modello della scheda (`params_2026-11-18.txt`): RC1-4 1100/1900/1500, DZ 20/20/30/20,
    /// THR_DZ 100.
    fn board_model() -> BoardModel {
        let canale = |dz| Channel {
            min: 1100,
            max: 1900,
            trim: 1500,
            dz,
        };
        BoardModel {
            roll: canale(20),
            pitch: canale(20),
            throttle: canale(30),
            yaw: canale(20),
            thr_dz: 100,
        }
    }

    /// Levette con un solo asse d'angolo spostato, e l'unità di quell'asse nell'uscita.
    fn angle_axis(ch: Ch, v: f32, f: &FirstLive) -> i16 {
        match ch {
            Ch::Roll => to_units(&sticks(0.0, v, 0.0, 0.0), f).y(),
            Ch::Pitch => to_units(&sticks(v, 0.0, 0.0, 0.0), f).x(),
            Ch::Yaw => to_units(&sticks(0.0, 0.0, 0.0, v), f).r(),
            Ch::Throttle => panic!("la salita non è un asse d'angolo"),
        }
    }

    fn sticks(pitch: f32, roll: f32, climb: f32, yaw: f32) -> Sticks {
        Sticks {
            pitch,
            roll,
            climb,
            yaw,
        }
    }

    fn axes_with(pairs: &[(PadAxis, f32)]) -> [f32; AXES] {
        let mut a = [0.0; AXES];
        for &(asse, v) in pairs {
            a[asse.index()] = v;
        }
        a
    }

    /// Una sola forma, in Normale, con la configurazione predefinita.
    fn shape_once(pairs: &[(PadAxis, f32)]) -> Sticks {
        Shaper::new().shape(&axes_with(pairs), &ShapingConfig::default(), false, t0())
    }

    #[test]
    fn calibrate_maps_center_and_travel() {
        let cal = AxisCal {
            center: 0.04,
            min: -0.9,
            max: 0.95,
        };
        close(calibrate(0.04, &cal), 0.0);
        assert_eq!(calibrate(0.04, &cal), 0.0, "il centro dà esattamente 0");
        close(calibrate(0.95, &cal), 1.0);
        close(calibrate(-0.9, &cal), -1.0);
        close(calibrate(0.495, &cal), 0.5);
        close(calibrate(1.0, &cal), 1.0);
        close(calibrate(-1.0, &cal), -1.0);
        // Sotto il centro conta la corsa negativa: (−0,43 − 0,04)/0,94 = −0,5.
        close(calibrate(-0.43, &cal), -0.5);
    }

    #[test]
    fn calibrate_rejects_bad_input_and_bad_calibration() {
        let cal = AxisCal::default();
        assert_eq!(
            cal,
            AxisCal {
                center: 0.0,
                min: -1.0,
                max: 1.0
            }
        );
        for raw in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            assert_eq!(calibrate(raw, &cal), 0.0, "{raw}");
        }
        // Corsa nulla o rovesciata su un lato: quel lato resta fermo, l'altro funziona.
        let piatta = AxisCal {
            center: 0.0,
            min: -1.0,
            max: 0.0,
        };
        assert_eq!(calibrate(0.7, &piatta), 0.0);
        close(calibrate(-0.5, &piatta), -0.5);
        let rovesciata = AxisCal {
            center: 0.0,
            min: 0.2,
            max: 1.0,
        };
        assert_eq!(calibrate(-0.5, &rovesciata), 0.0);
        close(calibrate(0.5, &rovesciata), 0.5);
        // Una calibrazione non finita non comanda niente.
        for c in [
            AxisCal {
                center: f32::NAN,
                ..AxisCal::default()
            },
            AxisCal {
                max: f32::INFINITY,
                ..AxisCal::default()
            },
            AxisCal {
                min: f32::NAN,
                ..AxisCal::default()
            },
        ] {
            for raw in [-1.0, -0.5, 0.5, 1.0] {
                assert_eq!(calibrate(raw, &c), 0.0, "{c:?} {raw}");
            }
        }
    }

    #[test]
    fn radial_scaled_keeps_direction() {
        let (x, y) = radial(0.04, 0.0, 0.05, 0.03);
        assert_eq!((x, y), (0.0, 0.0));
        let (x, y) = radial(0.5, 0.0, 0.05, 0.03);
        close(x, 0.48913);
        close(y, 0.0);
        let (x, y) = radial(0.97, 0.0, 0.05, 0.03);
        close(x, 1.0);
        close(y, 0.0);
        let (x, y) = radial(0.6, 0.6, 0.1, 0.03);
        close(x, 0.60835);
        close(y, 0.60835);
        let (x, y) = radial(1.0, 1.0, 0.1, 0.03);
        close(x, std::f32::consts::FRAC_1_SQRT_2);
        close(y, std::f32::consts::FRAC_1_SQRT_2);
        // La direzione si conserva anche su un angolo qualsiasi e con i segni.
        let (x, y) = radial(-0.3, 0.6, 0.1, 0.03);
        close(y / x, 0.6 / -0.3);
        assert!(x < 0.0 && y > 0.0);
    }

    #[test]
    fn radial_symmetric_monotone_and_continuous() {
        let (inner, outer) = (0.15, 0.03);
        // Simmetria: segni rovesciati e assi scambiati.
        for &(a, b) in &[(0.3, 0.1), (0.7, -0.2), (0.05, 0.9)] {
            let (x, y) = radial(a, b, inner, outer);
            let (nx, ny) = radial(-a, -b, inner, outer);
            assert_eq!((nx, ny), (-x, -y));
            let (sy, sx) = radial(b, a, inner, outer);
            close(sx, x);
            close(sy, y);
        }
        // Lungo un raggio il modulo cresce sempre e non salta ai bordi.
        let dir = (0.6_f32, 0.8_f32);
        let mut prima = 0.0_f32;
        for i in 0..=1200 {
            let m = i as f32 / 1000.0;
            let (x, y) = radial(dir.0 * m, dir.1 * m, inner, outer);
            let n = x.hypot(y);
            // Tolleranza di 1e−6: l'arrotondamento di x·k e y·k in f32.
            assert!(n >= prima - 1e-6, "m {m}: {n} < {prima}");
            assert!(n - prima < 0.002, "salto a m {m}: {prima} → {n}");
            assert!(n <= 1.0 + 1e-6);
            prima = n;
        }
        // Appena oltre la zona interna l'uscita è piccola, appena dentro è zero.
        let (x, _) = radial(inner - 1e-4, 0.0, inner, outer);
        assert_eq!(x, 0.0);
        let (x, _) = radial(inner + 1e-3, 0.0, inner, outer);
        assert!(x > 0.0 && x < 2e-3);
        // Nella zona esterna l'uscita è piena.
        let (x, _) = radial(1.0 - outer, 0.0, inner, outer);
        close(x, 1.0);
    }

    #[test]
    fn radial_and_axial_reject_non_finite() {
        for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            assert_eq!(radial(bad, 0.5, 0.15, 0.03), (0.0, 0.0), "{bad}");
            assert_eq!(radial(0.5, bad, 0.15, 0.03), (0.0, 0.0), "{bad}");
            assert_eq!(axial(bad, 0.15, 0.03), 0.0, "{bad}");
        }
    }

    #[test]
    fn dead_zone_parameters_are_kept_in_their_range() {
        // Una zona interna fuori dai limiti (o non finita) vale il limite più prudente.
        for inner in [0.0, -1.0, f32::NAN] {
            let atteso = if inner.is_nan() {
                DZ_INNER_MAX
            } else {
                DZ_INNER_MIN
            };
            assert_eq!(axial(0.5, inner, 0.03), axial(0.5, atteso, 0.03), "{inner}");
        }
        assert_eq!(axial(0.5, 0.9, 0.03), axial(0.5, DZ_INNER_MAX, 0.03));
        assert_eq!(axial(0.5, 0.15, 0.5), axial(0.5, 0.15, DZ_OUTER_MAX));
        assert_eq!(axial(0.5, 0.15, -0.5), axial(0.5, 0.15, DZ_OUTER_MIN));
        // Nessuna divisione per zero: con i limiti più larghi l'uscita resta finita.
        assert!(axial(0.5, 1.0, 1.0).is_finite());
        assert!(radial(0.5, 0.5, 1.0, 1.0).0.is_finite());
    }

    #[test]
    fn axial_scaled() {
        close(axial(-0.5, 0.05, 0.03), -0.48913);
        assert_eq!(axial(0.05, 0.05, 0.03), 0.0);
        close(axial(0.97, 0.05, 0.03), 1.0);
        close(axial(2.0, 0.05, 0.03), 1.0);
        close(axial(-2.0, 0.05, 0.03), -1.0);
    }

    #[test]
    fn axial_symmetric_monotone_and_continuous() {
        let (inner, outer) = (0.15, 0.03);
        let mut prima = -1.0_f32;
        for i in -1200..=1200 {
            let v = i as f32 / 1000.0;
            let a = axial(v, inner, outer);
            assert_eq!(axial(-v, inner, outer), -a, "simmetria a {v}");
            assert!(a >= prima, "v {v}: {a} < {prima}");
            assert!(a - prima < 0.002, "salto a v {v}: {prima} → {a}");
            prima = a;
        }
        assert_eq!(axial(inner, inner, outer), 0.0);
        let a = axial(inner + 1e-3, inner, outer);
        assert!(a > 0.0 && a < 2e-3);
    }

    #[test]
    fn expo_cubic() {
        close(expo(0.5, 0.3), 0.3875);
        close(expo(-0.5, 0.5), -0.3125);
        close(expo(1.0, 0.7), 1.0);
        close(expo(-1.0, 0.7), -1.0);
        assert_eq!(expo(0.0, 0.5), 0.0);
        // Senza expo la curva è la retta.
        close(expo(0.37, 0.0), 0.37);
    }

    #[test]
    fn expo_symmetric_monotone_and_safe() {
        for e in [0.0, 0.3, 0.5, 0.7] {
            let mut prima = -1.0_f32;
            for i in -1000..=1000 {
                let x = i as f32 / 1000.0;
                let y = expo(x, e);
                assert_eq!(expo(-x, e), -y);
                assert!(y >= prima, "e {e}, x {x}");
                prima = y;
            }
        }
        // Expo fuori dai limiti: vale il limite (oltre 1 la curva non sarebbe monotona).
        assert_eq!(expo(0.5, 3.0), expo(0.5, EXPO_MAX));
        assert_eq!(expo(0.5, -1.0), expo(0.5, 0.0));
        assert_eq!(expo(0.5, f32::NAN), expo(0.5, EXPO_MAX));
        // Ingresso oltre la corsa o non finito.
        close(expo(1.5, 0.3), 1.0);
        for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            assert_eq!(expo(bad, 0.3), 0.0);
        }
    }

    /// La forma della zona morta interna dice quello che `shape` fa: cerchio con la mappa
    /// predefinita (beccheggio e rollio dalla stessa levetta), fasce con levette diverse,
    /// la più larga delle due curve, i limiti.
    #[test]
    fn the_dead_shape_is_what_shape_applies() {
        let mut cfg = ShapingConfig::default();
        assert_eq!(cfg.attitude_dead(), AttitudeDead::Radial(DZ_INNER_DEFAULT));
        assert_eq!(cfg.climb_dead(), DZ_INNER_DEFAULT);
        assert_eq!(cfg.yaw_dead(), DZ_INNER_DEFAULT);
        cfg.pitch.dz.inner = 0.2;
        cfg.roll.dz.inner = 0.1;
        assert_eq!(cfg.attitude_dead(), AttitudeDead::Radial(0.2));
        cfg.map.roll.axis = PadAxis::LeftX;
        assert_eq!(
            cfg.attitude_dead(),
            AttitudeDead::Axial {
                pitch: 0.2,
                roll: 0.1
            }
        );
        cfg.climb.inner = 0.9;
        cfg.yaw.dz.inner = f32::NAN;
        assert_eq!(cfg.climb_dead(), DZ_INNER_MAX);
        assert_eq!(cfg.yaw_dead(), DZ_INNER_MAX);
    }

    #[test]
    fn inner_from_noise_clamps() {
        close(inner_from_noise(0.02), 0.05);
        close(inner_from_noise(0.1), 0.13);
        close(inner_from_noise(0.3), 0.25);
        close(inner_from_noise(-0.1), 0.05);
        assert_eq!(inner_from_noise(f32::NAN), DZ_INNER_MAX);
        assert_eq!(inner_from_noise(f32::INFINITY), DZ_INNER_MAX);
    }

    #[test]
    fn to_units_compensates_exactly() {
        let f = board_first();
        let u = |s: Sticks| to_units(&s, &f);
        let roll = |v: f32| u(sticks(0.0, v, 0.0, 0.0)).y();
        let pitch = |v: f32| u(sticks(v, 0.0, 0.0, 0.0)).x();
        let climb = |v: f32| u(sticks(0.0, 0.0, v, 0.0)).z();
        let yaw = |v: f32| u(sticks(0.0, 0.0, 0.0, v)).r();
        assert_eq!(roll(0.0), 0);
        assert_eq!(roll(1e-6), 53);
        assert_eq!(roll(-1e-6), -51);
        assert_eq!(roll(0.5), 527);
        assert_eq!(roll(1.0), 1000);
        assert_eq!(roll(-1.0), -1000);
        assert_eq!(pitch(0.5), 526);
        assert_eq!(pitch(-1.0), -1000);
        assert_eq!(pitch(1e-6), 51);
        assert_eq!(pitch(-1e-6), -53);
        assert_eq!(yaw(1e-6), 53);
        assert_eq!(yaw(-1e-6), -51);
        assert_eq!(climb(0.0), 500);
        assert_eq!(climb(1e-6), 598);
        assert_eq!(climb(-1e-6), 403);
        assert_eq!(climb(0.5), 799);
        // Discesa fra 403 e 39, l'ultimo z prima della discesa piena: 403 − round(364·0,5).
        assert_eq!(climb(-0.5), 221);
        assert_eq!(climb(-0.9999), 39);
        assert_eq!(climb(-1.0), 0);
        assert_eq!(climb(1.0), 1000);
        // Gli assi non si mescolano.
        let m = u(sticks(0.5, -0.5, 0.5, 1.0));
        assert_eq!((m.x(), m.y(), m.z(), m.r()), (526, -526, 799, 1000));
    }

    #[test]
    fn to_units_monotone_and_safe() {
        let f = board_first();
        let mut prima = (i16::MIN, i16::MIN, i16::MIN, i16::MIN);
        for i in -1500..=1500 {
            let v = i as f32 / 1000.0;
            let m = to_units(&sticks(v, v, v, v), &f);
            let ora = (m.x(), m.y(), m.z(), m.r());
            assert!(ora.0 >= prima.0 && ora.1 >= prima.1, "v {v}");
            assert!(ora.2 >= prima.2 && ora.3 >= prima.3, "v {v}");
            prima = ora;
        }
        // Valori non finiti: neutro.
        for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            assert_eq!(
                to_units(&sticks(bad, bad, bad, bad), &f),
                ManualControl::NEUTRAL,
                "{bad}"
            );
        }
        // Senza unità vive su un lato (campo al neutro): nessuna compensazione.
        let piatta = FirstLive {
            roll: (0, 0),
            pitch: (0, 0),
            yaw: (0, 0),
            climb_up: 500,
            climb_down: 500,
            descent_end: 0,
            climb_end: 1000,
        };
        let m = to_units(&sticks(0.5, 0.5, 0.5, -0.5), &piatta);
        assert_eq!((m.x(), m.y(), m.z(), m.r()), (500, 500, 750, -500));
    }

    #[test]
    fn neutral_input_gives_exactly_neutral_output() {
        let f = board_first();
        let cfg = ShapingConfig::default();
        let mut s = Shaper::new();
        let now = t0();
        assert_eq!(
            to_units(&s.shape(&[0.0; AXES], &cfg, false, now), &f),
            ManualControl::NEUTRAL
        );
        let rumori = [-0.1, -0.05, 0.0, 0.05, 0.1];
        let mut k = 0u64;
        for &a in &rumori {
            for &b in &rumori {
                for &c in &rumori {
                    for &d in &rumori {
                        k += 1;
                        let assi = [a, b, c, d, 0.0, 0.0];
                        for board_yaw in [false, true] {
                            let out = s.shape(&assi, &cfg, board_yaw, now + ms(k));
                            assert_eq!(out, sticks(0.0, 0.0, 0.0, 0.0), "{assi:?}");
                            assert_eq!(to_units(&out, &f), ManualControl::NEUTRAL);
                        }
                    }
                }
            }
        }
        // Anche in Cine e con il passa-basso.
        let cfg = ShapingConfig {
            lowpass: true,
            ..ShapingConfig::default()
        };
        s.toggle(now);
        let out = s.shape(
            &[0.1, -0.1, 0.1, -0.1, 0.0, 0.0],
            &cfg,
            false,
            now + ms(600),
        );
        assert_eq!(to_units(&out, &f), ManualControl::NEUTRAL);
    }

    #[test]
    fn non_finite_axes_give_neutral() {
        let f = board_first();
        let cfg = ShapingConfig::default();
        for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            for lowpass in [false, true] {
                let cfg = ShapingConfig {
                    lowpass,
                    ..cfg.clone()
                };
                let mut s = Shaper::new();
                let out = s.shape(&[bad; AXES], &cfg, false, t0());
                assert_eq!(to_units(&out, &f), ManualControl::NEUTRAL, "{bad}");
                // Il passa-basso non resta avvelenato: un ingresso buono dopo torna a contare.
                let out = s.shape(
                    &axes_with(&[(PadAxis::RightX, 1.0)]),
                    &cfg,
                    false,
                    t0() + ms(500),
                );
                assert!(out.roll > 0.9, "{bad} {lowpass}: {}", out.roll);
            }
        }
    }

    #[test]
    fn climb_never_gets_expo_or_scale() {
        let cfg = ShapingConfig::default();
        let atteso = axial(0.5, cfg.climb.inner, cfg.climb.outer);
        let mut s = Shaper::new();
        let now = t0();
        // LeftY −0,5 (levetta su in SDL) è salita +0,5.
        let assi = axes_with(&[(PadAxis::LeftY, -0.5)]);
        assert_eq!(s.shape(&assi, &cfg, false, now).climb, atteso);
        s.toggle(now);
        assert_eq!(s.drive(), DriveMode::Cine);
        let dopo = now + DRIVE_RAMP;
        assert_eq!(s.blend(dopo), 1.0);
        assert_eq!(s.shape(&assi, &cfg, false, dopo).climb, atteso);
    }

    #[test]
    fn yaw_expo_off_when_board_has_one() {
        let cfg = ShapingConfig::default();
        let senza = axial(0.5, cfg.yaw.dz.inner, cfg.yaw.dz.outer);
        let assi = axes_with(&[(PadAxis::LeftX, 0.5)]);
        let mut s = Shaper::new();
        assert_eq!(s.shape(&assi, &cfg, true, t0()).yaw, senza);
        // Senza expo a bordo la curva di G-Controller c'è.
        let con = s.shape(&assi, &cfg, false, t0()).yaw;
        assert_eq!(con, expo(senza, cfg.yaw.expo_normal));
        assert!(con < senza);
    }

    #[test]
    fn drive_ramp_half_second() {
        let t = t0();
        let mut s = Shaper::new();
        assert_eq!(s.drive(), DriveMode::Normal);
        assert_eq!(s.blend(t), 0.0);
        s.toggle(t);
        assert_eq!(s.drive(), DriveMode::Cine);
        close(s.blend(t), 0.0);
        close(s.blend(t + ms(250)), 0.5);
        close(s.blend(t + ms(500)), 1.0);
        close(s.blend(t + ms(900)), 1.0);
        // Un istante prima del cambio non porta la rampa indietro.
        close(s.blend(t - ms(100)), 0.0);

        let mut s = Shaper::new();
        s.toggle(t);
        s.toggle(t + ms(250));
        assert_eq!(s.drive(), DriveMode::Normal);
        close(s.blend(t + ms(250)), 0.5);
        close(s.blend(t + ms(375)), 0.25);
        close(s.blend(t + ms(500)), 0.0);
        close(s.blend(t + ms(800)), 0.0);
    }

    #[test]
    fn cine_halves_pitch_roll_yaw() {
        let cfg = ShapingConfig::default();
        let t = t0();
        let mut s = Shaper::new();
        s.toggle(t);
        let dopo = t + DRIVE_RAMP;
        // RightY −1 è beccheggio in avanti in fondo.
        let out = s.shape(&axes_with(&[(PadAxis::RightY, -1.0)]), &cfg, false, dopo);
        close(out.pitch, 0.5);
        let out = s.shape(&axes_with(&[(PadAxis::RightX, 1.0)]), &cfg, false, dopo);
        close(out.roll, 0.5);
        let out = s.shape(&axes_with(&[(PadAxis::LeftX, -1.0)]), &cfg, false, dopo);
        close(out.yaw, -0.5);
        // A metà rampa la scala è 0,75; in Normale è piena.
        let mut s = Shaper::new();
        s.toggle(t);
        let out = s.shape(
            &axes_with(&[(PadAxis::RightX, 1.0)]),
            &cfg,
            false,
            t + ms(250),
        );
        close(out.roll, 0.75);
        let out = Shaper::new().shape(&axes_with(&[(PadAxis::RightX, 1.0)]), &cfg, false, t);
        close(out.roll, 1.0);
        // L'expo segue la rampa: a metà corsa, in Cine, (0,5·x + 0,5·x³)·0,5.
        let mut s = Shaper::new();
        s.toggle(t);
        let x = 0.6_f32;
        let raw = x * (1.0 - 0.03 - 0.15) + 0.15;
        let out = s.shape(&axes_with(&[(PadAxis::RightX, raw)]), &cfg, false, dopo);
        close(out.roll, expo(x, 0.5) * 0.5);
    }

    #[test]
    fn default_map_signs() {
        let out = shape_once(&[(PadAxis::RightY, -1.0)]);
        close(out.pitch, 1.0);
        assert_eq!((out.roll, out.climb, out.yaw), (0.0, 0.0, 0.0));
        let out = shape_once(&[(PadAxis::LeftY, -1.0)]);
        close(out.climb, 1.0);
        assert_eq!((out.pitch, out.roll, out.yaw), (0.0, 0.0, 0.0));
        let out = shape_once(&[(PadAxis::RightX, 1.0)]);
        close(out.roll, 1.0);
        let out = shape_once(&[(PadAxis::LeftX, 1.0)]);
        close(out.yaw, 1.0);
        // Beccheggio avanti → x positivo; salita su → z sopra 500.
        let m = to_units(
            &shape_once(&[(PadAxis::RightY, -1.0), (PadAxis::LeftY, -1.0)]),
            &board_first(),
        );
        assert_eq!((m.x(), m.z()), (1000, 1000));
    }

    #[test]
    fn default_config_values() {
        let c = ShapingConfig::default();
        assert_eq!(
            c.map,
            AxisMap {
                pitch: AxisSource {
                    axis: PadAxis::RightY,
                    invert: true
                },
                roll: AxisSource {
                    axis: PadAxis::RightX,
                    invert: false
                },
                climb: AxisSource {
                    axis: PadAxis::LeftY,
                    invert: true
                },
                yaw: AxisSource {
                    axis: PadAxis::LeftX,
                    invert: false
                },
            }
        );
        assert_eq!(c.cal, [AxisCal::default(); 4]);
        let dz = Deadzone {
            inner: 0.15,
            outer: 0.03,
        };
        for curva in [&c.pitch, &c.roll] {
            assert_eq!(
                *curva,
                Curve {
                    dz,
                    expo_normal: 0.3,
                    expo_cine: 0.5
                }
            );
        }
        assert_eq!(
            c.yaw,
            Curve {
                dz,
                expo_normal: 0.3,
                expo_cine: 0.3
            }
        );
        assert_eq!(c.climb, dz);
        assert!(!c.lowpass);
        assert_eq!(LOWPASS_TAU, ms(30));
    }

    #[test]
    fn config_round_trips_through_serde() {
        let c = ShapingConfig::default();
        let testo = serde_json::to_string(&c).expect("serializza");
        let letto: ShapingConfig = serde_json::from_str(&testo).expect("deserializza");
        assert_eq!(letto, c);
    }

    #[test]
    fn calibration_is_applied_per_physical_axis() {
        // Centro di RightX spostato a 0,2: la levetta ferma lì dà rollio 0.
        let mut cfg = ShapingConfig::default();
        cfg.cal[PadAxis::RightX.index()] = AxisCal {
            center: 0.2,
            min: -1.0,
            max: 1.0,
        };
        let mut s = Shaper::new();
        let out = s.shape(&axes_with(&[(PadAxis::RightX, 0.2)]), &cfg, false, t0());
        assert_eq!(out.roll, 0.0);
        // Senza calibrazione lo stesso 0,2 esce dalla zona morta.
        let out = shape_once(&[(PadAxis::RightX, 0.2)]);
        assert!(out.roll > 0.0);
        // Calibrazione asimmetrica su un asse invertito: la corsa piena dà comunque ±1.
        cfg.cal[PadAxis::RightY.index()] = AxisCal {
            center: 0.0,
            min: -0.8,
            max: 0.9,
        };
        // RightX resta al suo centro (0,2), altrimenti la zona radiale ne terrebbe conto.
        let fermo_x = (PadAxis::RightX, 0.2);
        let out = s.shape(
            &axes_with(&[fermo_x, (PadAxis::RightY, -0.8)]),
            &cfg,
            false,
            t0(),
        );
        close(out.pitch, 1.0);
        assert_eq!(out.roll, 0.0);
        let out = s.shape(
            &axes_with(&[fermo_x, (PadAxis::RightY, 0.9)]),
            &cfg,
            false,
            t0(),
        );
        close(out.pitch, -1.0);
        // A metà della corsa negativa (−0,4) il beccheggio è quello di 0,5, non di 0,4.
        let out = s.shape(
            &axes_with(&[fermo_x, (PadAxis::RightY, -0.4)]),
            &cfg,
            false,
            t0(),
        );
        close(out.pitch, expo(axial(0.5, 0.15, 0.03), 0.3));
    }

    #[test]
    fn radial_only_for_one_stick() {
        // Mappa predefinita: beccheggio e rollio sulla stessa levetta, zona radiale.
        // In diagonale (0,12; 0,12) il modulo 0,17 supera la zona interna 0,15.
        let out = shape_once(&[(PadAxis::RightX, 0.12), (PadAxis::RightY, -0.12)]);
        assert!(out.roll > 0.0 && out.pitch > 0.0, "{out:?}");
        // Beccheggio su una levetta e rollio sull'altra: zone assiali, 0,12 resta dentro.
        let mut cfg = ShapingConfig::default();
        cfg.map.roll.axis = PadAxis::LeftX;
        cfg.map.yaw.axis = PadAxis::RightX;
        let out = Shaper::new().shape(
            &axes_with(&[(PadAxis::LeftX, 0.12), (PadAxis::RightY, -0.12)]),
            &cfg,
            false,
            t0(),
        );
        assert_eq!((out.roll, out.pitch), (0.0, 0.0));
        // Beccheggio e rollio sullo stesso asse: niente radiale (non è una levetta X/Y).
        let mut cfg = ShapingConfig::default();
        cfg.map.roll.axis = PadAxis::RightY;
        let out = Shaper::new().shape(&axes_with(&[(PadAxis::RightY, -0.5)]), &cfg, false, t0());
        close(out.pitch, expo(axial(0.5, 0.15, 0.03), 0.3));
        close(out.roll, -out.pitch);
    }

    /// La levetta destra in fondo, su o giù, con l'altro asse a 0,001 (sotto lo 0,00 che
    /// mostra il joypad): il rollio resta zero, anche con la compensazione della scheda, che
    /// porterebbe un rollio minimo alla sua prima unità viva (53, poi 54 come sul drone).
    /// Lo stesso a parti scambiate, con il rollio in fondo e il beccheggio quasi a zero.
    #[test]
    fn a_full_stick_does_not_leak_into_the_other_axis() {
        for (y, x) in [(-1.0, 0.001), (1.0, 0.001), (-1.0, -0.001), (1.0, -0.001)] {
            let out = shape_once(&[(PadAxis::RightY, y), (PadAxis::RightX, x)]);
            assert_eq!(out.roll, 0.0, "y {y} x {x}: {out:?}");
            let units = to_units(&out, &board_first());
            assert_eq!(units.y(), 0, "y {y} x {x}: {units:?}");
            assert_eq!(units.x().abs(), 1000, "y {y} x {x}: {units:?}");
            let out = shape_once(&[(PadAxis::RightX, y), (PadAxis::RightY, x)]);
            assert_eq!(out.pitch, 0.0, "x {y} y {x}: {out:?}");
            close(out.roll.abs(), 1.0);
        }
        // Dentro la fascia, in fondo, il rollio resta zero fino alla zona morta interna,
        // poi cresce senza salti: a 0,16 è appena sopra lo zero.
        let quasi = |x: f32| shape_once(&[(PadAxis::RightY, -1.0), (PadAxis::RightX, x)]).roll;
        assert_eq!(quasi(0.14), 0.0);
        assert!(quasi(0.16) > 0.0 && quasi(0.16) < 0.02, "{}", quasi(0.16));
        // In diagonale piena i due assi restano uguali e grandi.
        let d = shape_once(&[
            (PadAxis::RightY, -std::f32::consts::FRAC_1_SQRT_2),
            (PadAxis::RightX, std::f32::consts::FRAC_1_SQRT_2),
        ]);
        close(d.pitch, d.roll);
        assert!(d.roll > 0.4, "{d:?}");
    }

    #[test]
    fn radial_uses_the_larger_dead_zone() {
        // Curve diverse su beccheggio e rollio: la zona radiale prende la più larga.
        let mut cfg = ShapingConfig::default();
        cfg.pitch.dz.inner = 0.05;
        cfg.roll.dz.inner = 0.2;
        let out = Shaper::new().shape(&axes_with(&[(PadAxis::RightY, -0.18)]), &cfg, false, t0());
        assert_eq!(out.pitch, 0.0);
    }

    #[test]
    fn triggers_never_drive_the_sticks() {
        // Un grilletto (0..1) assegnato a un asse non comanda: l'asse resta neutro.
        let mut cfg = ShapingConfig::default();
        cfg.map.climb.axis = PadAxis::RightTrigger;
        cfg.map.yaw.axis = PadAxis::LeftTrigger;
        let out = Shaper::new().shape(
            &axes_with(&[(PadAxis::RightTrigger, 1.0), (PadAxis::LeftTrigger, 1.0)]),
            &cfg,
            false,
            t0(),
        );
        assert_eq!((out.climb, out.yaw), (0.0, 0.0));
    }

    #[test]
    fn lowpass_only_when_enabled() {
        close(lowpass(0.0, 1.0, ms(30)), 0.6321);
        assert_eq!(lowpass(0.0, 1.0, ms(0)), 0.0);
        close(lowpass(0.5, 0.5, ms(30)), 0.5);
        close(lowpass(0.0, 1.0, Duration::from_secs(10)), 1.0);
        // Ingressi non finiti: si riparte dal neutro, mai NaN.
        assert_eq!(lowpass(f32::NAN, 0.0, ms(30)), 0.0);
        assert_eq!(lowpass(0.0, f32::NAN, ms(30)), 0.0);

        let t = t0();
        let fermo = [0.0; AXES];
        let gradino = axes_with(&[(PadAxis::RightX, 1.0)]);
        let filtrato = ShapingConfig {
            lowpass: true,
            ..ShapingConfig::default()
        };
        let mut s = Shaper::new();
        s.shape(&fermo, &filtrato, false, t);
        let lento = s.shape(&gradino, &filtrato, false, t + ms(30)).roll;
        let mut s = Shaper::new();
        s.shape(&fermo, &ShapingConfig::default(), false, t);
        let pieno = s
            .shape(&gradino, &ShapingConfig::default(), false, t + ms(30))
            .roll;
        close(pieno, 1.0);
        assert!(lento < pieno, "{lento} ≥ {pieno}");
        assert!(lento > 0.0, "{lento}");
        // Il filtro agisce prima della zona morta: 0,6321 calibrato → axial → expo.
        close(lento, expo(axial(0.63212, 0.15, 0.03), 0.3));
        // Accendere il filtro a metà non fa saltare: lo stato segue l'ingresso anche spento.
        let mut s = Shaper::new();
        s.shape(&gradino, &ShapingConfig::default(), false, t);
        let acceso = s.shape(&gradino, &filtrato, false, t + ms(20)).roll;
        close(acceso, 1.0);
    }

    #[test]
    fn compensation_matches_the_board_model() {
        let b = board_model();
        let f = b.first_live();
        assert_eq!(f, board_first());
        // Rollio, beccheggio (che la scheda inverte) e imbardata: verso comandato per ogni
        // v ≠ 0, zero a v = 0, monotoni, ±4500 in fondo corsa.
        for (ch, verso) in [(Ch::Roll, 1), (Ch::Pitch, -1), (Ch::Yaw, 1)] {
            let angolo = |v: f32| {
                let u = angle_axis(ch, v, &f);
                verso * b.angle_in(ch, i32::from(b.pwm_channel(ch, u)))
            };
            let mut prima = i32::MIN;
            for i in -1000_i32..=1000 {
                let v = i as f32 / 1000.0;
                let a = angolo(v);
                assert_eq!(a.signum(), i.signum(), "{ch:?} v {v}");
                assert!(a >= prima, "{ch:?} v {v}: {a} < {prima}");
                prima = a;
            }
            assert_eq!(angolo(1e-6).signum(), 1, "{ch:?}");
            assert_eq!(angolo(-1e-6).signum(), -1, "{ch:?}");
            assert_eq!(angolo(1.0), 4500, "{ch:?}");
            assert_eq!(angolo(-1.0), -4500, "{ch:?}");
        }

        // Salita: verso comandato per ogni v ≠ 0, monotona, piena solo in fondo corsa.
        let gas = |z: i16| b.throttle_in(i32::from(b.pwm_channel(Ch::Throttle, z)));
        let z_di = |v: f32| to_units(&sticks(0.0, 0.0, v, 0.0), &f).z();
        let passi: i32 = 10_000;
        let mut prima = (i16::MIN, i32::MIN);
        for i in -passi..=passi {
            let v = i as f32 / passi as f32;
            let z = z_di(v);
            assert_eq!(i32::from(b.climb(z)), i.signum(), "v {v} z {z}");
            assert!(z >= prima.0 && gas(z) >= prima.1, "v {v} z {z}");
            assert_eq!(gas(z) == 0, i == -passi, "discesa piena a v {v} (z {z})");
            assert_eq!(gas(z) == 1000, i == passi, "salita piena a v {v} (z {z})");
            prima = (z, gas(z));
        }
        assert_eq!(i32::from(b.climb(z_di(1e-6))), 1);
        assert_eq!(i32::from(b.climb(z_di(-1e-6))), -1);
        assert_eq!((z_di(-1.0), z_di(1.0)), (0, 1000));
        // Guadagno: la discesa copre 403 → 39 come la salita 598 → 999, senza un tratto
        // piatto in fondo. Metà corsa cade a metà di ciascun tratto.
        assert_eq!(z_di(-0.5), 403 - 182);
        assert_eq!(z_di(0.5), 598 + 201);
    }

    #[test]
    fn axes_finite_flags_bad_readings() {
        assert!(axes_finite(&[0.0; AXES]));
        assert!(axes_finite(&[-1.0, 1.0, 0.5, -0.5, 0.0, 1.0]));
        for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            for i in 0..AXES {
                let mut a = [0.0; AXES];
                a[i] = bad;
                assert!(!axes_finite(&a), "{bad} sull'asse {i}");
            }
        }
    }

    #[test]
    fn radial_dead_zone_nan_is_cautious() {
        // Zona interna NaN sul beccheggio e 0,05 sul rollio: la radiale usa 0,25 (il limite
        // prudente del NaN), non 0,05. Con 0,2 di corsa il beccheggio resta fermo.
        let mut cfg = ShapingConfig::default();
        cfg.pitch.dz.inner = f32::NAN;
        cfg.roll.dz.inner = 0.05;
        let out = Shaper::new().shape(&axes_with(&[(PadAxis::RightY, -0.2)]), &cfg, false, t0());
        assert_eq!(out.pitch, 0.0);
        // Lo stesso con il NaN sul rollio.
        let mut cfg = ShapingConfig::default();
        cfg.roll.dz.inner = f32::NAN;
        cfg.pitch.dz.inner = 0.05;
        let out = Shaper::new().shape(&axes_with(&[(PadAxis::RightX, 0.2)]), &cfg, false, t0());
        assert_eq!(out.roll, 0.0);
        // Zona esterna NaN: vale 0,05, quindi 0,96 è già fondo corsa; con 0,02 non lo sarebbe.
        let mut cfg = ShapingConfig::default();
        cfg.pitch.dz.outer = f32::NAN;
        cfg.roll.dz.outer = 0.02;
        let out = Shaper::new().shape(&axes_with(&[(PadAxis::RightX, 0.96)]), &cfg, false, t0());
        close(out.roll, 1.0);
    }

    #[test]
    fn lowpass_resets_on_non_finite() {
        let cfg = ShapingConfig {
            lowpass: true,
            ..ShapingConfig::default()
        };
        let t = t0();
        let piena = [-1.0, -1.0, 1.0, -1.0, 0.0, 0.0];
        for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            let mut s = Shaper::new();
            s.shape(&piena, &cfg, false, t);
            let out = s.shape(&piena, &cfg, false, t + Duration::from_secs(1));
            // Levetta destra in diagonale: la radiale dà 0,707 per asse, prima dell'expo.
            assert!(out.roll > 0.5 && out.pitch > 0.5, "{out:?}");
            assert!(out.climb > 0.9 && out.yaw < -0.9, "{out:?}");
            let dopo = t + Duration::from_secs(1) + ms(20);
            let out = s.shape(&[bad; AXES], &cfg, false, dopo);
            assert_eq!(out, sticks(0.0, 0.0, 0.0, 0.0), "{bad}");
            assert_eq!(to_units(&out, &board_first()), ManualControl::NEUTRAL);
        }
    }
}
