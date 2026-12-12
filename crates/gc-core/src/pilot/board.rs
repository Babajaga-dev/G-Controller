//! Modello della scheda: la catena intera di ArduCopter.
//!
//! Da MANUAL_CONTROL all'ingresso dei controllori, come in Copter-4.7.3:
//! - `GCS_MAVLINK::manual_override` (`GCS_Common.cpp`), con gli argomenti di
//!   `GCS_MAVLINK_Copter::handle_manual_control_axes` (`GCS_MAVLink_Copter.cpp`);
//! - `RC_Channel::pwm_to_angle_dz_trim`, `pwm_to_range_dz` e `get_control_mid`
//!   (`RC_Channel.cpp`), con `high_in` 4500 sugli angoli e 1000 sul gas (`radio.cpp`);
//! - la banda della salita di `Copter::get_pilot_desired_climb_rate_ms` (`Attitude.cpp`).
//!
//! Ogni conto rifà quello del C: interi dove il C usa interi, `f32` dove usa `float`,
//! troncamento verso lo zero dove assegna un `float` a un intero. Il modello presume quello
//! che il cancello dei parametri del joypad garantisce: `RCMAP_*` di fabbrica (rollio RC1,
//! beccheggio RC2, gas RC3, imbardata RC4) e `RCn_REVERSED` = 0. Il modo giocattolo
//! (`TOY_MODE_ENABLED`) non c'è: è un'opzione di compilazione che le build standard
//! lasciano fuori.
//!
//! Sulla scheda i parametri sono `AP_Int16`, e `from_params` accetta solo quelli. I campi
//! però sono pubblici: con valori che la scheda non può avere i conti non vanno mai in
//! panico (interi in `i64`, conversioni che saturano o troncano come in C), ma non imitano
//! più il C.

use crate::checks::ParamLookup;

use super::ManualControl;

/// Corsa di MANUAL_CONTROL: ±1000 su x, y e r, 0..=1000 su z.
const UNITS: i16 = 1000;
/// `ROLL_PITCH_YAW_INPUT_MAX` (`config.h`): `high_in` di rollio, beccheggio e imbardata.
const ANGLE_HIGH_IN: i16 = 4500;
/// `channel_throttle->set_range(1000)` (`radio.cpp`): `high_in` del gas.
const THROTTLE_HIGH_IN: i16 = 1000;
/// `get_pilot_desired_climb_rate_ms` limita THR_DZ a 0..=400.
const THR_DZ_MAX: i32 = 400;

/// Funzione di un canale RC.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Ch {
    Roll,
    Pitch,
    Throttle,
    Yaw,
}

impl Ch {
    /// Canale RC della funzione, con i `RCMAP_*` di fabbrica.
    fn number(self) -> u8 {
        match self {
            Ch::Roll => 1,
            Ch::Pitch => 2,
            Ch::Throttle => 3,
            Ch::Yaw => 4,
        }
    }
}

/// `RCn_MIN`, `RCn_MAX`, `RCn_TRIM` e `RCn_DZ` di un canale, in µs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Channel {
    pub min: i32,
    pub max: i32,
    pub trim: i32,
    pub dz: i32,
}

/// I quattro canali del pilota e `THR_DZ`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BoardModel {
    pub roll: Channel,
    pub pitch: Channel,
    pub throttle: Channel,
    pub yaw: Channel,
    pub thr_dz: i32,
}

/// (pos, neg): la più piccola unità positiva e il modulo della negativa più vicina a zero
/// con uscita ≠ 0 nel verso del comando. Se su un lato nessuna unità dà quell'uscita, il
/// campo vale il neutro (0, o 500 sulla salita): nessuna compensazione.
/// Sulla salita ci sono anche i due estremi prima della saturazione, descritti sui campi.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FirstLive {
    pub roll: (i16, i16),
    pub pitch: (i16, i16),
    pub yaw: (i16, i16),
    /// z minimo che sale.
    pub climb_up: i16,
    /// z massimo che scende.
    pub climb_down: i16,
    /// z più basso che non è ancora discesa piena (`throttle_in` > 0): da lì a 0 la scheda
    /// scende già alla velocità massima. 500 se nessun z sotto il neutro dà più di 0.
    pub descent_end: i16,
    /// z più alto che non è ancora salita piena (`throttle_in` < 1000). 500 se nessun z
    /// sopra il neutro resta sotto 1000.
    pub climb_end: i16,
}

/// `constrain_value` di `AP_Math.cpp`: prima il minimo, poi il massimo. Non va in panico
/// con `low > high`, a differenza di `Ord::clamp`.
fn constrain<T: PartialOrd>(amt: T, low: T, high: T) -> T {
    if amt < low {
        low
    } else if amt > high {
        high
    } else {
        amt
    }
}

/// Vero per un intero a 16 bit, come un `AP_Int16` della scheda. La scheda lo manda come
/// `f32`, che fino a 2²⁴ è esatto: il numero letto è quello della scheda, bit compresi.
fn is_int16(v: f32) -> bool {
    v.fract() == 0.0 && v >= f32::from(i16::MIN) && v <= f32::from(i16::MAX)
}

impl BoardModel {
    /// Legge `RC1..4_MIN/MAX/TRIM/DZ` e `THR_DZ`. L'errore elenca, nell'ordine, i parametri
    /// mancanti o che non sono interi a 16 bit.
    pub fn from_params(p: &dyn ParamLookup) -> Result<BoardModel, Vec<String>> {
        let mut bad = Vec::new();
        let mut read = |name: String| match p.value(&name) {
            // Intero a 16 bit: la conversione è esatta.
            Some(v) if is_int16(v) => v as i32,
            _ => {
                bad.push(name);
                0
            }
        };
        let mut channel = |ch: Ch| {
            let n = ch.number();
            Channel {
                min: read(format!("RC{n}_MIN")),
                max: read(format!("RC{n}_MAX")),
                trim: read(format!("RC{n}_TRIM")),
                dz: read(format!("RC{n}_DZ")),
            }
        };
        let roll = channel(Ch::Roll);
        let pitch = channel(Ch::Pitch);
        let throttle = channel(Ch::Throttle);
        let yaw = channel(Ch::Yaw);
        let thr_dz = read("THR_DZ".to_owned());
        if bad.is_empty() {
            Ok(BoardModel {
                roll,
                pitch,
                throttle,
                yaw,
                thr_dz,
            })
        } else {
            Err(bad)
        }
    }

    fn channel(&self, ch: Ch) -> &Channel {
        match ch {
            Ch::Roll => &self.roll,
            Ch::Pitch => &self.pitch,
            Ch::Throttle => &self.throttle,
            Ch::Yaw => &self.yaw,
        }
    }

    /// PWM che `manual_override` dà al canale per l'unità `v` di MANUAL_CONTROL.
    /// INT16_MAX è «asse non valido»: dà 0, cioè nessun override, e la scheda tiene il
    /// valore di prima.
    pub fn pwm_channel(&self, ch: Ch, v: i16) -> u16 {
        // Argomenti di handle_manual_control_axes: y, x invertito, z e r.
        let (offset, scaler, reversed) = match ch {
            Ch::Roll | Ch::Yaw => (1000, 2000.0, false),
            Ch::Pitch => (1000, 2000.0, true),
            Ch::Throttle => (0, 1000.0, false),
        };
        if v == i16::MAX {
            return 0;
        }
        let c = self.channel(ch);
        // `value_in *= -1` su un int16_t.
        let value_in = if reversed { v.wrapping_neg() } else { v };
        let span = i64::from(c.max) - i64::from(c.min);
        let units = i64::from(value_in) + offset;
        // radio_min + (radio_max − radio_min)·(value_in + offset)/scaler: il prodotto è
        // intero, la divisione per lo scaler `float`; l'assegnazione all'int16_t tronca.
        let override_value = (c.min as f32 + (span * units) as f32 / scaler) as i16;
        // set_override riceve un uint16_t.
        override_value as u16
    }

    /// PWM di RC1..RC4 per un MANUAL_CONTROL.
    pub fn pwm(&self, mc: &ManualControl) -> [u16; 4] {
        [
            self.pwm_channel(Ch::Roll, mc.y()),
            self.pwm_channel(Ch::Pitch, mc.x()),
            self.pwm_channel(Ch::Throttle, mc.z()),
            self.pwm_channel(Ch::Yaw, mc.r()),
        ]
    }

    /// `radio_in` (int16_t) dopo l'override dell'unità `v`.
    fn radio_in(&self, ch: Ch, v: i16) -> i32 {
        i32::from(self.pwm_channel(ch, v) as i16)
    }

    /// `control_in` del canale per un PWM: `pwm_to_angle_dz_trim(dead_zone, radio_trim)`,
    /// fra −4500 e 4500. È il valore del controllo «is not neutral» all'armamento. Il gas
    /// ArduCopter lo tratta come intervallo, non come angolo: per `Ch::Throttle` il valore è
    /// quello di `throttle_in`, come in `RC_Channel::update`.
    ///
    /// AltHold, Loiter e PosHold leggono invece `norm_input_dz`, che ha le stesse soglie
    /// strette (oltre trim + dz, sotto trim − dz): sulle unità di MANUAL_CONTROL le due
    /// uscite sono nulle insieme finché il tratto oltre la zona morta non supera 4500 µs.
    pub fn angle_in(&self, ch: Ch, pwm: i32) -> i32 {
        if ch == Ch::Throttle {
            return self.throttle_in(pwm);
        }
        let c = self.channel(ch);
        let (min, max) = (i64::from(c.min), i64::from(c.max));
        let trim_high = i64::from(c.trim) + i64::from(c.dz);
        let trim_low = i64::from(c.trim) - i64::from(c.dz);
        let r_in = constrain(i64::from(pwm), min, max);
        let high_in = f32::from(ANGLE_HIGH_IN);
        let angle = if r_in > trim_high && max != trim_high {
            high_in * (r_in - trim_high) as f32 / (max - trim_high) as f32
        } else if r_in < trim_low && trim_low != min {
            high_in * (r_in - trim_low) as f32 / (trim_low - min) as f32
        } else {
            0.0
        };
        // control_in è un int16_t: l'assegnazione tronca verso lo zero.
        i32::from(angle as i16)
    }

    /// `control_in` del gas per un PWM: `pwm_to_range_dz(dead_zone)`, fra 0 e 1000.
    pub fn throttle_in(&self, pwm: i32) -> i32 {
        let c = &self.throttle;
        let (min, max) = (i64::from(c.min), i64::from(c.max));
        let r_in = constrain(i64::from(pwm), min, max);
        let trim_low = min + i64::from(c.dz);
        let throttle = if r_in > trim_low {
            f32::from(THROTTLE_HIGH_IN) * (r_in - trim_low) as f32 / (max - trim_low) as f32
        } else {
            0.0
        };
        i32::from(throttle as i16)
    }

    /// Gas a metà corsa: `get_control_mid`, tutto in interi.
    pub fn throttle_mid(&self) -> i32 {
        let c = &self.throttle;
        let (min, max) = (i64::from(c.min), i64::from(c.max));
        let r_in = (min + max) / 2;
        let trim_low = min + i64::from(c.dz);
        // Con il divisore nullo (RC3_MAX = RC3_MIN + RC3_DZ) il C è indefinito: qui 0.
        let mid = (i64::from(THROTTLE_HIGH_IN) * (r_in - trim_low))
            .checked_div(max - trim_low)
            .unwrap_or(0);
        // Il risultato è un int16_t.
        i32::from(mid as i16)
    }

    /// Verso della salita che lo z `z` chiede: −1 scende, 0 nella banda, +1 sale. È il segno
    /// di `get_pilot_desired_climb_rate_ms` finché `PILOT_SPD_UP` non vale 0 (con
    /// `PILOT_SPD_DN` a 0 la discesa usa la velocità di salita). Vale per z fra 0 e 1000, gli
    /// unici che `ManualControl` produce: la scheda scarta il pacchetto con z negativo.
    pub fn climb(&self, z: i16) -> i8 {
        let throttle = self.throttle_level(z);
        let dz = constrain(self.thr_dz, 0, THR_DZ_MAX);
        let mid = self.throttle_mid();
        if throttle < mid - dz {
            -1
        } else if throttle > mid + dz {
            1
        } else {
            0
        }
    }

    /// Prime unità vive, cercate una per una dal neutro verso il fondo corsa: `angle_in` nel
    /// verso del comando su rollio, beccheggio e imbardata, `climb` +1 o −1 sulla salita.
    /// Sulla salita dà anche i due estremi (`descent_end`, `climb_end`), cercati dai fondo
    /// corsa verso il neutro: gli ultimi z prima della discesa piena e della salita piena.
    pub fn first_live(&self) -> FirstLive {
        let neutral = ManualControl::NEUTRAL.z();
        FirstLive {
            roll: self.first_live_angle(Ch::Roll),
            pitch: self.first_live_angle(Ch::Pitch),
            yaw: self.first_live_angle(Ch::Yaw),
            climb_up: (neutral + 1..=UNITS)
                .find(|&z| self.climb(z) == 1)
                .unwrap_or(neutral),
            climb_down: (0..neutral)
                .rev()
                .find(|&z| self.climb(z) == -1)
                .unwrap_or(neutral),
            descent_end: (0..=neutral)
                .find(|&z| self.throttle_level(z) > 0)
                .unwrap_or(neutral),
            climb_end: (neutral..=UNITS)
                .rev()
                .find(|&z| self.throttle_level(z) < i32::from(THROTTLE_HIGH_IN))
                .unwrap_or(neutral),
        }
    }

    /// Gas che la scheda legge per lo z `z`, fra 0 e 1000, come in `climb`.
    fn throttle_level(&self, z: i16) -> i32 {
        constrain(
            self.throttle_in(self.radio_in(Ch::Throttle, z)),
            0,
            i32::from(THROTTLE_HIGH_IN),
        )
    }

    /// (pos, neg) di un canale d'angolo; 0 sul lato senza unità vive. Un'unità è viva se
    /// l'uscita ha il verso del comando: quello dell'unità su rollio e imbardata, l'opposto
    /// sul beccheggio, che `manual_override` inverte.
    fn first_live_angle(&self, ch: Ch) -> (i16, i16) {
        let verso = if ch == Ch::Pitch { -1 } else { 1 };
        let live = |v: i16| {
            self.angle_in(ch, self.radio_in(ch, v)).signum() == verso * i32::from(v.signum())
        };
        let pos = (1..=UNITS).find(|&u| live(u)).unwrap_or(0);
        let neg = (1..=UNITS).find(|&u| live(-u)).unwrap_or(0);
        (pos, neg)
    }
}

#[cfg(test)]
mod tests {
    use std::collections::HashMap;

    use super::*;

    /// Parametri della scheda (`params_2026-11-18.txt`): RC1-4 1100/1900/1500,
    /// DZ 20/20/30/20, THR_DZ 100.
    fn board_params() -> HashMap<String, f32> {
        let mut p = HashMap::new();
        for (n, dz) in [(1, 20.0), (2, 20.0), (3, 30.0), (4, 20.0)] {
            p.insert(format!("RC{n}_MIN"), 1100.0);
            p.insert(format!("RC{n}_MAX"), 1900.0);
            p.insert(format!("RC{n}_TRIM"), 1500.0);
            p.insert(format!("RC{n}_DZ"), dz);
        }
        p.insert("THR_DZ".into(), 100.0);
        p
    }

    fn model(p: &HashMap<String, f32>) -> BoardModel {
        BoardModel::from_params(p).expect("parametri completi")
    }

    fn board() -> BoardModel {
        model(&board_params())
    }

    #[test]
    fn pwm_follows_manual_override() {
        let b = board();
        assert_eq!(b.pwm(&ManualControl::NEUTRAL), [1500; 4]);
        assert_eq!(
            b.pwm(&ManualControl::new(1000, 1000, 1000, 1000)),
            [1900, 1100, 1900, 1900]
        );
        assert_eq!(
            b.pwm(&ManualControl::new(-1000, -1000, 0, -1000)),
            [1100, 1900, 1100, 1100]
        );
        // Ingressi tutti diversi: fissano quale asse va a quale canale e l'inversione del
        // beccheggio. y −1000 → 1100; −x −500 → 1300; z 750 → 1700; r 250 → 1600.
        assert_eq!(
            b.pwm(&ManualControl::new(500, -1000, 750, 250)),
            [1100, 1300, 1700, 1600]
        );
    }

    #[test]
    fn throttle_mid_is_480_with_rc3_dz_30() {
        let b = board();
        assert_eq!(b.throttle_mid(), 480);
        assert_eq!(b.throttle_in(1500), 480);
        assert_eq!(b.throttle_in(1130), 0);
    }

    #[test]
    fn first_live_on_the_board() {
        assert_eq!(
            board().first_live(),
            FirstLive {
                roll: (53, 51),
                pitch: (51, 53),
                yaw: (53, 51),
                climb_up: 598,
                climb_down: 403,
                descent_end: 39,
                climb_end: 999,
            }
        );
    }

    #[test]
    fn full_descent_and_full_climb_ends() {
        // RC3_DZ 30: throttle_in è 0 fino a PWM 1130, cioè fino a z 38 (1100 + 30,4 → 1130);
        // z 39 dà 1131 → 1. In cima throttle_in arriva a 1000 solo con z 1000 (1900).
        let b = board();
        assert_eq!(b.throttle_in(i32::from(b.pwm_channel(Ch::Throttle, 38))), 0);
        assert_eq!(b.throttle_in(i32::from(b.pwm_channel(Ch::Throttle, 39))), 1);
        assert_eq!(
            b.throttle_in(i32::from(b.pwm_channel(Ch::Throttle, 999))),
            998
        );
        let f = b.first_live();
        assert_eq!((f.descent_end, f.climb_end), (39, 999));

        // Senza zona morta su RC3: z 1 dà ancora 1100 (0), z 2 dà 1101 (1).
        let mut p = board_params();
        p.insert("RC3_DZ".into(), 0.0);
        let f = model(&p).first_live();
        assert_eq!((f.descent_end, f.climb_end), (2, 999));

        // RC3_DZ 100: throttle_in è 0 fino a PWM 1200, cioè fino a z 126 (1100 + 100,8 → 1200).
        let mut p = board_params();
        p.insert("RC3_DZ".into(), 100.0);
        let f = model(&p).first_live();
        assert_eq!((f.descent_end, f.climb_end), (127, 999));
    }

    #[test]
    fn climb_band() {
        let b = board();
        for (z, salita) in [(597, 0), (598, 1), (403, -1), (404, 0), (500, 0)] {
            assert_eq!(b.climb(z), salita, "z {z}");
        }
    }

    #[test]
    fn first_live_follows_the_parameters() {
        let mut p = board_params();
        p.insert("RC1_DZ".into(), 0.0);
        assert_eq!(model(&p).first_live().roll, (3, 1));

        let mut p = board_params();
        p.insert("THR_DZ".into(), 0.0);
        let f = model(&p).first_live();
        assert_eq!((f.climb_up, f.climb_down), (502, 499));
    }

    #[test]
    fn first_live_needs_the_commanded_sign() {
        // DZ −5: trim_high 1495 sotto trim_low 1505, e il neutro (1500) dà già un'uscita
        // positiva. Sul rollio le unità −1..=−10 (PWM 1496..1499) escono ancora positive:
        // la prima negativa vera è −11 (1100 + 395,6 → 1495, sotto trim_low).
        let mut p = board_params();
        p.insert("RC1_DZ".into(), -5.0);
        assert_eq!(model(&p).first_live().roll, (1, 11));

        // Beccheggio invertito: x positivo deve dare un'uscita negativa.
        let mut p = board_params();
        p.insert("RC2_DZ".into(), -5.0);
        assert_eq!(model(&p).first_live().pitch, (11, 1));
    }

    #[test]
    fn missing_parameter_is_reported() {
        let mut p = board_params();
        p.remove("RC3_DZ");
        assert_eq!(BoardModel::from_params(&p), Err(vec!["RC3_DZ".to_string()]));
    }

    #[test]
    fn parameter_that_is_not_int16_is_reported() {
        // Sulla scheda sono AP_Int16: un valore non intero o fuori dai 16 bit non viene
        // dalla scheda, e il modello non lo arrotonda di nascosto.
        let mut p = board_params();
        p.insert("RC1_MIN".into(), 1100.5);
        p.insert("RC4_MAX".into(), 40000.0);
        p.insert("THR_DZ".into(), f32::NAN);
        assert_eq!(
            BoardModel::from_params(&p),
            Err(vec!["RC1_MIN".into(), "RC4_MAX".into(), "THR_DZ".into()])
        );
    }

    #[test]
    fn angle_in_band_and_limits() {
        let b = board();
        // Banda 1480..=1520 (trim 1500 ± dz 20): fuori, 4500 · 1/380 troncato.
        assert_eq!(b.angle_in(Ch::Roll, 1520), 0);
        assert_eq!(b.angle_in(Ch::Roll, 1521), 11);
        assert_eq!(b.angle_in(Ch::Roll, 1480), 0);
        assert_eq!(b.angle_in(Ch::Roll, 1479), -11);
        // Il PWM si limita a min..max.
        assert_eq!(b.angle_in(Ch::Yaw, 2500), 4500);
        assert_eq!(b.angle_in(Ch::Pitch, 500), -4500);
        // Il gas è un intervallo, non un angolo: il suo ingresso è quello di throttle_in.
        assert_eq!(b.angle_in(Ch::Throttle, 1500), 480);
    }

    #[test]
    fn invalid_axis_is_no_override() {
        // INT16_MAX: override nullo, la scheda tiene il valore di prima.
        let b = board();
        for ch in [Ch::Roll, Ch::Pitch, Ch::Throttle, Ch::Yaw] {
            assert_eq!(b.pwm_channel(ch, i16::MAX), 0, "{ch:?}");
        }
    }

    #[test]
    fn thr_dz_is_limited_to_400() {
        // get_pilot_desired_climb_rate_ms limita THR_DZ a 0..=400.
        let salita = |thr_dz: f32| {
            let mut p = board_params();
            p.insert("THR_DZ".into(), thr_dz);
            let f = model(&p).first_live();
            (f.climb_up, f.climb_down)
        };
        assert_eq!(salita(450.0), salita(400.0));
        assert_ne!(salita(350.0), salita(400.0));
        assert_eq!(salita(-5.0), salita(0.0));
    }

    #[test]
    fn dead_side_is_neutral() {
        // Nessuna unità viva su un lato: il campo vale il neutro, cioè nessuna compensazione.
        let mut p = board_params();
        p.insert("RC1_DZ".into(), 400.0);
        assert_eq!(model(&p).first_live().roll, (0, 0));

        // RC3_DZ 300: metà 1000 · 100/500 = 200; con THR_DZ 300 la banda va da −100 a 500.
        let mut p = board_params();
        p.insert("RC3_DZ".into(), 300.0);
        p.insert("THR_DZ".into(), 300.0);
        // Sopra: 1000 · (1651 − 1400)/500 = 502 > 500, e z 689 dà 1100 + 551,2 → 1651.
        let f = model(&p).first_live();
        assert_eq!((f.climb_up, f.climb_down), (689, 500));
    }

    /// `RC_Channel::norm_input_dz` di Copter-4.7.3 con REVERSED = 0: l'ingresso che
    /// AltHold, Loiter e PosHold leggono per rollio, beccheggio e imbardata.
    fn norm_input_dz(c: &Channel, radio_in: i32) -> f32 {
        let dz_min = c.trim - c.dz;
        let dz_max = c.trim + c.dz;
        let ret = if radio_in < dz_min && dz_min > c.min {
            (radio_in - dz_min) as f32 / (dz_min - c.min) as f32
        } else if radio_in > dz_max && c.max > dz_max {
            (radio_in - dz_max) as f32 / (c.max - dz_max) as f32
        } else {
            0.0
        };
        ret.clamp(-1.0, 1.0)
    }

    #[test]
    fn angle_in_is_live_where_the_flight_modes_are() {
        // I modi di volo leggono norm_input_dz, il controllo dell'armamento angle_in
        // (control_in): sulle unità di MANUAL_CONTROL sono nulli insieme.
        let mut varianti = vec![board_params()];
        for (nome, valore) in [("RC1_DZ", 0.0), ("RC2_DZ", 5.0), ("RC4_TRIM", 1490.0)] {
            let mut p = board_params();
            p.insert(nome.into(), valore);
            varianti.push(p);
        }
        for p in &varianti {
            let b = model(p);
            for (ch, c) in [(Ch::Roll, b.roll), (Ch::Pitch, b.pitch), (Ch::Yaw, b.yaw)] {
                for v in -1000..=1000 {
                    let pwm = i32::from(b.pwm_channel(ch, v));
                    assert_eq!(
                        b.angle_in(ch, pwm) != 0,
                        norm_input_dz(&c, pwm) != 0.0,
                        "{ch:?} v {v} pwm {pwm}"
                    );
                }
            }
        }
    }

    #[test]
    fn odd_parameters_never_panic() {
        // Il thread del pilota usa il modello a ogni giro: nessun valore lo fa cadere.
        // (min, max, trim, dz): minimo sopra il massimo, corsa nulla, divisore di
        // get_control_mid nullo, zona morta negativa, estremi di i32.
        let strani = [
            (1900, 1100, 1500, 20),
            (1500, 1500, 1500, 0),
            (1100, 1900, 1500, 800),
            (1100, 1900, 1500, -900),
            (i32::MIN, i32::MAX, 0, i32::MAX),
            (i32::MAX, i32::MIN, i32::MIN, i32::MIN),
        ];
        for (min, max, trim, dz) in strani {
            let c = Channel { min, max, trim, dz };
            let b = BoardModel {
                roll: c,
                pitch: c,
                throttle: c,
                yaw: c,
                thr_dz: c.dz,
            };
            b.first_live();
            b.throttle_mid();
            for v in [i16::MIN, -1000, -1, 0, 1, 500, 1000, i16::MAX] {
                b.climb(v);
                for ch in [Ch::Roll, Ch::Pitch, Ch::Throttle, Ch::Yaw] {
                    b.angle_in(ch, i32::from(b.pwm_channel(ch, v)));
                }
            }
            for pwm in [i32::MIN, -1, 0, 1500, i32::MAX] {
                b.throttle_in(pwm);
                b.angle_in(Ch::Roll, pwm);
            }
        }
    }
}
