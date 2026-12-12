//! La batteria «vera» del banco, letta come la legge il firmware.
//!
//! Di fabbrica il finto dà la batteria del suo modello di volo (tensione a
//! riposo, scarica in volo): nessuna prova che non la chiede cambia. Con
//! `FakeVehicle::set_true_battery` la batteria è fissa e vera (tensione ai
//! morsetti e corrente nel ramo che il sensore vede), e BATTERY_STATUS e
//! SYS_STATUS dicono quello che leggerebbe la scheda dai suoi due pin con i
//! suoi parametri, come `AP_BattMonitor_Analog::read` di master
//! (`libraries/AP_BattMonitor/AP_BattMonitor_Analog.cpp`, verificato il
//! 03/12): `V = (Vpin − BATT_VLT_OFFSET) × BATT_VOLT_MULT` e
//! `I = (Vpin − BATT_AMP_OFFSET) × BATT_AMP_PERVLT`, senza limite sulla
//! corrente negativa. La scheda ha un partitore e un sensore veri con un
//! moltiplicatore loro (`TRUE_VOLT_MULT` e `TRUE_AMP_PERVLT`, offset 0): con
//! i valori della scheda le letture sbagliano dell'1-3 %, e la taratura ha
//! qualcosa da correggere.
//!
//! Le letture dai pin di BATTERY_STATUS hanno un rumore piccolo e
//! deterministico (`PIN_NOISE_MV`, `PIN_NOISE_CA`, seme fisso): senza, la
//! media di 5 s della pagina non si proverebbe su dati non costanti. Il rumore
//! c'è solo dove la lettura viene dai pin (batteria vera con monitor 3 o 4).
//!
//! La corrente è quella del sensore, che non vede il ramo degli ESC (fatto
//! della scheda): di fabbrica `TRUE_AMPS`, la sola elettronica, non il
//! consumo dei motori. Il consumo (mAh) e la carica restano quelli del
//! modello (non si integra la corrente vera): con la batteria «vera» consumo,
//! carica e failsafe di bassa tensione restano quelli del modello di volo, non
//! seguono la tensione vera. Una prova di consumo, carica o failsafe (la 9.5)
//! non va scritta contro questo modo.
//!
//! `BATT_MONITOR` vale all'avvio: il driver lo sceglie `AP_BattMonitor::init`
//! e una scrittura cambia effetto dopo il riavvio. Con 4 (tensione e
//! corrente) c'è tutto; con 3 (solo la tensione) il firmware manda −1 per la
//! corrente, per il consumo e per la carica (`send_battery_status` di
//! `GCS_Common.cpp`: −1 se non noti). Gli altri tipi di monitor il finto non
//! li modella: lì resta la batteria del modello.

use super::flight::Energy;
use super::SimState;

/// La tensione vera ai morsetti con cui parte la batteria del banco, V.
pub const TRUE_VOLT: f32 = 12.0;
/// La corrente vera con cui parte, A: la sola elettronica, il sensore non
/// vede gli ESC.
pub const TRUE_AMPS: f32 = 0.5;
/// Il moltiplicatore vero del partitore del banco: quello che `BATT_VOLT_MULT`
/// dovrebbe valere. La scheda ha 15,7 (valore del banco, non verificato).
pub const TRUE_VOLT_MULT: f32 = 15.9;
/// Il moltiplicatore vero del sensore di corrente del banco, A/V: quello che
/// `BATT_AMP_PERVLT` dovrebbe valere. La scheda ha 27,32.
pub const TRUE_AMP_PERVLT: f32 = 28.0;

/// Il rumore dell'ADC sulla tensione letta dai pin in BATTERY_STATUS, mV
/// (ampiezza di un rumore uniforme: il banco, non un fatto del firmware).
pub const PIN_NOISE_MV: f32 = 3.0;
/// Il rumore sulla corrente letta dai pin, cA. Sotto mezzo cA, così una lettura
/// resta a meno di 1 cA (0,01 A) dal valore esatto.
pub const PIN_NOISE_CA: f32 = 0.45;

/// `BATT_MONITOR` 3: tensione analogica, senza corrente.
const MONITOR_VOLTAGE_ONLY: f32 = 3.0;
/// `BATT_MONITOR` 4: tensione e corrente analogiche.
const MONITOR_VOLTAGE_AND_CURRENT: f32 = 4.0;

/// La batteria vera: tensione ai morsetti (V) e corrente nel ramo del sensore (A).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct TrueBattery {
    pub(super) volt: f32,
    pub(super) amps: f32,
}

/// Quello che BATTERY_STATUS e SYS_STATUS dicono della batteria.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Readout {
    /// mV.
    pub(super) mv: u16,
    /// cA, −1 se non nota.
    pub(super) ca: i16,
    /// mAh, −1 se non noti.
    pub(super) mah: i32,
    /// %, −1 se non nota.
    pub(super) pct: i8,
    /// Letta dai pin (batteria vera): il rumore dell'ADC vale solo qui.
    pub(super) pins: bool,
}

impl Readout {
    /// La lettura della scheda `s`, con il modello di volo `energy` dove la
    /// batteria vera non c'è o il monitor non è modellato.
    pub(super) fn of(s: &SimState, energy: &Energy) -> Readout {
        s.true_battery
            .and_then(|t| from_pins(s, t, energy))
            .unwrap_or_else(|| Readout {
                mv: energy.mv(),
                ca: energy.ca(),
                mah: energy.mah(),
                pct: energy.remaining_pct(),
                pins: false,
            })
    }
}

/// Il valore di un parametro della scheda.
fn value(s: &SimState, name: &str) -> Option<f32> {
    s.params.iter().find_map(|(n, v)| (n == name).then_some(*v))
}

/// La lettura dai due pin con i parametri di adesso; `None` se un parametro
/// manca o il monitor in uso non è modellato (resta il modello).
fn from_pins(s: &SimState, truth: TrueBattery, energy: &Energy) -> Option<Readout> {
    let monitor = s.battery_monitor?;
    let has_current = if monitor == MONITOR_VOLTAGE_AND_CURRENT {
        true
    } else if monitor == MONITOR_VOLTAGE_ONLY {
        false
    } else {
        return None;
    };
    let volt =
        (truth.volt / TRUE_VOLT_MULT - value(s, "BATT_VLT_OFFSET")?) * value(s, "BATT_VOLT_MULT")?;
    let mv = (volt * 1000.0).round().clamp(0.0, f32::from(u16::MAX - 1)) as u16;
    if !has_current {
        return Some(Readout {
            mv,
            ca: -1,
            mah: -1,
            pct: -1,
            pins: true,
        });
    }
    let amps = (truth.amps / TRUE_AMP_PERVLT - value(s, "BATT_AMP_OFFSET")?)
        * value(s, "BATT_AMP_PERVLT")?;
    // `send_battery_status`: cA limitati a ±INT16_MAX.
    let ca = (amps * 100.0)
        .round()
        .clamp(-f32::from(i16::MAX), f32::from(i16::MAX)) as i16;
    Some(Readout {
        mv,
        ca,
        mah: energy.mah(),
        pct: energy.remaining_pct(),
        pins: true,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim::bench_params;

    fn board(truth: Option<TrueBattery>) -> SimState {
        let mut s = SimState::new(bench_params());
        s.true_battery = truth;
        s
    }

    fn rest() -> Energy {
        super::super::flight::energy(0.0, false, 3300.0)
    }

    fn truth(volt: f32, amps: f32) -> Option<TrueBattery> {
        Some(TrueBattery { volt, amps })
    }

    #[test]
    fn without_a_true_battery_the_model_reads() {
        let r = Readout::of(&board(None), &rest());
        assert_eq!((r.mv, r.ca), (11_820, 31));
        assert!(!r.pins);
    }

    #[test]
    fn the_pins_are_read_with_the_board_parameters() {
        // 15,7 contro 15,9: 12,0 V sono letti 11,849 V; 2,5 A con 27,32
        // contro 28,0 sono letti 2,439 A.
        let r = Readout::of(&board(truth(12.0, 2.5)), &rest());
        assert_eq!(r.mv, 11_849);
        assert_eq!(r.ca, 244);
    }

    #[test]
    fn the_offsets_come_off_the_pin_before_the_multiplier() {
        let mut s = board(truth(12.0, 2.8));
        set(&mut s, "BATT_VLT_OFFSET", 0.05);
        set(&mut s, "BATT_AMP_OFFSET", 0.04);
        // (12 / 15,9 − 0,05) × 15,7 = 11,0642; (2,8 / 28 − 0,04) × 27,32 = 1,6392.
        let r = Readout::of(&s, &rest());
        assert_eq!((r.mv, r.ca), (11_064, 164));
    }

    #[test]
    fn a_negative_current_is_not_clamped_but_limited_to_the_message() {
        let mut s = board(truth(12.0, 0.0));
        set(&mut s, "BATT_AMP_OFFSET", 0.1);
        assert_eq!(Readout::of(&s, &rest()).ca, -273);
        set(&mut s, "BATT_AMP_PERVLT", 1.0e9);
        assert_eq!(Readout::of(&s, &rest()).ca, i16::MIN + 1);
    }

    #[test]
    fn voltage_only_monitor_does_not_know_the_current() {
        let mut s = board(truth(12.0, 2.5));
        set(&mut s, "BATT_MONITOR", 3.0);
        // Il driver in uso è quello dell'avvio: la scrittura non basta.
        assert_eq!(Readout::of(&s, &rest()).ca, 244);
        s.boot_config();
        let r = Readout::of(&s, &rest());
        assert_eq!((r.mv, r.ca, r.mah, r.pct), (11_849, -1, -1, -1));
        assert!(r.pins);
    }

    #[test]
    fn an_unmodelled_monitor_or_a_missing_parameter_keeps_the_model() {
        let mut s = board(truth(12.0, 2.5));
        set(&mut s, "BATT_MONITOR", 7.0);
        s.boot_config();
        assert_eq!(Readout::of(&s, &rest()).mv, 11_820);
        let mut s = board(truth(12.0, 2.5));
        s.params.retain(|(n, _)| n != "BATT_VOLT_MULT");
        assert_eq!(Readout::of(&s, &rest()).mv, 11_820);
    }

    fn set(s: &mut SimState, name: &str, v: f32) {
        crate::sim::set_param(&mut s.params, name, v);
    }
}
