/// Nome del modo di volo ArduCopter dato il valore `custom_mode` dell'heartbeat,
/// come nei metadati ufficiali (i valori di FLTMODE1). Restituisce `None` per i
/// valori non usati da ArduCopter.
pub fn copter_mode_name(custom_mode: u32) -> Option<&'static str> {
    match custom_mode {
        0 => Some("Stabilize"),
        1 => Some("Acro"),
        2 => Some("AltHold"),
        3 => Some("Auto"),
        4 => Some("Guided"),
        5 => Some("Loiter"),
        6 => Some("RTL"),
        7 => Some("Circle"),
        9 => Some("Land"),
        11 => Some("Drift"),
        13 => Some("Sport"),
        14 => Some("Flip"),
        15 => Some("AutoTune"),
        16 => Some("PosHold"),
        17 => Some("Brake"),
        18 => Some("Throw"),
        19 => Some("Avoid_ADSB"),
        20 => Some("Guided_NoGPS"),
        21 => Some("Smart_RTL"),
        22 => Some("FlowHold"),
        23 => Some("Follow"),
        24 => Some("ZigZag"),
        25 => Some("SystemID"),
        26 => Some("Heli_Autorotate"),
        27 => Some("Auto RTL"),
        28 => Some("Turtle"),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::params::meta::MetaDb;

    #[test]
    fn copter_modes_have_ardupilot_names() {
        // La tabella intera, contro i nomi dei metadati ufficiali di ArduPilot
        // (i valori di FLTMODE1).
        let fltmode = MetaDb::embedded().get("FLTMODE1").expect("FLTMODE1");
        assert_eq!(fltmode.values.len(), 26);
        for (value, name) in &fltmode.values {
            let mode = *value as u32;
            assert_eq!(copter_mode_name(mode), Some(name.as_str()), "modo {mode}");
        }
        // Gli altri valori non sono modi di ArduCopter.
        for mode in (0..=40).chain([u32::MAX]) {
            if !fltmode.values.iter().any(|(v, _)| *v as u32 == mode) {
                assert_eq!(copter_mode_name(mode), None, "modo {mode}");
            }
        }
    }
}
