use gc_core::params::meta::MetaDb;

const SAMPLE: &str = include_str!("data/pdef_sample.json");

#[test]
fn reads_range_units_values() {
    let db = MetaDb::from_pdef_json(SAMPLE).unwrap();
    let act = db.get("BATT_FS_LOW_ACT").unwrap();
    assert!(act.values.contains(&(2.0, "RTL".to_string())));
    assert_eq!(act.values.len(), 4);
    let volt = db.get("BATT_LOW_VOLT").unwrap();
    assert_eq!(volt.units.as_deref(), Some("V"));
    assert_eq!(volt.range, Some((0.0, 100.0)));
    assert_eq!(volt.increment, Some(0.1));
    assert!(!volt.reboot_required);
    assert_eq!(volt.display_name, "Low battery voltage");
    assert!(db.get("NOPE").is_none());
}

#[test]
fn reads_bitmask_and_reboot_flag() {
    let db = MetaDb::from_pdef_json(SAMPLE).unwrap();
    let log = db.get("LOG_BITMASK").unwrap();
    assert_eq!(
        log.bitmask,
        vec![(0, "ATTITUDE_FAST".to_string()), (2, "IMU".to_string())]
    );
    assert!(db.get("FRAME_CLASS").unwrap().reboot_required);
}

#[test]
fn accepts_numbers_and_bool() {
    let db = MetaDb::from_pdef_json(SAMPLE).unwrap();
    let n = db.get("NUMERIC_ONE").unwrap();
    assert_eq!(n.range, Some((1.0, 2.0)));
    assert_eq!(n.increment, Some(0.5));
    assert!(n.reboot_required);
}

#[test]
fn embedded_has_copter_params() {
    let db = MetaDb::embedded();
    assert!(db.get("FRAME_CLASS").is_some());
    assert_eq!(
        db.get("BATT_CAPACITY").unwrap().units.as_deref(),
        Some("mAh")
    );
}

fn one_param(body: &str) -> gc_core::params::meta::ParamMeta {
    let json = format!(r#"{{"P": {{"Description": "d", {body}}}}}"#);
    let db = MetaDb::from_pdef_json(&json).unwrap();
    db.get("P").unwrap().clone()
}

#[test]
fn values_and_bitmask_are_sorted_by_number() {
    // Come testo "10" viene prima di "2": l'ordine è quello dei numeri.
    let p = one_param(
        r#""Values": {"10": "Dieci", "2": "Due", "-1": "Meno uno"},
           "Bitmask": {"10": "B10", "2": "B2"}"#,
    );
    assert_eq!(
        p.values,
        vec![
            (-1.0, "Meno uno".to_string()),
            (2.0, "Due".to_string()),
            (10.0, "Dieci".to_string())
        ]
    );
    assert_eq!(
        p.bitmask,
        vec![(2, "B2".to_string()), (10, "B10".to_string())]
    );
}

#[test]
fn malformed_entries_are_dropped() {
    let p = one_param(
        r#""Range": {"low": "abc", "high": "10"},
           "Values": {"x": "Ics", "1": "Uno", "5": 5},
           "Bitmask": {"256": "Troppo", "-1": "Negativo", "b": "Bi", "3": "Tre"},
           "Increment": "passo""#,
    );
    assert_eq!(p.range, None);
    assert_eq!(p.values, vec![(1.0, "Uno".to_string())]);
    assert_eq!(p.bitmask, vec![(3, "Tre".to_string())]);
    assert_eq!(p.increment, None);
}

#[test]
fn read_only_and_volatile_come_from_the_embedded_file() {
    // Nel file di ArduPilot i due segni sono scritti `"ReadOnly": "True"` e
    // `"Volatile": "True"`.
    let db = MetaDb::embedded();
    let flags = |name: &str| {
        let m = db.get(name).unwrap_or_else(|| panic!("{name} non c'è"));
        (m.read_only, m.volatile)
    };
    assert_eq!(flags("STAT_BOOTCNT"), (true, false));
    assert_eq!(flags("STAT_RUNTIME"), (true, false));
    assert_eq!(flags("BARO1_DEVID"), (true, false));
    assert_eq!(flags("INS_ACC_ID"), (true, false));
    assert_eq!(flags("BARO1_GND_PRESS"), (true, true));
    assert_eq!(flags("BATT_CAPACITY"), (false, false));
    assert_eq!(flags("FRAME_CLASS"), (false, false));
}

#[test]
fn read_only_and_volatile_accept_text_or_bool_and_default_to_false() {
    let p = one_param(r#""ReadOnly": "True", "Volatile": true"#);
    assert!(p.read_only);
    assert!(p.volatile);
    let p = one_param(r#""ReadOnly": "true", "Volatile": "TRUE""#);
    assert!(p.read_only);
    assert!(p.volatile);
    let p = one_param(r#""ReadOnly": "False", "Volatile": false"#);
    assert!(!p.read_only);
    assert!(!p.volatile);
    let p = one_param(r#""Units": "s""#);
    assert!(!p.read_only);
    assert!(!p.volatile);
}

#[test]
fn a_bitmask_value_is_decoded_bit_by_bit() {
    let log = MetaDb::embedded().get("LOG_BITMASK").unwrap();
    // Il bit 14 non ha un nome nei metadati, ma è acceso: si dice.
    let value = (1u32 | 1 << 2 | 1 << 14 | 1 << 21) as f32;
    let bits: Vec<(u8, Option<&str>)> = log
        .set_bits(value)
        .unwrap()
        .into_iter()
        .map(|b| (b.bit, b.name))
        .collect();
    assert_eq!(
        bits,
        [
            (0, Some("Fast Attitude")),
            (2, Some("GPS")),
            (14, None),
            (21, Some("Fast harmonic notch logging")),
        ]
    );
    // Nessun bit acceso è una risposta vera: la lista è vuota.
    assert_eq!(log.set_bits(0.0), Some(Vec::new()));
    assert_eq!(log.set_bits(-0.0), Some(Vec::new()));
    // Anche un bit alto senza nome, fino al 63.
    for bit in [40, 63] {
        let only: Vec<(u8, Option<&str>)> = log
            .set_bits(2f32.powi(bit))
            .unwrap()
            .into_iter()
            .map(|b| (b.bit, b.name))
            .collect();
        assert_eq!(only, [(bit as u8, None)]);
    }
}

#[test]
fn a_value_that_is_not_a_mask_is_not_decoded() {
    let log = MetaDb::embedded().get("LOG_BITMASK").unwrap();
    for v in [1.5, -1.0, f32::NAN, f32::INFINITY, 2f32.powi(64), f32::MAX] {
        assert_eq!(log.set_bits(v), None, "{v}");
    }
    // Un parametro senza maschera nei metadati non si scompone.
    let capacity = MetaDb::embedded().get("BATT_CAPACITY").unwrap();
    assert_eq!(capacity.set_bits(5.0), None);
}

#[test]
fn a_mask_value_is_exact_only_below_two_to_the_24() {
    use gc_core::params::meta::ParamMeta;
    // Sotto 2²⁴ ogni intero sta esatto in un f32: i bit sono quelli della scheda.
    assert!(ParamMeta::bitmask_exact(0.0));
    assert!(ParamMeta::bitmask_exact(16_777_215.0));
    // Da 2²⁴ in su il f32 ha perso i bit bassi: 2²⁴ + 1 arriva come 2²⁴, e il
    // bit 0 acceso sulla scheda si leggerebbe spento.
    assert_eq!(16_777_217_u32 as f32, 16_777_216.0);
    assert!(!ParamMeta::bitmask_exact(16_777_216.0));
    assert!(!ParamMeta::bitmask_exact(2f32.powi(40)));
    // Un valore che non si scompone non è esatto.
    for v in [1.5, -1.0, f32::NAN, f32::INFINITY] {
        assert!(!ParamMeta::bitmask_exact(v), "{v}");
    }
}
