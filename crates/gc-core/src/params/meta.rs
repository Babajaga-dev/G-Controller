//! Metadati dei parametri di ArduCopter (descrizioni, unità, intervalli, valori,
//! maschere di bit, sola lettura e volatili) letti dal file ufficiale
//! `apm.pdef.json`. La lettura è
//! tollerante: si visita il JSON in modo generico e ogni oggetto con la chiave
//! `"Description"` è un parametro, il cui nome è la chiave. Le chiavi di primo
//! livello del file sono i gruppi dei parametri: un prefisso come `"BATT_"`, il
//! gruppo del veicolo (`"Copter"`) e `""` per i parametri senza prefisso, in buona
//! parte quelli degli script.

use std::collections::{BTreeSet, HashMap};
use std::sync::OnceLock;

use serde_json::Value;

#[derive(Debug, Clone, Default, PartialEq)]
pub struct ParamMeta {
    pub display_name: String,
    pub description: String,
    pub units: Option<String>,
    pub range: Option<(f64, f64)>,
    pub values: Vec<(f64, String)>,
    pub bitmask: Vec<(u8, String)>,
    pub increment: Option<f64>,
    pub reboot_required: bool,
    /// `"ReadOnly": "True"`: la scheda lo scrive da sé (contatori come
    /// `STAT_BOOTCNT`, identificativi dei sensori `*_DEVID`); non si scrive.
    pub read_only: bool,
    /// `"Volatile": "True"`: la scheda lo cambia da sé mentre funziona (per
    /// esempio `BARO1_GND_PRESS`); il valore di un file salvato è già vecchio.
    pub volatile: bool,
}

/// Un bit acceso nel valore di un parametro a maschera: il numero del bit e il
/// suo nome nei metadati, `None` se i metadati non lo nominano.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SetBit<'a> {
    pub bit: u8,
    pub name: Option<&'a str>,
}

impl ParamMeta {
    /// I bit accesi in `value`, in ordine di numero, con il nome dei metadati;
    /// anche quelli che i metadati non nominano. Una lista vuota vuol dire
    /// nessun bit acceso. `None` quando il valore non si scompone: i metadati non
    /// hanno una maschera, oppure il valore non è un intero tra 0 e 2⁶⁴ − 1
    /// (decimale, negativo, NaN, infinito). Un valore negativo non si scompone
    /// perché senza il tipo del parametro non si sa su quanti bit è scritto.
    ///
    /// Il valore arriva dalla scheda in un f32: da 2²⁴ in su i bit bassi sono
    /// persi (2²⁴ + 1 arriva come 2²⁴), e un bit acceso sulla scheda può
    /// risultare spento qui. `bitmask_exact` dice se la scomposizione è quella
    /// della scheda.
    pub fn set_bits(&self, value: f32) -> Option<Vec<SetBit<'_>>> {
        // 2⁶⁴, esatto in f32: il primo valore che non sta in un u64.
        const LIMIT: f32 = 18_446_744_073_709_551_616.0;
        if self.bitmask.is_empty() || !(0.0..LIMIT).contains(&value) || value.fract() != 0.0 {
            return None;
        }
        // Intero tra 0 e 2⁶⁴ − 1: la conversione è esatta.
        let mask = value as u64;
        let bits = (0..64u8)
            .filter(|&bit| mask & (1u64 << bit) != 0)
            .map(|bit| SetBit {
                bit,
                name: self
                    .bitmask
                    .iter()
                    .find(|(b, _)| *b == bit)
                    .map(|(_, name)| name.as_str()),
            })
            .collect();
        Some(bits)
    }

    /// La scomposizione di `value` con `set_bits` è quella della scheda: il
    /// valore è un intero da 0 a 2²⁴ − 1, che un f32 porta senza perdere bit.
    /// Da 2²⁴ in su (o per un valore che non si scompone) `false`: i bit bassi
    /// mostrati possono essere sbagliati.
    pub fn bitmask_exact(value: f32) -> bool {
        // 2²⁴: il primo intero oltre il quale un f32 non tiene più ogni intero.
        const EXACT_LIMIT: f32 = 16_777_216.0;
        (0.0..EXACT_LIMIT).contains(&value) && value.fract() == 0.0
    }
}

#[derive(Debug, Default)]
pub struct MetaDb {
    map: HashMap<String, ParamMeta>,
    /// Il gruppo di ogni parametro: la chiave di primo livello sotto cui sta.
    groups: HashMap<String, String>,
    /// I nomi dei parametri in ordine alfabetico, ordinati una volta sola.
    names: Vec<String>,
    /// I nomi per esteso non vuoti, senza doppioni e in ordine alfabetico.
    display_names: Vec<String>,
}

/// Numero scritto come stringa o come numero JSON.
fn num(v: &Value) -> Option<f64> {
    match v {
        Value::Number(n) => n.as_f64(),
        Value::String(s) => s.trim().parse().ok(),
        _ => None,
    }
}

fn text(v: Option<&Value>) -> String {
    v.and_then(Value::as_str).unwrap_or_default().to_string()
}

/// Le voci malformate si scartano in silenzio, ognuna da sola: un `Range` con un
/// estremo che non è un numero, una chiave di `Values` non numerica, un bit di
/// `Bitmask` che non sta in 0..=255, una descrizione che non è testo, un
/// `Increment` che non è un numero. Il resto del parametro resta. `Values` e
/// `Bitmask` sono in ordine di numero, non di testo ("2" prima di "10").
fn parse_param(obj: &serde_json::Map<String, Value>) -> ParamMeta {
    let range = obj.get("Range").and_then(|r| {
        let low = num(r.get("low")?)?;
        let high = num(r.get("high")?)?;
        Some((low, high))
    });
    let mut values: Vec<(f64, String)> = obj
        .get("Values")
        .and_then(Value::as_object)
        .map(|m| {
            m.iter()
                .filter_map(|(k, v)| Some((k.trim().parse().ok()?, v.as_str()?.to_string())))
                .collect()
        })
        .unwrap_or_default();
    values.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut bitmask: Vec<(u8, String)> = obj
        .get("Bitmask")
        .and_then(Value::as_object)
        .map(|m| {
            m.iter()
                .filter_map(|(k, v)| Some((k.trim().parse().ok()?, v.as_str()?.to_string())))
                .collect()
        })
        .unwrap_or_default();
    bitmask.sort_by_key(|b| b.0);
    ParamMeta {
        display_name: text(obj.get("DisplayName")),
        description: text(obj.get("Description")),
        units: obj
            .get("Units")
            .and_then(Value::as_str)
            .filter(|s| !s.is_empty())
            .map(str::to_string),
        range,
        values,
        bitmask,
        increment: obj.get("Increment").and_then(num),
        reboot_required: flag(obj.get("RebootRequired")),
        read_only: flag(obj.get("ReadOnly")),
        volatile: flag(obj.get("Volatile")),
    }
}

/// Un segno sì/no: il file di ArduPilot scrive `"True"`; si accetta anche il
/// booleano JSON e il testo in qualunque maiuscolo. Assente o altro: no.
fn flag(v: Option<&Value>) -> bool {
    match v {
        Some(Value::Bool(b)) => *b,
        Some(Value::String(s)) => s.eq_ignore_ascii_case("true"),
        _ => false,
    }
}

/// Visita `v` una volta sola: ogni oggetto con `"Description"` va in `map` e, se
/// sta sotto una chiave di primo livello, quella chiave va in `groups` come suo
/// gruppo. `group` è `None` al primo livello, poi la chiave da cui si è scesi.
fn visit(
    v: &Value,
    group: Option<&str>,
    map: &mut HashMap<String, ParamMeta>,
    groups: &mut HashMap<String, String>,
) {
    let Some(obj) = v.as_object() else { return };
    for (key, child) in obj {
        match child.as_object() {
            Some(o) if o.contains_key("Description") => {
                map.insert(key.clone(), parse_param(o));
                if let Some(group) = group {
                    groups.insert(key.clone(), group.to_string());
                }
            }
            Some(_) => visit(child, Some(group.unwrap_or(key)), map, groups),
            None => {}
        }
    }
}

/// Parametri che chiedono il riavvio ma nei metadati non hanno `RebootRequired`.
/// Ogni voce ha nella descrizione dei metadati «takes affect on next boot» e
/// serve a una pagina di configurazione (`AHRS_ORIENTATION`: pagina Telaio).
/// Il JSON generato non si tocca: l'elenco va riesaminato a ogni
/// aggiornamento dei metadati (la prova in questo file fallisce se una voce
/// riceve il flag).
const REBOOT_WITHOUT_FLAG: [&str; 1] = ["AHRS_ORIENTATION"];

impl MetaDb {
    pub fn from_pdef_json(text: &str) -> Result<MetaDb, serde_json::Error> {
        let root: Value = serde_json::from_str(text)?;
        let mut map = HashMap::new();
        let mut groups = HashMap::new();
        visit(&root, None, &mut map, &mut groups);
        let mut names: Vec<String> = map.keys().cloned().collect();
        names.sort_unstable();
        let display: BTreeSet<&str> = map
            .values()
            .map(|m| m.display_name.as_str())
            .filter(|d| !d.is_empty())
            .collect();
        let display_names = display.into_iter().map(str::to_string).collect();
        Ok(MetaDb {
            map,
            groups,
            names,
            display_names,
        })
    }

    pub fn get(&self, name: &str) -> Option<&ParamMeta> {
        self.map.get(name)
    }

    /// Il parametro vale dopo il riavvio della scheda: il flag dei metadati o
    /// un nome di `REBOOT_WITHOUT_FLAG`. Un nome che i metadati non conoscono e
    /// che non è nell'elenco: `false` (non si sa se chiede il riavvio).
    pub fn needs_reboot(&self, name: &str) -> bool {
        self.get(name).is_some_and(|m| m.reboot_required) || REBOOT_WITHOUT_FLAG.contains(&name)
    }

    /// I nomi di tutti i parametri del file dei metadati, in ordine alfabetico.
    pub fn names(&self) -> impl Iterator<Item = &str> {
        self.names.iter().map(String::as_str)
    }

    /// I nomi per esteso di tutti i parametri, non vuoti, senza doppioni, in ordine
    /// alfabetico.
    pub fn display_names(&self) -> &[String] {
        &self.display_names
    }

    /// Il gruppo del parametro nel file dei metadati: un prefisso (`"BATT_"`), il
    /// gruppo del veicolo (`"Copter"`) o `""` per i parametri senza prefisso; `None`
    /// per un parametro che il file non conosce o che sta al primo livello, fuori da
    /// ogni gruppo.
    pub fn group(&self, name: &str) -> Option<&str> {
        self.groups.get(name).map(String::as_str)
    }

    /// Metadati incorporati nel programma (nessun accesso alla rete).
    pub fn embedded() -> &'static MetaDb {
        static DB: OnceLock<MetaDb> = OnceLock::new();
        DB.get_or_init(|| {
            MetaDb::from_pdef_json(include_str!("../../data/apm.pdef.json"))
                .expect("apm.pdef.json incorporato non valido")
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn needs_reboot_is_the_flag_or_the_listed_names() {
        let db = MetaDb::embedded();
        // Con il flag dei metadati.
        assert!(db.needs_reboot("FRAME_CLASS"));
        assert!(db.needs_reboot("FRAME_TYPE"));
        // Senza flag ma con la descrizione «on next boot»: nell'elenco.
        assert!(!db
            .get("AHRS_ORIENTATION")
            .is_some_and(|m| m.reboot_required));
        assert!(db.needs_reboot("AHRS_ORIENTATION"));
        // Senza né l'uno né l'altro, o sconosciuto.
        assert!(!db.needs_reboot("BATT_LOW_VOLT"));
        assert!(!db.needs_reboot("NON_ESISTE"));
        // Ogni voce dell'elenco esiste nei metadati e ne è priva (altrimenti
        // l'elenco è superato) e la sua descrizione dice del prossimo avvio.
        for name in REBOOT_WITHOUT_FLAG {
            let m = db
                .get(name)
                .unwrap_or_else(|| panic!("{name} nei metadati"));
            assert!(!m.reboot_required, "{name}: ora ha il flag, togli la voce");
            assert!(m.description.contains("next boot"), "{name}");
        }
    }

    #[test]
    fn every_parameter_knows_its_top_level_group() {
        let db = MetaDb::from_pdef_json(
            r#"{
                "": {"FORMAT_VERSION": {"Description": "Versione"}},
                "BATT_": {
                    "BATT_CAPACITY": {"Description": "Capacità"},
                    "nested": {"BATT_DEEP": {"Description": "Più giù"}}
                },
                "LONE": {"Description": "Fuori da ogni gruppo"}
            }"#,
        )
        .unwrap();
        assert_eq!(db.group("FORMAT_VERSION"), Some(""));
        assert_eq!(db.group("BATT_CAPACITY"), Some("BATT_"));
        assert_eq!(db.group("BATT_DEEP"), Some("BATT_"));
        assert_eq!(db.group("LONE"), None);
        assert!(db.get("LONE").is_some());
        assert_eq!(db.group("NOPE"), None);
        // Tutti i nomi, anche quello fuori da ogni gruppo, in ordine alfabetico.
        let names: Vec<&str> = db.names().collect();
        assert_eq!(
            names,
            ["BATT_CAPACITY", "BATT_DEEP", "FORMAT_VERSION", "LONE"]
        );
        // Nessun nome per esteso in questo file.
        assert!(db.display_names().is_empty());
    }

    #[test]
    fn names_and_display_names_are_sorted_once_without_duplicates() {
        let db = MetaDb::embedded();
        let names: Vec<&str> = db.names().collect();
        assert!(names.windows(2).all(|w| w[0] < w[1]));
        assert_eq!(names.len(), db.map.len());
        let display = db.display_names();
        assert!(!display.is_empty());
        assert!(display.windows(2).all(|w| w[0] < w[1]));
        assert!(display.iter().all(|d| !d.is_empty()));
        assert!(display.iter().any(|d| d == "Battery capacity"));
    }

    #[test]
    fn the_embedded_file_groups_the_board_parameters() {
        let db = MetaDb::embedded();
        assert_eq!(db.group("BATT_CAPACITY"), Some("BATT_"));
        assert_eq!(db.group("FRAME_CLASS"), Some("Copter"));
        assert_eq!(db.group("INS_GYRO_RATE"), Some("INS"));
    }
}
