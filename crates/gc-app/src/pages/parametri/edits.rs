//! Le modifiche non scritte (valide e non valide), i filtri della tabella e la
//! lettura di un valore scritto dall'utente.

use std::collections::{BTreeMap, BTreeSet};

use gc_core::params::meta::{MetaDb, ParamMeta};
use gc_core::params::{same_value, Param, ParamStore};
use gc_core::profile::Profile;
use gc_core::text::it_num;
use mavlink::dialects::ardupilotmega::MavParamType;

use crate::fmt::num;

/// I valori voluti dall'utente e non ancora scritti, per nome: le modifiche, che si
/// possono mandare, e i valori non validi, che restano a schermo con il motivo e non
/// si mandano mai.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Edits {
    map: BTreeMap<String, f32>,
    drafts: BTreeMap<String, Draft>,
}

impl Edits {
    pub fn set(&mut self, name: &str, v: f32) {
        self.map.insert(name.to_string(), v);
    }

    /// Toglie modifiche e valori non validi.
    pub fn clear(&mut self) {
        self.map.clear();
        self.drafts.clear();
    }

    /// Quante modifiche valide ci sono.
    pub fn len(&self) -> usize {
        self.map.len()
    }

    /// Quanti parametri hanno una modifica o un valore non valido (o tutti e due).
    pub fn count_all(&self) -> usize {
        self.map.len()
            + self
                .drafts
                .keys()
                .filter(|n| !self.map.contains_key(*n))
                .count()
    }

    /// Nessuna modifica e nessun valore non valido.
    pub fn is_clean(&self) -> bool {
        self.map.is_empty() && self.drafts.is_empty()
    }

    pub fn get(&self, name: &str) -> Option<f32> {
        self.map.get(name).copied()
    }

    /// Toglie la modifica e il valore non valido di `name`.
    pub fn remove(&mut self, name: &str) {
        self.map.remove(name);
        self.drafts.remove(name);
    }

    /// I nomi delle modifiche valide, in ordine alfabetico.
    pub fn names(&self) -> impl Iterator<Item = &str> {
        self.map.keys().map(String::as_str)
    }

    /// Il valore voluto per `p`, valido: se è quello della scheda non resta nessuna
    /// modifica. Un valore non valido di prima non vale più.
    pub fn want(&mut self, p: &Param, v: f32) {
        self.drafts.remove(&p.name);
        if same_value(v, p.value, p.kind) {
            self.map.remove(&p.name);
        } else {
            self.set(&p.name, v);
        }
    }

    pub fn draft(&self, name: &str) -> Option<&Draft> {
        self.drafts.get(name)
    }

    /// Un valore non valido per `name`; la modifica valida di prima resta, ma non si
    /// scrive finché il campo non è corretto.
    pub fn set_draft(&mut self, name: &str, draft: Draft) {
        self.drafts.insert(name.to_string(), draft);
    }

    /// I nomi dei valori non validi, in ordine alfabetico.
    pub fn draft_names(&self) -> impl Iterator<Item = &str> {
        self.drafts.keys().map(String::as_str)
    }

    /// `name` ha una modifica o un valore non valido.
    pub fn modified(&self, name: &str) -> bool {
        self.map.contains_key(name) || self.drafts.contains_key(name)
    }

    /// Le modifiche e i valori non validi di parametri che `store` non ha, in ordine
    /// alfabetico: dopo una nuova lettura la scheda può averne di meno (per esempio i
    /// BATT2_* con BATT2_MONITOR a 0 e un riavvio).
    pub fn orphans(&self, store: &ParamStore) -> Vec<String> {
        let names: BTreeSet<&String> = self.map.keys().chain(self.drafts.keys()).collect();
        names
            .into_iter()
            .filter(|n| store.get(n).is_none())
            .cloned()
            .collect()
    }

    /// Il valore che la scheda avrà dopo la scrittura: la modifica o, senza, quello letto.
    pub fn value_of(&self, p: &Param) -> f32 {
        self.get(&p.name).unwrap_or(p.value)
    }
}

/// Un valore scritto nel campo che non si può usare: resta a schermo con il motivo e
/// non si manda mai.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Draft {
    pub text: String,
    pub error: String,
}

/// Legge il valore scritto nel campo di `p`: virgola o punto per i decimali, "−" o
/// "-" per il meno. Il motivo del rifiuto è quello di `check_value`.
pub fn parse_value(text: &str, p: &Param) -> Result<f32, String> {
    let clean = text.trim().replace(',', ".").replace('−', "-");
    if clean.is_empty() {
        return Err("Scrivi un valore".to_string());
    }
    let v: f32 = clean.parse().map_err(|_| "Non è un numero".to_string())?;
    check_value(v, p.kind)
}

/// Un valore che si può mandare alla scheda: finito e, per un parametro intero,
/// senza decimali (ArduPilot li taglierebbe) e dentro i limiti del tipo. Sono gli
/// unici rifiuti: l'intervallo dei metadati è un avviso (`range_warning`), perché la
/// scheda accetta anche valori fuori e il profilo può consigliarne uno (RC_SPEED
/// 1600 con l'intervallo 50-490).
pub fn check_value(v: f32, kind: MavParamType) -> Result<f32, String> {
    if !v.is_finite() {
        return Err("Non è un numero finito".to_string());
    }
    let wide = f64::from(v);
    if let Some((low, high)) = integer_limits(kind) {
        if v.fract() != 0.0 {
            return Err("Solo numeri interi: la scheda taglierebbe i decimali".to_string());
        }
        if wide < low || wide > high {
            return Err(format!(
                "Fuori dai limiti del tipo intero: da {} a {}",
                num(Some(low), 0),
                num(Some(high), 0)
            ));
        }
    }
    Ok(v)
}

/// L'avviso di un valore fuori dall'intervallo dei metadati, con l'intervallo; `None`
/// dentro (estremi compresi) o senza intervallo. Non blocca la scrittura.
pub fn range_warning(v: f32, meta: Option<&ParamMeta>) -> Option<String> {
    let (low, high) = meta.and_then(|m| m.range)?;
    // Si confronta come f32, il numero che si manda: uno 0,3 scritto dall'utente è
    // l'f32 di 0,3, più grande dell'f64 di 0,3, e sta dentro un estremo alto di 0,3.
    (v < low as f32 || v > high as f32).then(|| {
        // Gli estremi dei metadati sono numeri brevi scritti nel file di ArduPilot.
        format!(
            "Fuori dall'intervallo dei metadati, da {} a {}: si può scrivere",
            it_num(low as f32),
            it_num(high as f32)
        )
    })
}

/// Il parametro con la versione del formato dei parametri. I metadati non lo danno di
/// sola lettura, ma ArduPilot lo confronta all'avvio con quella del firmware.
pub const FORMAT_VERSION: &str = "FORMAT_VERSION";

/// Perché `FORMAT_VERSION` non si scrive: la frase del dettaglio, del suggerimento
/// del campo spento e del caricamento da file.
pub const FORMAT_LOCK: &str = "FORMAT_VERSION non si scrive da qui: un valore diverso da quello \
     del firmware fa cancellare tutti i parametri al riavvio";

/// Il parametro è protetto per nome, qualunque cosa dicano i metadati: oggi solo
/// `FORMAT_VERSION`.
pub fn protected(name: &str) -> bool {
    name == FORMAT_VERSION
}

/// Il parametro non si modifica da qui: è protetto per nome (`protected`), o i
/// metadati lo danno di sola lettura (la scheda lo imposta da sé, come
/// `STAT_BOOTCNT` o un `*_DEVID`) o volatile (la scheda lo ricalcola o lo azzera a
/// ogni avvio, come `BARO1_GND_PRESS`). Un volatile che non è di sola lettura
/// (`BARO_FIELD_ELV`) resta bloccato lo stesso: un valore scritto si perde al riavvio
/// senza che nulla lo dica, e un file non deve riproporlo.
pub fn locked(name: &str, meta: Option<&ParamMeta>) -> bool {
    protected(name) || meta.is_some_and(|m| m.read_only || m.volatile)
}

/// I limiti di un parametro intero, dal suo tipo; `None` per i reali.
fn integer_limits(kind: MavParamType) -> Option<(f64, f64)> {
    match kind {
        MavParamType::MAV_PARAM_TYPE_UINT8 => Some((0.0, f64::from(u8::MAX))),
        MavParamType::MAV_PARAM_TYPE_INT8 => Some((f64::from(i8::MIN), f64::from(i8::MAX))),
        MavParamType::MAV_PARAM_TYPE_UINT16 => Some((0.0, f64::from(u16::MAX))),
        MavParamType::MAV_PARAM_TYPE_INT16 => Some((f64::from(i16::MIN), f64::from(i16::MAX))),
        MavParamType::MAV_PARAM_TYPE_UINT32 => Some((0.0, f64::from(u32::MAX))),
        MavParamType::MAV_PARAM_TYPE_INT32 => Some((f64::from(i32::MIN), f64::from(i32::MAX))),
        MavParamType::MAV_PARAM_TYPE_UINT64 => Some((0.0, u64::MAX as f64)),
        MavParamType::MAV_PARAM_TYPE_INT64 => Some((i64::MIN as f64, i64::MAX as f64)),
        MavParamType::MAV_PARAM_TYPE_REAL32 | MavParamType::MAV_PARAM_TYPE_REAL64 => None,
    }
}

/// Il parametro è di un tipo intero.
pub fn is_integer(kind: MavParamType) -> bool {
    integer_limits(kind).is_some()
}

/// Quali righe mostra la tabella.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Filter {
    All,
    /// Con una modifica o un valore non valido.
    Modified,
    DiffersFromRecommended,
    /// Un gruppo del profilo, per posizione.
    Group(usize),
    /// Un gruppo dei metadati (`MetaDb::group`); `None` raccoglie i parametri che i
    /// metadati non conoscono.
    MetaGroup(Option<String>),
}

/// Dove cerca il testo della ricerca.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Scope {
    /// Solo tra le righe del filtro scelto.
    Selection,
    /// Tra tutti i parametri, qualunque sia il filtro.
    All,
}

/// Il filtro con cui si cerca: con del testo e la ricerca su tutti i parametri,
/// `Filter::All`; altrimenti quello scelto.
pub fn search_filter(filter: &Filter, q: &str, scope: Scope) -> Filter {
    if scope == Scope::All && !q.trim().is_empty() {
        Filter::All
    } else {
        filter.clone()
    }
}

/// Il profilo consiglia per `p` un valore diverso da quello che la scheda avrà dopo la scrittura.
pub fn differs_from_recommended(p: &Param, prof: &Profile, edits: &Edits) -> bool {
    prof.recommended_for(&p.name)
        .is_some_and(|r| !same_value(r.value, edits.value_of(p), p.kind))
}

/// `hay` contiene `needle`, già in minuscolo e non vuoto, senza distinguere
/// maiuscole e minuscole. Con un `needle` ASCII (nomi e metadati di ArduPilot sono
/// in inglese) il confronto non alloca: la ricerca gira su 1000 parametri a ogni
/// disegno.
fn contains_folded(hay: &str, needle: &str) -> bool {
    if needle.is_ascii() {
        hay.as_bytes()
            .windows(needle.len())
            .any(|w| w.eq_ignore_ascii_case(needle.as_bytes()))
    } else {
        hay.to_lowercase().contains(needle)
    }
}

/// Le righe della tabella: quelle del filtro `f` che contengono `q` (senza distinguere
/// maiuscole e minuscole) nel nome o, nei metadati, nel nome per esteso o nella
/// descrizione. Un gruppo del profilo segue l'ordine del profilo; gli altri filtri
/// l'ordine alfabetico. Un parametro del profilo che la scheda non ha non compare.
pub fn filter_rows<'a>(
    store: &'a ParamStore,
    meta: &MetaDb,
    q: &str,
    f: &Filter,
    prof: &Profile,
    edits: &Edits,
) -> Vec<&'a Param> {
    let q = q.trim().to_lowercase();
    let found = |p: &Param| {
        q.is_empty()
            || contains_folded(&p.name, &q)
            || meta.get(&p.name).is_some_and(|m| {
                contains_folded(&m.display_name, &q) || contains_folded(&m.description, &q)
            })
    };
    let kept = |p: &Param| match f {
        Filter::All | Filter::Group(_) => true,
        Filter::Modified => edits.modified(&p.name),
        Filter::DiffersFromRecommended => differs_from_recommended(p, prof, edits),
        Filter::MetaGroup(key) => meta.group(&p.name) == key.as_deref(),
    };
    let candidates: Vec<&Param> = match f {
        Filter::Group(i) => prof
            .groups
            .get(*i)
            .map(|g| g.params.iter().filter_map(|n| store.get(n)).collect())
            .unwrap_or_default(),
        _ => store.iter().collect(),
    };
    candidates
        .into_iter()
        .filter(|p| kept(p) && found(p))
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pages::parametri::baseline_store;

    fn names<'a>(rows: &[&'a Param]) -> Vec<&'a str> {
        rows.iter().map(|p| p.name.as_str()).collect()
    }

    fn param(name: &str, value: f32, kind: MavParamType) -> Param {
        Param {
            name: name.to_string(),
            value,
            kind,
            index: 0,
        }
    }

    fn range(low: f64, high: f64) -> ParamMeta {
        ParamMeta {
            range: Some((low, high)),
            ..ParamMeta::default()
        }
    }

    #[test]
    fn an_integer_parameter_takes_only_whole_numbers() {
        for kind in [
            MavParamType::MAV_PARAM_TYPE_INT8,
            MavParamType::MAV_PARAM_TYPE_INT16,
            MavParamType::MAV_PARAM_TYPE_INT32,
            MavParamType::MAV_PARAM_TYPE_UINT8,
            MavParamType::MAV_PARAM_TYPE_UINT16,
            MavParamType::MAV_PARAM_TYPE_UINT32,
        ] {
            let p = param("BATT_FS_LOW_ACT", 0.0, kind);
            assert_eq!(parse_value("2", &p), Ok(2.0), "{kind:?}");
            assert_eq!(parse_value(" 2,0 ", &p), Ok(2.0), "{kind:?}");
            let err = parse_value("2,5", &p).unwrap_err();
            assert_eq!(
                err, "Solo numeri interi: la scheda taglierebbe i decimali",
                "{kind:?}"
            );
            assert!(parse_value("2.5", &p).is_err(), "{kind:?}");
        }
        // Un reale accetta i decimali, con la virgola o il punto e con il meno tipografico.
        let p = param("BATT_CRT_VOLT", 0.0, MavParamType::MAV_PARAM_TYPE_REAL32);
        assert_eq!(parse_value("10,2", &p), Ok(10.2));
        assert_eq!(parse_value("10.2", &p), Ok(10.2));
        assert_eq!(parse_value("−0,5", &p), Ok(-0.5));
    }

    #[test]
    fn an_integer_parameter_stays_inside_its_type() {
        let p = param("SERIAL1_PROTOCOL", 0.0, MavParamType::MAV_PARAM_TYPE_INT8);
        assert_eq!(parse_value("127", &p), Ok(127.0));
        assert_eq!(
            parse_value("128", &p).unwrap_err(),
            "Fuori dai limiti del tipo intero: da −128 a 127"
        );
        let p = param("LOG_BITMASK", 0.0, MavParamType::MAV_PARAM_TYPE_UINT8);
        assert_eq!(
            parse_value("−1", &p).unwrap_err(),
            "Fuori dai limiti del tipo intero: da 0 a 255"
        );
    }

    #[test]
    fn the_metadata_range_is_a_warning_that_does_not_block() {
        let p = param("MOT_BAT_VOLT_MAX", 0.0, MavParamType::MAV_PARAM_TYPE_REAL32);
        let meta = range(6.0, 53.0);
        // Dentro, estremi compresi: nessun avviso.
        for v in [6.0, 12.6, 53.0] {
            assert_eq!(check_value(v, p.kind), Ok(v));
            assert_eq!(range_warning(v, Some(&meta)), None, "{v}");
        }
        // Fuori, da tutte e due le parti: il valore si può mandare, con l'avviso.
        for (text, v) in [("60", 60.0), ("5,9", 5.9)] {
            assert_eq!(parse_value(text, &p), Ok(v));
            assert_eq!(
                range_warning(v, Some(&meta)).as_deref(),
                Some("Fuori dall'intervallo dei metadati, da 6 a 53: si può scrivere"),
                "{v}"
            );
        }
        // Un estremo scritto come lo scrive l'utente è dentro: il confronto è tra f32.
        let p = param("PSC_X", 0.0, MavParamType::MAV_PARAM_TYPE_REAL32);
        let tenths = range(0.7, 1.0);
        assert_eq!(
            range_warning(parse_value("0,7", &p).unwrap(), Some(&tenths)),
            None
        );
        let high = range(0.1, 0.3);
        assert_eq!(
            range_warning(parse_value("0,3", &p).unwrap(), Some(&high)),
            None
        );
        // Un passo f32 oltre l'estremo è fuori.
        assert!(range_warning(f32::from_bits(0.3_f32.to_bits() + 1), Some(&high)).is_some());
        assert!(range_warning(f32::from_bits(0.7_f32.to_bits() - 1), Some(&tenths)).is_some());
        // Senza intervallo, o senza metadati, nessun avviso.
        assert_eq!(range_warning(1e9, Some(&ParamMeta::default())), None);
        assert_eq!(range_warning(1e9, None), None);
    }

    #[test]
    fn the_recommended_rc_speed_is_writable_with_a_warning() {
        // Il profilo consiglia RC_SPEED 1600; i metadati dicono da 50 a 490.
        let meta = MetaDb::embedded()
            .get("RC_SPEED")
            .expect("RC_SPEED nei metadati");
        assert_eq!(meta.range, Some((50.0, 490.0)));
        let profile = Profile::embedded();
        let rec = profile.recommended_for("RC_SPEED").expect("consigliato");
        assert_eq!(rec.value, 1600.0);
        let store = baseline_store();
        let p = store.get("RC_SPEED").expect("RC_SPEED sulla scheda");
        assert_eq!(check_value(rec.value, p.kind), Ok(1600.0));
        assert_eq!(
            range_warning(rec.value, Some(meta)).as_deref(),
            Some("Fuori dall'intervallo dei metadati, da 50 a 490: si può scrivere")
        );
        assert_eq!(range_warning(490.0, Some(meta)), None);
        assert!(range_warning(491.0, Some(meta)).is_some());
    }

    #[test]
    fn read_only_and_volatile_parameters_are_locked() {
        let meta = MetaDb::embedded();
        for name in [
            "STAT_BOOTCNT",
            "BARO1_DEVID",
            "BARO1_GND_PRESS",
            "BARO_FIELD_ELV",
        ] {
            assert!(locked(name, meta.get(name)), "{name}");
        }
        for name in ["BATT_CAPACITY", "RC_SPEED"] {
            assert!(!locked(name, meta.get(name)), "{name}");
        }
        assert!(!locked("X", None));
        let only_volatile = ParamMeta {
            volatile: true,
            ..ParamMeta::default()
        };
        assert!(locked("X", Some(&only_volatile)));
    }

    #[test]
    fn format_version_is_locked_by_name_whatever_the_metadata_say() {
        let meta = MetaDb::embedded();
        let m = meta
            .get(FORMAT_VERSION)
            .expect("FORMAT_VERSION nei metadati");
        // I metadati non lo bloccano: lo blocca il nome.
        assert!(!m.read_only && !m.volatile);
        assert!(protected(FORMAT_VERSION));
        assert!(locked(FORMAT_VERSION, Some(m)));
        assert!(locked(FORMAT_VERSION, None));
        assert!(!protected("FORMAT_VERSIONX"));
        let store = baseline_store();
        assert_eq!(store.get(FORMAT_VERSION).map(|p| p.value), Some(120.0));
    }

    #[test]
    fn text_that_is_not_a_finite_number_is_refused() {
        let p = param("BATT_CRT_VOLT", 0.0, MavParamType::MAV_PARAM_TYPE_REAL32);
        assert_eq!(parse_value("", &p).unwrap_err(), "Scrivi un valore");
        assert_eq!(parse_value("  ", &p).unwrap_err(), "Scrivi un valore");
        for bad in ["abc", "10,2 V", "1,2,3"] {
            assert_eq!(
                parse_value(bad, &p).unwrap_err(),
                "Non è un numero",
                "{bad}"
            );
        }
        for bad in ["nan", "inf", "-inf", "1e40"] {
            assert_eq!(
                parse_value(bad, &p).unwrap_err(),
                "Non è un numero finito",
                "{bad}"
            );
        }
    }

    #[test]
    fn the_search_ignores_case_in_names_and_descriptions() {
        assert!(contains_folded("BATT_CAPACITY", "capacity"));
        assert!(contains_folded("Battery capacity", "y cap"));
        assert!(!contains_folded("BATT", "batt_"));
        assert!(contains_folded("Velocità massima", "velocità"));
        assert!(contains_folded("VELOCITÀ", "velocità"));
        let store = baseline_store();
        let profile = Profile::embedded();
        let edits = Edits::default();
        let meta = MetaDb::embedded();
        // "Battery voltage that triggers..." è nella descrizione, non nel nome.
        let found = filter_rows(
            &store,
            meta,
            "  TRIGGERS A LOW ",
            &Filter::All,
            &profile,
            &edits,
        );
        assert!(
            names(&found).contains(&"BATT_LOW_VOLT"),
            "{:?}",
            names(&found)
        );
        let mut edited = Edits::default();
        edited.set("BATT_CAPACITY", 5000.0);
        let modified = filter_rows(&store, meta, "", &Filter::Modified, &profile, &edited);
        assert_eq!(names(&modified), ["BATT_CAPACITY"]);
        // Con la modifica al consigliato BATT_CAPACITY non è più diverso.
        let differs = filter_rows(
            &store,
            meta,
            "",
            &Filter::DiffersFromRecommended,
            &profile,
            &edited,
        );
        assert!(!names(&differs).contains(&"BATT_CAPACITY"));
    }

    fn draft(text: &str) -> Draft {
        Draft {
            text: text.to_string(),
            error: "Non è un numero".to_string(),
        }
    }

    #[test]
    fn modified_shows_invalid_values_too() {
        let store = baseline_store();
        let profile = Profile::embedded();
        let meta = MetaDb::embedded();
        let mut edits = Edits::default();
        edits.set("BATT_CAPACITY", 5000.0);
        edits.set_draft("BATT_CRT_VOLT", draft("abc"));
        let rows = filter_rows(&store, meta, "", &Filter::Modified, &profile, &edits);
        assert_eq!(names(&rows), ["BATT_CAPACITY", "BATT_CRT_VOLT"]);
        assert_eq!(edits.len(), 1);
        assert_eq!(edits.draft_names().collect::<Vec<_>>(), ["BATT_CRT_VOLT"]);
        assert!(!edits.is_clean());
        // Un valore valido toglie quello non valido.
        let crt = store.get("BATT_CRT_VOLT").unwrap();
        edits.want(crt, 10.2);
        assert!(edits.draft("BATT_CRT_VOLT").is_none());
        assert_eq!(edits.get("BATT_CRT_VOLT"), Some(10.2));
    }

    #[test]
    fn edits_for_parameters_the_board_no_longer_has_are_orphans() {
        let store = baseline_store();
        let mut edits = Edits::default();
        edits.set("BATT_CAPACITY", 5000.0);
        edits.set("BATT2_CAPACITY", 1000.0);
        edits.set_draft("BATT2_AMP_OFFSET", draft("x"));
        assert!(store.get("BATT2_CAPACITY").is_none());
        assert_eq!(
            edits.orphans(&store),
            ["BATT2_AMP_OFFSET", "BATT2_CAPACITY"]
        );
    }

    #[test]
    fn a_metadata_group_filters_by_the_group_of_each_parameter() {
        let store = baseline_store();
        let profile = Profile::embedded();
        let meta = MetaDb::embedded();
        let edits = Edits::default();
        let batt = Filter::MetaGroup(Some("BATT_".to_string()));
        let rows = filter_rows(&store, meta, "", &batt, &profile, &edits);
        assert_eq!(rows.len(), 20);
        assert!(rows.iter().all(|p| meta.group(&p.name) == Some("BATT_")));
        let unknown = filter_rows(&store, meta, "", &Filter::MetaGroup(None), &profile, &edits);
        assert!(unknown.is_empty());
    }

    #[test]
    fn the_search_looks_in_the_selection_or_everywhere() {
        let store = baseline_store();
        let profile = Profile::embedded();
        let meta = MetaDb::embedded();
        let edits = Edits::default();
        let atc = Filter::MetaGroup(Some("ATC_".to_string()));
        let inside = search_filter(&atc, "batt_capacity", Scope::Selection);
        assert_eq!(inside, atc);
        assert!(filter_rows(&store, meta, "batt_capacity", &inside, &profile, &edits).is_empty());
        let everywhere = search_filter(&atc, "batt_capacity", Scope::All);
        assert_eq!(everywhere, Filter::All);
        let found = filter_rows(&store, meta, "batt_capacity", &everywhere, &profile, &edits);
        assert_eq!(names(&found), ["BATT_CAPACITY"]);
        // Senza testo conta il filtro scelto anche con la ricerca su tutti.
        assert_eq!(search_filter(&atc, "  ", Scope::All), atc);
    }

    #[test]
    fn filter_by_text_and_group() {
        let store = baseline_store();
        let profile = Profile::embedded();
        let meta = MetaDb::embedded();
        let edits = Edits::default();
        let found = filter_rows(&store, meta, "capacity", &Filter::All, &profile, &edits);
        assert!(names(&found).contains(&"BATT_CAPACITY"));
        let battery = profile
            .groups
            .iter()
            .position(|g| g.name == "Batteria")
            .expect("gruppo Batteria nel profilo");
        let group = filter_rows(&store, meta, "", &Filter::Group(battery), &profile, &edits);
        assert_eq!(group.len(), 9);
    }

    #[test]
    fn differs_from_recommended_on_baseline() {
        let store = baseline_store();
        let profile = Profile::embedded();
        let rows = filter_rows(
            &store,
            MetaDb::embedded(),
            "",
            &Filter::DiffersFromRecommended,
            &profile,
            &Edits::default(),
        );
        let names = names(&rows);
        for name in ["BATT_CAPACITY", "BATT_CRT_VOLT", "BATT_FS_LOW_ACT"] {
            assert!(names.contains(&name), "{name} manca: {names:?}");
        }
        assert!(!names.contains(&"BATT_LOW_VOLT"), "{names:?}");
    }
}
