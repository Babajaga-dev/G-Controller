//! I parametri del filtro notch armonico (`INS_HNTCH_*`) del finto.
//!
//! Il gruppo si accende con `INS_HNTCH_ENABLE`. Di fabbrica (`ENABLE` 0) la
//! scheda elenca solo `ENABLE`: gli altri non sono nell'elenco. Quando
//! compaiano dopo la scrittura di `ENABLE` non è verificato: su master
//! (`AP_Param::next_group`, `libraries/AP_Param/AP_Param.cpp`,
//! `_hide_disabled_groups`) il gruppo si nasconde in base al valore di adesso
//! di `ENABLE`, quindi la scheda vera potrebbe elencarli già alla rilettura e
//! lasciarli scrivere per nome. Il finto ha due modi, a scelta del banco
//! (`FakeVehicle::notch_visible_at_once`):
//! - spento (di fabbrica): compaiono solo all'avvio con `ENABLE` acceso, cioè
//!   dopo un riavvio, e prima la scrittura per nome è rifiutata
//!   (DOES_NOT_EXIST): il lato severo;
//! - acceso: compaiono (o spariscono) subito dopo la scrittura di `ENABLE`,
//!   alla rilettura dell'elenco, e si scrivono per nome.
//!
//! Le prove delle pagine devono reggere in entrambi. Voce del banco.
//!
//! I valori di fabbrica sono quelli di `HarmonicNotchFilterParams::var_info`
//! (`libraries/Filter/HarmonicNotchFilter.cpp`, master, verificato il 03/12);
//! `MODE` 1 è il modo legato al gas di Copter (`NOTCHFILTER_DEFAULT_MODE`,
//! `UpdateThrottle` fuori dagli elicotteri). Spento di nuovo e riavviato, il
//! gruppo sparisce dall'elenco ma i valori restano in memoria, come la
//! EEPROM della scheda, e tornano con il prossimo avvio acceso.

/// L'interruttore del gruppo.
const ENABLE: &str = "INS_HNTCH_ENABLE";
/// Gli altri parametri del gruppo, nell'ordine dell'indice del gruppo di
/// master, con il valore di fabbrica.
const GROUP: [(&str, f32); 9] = [
    ("INS_HNTCH_FREQ", 80.0),
    ("INS_HNTCH_BW", 40.0),
    ("INS_HNTCH_ATT", 40.0),
    ("INS_HNTCH_HMNCS", 3.0),
    ("INS_HNTCH_REF", 0.0),
    ("INS_HNTCH_MODE", 1.0),
    ("INS_HNTCH_OPTS", 0.0),
    ("INS_HNTCH_FM_RAT", 1.0),
    ("INS_HNTCH_ESCMSK", 0.0),
];

/// `name` è un parametro del gruppo (non `ENABLE`): il gruppo si nasconde da
/// spento ma esiste, e la memoria della scheda ne tiene i valori.
pub(super) fn is_group_name(name: &str) -> bool {
    GROUP.iter().any(|(n, _)| *n == name)
}

/// L'elenco dei parametri all'avvio: con `ENABLE` acceso il gruppo c'è (con i
/// valori nascosti di prima o quelli di fabbrica), altrimenti i suoi
/// parametri escono dall'elenco in `hidden`. Senza `ENABLE` in elenco non
/// cambia niente.
pub(super) fn at_boot(params: &mut Vec<(String, f32)>, hidden: &mut Vec<(String, f32)>) {
    let Some(at) = params.iter().position(|(n, _)| n == ENABLE) else {
        return;
    };
    if params[at].1.round() != 0.0 {
        for (k, (name, factory)) in GROUP.iter().enumerate() {
            if params.iter().any(|(n, _)| n == name) {
                continue;
            }
            let value = match hidden.iter().position(|(n, _)| n == name) {
                Some(i) => hidden.remove(i).1,
                None => *factory,
            };
            let place = (at + 1 + k).min(params.len());
            params.insert(place, ((*name).to_string(), value));
        }
    } else {
        for (name, _) in GROUP {
            if let Some(i) = params.iter().position(|(n, _)| n == name) {
                let gone = params.remove(i);
                hidden.retain(|(n, _)| *n != gone.0);
                hidden.push(gone);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn list(enable: f32) -> Vec<(String, f32)> {
        vec![
            ("A".to_string(), 1.0),
            (ENABLE.to_string(), enable),
            ("Z".to_string(), 2.0),
        ]
    }

    fn names(p: &[(String, f32)]) -> Vec<&str> {
        p.iter().map(|(n, _)| n.as_str()).collect()
    }

    #[test]
    fn off_at_boot_lists_only_the_switch() {
        let mut p = list(0.0);
        at_boot(&mut p, &mut Vec::new());
        assert_eq!(names(&p), ["A", ENABLE, "Z"]);
    }

    #[test]
    fn on_at_boot_adds_the_group_after_the_switch_with_factory_values() {
        let mut p = list(1.0);
        at_boot(&mut p, &mut Vec::new());
        let n = names(&p);
        assert_eq!(n[..3], ["A", ENABLE, "INS_HNTCH_FREQ"]);
        assert_eq!(n.len(), 3 + GROUP.len());
        assert_eq!(n.last(), Some(&"Z"));
        let get = |name: &str| p.iter().find(|(n, _)| n == name).map(|(_, v)| *v);
        assert_eq!(get("INS_HNTCH_MODE"), Some(1.0));
        assert_eq!(get("INS_HNTCH_FREQ"), Some(80.0));
        // Un secondo avvio non duplica niente.
        let before = p.clone();
        at_boot(&mut p, &mut Vec::new());
        assert_eq!(p, before);
    }

    #[test]
    fn off_again_hides_the_group_and_keeps_its_values() {
        let mut p = list(1.0);
        let mut hidden = Vec::new();
        at_boot(&mut p, &mut hidden);
        crate::sim::set_param(&mut p, "INS_HNTCH_FREQ", 120.0);
        crate::sim::set_param(&mut p, ENABLE, 0.0);
        at_boot(&mut p, &mut hidden);
        assert_eq!(names(&p), ["A", ENABLE, "Z"]);
        crate::sim::set_param(&mut p, ENABLE, 1.0);
        at_boot(&mut p, &mut hidden);
        let freq = p
            .iter()
            .find(|(n, _)| n == "INS_HNTCH_FREQ")
            .map(|(_, v)| *v);
        assert_eq!(freq, Some(120.0));
    }

    #[test]
    fn a_write_shows_the_group_only_with_the_visible_at_once_switch() {
        let mut s = crate::sim::SimState::new(crate::sim::bench_params());
        crate::sim::set_param(&mut s.params, ENABLE, 1.0);
        s.after_set();
        assert!(!s.params.iter().any(|(n, _)| n == "INS_HNTCH_FREQ"));
        s.notch_at_once = true;
        s.after_set();
        assert!(s.params.iter().any(|(n, _)| n == "INS_HNTCH_FREQ"));
        crate::sim::set_param(&mut s.params, ENABLE, 0.0);
        s.after_set();
        assert!(!s.params.iter().any(|(n, _)| n == "INS_HNTCH_FREQ"));
    }

    #[test]
    fn a_list_without_the_switch_is_left_alone() {
        let mut p = vec![("A".to_string(), 1.0)];
        at_boot(&mut p, &mut Vec::new());
        assert_eq!(p.len(), 1);
    }
}
