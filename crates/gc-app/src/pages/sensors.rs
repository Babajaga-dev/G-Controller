//! Quello che la Panoramica e lo Stato dei sensori leggono dei sensori della scheda:
//! una sola fotografia, con la stessa regola, e i testi che le due pagine hanno in
//! comune.

use gc_core::checks::ParamLookup;
use gc_core::link::{LinkState, Shared};
use gc_core::profile::Profile;
use gc_core::vehicle::{Baro, Gps, Imu, SensorHealth, SensorState};

use crate::app::checks_apply;
use crate::chrome::fix_name;
use crate::fmt::MISSING;
use crate::theme::Tokens;
use crate::widgets::{Icon, StatusLook};

/// Il parametro che dice quale barometro usa ArduPilot.
pub const BARO_PRIMARY: &str = "BARO_PRIMARY";

/// Le misure e la salute dei sensori copiate fuori dal lock. Esiste solo con il
/// collegamento attivo, così non restano a schermo i dati dell'ultima sessione;
/// `Default` è la fotografia di quando non c'è collegamento (nessun dato).
#[derive(Debug, Default, Clone)]
pub struct Snapshot {
    /// La salute di ogni sensore del profilo, nello stesso ordine (`Vehicle::sensor_health`).
    pub health: Vec<Option<SensorHealth>>,
    pub imu: [Option<Imu>; 2],
    pub baro: [Option<Baro>; 2],
    pub mag_mgauss: Option<[f32; 3]>,
    pub gps: Option<Gps>,
    /// `BARO_PRIMARY` letto dalla scheda; `None` finché non è arrivato e mentre è
    /// in dubbio (una scrittura aperta o un valore incerto, `ParamLookup::value`).
    pub baro_primary: Option<f32>,
}

impl Snapshot {
    /// `None` se il collegamento non è attivo.
    pub fn read(s: &Shared, profile: &Profile) -> Option<Snapshot> {
        if s.link.state != LinkState::Connected {
            return None;
        }
        let v = &s.vehicle;
        Some(Snapshot {
            health: profile
                .sensors
                .iter()
                .map(|sensor| v.sensor_health(&sensor.key))
                .collect(),
            imu: v.imu,
            baro: v.baro,
            mag_mgauss: v.mag_mgauss,
            gps: v.gps,
            // Solo da una lettura finita, con la stessa regola dei controlli dei pezzi:
            // durante una rilettura (dopo un riavvio o un ritorno) i valori sono di prima.
            baro_primary: checks_apply(s.params.state())
                .then(|| s.params.value(BARO_PRIMARY))
                .flatten(),
        })
    }

    /// La salute del sensore in posizione `index` nel profilo.
    pub fn health_at(&self, index: usize) -> Option<SensorHealth> {
        self.health.get(index).copied().flatten()
    }
}

/// Modulo di un vettore (campo magnetico in mG, accelerazione in g).
pub fn norm(v: &[f32; 3]) -> f64 {
    v.iter().map(|x| f64::from(*x).powi(2)).sum::<f64>().sqrt()
}

/// Quando il verdetto di un sensore viene da un bit comune a più sensori, lo dice.
/// Prima del primo SYS_STATUS non si sa nulla, quindi nemmeno questo.
pub fn shared_bit(key: &str, health: Option<SensorHealth>) -> Option<&'static str> {
    health
        .filter(|h| h.shared && h.state != SensorState::Unknown)
        .map(|_| {
            if key.starts_with("imu") {
                "comune alle due IMU"
            } else {
                "comune ai due barometri"
            }
        })
}

/// Il ruolo di un barometro per ArduPilot.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BaroRole {
    Primary,
    Secondary,
}

/// Il ruolo del barometro che arriva con il messaggio `source`, da `BARO_PRIMARY`
/// letto dalla scheda: 0 è quello di SCALED_PRESSURE, 1 quello di SCALED_PRESSURE2.
/// `None` ("—") per un altro valore (non nomina nessuno dei due, e non si sa quale
/// usa il firmware), finché il parametro non è letto e per un sensore che non è un
/// barometro: mai dal profilo, solo dalla scheda.
pub fn baro_role(source: &str, primary: Option<f32>) -> Option<BaroRole> {
    let index = match source {
        "SCALED_PRESSURE" => 0.0,
        "SCALED_PRESSURE2" => 1.0,
        _ => return None,
    };
    // Solo 0 e 1 nominano uno dei due barometri: con un altro valore il programma
    // non sa quale usa il firmware, e non lo dice.
    match primary? {
        p if p == index => Some(BaroRole::Primary),
        p if p == 1.0 - index => Some(BaroRole::Secondary),
        _ => None,
    }
}

/// La parola del ruolo di un barometro; "—" senza il parametro.
pub fn role_word(role: Option<BaroRole>) -> &'static str {
    match role {
        Some(BaroRole::Primary) => "Primario",
        Some(BaroRole::Secondary) => "Secondario",
        None => MISSING,
    }
}

/// Come si mostra il ruolo di un barometro: icona e parola in testo 2 (non è uno
/// stato, non ha colore); senza il parametro, il trattino.
pub fn role_look(t: &Tokens, role: Option<BaroRole>) -> StatusLook {
    match role {
        Some(BaroRole::Primary) => StatusLook {
            icon: Icon::Primary,
            color: t.tx2,
            word: role_word(role),
        },
        Some(BaroRole::Secondary) => StatusLook {
            icon: Icon::Secondary,
            color: t.tx2,
            word: role_word(role),
        },
        None => StatusLook {
            icon: Icon::Dash,
            color: t.off,
            word: role_word(role),
        },
    }
}

/// Come si scrivono i satelliti.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Satellites {
    /// "12 satelliti".
    Full,
    /// "12 sat": per le righe strette della Panoramica, dove il valore divide la riga
    /// con il nome, la parola di stato e la nota e non deve prendere più posto del dovuto.
    Short,
}

/// "3D · 12 satelliti": il fix e i satelliti in vista ("—" se la scheda non li conosce).
pub fn fix_and_satellites(gps: Gps, wording: Satellites) -> String {
    let word = match wording {
        Satellites::Full => "satelliti",
        Satellites::Short => "sat",
    };
    let sats = gps
        .sats
        .map_or_else(|| MISSING.to_string(), |n| n.to_string());
    format!("{} · {sats} {word}", fix_name(gps.fix))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn health(state: SensorState, shared: bool) -> Option<SensorHealth> {
        Some(SensorHealth {
            state,
            shared,
            bits: 0,
        })
    }

    #[test]
    fn a_shared_bit_is_named_by_sensor_kind_once_the_board_has_reported() {
        let shared = |key, state| shared_bit(key, health(state, true));
        assert_eq!(
            shared("imu1", SensorState::Healthy),
            Some("comune alle due IMU")
        );
        assert_eq!(
            shared("baro0", SensorState::Unhealthy),
            Some("comune ai due barometri")
        );
        assert_eq!(shared("imu0", SensorState::Unknown), None);
        assert_eq!(
            shared_bit("imu0", health(SensorState::Healthy, false)),
            None
        );
        assert_eq!(shared_bit("imu0", None), None);
    }

    #[test]
    fn the_baro_role_comes_from_baro_primary_as_read() {
        use BaroRole::*;
        for (primary, first, second) in [
            (Some(0.0), Some(Primary), Some(Secondary)),
            (Some(1.0), Some(Secondary), Some(Primary)),
            // Un valore che non nomina uno dei due: non si sa quale usa il firmware.
            (Some(2.0), None, None),
            (Some(-1.0), None, None),
            (Some(0.5), None, None),
            (Some(f32::NAN), None, None),
            // Non letto: non si sa.
            (None, None, None),
        ] {
            assert_eq!(baro_role("SCALED_PRESSURE", primary), first, "{primary:?}");
            assert_eq!(
                baro_role("SCALED_PRESSURE2", primary),
                second,
                "{primary:?}"
            );
        }
        // Non è un barometro.
        assert_eq!(baro_role("RAW_IMU", Some(0.0)), None);
        let t = crate::theme::tokens(crate::theme::ThemeKind::Dark);
        assert_eq!(role_look(&t, Some(Primary)).word, "Primario");
        assert_eq!(role_look(&t, Some(Secondary)).word, "Secondario");
        assert_eq!(role_look(&t, None).word, "—");
    }

    /// Un valore di `BARO_PRIMARY` in dubbio (qui una scrittura aperta) non si
    /// mostra come noto: il ruolo dei barometri è «—».
    #[test]
    fn a_baro_primary_in_doubt_is_not_shown() {
        let profile = Profile::embedded();
        let mut shared = Shared::default();
        shared.link.state = LinkState::Connected;
        let now = std::time::Instant::now();
        shared.params.set_target((1, 1));
        shared.params.on_heartbeat(now, false);
        shared.params.start_download(now);
        shared.params.on_param_value(
            &mavlink::dialects::ardupilotmega::PARAM_VALUE_DATA {
                param_value: 1.0,
                param_count: 1,
                param_index: 0,
                param_id: mavlink::types::CharArray::from(BARO_PRIMARY),
                param_type: mavlink::dialects::ardupilotmega::MavParamType::MAV_PARAM_TYPE_INT8,
            },
            now,
        );
        let read = Snapshot::read(&shared, &profile).expect("collegata");
        assert_eq!(read.baro_primary, Some(1.0));
        shared
            .params
            .begin_write(BARO_PRIMARY, 0.0, false, now)
            .expect("scrittura");
        assert!(shared.params.get(BARO_PRIMARY).is_some(), "l'elenco ha 1");
        let read = Snapshot::read(&shared, &profile).expect("collegata");
        assert_eq!(read.baro_primary, None);
    }

    #[test]
    fn the_snapshot_reads_baro_primary_from_the_board() {
        let profile = Profile::embedded();
        let mut shared = Shared::default();
        shared.link.state = LinkState::Connected;
        assert_eq!(
            Snapshot::read(&shared, &profile).unwrap().baro_primary,
            None
        );
        let now = std::time::Instant::now();
        shared.params.set_target((1, 1));
        shared.params.start_download(now);
        shared.params.on_param_value(
            &mavlink::dialects::ardupilotmega::PARAM_VALUE_DATA {
                param_value: 1.0,
                param_count: 1,
                param_index: 0,
                param_id: mavlink::types::CharArray::from(BARO_PRIMARY),
                param_type: mavlink::dialects::ardupilotmega::MavParamType::MAV_PARAM_TYPE_INT8,
            },
            now,
        );
        assert_eq!(*shared.params.state(), gc_core::params::Download::Complete);
        let read = Snapshot::read(&shared, &profile).unwrap();
        assert_eq!(read.baro_primary, Some(1.0));
        // Una rilettura (dopo un riavvio): il valore di prima c'è ancora nel negozio,
        // ma non si mostra finché la lettura non è finita.
        shared.params.start_download(now);
        assert!(shared.params.get(BARO_PRIMARY).is_some());
        assert_eq!(
            Snapshot::read(&shared, &profile).unwrap().baro_primary,
            None
        );
        // Valori non più aggiornati (ritorno dopo una perdita): nemmeno.
        shared.params.mark_stale();
        assert_eq!(
            Snapshot::read(&shared, &profile).unwrap().baro_primary,
            None
        );
        // Senza collegamento niente, nemmeno il parametro.
        shared.link.state = LinkState::Lost;
        assert!(Snapshot::read(&shared, &profile).is_none());
    }

    #[test]
    fn norm_is_the_length_of_the_vector() {
        assert_eq!(norm(&[300.0, 400.0, 0.0]), 500.0);
        assert_eq!(norm(&[0.0; 3]), 0.0);
    }

    #[test]
    fn fix_and_satellites_has_a_full_and_a_short_form() {
        let gps = Gps {
            fix: 3,
            sats: Some(12),
            hdop: None,
        };
        assert_eq!(
            fix_and_satellites(gps, Satellites::Full),
            "3D · 12 satelliti"
        );
        assert_eq!(fix_and_satellites(gps, Satellites::Short), "3D · 12 sat");
        let unknown = Gps { sats: None, ..gps };
        assert_eq!(
            fix_and_satellites(unknown, Satellites::Full),
            "3D · — satelliti"
        );
    }

    #[test]
    fn the_snapshot_has_one_health_slot_per_profile_sensor() {
        let profile = Profile::embedded();
        let mut shared = Shared::default();
        // Senza collegamento non c'è fotografia.
        assert!(Snapshot::read(&shared, &profile).is_none());
        shared.link.state = LinkState::Connected;
        let snapshot = Snapshot::read(&shared, &profile).expect("collegato");
        assert_eq!(snapshot.health.len(), profile.sensors.len());
        // Prima del primo SYS_STATUS ogni sensore del profilo è "ignoto".
        assert!(snapshot
            .health
            .iter()
            .all(|h| h.is_some_and(|h| h.state == SensorState::Unknown)));
        assert_eq!(snapshot.health_at(profile.sensors.len()), None);
        assert_eq!(Snapshot::default().health_at(0), None);
    }
}
