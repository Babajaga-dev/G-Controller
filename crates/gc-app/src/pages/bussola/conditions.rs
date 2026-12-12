//! Le condizioni per avviare la calibrazione della bussola ("Prima di
//! cominciare"), dai dati della scheda copiati in `MagSnapshot`.
//!
//! Calibrazione precisa ma non paranoica (regola del proprietario): bloccano
//! l'avvio solo le condizioni che rendono il risultato sbagliato o pericoloso
//! (collegamento, identità della scheda, disarmo, un'altra procedura o il
//! joypad che comanda la scheda, una scrittura aperta, le eliche) e quella
//! senza cui il comando non si può fare (nessuna bussola da calibrare). Le
//! buone pratiche (bussola sana, fix GPS, batteria, flusso EXTRA3, il posto)
//! sono consigli in parole: la riga è ambra e l'avvio resta acceso.

use gc_core::calc::compass::{cal_mask, CompassSlot};
use gc_core::checks::ParamLookup;
use gc_core::vehicle::SensorState;

use super::{MagSnapshot, OUTDOORS};
use crate::calib_ui::{other_flow_row, Condition, TagKind};
use crate::fmt::{num, MISSING};
use crate::widgets;

/// Le condizioni per avviare la calibrazione, nell'ordine in cui si
/// controllano. `extra3` è il flusso EXTRA3 letto (`compass::extra3_rate`),
/// `outdoors` l'osservazione dell'operatore sul posto.
pub fn mag_conditions(
    s: &MagSnapshot,
    slots: &[CompassSlot],
    extra3: Option<(&'static str, f32)>,
    outdoors: bool,
) -> Vec<Condition> {
    let b = &s.board;
    vec![
        b.link_row(),
        b.identity_row(),
        b.armed_row(),
        b.writes_row(),
        other_flow_row(s.other_flow),
        b.pilot_row(),
        mask_row(s, slots),
        health_row(s),
        fix_row(s),
        battery_row(s),
        radio_row(s),
        extra3_row(s, extra3),
        outdoors_row(outdoors),
        b.props_row(),
    ]
}

/// Almeno una bussola usata da calibrare: con la maschera 0 il comando non
/// parte (per il firmware vorrebbe dire "tutte").
fn mask_row(s: &MagSnapshot, slots: &[CompassSlot]) -> Condition {
    let mask = cal_mask(slots);
    let read = s.board.connected && (!slots.is_empty() || s.params.all_read());
    let (ok, value) = if !read {
        (None, MISSING.to_string())
    } else if mask == 0 {
        (
            Some(false),
            "nessuna: nessuna bussola con COMPASS_USE letto e diverso da 0".to_string(),
        )
    } else {
        let ids: Vec<String> = slots
            .iter()
            .filter(|slot| mask & (1 << slot.priority) != 0)
            .map(|slot| slot.priority.to_string())
            .collect();
        (Some(true), format!("bussole {}", ids.join(", ")))
    };
    Condition {
        ok,
        label: "Bussole da calibrare".to_string(),
        value,
        source: "COMPASS_PRIOn_ID, COMPASS_USEn",
        note: None,
        advice: false,
    }
}

/// La bussola della scheda presente e sana: senza, la scheda rifiuta
/// l'avvio; la pagina non lo previene, lo dice.
fn health_row(s: &MagSnapshot) -> Condition {
    let (ok, value) = match s.mag_health {
        None | Some(SensorState::Unknown) => (None, MISSING.to_string()),
        Some(SensorState::Healthy) => (
            Some(true),
            widgets::sensor_word(SensorState::Healthy).to_string(),
        ),
        Some(state) => (
            Some(false),
            format!(
                "{}: la scheda rifiuterà l'avvio",
                widgets::sensor_word(state)
            ),
        ),
    };
    Condition {
        ok,
        label: "Bussola presente e sana".to_string(),
        value,
        source: "SYS_STATUS",
        note: None,
        advice: true,
    }
}

/// Il fix 3D: con la posizione la scheda corregge il raggio del campo
/// (`scale_factor`); senza, "nessuna posizione".
fn fix_row(s: &MagSnapshot) -> Condition {
    let value = match (s.gps_fix, s.gps_sats) {
        (None, _) => MISSING.to_string(),
        (Some(fix), sats) => format!(
            "fix {fix} · satelliti {}",
            sats.map_or_else(|| MISSING.to_string(), |n| n.to_string())
        ),
    };
    Condition {
        ok: s.gps_fix.map(|f| f >= 3),
        label: "Fix GPS 3D, per la correzione del raggio del campo".to_string(),
        value,
        source: "GPS_RAW_INT",
        note: None,
        advice: true,
    }
}

/// La batteria collegata: i cavi di potenza vicino alla bussola come in volo.
/// "Collegata" vuol dire una tensione misurata di almeno 1 V.
fn battery_row(s: &MagSnapshot) -> Condition {
    Condition {
        ok: s.volt.map(|v| v >= BATTERY_MIN_V),
        label: "Batteria collegata, come in volo".to_string(),
        value: s.volt.map_or_else(
            || MISSING.to_string(),
            |v| format!("{} V", num(Some(f64::from(v)), 1)),
        ),
        source: "BATTERY_STATUS o SYS_STATUS",
        note: Some(TagKind::Tolerance.text()),
        advice: true,
    }
}

/// Il Raspberry Pi e la radio accesi come in volo: il collegamento in rete
/// con la scheda lo mostra.
fn radio_row(s: &MagSnapshot) -> Condition {
    Condition {
        ok: Some(s.board.connected),
        label: "Raspberry Pi e radio accesi come in volo".to_string(),
        value: if s.board.connected {
            "collegamento Wi-Fi attivo"
        } else {
            "scheda non collegata"
        }
        .to_string(),
        source: "HEARTBEAT",
        note: None,
        advice: true,
    }
}

/// La tensione sotto cui la batteria non risulta collegata, in V
/// (tolleranza della procedura).
const BATTERY_MIN_V: f32 = 1.0;

/// Il flusso EXTRA3, che porta MAG_CAL_PROGRESS e MAG_CAL_REPORT, con il
/// nome del parametro letto (decisione 2 del piano). Il worker chiede comunque
/// i due messaggi con SET_MESSAGE_INTERVAL: è un consiglio.
fn extra3_row(s: &MagSnapshot, extra3: Option<(&'static str, f32)>) -> Condition {
    let (ok, value, source) = match extra3.filter(|_| s.board.connected) {
        Some((name, v)) => (
            Some(v > 0.0),
            format!("{name} = {}", num(Some(f64::from(v)), 0)),
            name,
        ),
        None => (None, MISSING.to_string(), "MAV1_EXTRA3 o SR0_EXTRA3"),
    };
    Condition {
        ok,
        label: "Flusso EXTRA3 acceso (più di 0 Hz)".to_string(),
        value,
        source,
        note: None,
        advice: true,
    }
}

/// Il posto della calibrazione: lo dice l'operatore.
fn outdoors_row(outdoors: bool) -> Condition {
    Condition {
        ok: Some(outdoors),
        label: OUTDOORS.to_string(),
        value: if outdoors {
            "confermato"
        } else {
            "non confermato"
        }
        .to_string(),
        source: "casella nell'avvio",
        note: Some(TagKind::Operator.text()),
        advice: true,
    }
}
