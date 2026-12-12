//! Le condizioni per avviare le sei pose ("Prima di cominciare"), dai dati
//! della scheda copiati in `AccelSnapshot`. Quelle comuni a tutte le
//! calibrazioni (collegamento, identità, disarmo, joypad fermo, rapporto
//! della bussola in attesa, scritture, eliche e il riavvio della FC) stanno in
//! `calib_ui::BoardState`.

use gc_core::calc::pose::{ThermalTrend, THERMAL_STABLE_C_PER_MIN, THERMAL_WINDOW_MS};

use super::AccelSnapshot;
use crate::calib_ui::{Condition, TagKind};
use crate::fmt::{num, MISSING};

/// Frequenza minima di RAW_IMU e SCALED_IMU2, in Hz (tolleranza della procedura).
pub const MIN_IMU_HZ: f32 = 20.0;

/// I nomi delle due IMU e il messaggio da cui arrivano.
pub const IMU_NAMES: [(&str, &str); 2] = [("IMU 1", "RAW_IMU"), ("IMU 2", "SCALED_IMU2")];

pub use crate::calib_ui::IDENTITY_WAIT;

/// Le condizioni di "Prima di cominciare", nell'ordine in cui si controllano,
/// ognuna con il suo uso: `true` se le chiedono anche il livello e i giroscopi
/// (il riquadro di `level.rs` le conta nel motivo dei suoi pulsanti senza
/// ridisegnarle). Una condizione nuova della pagina si aggiunge qui e sceglie
/// da sola se arriva a quelle procedure.
fn page_conditions(
    s: &AccelSnapshot,
    recommended_orientation: Option<f32>,
    thermal: &[ThermalTrend; 2],
) -> Vec<(bool, Condition)> {
    let b = s.board;
    let mut rows = vec![
        (true, b.link_row()),
        (true, b.identity_row()),
        (true, b.armed_row()),
        (true, b.pilot_row()),
        // Il livello e i giroscopi lo contano già nella loro riga «Nessun'altra
        // calibrazione in corso» (`level::busy`).
        (false, b.mag_report_row()),
    ];
    for (i, (name, _)) in IMU_NAMES.iter().enumerate() {
        let hz = s.imu_hz[i];
        rows.push((
            false,
            Condition {
                ok: hz.map(|h| h >= MIN_IMU_HZ),
                label: format!("{name} a {} Hz o più", num(Some(f64::from(MIN_IMU_HZ)), 0)),
                value: hz.map_or_else(
                    || MISSING.to_string(),
                    |h| format!("{} Hz", num(Some(f64::from(h)), 0)),
                ),
                source: if i == 0 {
                    "RAW_IMU, frequenza misurata"
                } else {
                    "SCALED_IMU2, frequenza misurata"
                },
                note: Some(TagKind::Tolerance.text()),
                advice: false,
            },
        ));
    }
    for (i, (name, _)) in IMU_NAMES.iter().enumerate() {
        rows.push((
            true,
            thermal_row(
                name,
                if i == 0 {
                    "RAW_IMU, temperatura"
                } else {
                    "SCALED_IMU2, temperatura"
                },
                s.imu[i].and_then(|m| m.temp_c),
                &thermal[i],
            ),
        ));
    }
    rows.push((
        false,
        orientation_row(s.ahrs_orientation, recommended_orientation),
    ));
    rows.push((true, b.writes_row()));
    rows.push((true, b.props_row()));
    rows
}

/// Le condizioni per avviare le sei pose: collegamento, identità della scheda,
/// disarmo, joypad fermo (il worker rifiuta con `PilotStream`), nessun
/// rapporto della bussola in attesa (`Busy`), frequenza e temperatura delle
/// due IMU, orientamento della scheda,
/// nessuna scrittura dei parametri aperta (il worker rifiuta l'avvio con
/// `WriteOpen`) ed eliche tolte. `thermal` è l'andamento della temperatura
/// delle due IMU che la pagina tiene in `poll`.
pub fn accel_conditions(
    s: &AccelSnapshot,
    recommended_orientation: Option<f32>,
    thermal: &[ThermalTrend; 2],
) -> Vec<Condition> {
    page_conditions(s, recommended_orientation, thermal)
        .into_iter()
        .map(|(_, row)| row)
        .collect()
}

/// Di quelle, le condizioni che chiedono anche il livello e i giroscopi.
pub(super) fn shared_page_conditions(
    s: &AccelSnapshot,
    thermal: &[ThermalTrend; 2],
) -> Vec<Condition> {
    page_conditions(s, None, thermal)
        .into_iter()
        .filter_map(|(shared, row)| shared.then_some(row))
        .collect()
}

/// La finestra della stabilità termica, in minuti ("1 min").
fn window() -> String {
    format!("{} min", num(Some(THERMAL_WINDOW_MS as f64 / 60_000.0), 0))
}

/// Quello che costa partire con la temperatura che si muove ancora, detto
/// una volta sotto il pulsante.
pub const THERMAL_COST: &str = "La temperatura delle IMU si muove ancora: puoi partire lo stesso, ma gli offset saranno calibrati a una temperatura che la scheda lascerà (ArduPilot la registra in INS_ACCn_CALTEMP).";

/// Le parole della riga che consiglia di aspettare.
pub const THERMAL_WAIT: &str = "consigliato aspettare";

/// Un tempo in "N s" sotto il minuto, in "M min SS s" da un minuto in su.
fn duration_text(ms: u64) -> String {
    let secs = ms / 1000;
    if secs < 60 {
        format!("{secs} s")
    } else {
        format!("{} min {:02} s", secs / 60, secs % 60)
    }
}

/// La riga della temperatura di un'IMU, controllabile con i numeri veri: la
/// temperatura all'inizio della storia e adesso, il tempo fra le due, la
/// pendenza e i campioni. Sotto il minuto niente pendenza, solo quanti secondi
/// di dati ci sono. È un consiglio: con la temperatura che si muove la riga è
/// ambra e l'avvio resta acceso.
pub(super) fn thermal_row(
    name: &str,
    source: &'static str,
    temp_c: Option<f32>,
    trend: &ThermalTrend,
) -> Condition {
    let window_s = THERMAL_WINDOW_MS / 1000;
    let c = |v: f32| num(Some(f64::from(v)), 1);
    let (ok, value) = match (temp_c, trend.span()) {
        (None, _) => (None, MISSING.to_string()),
        (Some(now), span) => match span.and_then(|s| s.slope_c_per_min.map(|k| (s, k))) {
            None => (
                None,
                format!(
                    "{} °C · {MISSING} °C/min · {} s di dati su {window_s}",
                    c(now),
                    span.map_or(0, |s| s.span_ms / 1000)
                ),
            ),
            Some((s, slope)) => {
                let stable = slope.abs() < THERMAL_STABLE_C_PER_MIN;
                let numbers = format!(
                    "da {} a {} °C in {} · {} °C/min · {} campioni",
                    c(s.from_c),
                    c(s.to_c),
                    duration_text(s.span_ms),
                    num(Some(slope), 2),
                    s.samples
                );
                let value = if stable {
                    numbers
                } else {
                    format!("{THERMAL_WAIT} · {numbers}")
                };
                (Some(stable), value)
            }
        },
    };
    Condition {
        ok,
        label: format!(
            "Temperatura dell'{name} ferma: meno di {} °C/min su {}",
            num(Some(THERMAL_STABLE_C_PER_MIN), 1),
            window()
        ),
        value,
        source,
        note: Some(TagKind::Choice.text()),
        advice: true,
    }
}

pub(super) fn orientation_row(read: Option<f32>, recommended: Option<f32>) -> Condition {
    let int = |v: f32| num(Some(f64::from(v)), 0);
    let (ok, value) = match (read, recommended) {
        (None, _) => (None, MISSING.to_string()),
        (Some(v), Some(r)) if v == r => (Some(true), int(v)),
        (Some(v), Some(r)) => (Some(false), format!("{} (consigliato {})", int(v), int(r))),
        (Some(v), None) => (None, format!("{} (nessun consigliato nel profilo)", int(v))),
    };
    Condition {
        ok,
        label: "AHRS_ORIENTATION come consigliato dal profilo".to_string(),
        value,
        source: "parametro della scheda",
        note: None,
        advice: false,
    }
}

#[cfg(test)]
mod tests {
    use std::time::Duration;

    use gc_core::vehicle::Imu;

    use crate::calib_ui::BoardState;

    use super::*;

    /// La scheda del 01/12 pronta: collegata, disarmata, IMU a 25 Hz,
    /// `AHRS_ORIENTATION` 4, eliche confermate, nessuna scrittura aperta.
    fn december() -> AccelSnapshot {
        let imu = |temp| Imu {
            at_ms: 130_000,
            acc_g: [0.0, 0.0, -1.0],
            gyro_dps: [0.0; 3],
            temp_c: Some(temp),
        };
        AccelSnapshot {
            board: BoardState {
                connected: true,
                identity_confirmed: true,
                heartbeat_age: Some(Duration::from_millis(400)),
                armed: Some(false),
                writes_open: Some(false),
                props_removed: true,
                ..BoardState::default()
            },
            imu_hz: [Some(25.0), Some(25.0)],
            imu: [Some(imu(38.62)), Some(imu(37.10))],
            ahrs_orientation: Some(4.0),
            ..AccelSnapshot::default()
        }
    }

    /// Due andamenti con 125 s di temperature ferme: stabili.
    fn stable() -> [ThermalTrend; 2] {
        let mut t = [ThermalTrend::new(), ThermalTrend::new()];
        for s in 0..=125u64 {
            t[0].push(s * 1000, 38.62);
            t[1].push(s * 1000, 37.10);
        }
        t
    }

    fn row<'a>(rows: &'a [Condition], start: &str) -> &'a Condition {
        rows.iter()
            .find(|r| r.label.starts_with(start))
            .unwrap_or_else(|| panic!("nessuna condizione «{start}…»"))
    }

    #[test]
    fn conditions_on_the_december_board() {
        let rows = accel_conditions(&december(), Some(4.0), &stable());
        assert!(rows.len() >= 8, "{}", rows.len());
        for r in &rows {
            assert_eq!(r.ok, Some(true), "{}: {}", r.label, r.value);
        }
        // Il valore letto è scritto: frequenza, orientamento, temperatura.
        assert_eq!(row(&rows, "IMU 1").value, "25 Hz");
        assert_eq!(row(&rows, "AHRS_ORIENTATION").value, "4");
        assert!(row(&rows, "Temperatura dell'IMU 1")
            .value
            .starts_with("da 38,6 a 38,6 °C in 1 min 00 s · 0,00 °C/min · 61 campioni"));

        let armed = AccelSnapshot {
            board: BoardState {
                armed: Some(true),
                ..december().board
            },
            ..december()
        };
        let rows = accel_conditions(&armed, Some(4.0), &stable());
        assert_eq!(row(&rows, "Drone disarmato").ok, Some(false));
        assert_eq!(row(&rows, "Drone disarmato").value, "Armato");

        let slow = AccelSnapshot {
            imu_hz: [Some(15.0), Some(25.0)],
            ..december()
        };
        let rows = accel_conditions(&slow, Some(4.0), &stable());
        let imu1 = row(&rows, "IMU 1");
        assert_eq!((imu1.ok, imu1.value.as_str()), (Some(false), "15 Hz"));
        assert_eq!(imu1.note, Some("tolleranza della procedura"));

        let flat = AccelSnapshot {
            ahrs_orientation: Some(0.0),
            ..december()
        };
        let rows = accel_conditions(&flat, Some(4.0), &stable());
        let o = row(&rows, "AHRS_ORIENTATION");
        assert_eq!((o.ok, o.value.as_str()), (Some(false), "0 (consigliato 4)"));
    }

    #[test]
    fn unknown_is_never_ok() {
        // Senza collegamento niente della scheda è vero, e quello che non si sa
        // resta "—". Il joypad fermo e il rapporto della bussola sono di
        // G-Controller: si sanno anche senza scheda.
        let rows = accel_conditions(&AccelSnapshot::default(), Some(4.0), &stable());
        let local = ["Joypad fermo", "Nessun rapporto della bussola in attesa"];
        assert!(
            rows.iter()
                .filter(|r| !local.contains(&r.label.as_str()))
                .all(|r| r.ok != Some(true)),
            "nessuna vera"
        );
        assert_eq!(row(&rows, "Collegamento").ok, Some(false));
        for start in ["Drone disarmato", "IMU 1", "IMU 2", "AHRS_ORIENTATION"] {
            let r = row(&rows, start);
            assert_eq!((r.ok, r.value.as_str()), (None, "—"), "{start}");
        }
        // Temperature con meno di un minuto di storia: ancora ignote, nessuna
        // pendenza, e lo dice con i secondi che ci sono.
        let short = [ThermalTrend::new(), ThermalTrend::new()];
        let rows = accel_conditions(&december(), Some(4.0), &short);
        let temp = row(&rows, "Temperatura dell'IMU 2");
        assert_eq!(temp.ok, None);
        assert_eq!(temp.value, "37,1 °C · — °C/min · 0 s di dati su 60");
        let mut part = [ThermalTrend::new(), ThermalTrend::new()];
        for s in 0..=42u64 {
            part[1].push(s * 1000, 37.10);
        }
        let rows = accel_conditions(&december(), Some(4.0), &part);
        let temp = row(&rows, "Temperatura dell'IMU 2");
        assert_eq!(temp.value, "37,1 °C · — °C/min · 42 s di dati su 60");
        // Un heartbeat vecchio di più di 2 s: collegamento non buono.
        let old = AccelSnapshot {
            board: BoardState {
                heartbeat_age: Some(Duration::from_millis(2100)),
                ..december().board
            },
            ..december()
        };
        let rows = accel_conditions(&old, Some(4.0), &stable());
        assert_eq!(row(&rows, "Collegamento").ok, Some(false));
        // Una scrittura aperta ferma l'avvio (il worker la rifiuta con WriteOpen).
        let writing = AccelSnapshot {
            board: BoardState {
                writes_open: Some(true),
                ..december().board
            },
            ..december()
        };
        let rows = accel_conditions(&writing, Some(4.0), &stable());
        assert_eq!(
            row(&rows, "Nessuna scrittura dei parametri aperta").ok,
            Some(false)
        );
        // Eliche non confermate.
        let props = AccelSnapshot {
            board: BoardState {
                props_removed: false,
                ..december().board
            },
            ..december()
        };
        let rows = accel_conditions(&props, Some(4.0), &stable());
        assert_eq!(row(&rows, "Eliche tolte").ok, Some(false));
        assert_eq!(
            row(&rows, "Eliche tolte").note,
            Some("osservazione dell'operatore")
        );
    }

    /// L'identità della scheda non dimostrata ferma l'avvio e il riavvio, come
    /// nel worker (`CalError::BoardUnconfirmed`), e la riga dice che cosa fare.
    #[test]
    fn an_unconfirmed_board_blocks_start_and_reboot() {
        let unconfirmed = AccelSnapshot {
            board: BoardState {
                identity_confirmed: false,
                ..december().board
            },
            ..december()
        };
        for rows in [
            accel_conditions(&unconfirmed, Some(4.0), &stable()),
            unconfirmed.board.reboot_rows(),
        ] {
            let r = row(&rows, "Identità della scheda");
            assert_eq!((r.ok, r.value.as_str()), (Some(false), IDENTITY_WAIT));
            assert!(r.value.contains("ricollegati"), "{}", r.value);
        }
        let rows = december().board.reboot_rows();
        assert_eq!(row(&rows, "Identità della scheda").ok, Some(true));
        // Senza collegamento non si sa.
        let rows = AccelSnapshot::default().board.reboot_rows();
        let r = row(&rows, "Identità della scheda");
        assert_eq!((r.ok, r.value.as_str()), (None, "—"));
    }

    /// La temperatura che sale di 1,64 °C/min (il caso segnalato il 02/12):
    /// consiglio non seguito, ambra, con i numeri per controllarlo; sotto
    /// 0,5 °C/min la riga è vera. Mai un blocco.
    #[test]
    fn a_warming_imu_is_advice_with_its_numbers() {
        let mut t = [ThermalTrend::new(), ThermalTrend::new()];
        for s in 0..=65u64 {
            t[0].push(s * 1000, 29.9 - 1.64 * (65 - s) as f32 / 60.0);
            t[1].push(s * 1000, 35.1 - 0.4 * (65 - s) as f32 / 60.0);
        }
        let rows = accel_conditions(&december(), Some(4.0), &t);
        let warm = row(&rows, "Temperatura dell'IMU 1");
        assert_eq!(warm.ok, Some(false));
        assert!(warm.advice);
        assert_eq!(
            warm.value,
            "consigliato aspettare · da 28,3 a 29,9 °C in 1 min 00 s · 1,64 °C/min · 61 campioni"
        );
        assert_eq!(warm.note, Some("scelta della procedura"));
        assert_eq!(
            warm.label,
            "Temperatura dell'IMU 1 ferma: meno di 0,5 °C/min su 1 min"
        );
        let slow = row(&rows, "Temperatura dell'IMU 2");
        assert_eq!(slow.ok, Some(true));
        assert!(
            slow.value.starts_with("da 34,7 a 35,1 °C"),
            "{}",
            slow.value
        );
        assert_eq!(crate::calib_ui::first_blocker(&rows), None);
        assert!(crate::calib_ui::advice_unmet(&rows));
        // Solo le due temperature sono consigli: le altre bloccano come prima.
        assert_eq!(rows.iter().filter(|r| r.advice).count(), 2);
        assert_eq!(duration_text(59_999), "59 s");
        assert_eq!(duration_text(65_000), "1 min 05 s");
    }
}
