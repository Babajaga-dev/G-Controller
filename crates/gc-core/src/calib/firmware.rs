//! I testi del firmware che G-Controller riconosce o che il veicolo finto
//! manda per le calibrazioni degli accelerometri, del livello e dei
//! giroscopi: un elenco solo, qui, con la fonte di ciascuno.
//!
//! Letti su ArduPilot `master` (4.8.0-dev, la versione della scheda); dove la
//! 4.7.3 è diversa vale master. Un testo cambiato in una versione nuova del
//! firmware si cambia qui, e lo vedono insieme il worker, la pagina e il
//! veicolo finto.
//!
//! L'esito di una calibrazione non viene mai da questi testi: viene dal
//! `param1` della fine delle sei pose (16777215 / 16777216) e dal risultato
//! degli ACK (vedi `calib::accel`). I testi danno il trim del livello, il
//! messaggio da mostrare e i PreArm che dicono se la calibrazione serve.

use std::time::Duration;

use crate::calc::accel_check::AccelPrearm;
use crate::calc::pose::AccelPose;

/// Quando i giroscopi non convergono (il drone mosso) la scheda rinuncia
/// dopo almeno 30,275 s: `AP_InertialSensor::_init_gyro` fa prima 5 ×
/// `delay(5)` (25 ms), poi fino a 121 giri (`j <= 30*4`), ognuno di 50 ×
/// (`update()` + `delay(5)`), cioè almeno 250 ms: 25 + 121 × 250 ms; più il
/// lavoro MAVLink della callback del ritardo, non misurato.
/// `EXPECT_DELAY_MS(30000)` è solo l'avviso al watchdog. Vale uguale per
/// l'avvio, i giroscopi e il livello: `calibrate_trim` risponde FAILED subito
/// dopo `calibrate_gyros`, prima di `LEVEL_AFTER_GYROS`. Una calibrazione che
/// converge dura molto meno (0,525 s o più).
pub const GYRO_CAL_GIVE_UP: Duration = Duration::from_millis(30_275);

/// Il livello, dopo giroscopi **riusciti**: 100 ms perché i filtri salgano e
/// 400 ms di media dell'IMU 0 (`AP_InertialSensor::calibrate_trim`).
pub const LEVEL_AFTER_GYROS: Duration = Duration::from_millis(500);

/// Il testo che la scheda manda mentre il ciclo principale è fermo in un
/// gestore lungo (i giroscopi): `AP_Vehicle::scheduler_delay_callback` lo
/// accoda (INFO) quando dall'ultimo sono passati più di
/// `INITIALISING_EVERY`, e la stessa callback manda la coda dei testi
/// (`GCS::update_send` → `service_statustext`, senza il filtro dei messaggi).
/// Con un errore di configurazione la scheda manda invece «Config Error: fix
/// problem then reboot» (CRITICAL).
pub const INITIALISING: &str = "Initialising ArduPilot";
/// `tnow - last_5s > 5000` in `scheduler_delay_callback` (`last_5s` statico,
/// da 0 all'accensione): il primo testo parte alla prima chiamata della
/// callback più di 5 s dopo l'accensione o dall'ultimo.
pub const INITIALISING_EVERY: Duration = Duration::from_millis(5000);

/// Il prefisso dei motivi periodici per cui la scheda non si arma
/// (`AP_Arming::check_failed`, `metafmt = "PreArm: %s"`; durante un comando
/// di armamento è «Arm: »). Mostrati ogni 30 s (`PREARM_DISPLAY_PERIOD` in
/// `AP_Arming::update`).
pub const PREARM_PREFIX: &str = "PreArm: ";

/// La frase dei PreArm che chiedono solo il riavvio della scheda: «Accels
/// calibrated requires reboot», «Compass calibrated requires reboot»
/// (`AP_Arming::ins_checks`, `compass_checks`).
pub const REQUIRES_REBOOT: &str = "requires reboot";

/// I PreArm che chiedono la calibrazione degli accelerometri o dei
/// giroscopi, senza prefisso: quelli degli accelerometri da `AccelPrearm`,
/// poi «Gyros not calibrated» e «Gyros inconsistent» (`AP_Arming::ins_checks`).
pub const ACCEL_TRIGGERS: &[&str] = &[
    AccelPrearm::CalibrationNeeded.firmware_text(),
    AccelPrearm::RequiresReboot.firmware_text(),
    AccelPrearm::Inconsistent.firmware_text(),
    "Gyros not calibrated",
    "Gyros inconsistent",
];

/// La fine riuscita delle sei pose (`AP_AccelCal::success`, CRITICAL). La
/// scheda la manda anche quando la GCS conferma le pose con il comando
/// (`_printf` non dipende dal modo legacy).
pub const CALIBRATION_SUCCESSFUL: &str = "Calibration successful";
/// La fine fallita delle sei pose (`AP_AccelCal::fail`, CRITICAL).
pub const CALIBRATION_FAILED: &str = "Calibration FAILED";
/// I testi con cui la scheda chiude le sei pose: un messaggio da mostrare,
/// mai l'esito.
pub const END_TEXTS: [&str; 2] = [CALIBRATION_FAILED, CALIBRATION_SUCCESSFUL];

/// L'inizio del testo del trim (`AP_InertialSensor::_calculate_trim`, INFO):
/// «Trim OK: roll=%.2f pitch=%.2f yaw=%.2f», in gradi. Lo mandano il livello
/// e, con `INS_TRIM_OPTION` = 1, le sei pose riuscite.
pub const TRIM_OK_PREFIX: &str = "Trim OK:";
/// Il trim oltre il limite (`_calculate_trim`, INFO): il livello fallisce, le
/// sei pose riescono e mettono il trim a zero.
pub const TRIM_OVER_LIMIT: &str = "trim over maximum of 10 degrees";

/// La calibrazione chiesta con la scheda armata
/// (`GCS_MAVLINK::handle_command_preflight_calibration`, NOTICE), con l'ACK
/// FAILED.
pub const DISARM_TO_CALIBRATE: &str = "Disarm to allow calibration";

/// «Place vehicle %s and press any key.» (`AP_AccelCal::update`, CRITICAL):
/// la scheda lo manda per ogni posa nuova solo finché la GCS non ha
/// confermato una posa con il comando (`_use_gcs_snoop`); con G-Controller
/// arriva quindi solo per la prima.
pub fn place_vehicle(pose: AccelPose) -> String {
    let words = match pose {
        AccelPose::Level => "level",
        AccelPose::LeftDown => "on its LEFT side",
        AccelPose::RightDown => "on its RIGHT side",
        AccelPose::NoseDown => "nose DOWN",
        AccelPose::NoseUp => "nose UP",
        AccelPose::Back => "on its BACK",
    };
    format!("Place vehicle {words} and press any key.")
}

/// Un PreArm della scheda con la frase `text` (senza prefisso).
pub fn prearm(text: &str) -> String {
    format!("{PREARM_PREFIX}{text}")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_texts_are_those_of_the_firmware() {
        assert_eq!(
            place_vehicle(AccelPose::Level),
            "Place vehicle level and press any key."
        );
        assert_eq!(
            place_vehicle(AccelPose::Back),
            "Place vehicle on its BACK and press any key."
        );
        assert_eq!(
            prearm(AccelPrearm::RequiresReboot.firmware_text()),
            "PreArm: Accels calibrated requires reboot"
        );
        // Ogni PreArm degli accelerometri è fra quelli che chiedono la
        // calibrazione, e uno solo chiede il riavvio.
        for p in AccelPrearm::ALL {
            assert!(ACCEL_TRIGGERS.contains(&p.firmware_text()), "{p:?}");
        }
        let reboot: Vec<&&str> = ACCEL_TRIGGERS
            .iter()
            .filter(|t| t.contains(REQUIRES_REBOOT))
            .collect();
        assert_eq!(reboot, [&"Accels calibrated requires reboot"]);
    }
}
