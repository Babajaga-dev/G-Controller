//! Verifica degli accelerometri dopo il riavvio.
//!
//! La scheda monta ArduCopter V4.8.0-dev, una versione di sviluppo di
//! `master` (detto dal proprietario il 01/12/2026). Ogni regola del firmware
//! qui sotto è letta sul sorgente di ArduPilot `master` (4.8.0-dev, commit
//! 70526ecd) il 01/12/2026, con il file da cui viene, e confrontata con il
//! tag Copter-4.7.3: dove le due versioni differiscono il commento lo dice.
//!
//! Due provenienze, sempre separate:
//! - quello che dice la scheda: i testi PreArm (`AccelPrearm`, il verdetto)
//!   e i valori dei parametri (`AccelParams`, `CaltempRecord`);
//! - quello che calcola G-Controller (`COMPUTED_SOURCE`): i confronti dei
//!   parametri con i limiti del firmware e dei metadati, il controllo
//!   parziale dai parametri (`partial_param_check`), la differenza fra le IMU
//!   con la formula dell'armamento e la verifica delle pose (`VERIFY`,
//!   tolleranza della procedura).
//!
//! Un calcolo di G-Controller non cambia mai quello che dice la scheda, e
//! nessun calcolo dice che la calibrazione è buona: lo dice solo la scheda.
//! Un parametro che manca è un dato non letto (`None`), mai un valore di
//! ripiego, e nessun PreArm ricevuto non vuol dire «ok» (vedi
//! `AccelPrearm`).

use super::pose::AccelPose;
use super::{angle_deg, norm, sub, V3};
use crate::checks::ParamLookup;
use crate::text::it_num;

/// La provenienza dei giudizi calcolati qui.
pub const COMPUTED_SOURCE: &str = "calcolato da G-Controller sui valori letti dalla scheda";

/// Un g in m/s²: `GRAVITY_MSS` in `libraries/AP_Math/definitions.h` (master
/// 4.8.0-dev, letto il 01/12/2026), un `float`.
pub const GRAVITY_MSS: f32 = 9.80665;

/// La scala minima che il firmware accetta (`accept_result` in
/// `libraries/AP_AccelCal/AccelCalibrator.cpp`, master 4.8.0-dev, letto il
/// 01/12/2026; uguale in Copter-4.7.3).
pub const SCALE_MIN: f32 = 0.8;

/// La scala massima che il firmware accetta (vedi `SCALE_MIN`).
pub const SCALE_MAX: f32 = 1.2;

/// Il valore di fabbrica di `INS_ACCn_CALTEMP`, che il firmware riscrive
/// anche per un'IMU la cui calibrazione non è riuscita
/// (`_acal_save_calibrations` in
/// `libraries/AP_InertialSensor/AP_InertialSensor.cpp`, master 4.8.0-dev,
/// letto il 01/12/2026; uguale in Copter-4.7.3).
pub const CALTEMP_UNSET: f32 = -300.0;

/// I parametri della calibrazione di un'IMU, come li ha la scheda.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AccelParams {
    /// Offset X, Y, Z in m/s².
    pub offs: [f32; 3],
    /// Scale X, Y, Z.
    pub scal: [f32; 3],
    /// Temperatura della calibrazione in °C; `None` se il parametro manca.
    /// Il firmware lo definisce solo con `HAL_INS_TEMPERATURE_CAL_ENABLE`
    /// (`AP_InertialSensor.cpp` e `AP_InertialSensor_config.h`, master
    /// 4.8.0-dev, letto il 01/12/2026: vero per le schede con più di 1024 kB
    /// di programma), e la sua assenza non toglie gli offset.
    pub caltemp: Option<f32>,
}

/// I nomi dei parametri della calibrazione di uno slot degli accelerometri.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AccelSlot {
    /// L'ID del sensore.
    pub id: &'static str,
    /// Il prefisso degli offset (seguito da un nome di `AXES`).
    pub offs_prefix: &'static str,
    /// Il prefisso delle scale (seguito da un nome di `AXES`).
    pub scal_prefix: &'static str,
    /// La temperatura della calibrazione.
    pub caltemp: &'static str,
}

/// Gli slot degli accelerometri. Slot 0 senza numero, poi "2" e "3"
/// (`AP_GROUPINFO` in `AP_InertialSensor.cpp`, master 4.8.0-dev, letto il
/// 01/12/2026; uguale in Copter-4.7.3). Tre slot: `INS_MAX_INSTANCES` è 3
/// senza istanze ausiliarie (`AP_InertialSensor_config.h`).
pub const ACCEL_SLOTS: [AccelSlot; 3] = [
    AccelSlot {
        id: "INS_ACC_ID",
        offs_prefix: "INS_ACCOFFS_",
        scal_prefix: "INS_ACCSCAL_",
        caltemp: "INS_ACC1_CALTEMP",
    },
    AccelSlot {
        id: "INS_ACC2_ID",
        offs_prefix: "INS_ACC2OFFS_",
        scal_prefix: "INS_ACC2SCAL_",
        caltemp: "INS_ACC2_CALTEMP",
    },
    AccelSlot {
        id: "INS_ACC3_ID",
        offs_prefix: "INS_ACC3OFFS_",
        scal_prefix: "INS_ACC3SCAL_",
        caltemp: "INS_ACC3_CALTEMP",
    },
];

/// Le IMU che la procedura calibra e verifica.
const VERIFIED_IMUS: usize = 2;

/// I nomi degli assi dopo i prefissi di `AccelSlot`.
pub const AXES: [&str; 3] = ["X", "Y", "Z"];

/// Il vettore `prefix` X, Y, Z; `Err` con il nome del primo che manca.
pub fn read_vector(p: &dyn ParamLookup, prefix: &str) -> Result<[f32; 3], String> {
    let mut v = [0.0; 3];
    for (slot, axis) in v.iter_mut().zip(AXES) {
        let name = format!("{prefix}{axis}");
        *slot = p.value(&name).ok_or(name)?;
    }
    Ok(v)
}

/// I parametri della calibrazione dell'IMU `imu` (0 o 1). `None` se manca
/// uno degli offset o delle scale, o per ogni altra IMU. I valori sono
/// quelli della scheda, anche non finiti: i confronti li danno fuori
/// limite.
pub fn read_accel_params(p: &dyn ParamLookup, imu: usize) -> Option<AccelParams> {
    if imu >= VERIFIED_IMUS {
        return None;
    }
    let slot = ACCEL_SLOTS.get(imu)?;
    Some(AccelParams {
        offs: read_vector(p, slot.offs_prefix).ok()?,
        scal: read_vector(p, slot.scal_prefix).ok()?,
        caltemp: p.value(slot.caltemp),
    })
}

/// Vero se ogni |offset| è al massimo un g (`GRAVITY_MSS`, compreso). Il
/// firmware scarta una calibrazione con `fabsf(offset) > GRAVITY_MSS`
/// (`accept_result` in `libraries/AP_AccelCal/AccelCalibrator.cpp`, master
/// 4.8.0-dev, letto il 01/12/2026; uguale in Copter-4.7.3). Qui NaN è fuori
/// limite, anche se quel confronto del firmware lo lascerebbe passare.
pub fn offsets_within_firmware(offs: [f32; 3]) -> bool {
    offs.iter().all(|o| o.abs() <= GRAVITY_MSS)
}

/// Vero se ogni scala sta fra `SCALE_MIN` e `SCALE_MAX`, estremi compresi,
/// come in `accept_result` (vedi `SCALE_MIN`). Un valore non finito è fuori.
pub fn scales_within_firmware(scal: [f32; 3]) -> bool {
    scal.iter().all(|s| (SCALE_MIN..=SCALE_MAX).contains(s))
}

/// Vero se ogni componente sta nell'intervallo dei metadati, estremi
/// compresi: per `INS_ACCOFFS_*` e `INS_ACC2OFFS_*` è (−3,5, 3,5) m/s². È
/// l'intervallo documentato del parametro: il firmware non lo applica alla
/// calibrazione (`accept_result` ammette un g).
pub fn within_range(v: [f32; 3], range: (f64, f64)) -> bool {
    let (low, high) = range;
    v.iter().all(|&x| (low..=high).contains(&f64::from(x)))
}

/// Che cosa dice `INS_ACCn_CALTEMP`. Dice solo se la scheda ha registrato
/// una temperatura di calibrazione: **non dice che la calibrazione è buona,
/// né che manca.** Una calibrazione buona fatta prima che esistesse il
/// parametro, o offset ripristinati senza di lui, lasciano −300; una scheda
/// con la temperatura registrata può dire «3D Accel calibration needed»
/// (sensore cambiato, offset caricati da un file).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum CaltempRecord {
    /// Temperatura registrata, in °C: il firmware la scrive quando una
    /// calibrazione riesce (`_acal_save_calibrations`, `get_temperature(i)`).
    Recorded(f32),
    /// −300 (`CALTEMP_UNSET`): il valore di fabbrica, riscritto anche per
    /// un'IMU la cui calibrazione non è riuscita.
    NotRecorded,
    /// Parametro assente, o un valore che non è una temperatura (NaN, ±∞).
    Unread,
}

impl CaltempRecord {
    /// Dal parametro letto (`AccelParams::caltemp`).
    pub fn from_param(caltemp: Option<f32>) -> CaltempRecord {
        match caltemp {
            Some(t) if t == CALTEMP_UNSET => CaltempRecord::NotRecorded,
            Some(t) if t.is_finite() => CaltempRecord::Recorded(t),
            _ => CaltempRecord::Unread,
        }
    }

    /// La frase per la tabella.
    pub fn sentence(self) -> String {
        match self {
            CaltempRecord::Recorded(t) => {
                format!("Temperatura di calibrazione registrata: {} °C.", it_num(t))
            }
            CaltempRecord::NotRecorded => {
                "Temperatura di calibrazione non registrata (−300).".to_string()
            }
            CaltempRecord::Unread => "Temperatura di calibrazione non letta.".to_string(),
        }
    }
}

/// Vero se `x` è nullo per il firmware: `is_zero(float)` vuole
/// |x| < `FLT_EPSILON` (`libraries/AP_Math/ftype.h`, master 4.8.0-dev,
/// letto il 01/12/2026; uguale in Copter-4.7.3). NaN non è zero.
fn is_zero_f32(x: f32) -> bool {
    x.abs() < f32::EPSILON
}

/// Vero se il vettore è nullo per il firmware: `Vector3<float>::is_zero`
/// vuole ogni componente nulla per `is_zero_f32`
/// (`libraries/AP_Math/vector3.h`, master 4.8.0-dev, letto il 01/12/2026;
/// uguale in Copter-4.7.3).
fn is_zero_like_firmware(v: [f32; 3]) -> bool {
    v.iter().all(|&x| is_zero_f32(x))
}

/// Vero se `x` vale 1 per il firmware: `is_equal(x, 1.0f)`, cioè
/// |x − 1| < `FLT_EPSILON` (`libraries/AP_Math/AP_Math.cpp`, master
/// 4.8.0-dev, letto il 01/12/2026).
fn is_one_like_firmware(x: f32) -> bool {
    (x - 1.0).abs() < f32::EPSILON
}

/// L'etichetta del controllo parziale dai parametri.
pub const PARTIAL_CHECK_LABEL: &str = "Controllo parziale dai parametri: l'ID del sensore riconosciuto all'avvio non si legge dai parametri.";

/// Un problema trovato dal controllo parziale. `imu` è lo slot, da 0; nelle
/// frasi è numerato da 1.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ParamFinding {
    /// Nessuno slot ha un ID: nessun accelerometro risulta trovato.
    NoSensorId,
    /// Slot usato con offset nulli.
    ZeroOffsets { imu: u8 },
    /// Slot usato con scale nulle.
    ZeroScales { imu: u8 },
    /// Slot inutilizzato (dopo uno slot senza ID) con un ID.
    UnusedSlotId { imu: u8 },
    /// Slot inutilizzato con offset non nulli.
    UnusedSlotOffsets { imu: u8 },
    /// Slot inutilizzato con una scala che non è né 0 né 1.
    UnusedSlotScales { imu: u8 },
}

impl ParamFinding {
    /// La frase per il pilota.
    pub fn sentence(self) -> String {
        match self {
            ParamFinding::NoSensorId => {
                "Nessun ID di accelerometro nei parametri letti.".to_string()
            }
            ParamFinding::ZeroOffsets { imu } => format!(
                "IMU {}: offset tutti nulli, come senza calibrazione.",
                imu + 1
            ),
            ParamFinding::ZeroScales { imu } => format!(
                "IMU {}: scale tutte nulle, come senza calibrazione.",
                imu + 1
            ),
            ParamFinding::UnusedSlotId { imu } => {
                format!("IMU {}: slot inutilizzato con un ID di sensore.", imu + 1)
            }
            ParamFinding::UnusedSlotOffsets { imu } => {
                format!("IMU {}: slot inutilizzato con degli offset.", imu + 1)
            }
            ParamFinding::UnusedSlotScales { imu } => {
                format!("IMU {}: slot inutilizzato con delle scale.", imu + 1)
            }
        }
    }
}

/// L'esito del controllo parziale dai parametri (`COMPUTED_SOURCE`,
/// `PARTIAL_CHECK_LABEL`). Nessun valore dice che la calibrazione è buona:
/// il migliore dice solo che nei parametri letti non c'è niente che la
/// scheda rifiuterebbe.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PartialCheck {
    /// Manca il parametro `missing`: il controllo non si fa.
    Unread { missing: String },
    /// I problemi trovati, nell'ordine degli slot.
    Findings(Vec<ParamFinding>),
    /// Nessun problema nei parametri letti. Solo la scheda dà il verdetto.
    NoFindingInReadParams,
}

impl PartialCheck {
    /// Le frasi per il pilota, una per riga.
    pub fn sentences(&self) -> Vec<String> {
        match self {
            PartialCheck::Unread { missing } => {
                vec![format!(
                    "Controllo parziale non fatto: {missing} non letto."
                )]
            }
            PartialCheck::Findings(f) => f.iter().map(|f| f.sentence()).collect(),
            PartialCheck::NoFindingInReadParams => vec![
                "Nessun problema nei parametri letti. Solo la scheda dà il verdetto (PreArm)."
                    .to_string(),
            ],
        }
    }
}

/// La parte di `accel_calibrated_ok_all` che si legge dai parametri
/// (`libraries/AP_InertialSensor/AP_InertialSensor.cpp`, master 4.8.0-dev,
/// 70526ecd, letto il 01/12/2026; uguale in Copter-4.7.3). È il criterio
/// con cui la scheda dà «3D Accel calibration needed», salvo `_accel_id_ok`
/// (l'ID salvato contro quello trovato all'avvio), che dai parametri non si
/// vede: questo calcolo non sostituisce il PreArm.
///
/// - Gli slot usati sono i primi con `INS_ACCn_ID` ≠ 0: `register_accel`
///   riempie gli slot in ordine e scrive in RAM l'ID trovato (`set`, non
///   `save`), e `_start_backends` porta a 0 in RAM l'ID degli slot
///   inutilizzati; una lettura PARAM rimanda il valore in RAM.
/// - Per uno slot usato: offset e scale non nulli (`is_zero`).
/// - Per uno slot inutilizzato: ID 0 («missing accel»), offset nulli, ogni
///   scala nulla o uguale a 1 (`is_equal(.., 1.0f)`).
///
/// Ogni ID, offset e scala dei tre slot va letto: uno che manca dà
/// `Unread`. La temperatura non entra.
pub fn partial_param_check(p: &dyn ParamLookup) -> PartialCheck {
    let mut slots = Vec::with_capacity(ACCEL_SLOTS.len());
    for slot in ACCEL_SLOTS {
        let read = || -> Result<(f32, [f32; 3], [f32; 3]), String> {
            let id = p.value(slot.id).ok_or_else(|| slot.id.to_string())?;
            Ok((
                id,
                read_vector(p, slot.offs_prefix)?,
                read_vector(p, slot.scal_prefix)?,
            ))
        };
        match read() {
            Ok(slot) => slots.push(slot),
            Err(missing) => return PartialCheck::Unread { missing },
        }
    }
    let used = slots.iter().take_while(|(id, _, _)| *id != 0.0).count();
    let mut findings = Vec::new();
    if used == 0 {
        findings.push(ParamFinding::NoSensorId);
    }
    for (imu, (id, offs, scal)) in (0u8..).zip(slots.iter().copied()) {
        if usize::from(imu) < used {
            if is_zero_like_firmware(offs) {
                findings.push(ParamFinding::ZeroOffsets { imu });
            }
            if is_zero_like_firmware(scal) {
                findings.push(ParamFinding::ZeroScales { imu });
            }
        } else {
            if !is_zero_like_firmware(offs) {
                findings.push(ParamFinding::UnusedSlotOffsets { imu });
            }
            let scaled = scal
                .iter()
                .any(|&s| !is_zero_f32(s) && !is_one_like_firmware(s));
            if scaled {
                findings.push(ParamFinding::UnusedSlotScales { imu });
            }
            if id != 0.0 {
                findings.push(ParamFinding::UnusedSlotId { imu });
            }
        }
    }
    if findings.is_empty() {
        PartialCheck::NoFindingInReadParams
    } else {
        PartialCheck::Findings(findings)
    }
}

/// La differenza fra due IMU con la formula dell'armamento, in m/s²: la
/// lunghezza di `a2 − a1` con la Z dimezzata (`accels_consistent` in
/// `libraries/AP_InertialSensor/AP_InertialSensor.cpp`, master 4.8.0-dev,
/// letto il 01/12/2026; uguale in Copter-4.7.3).
///
/// Il firmware confronta ogni IMU con quella primaria, su accelerazioni già
/// calibrate, e triplica la soglia dalla terza IMU in poi. Con due IMU la
/// primaria non cambia il numero: la formula è simmetrica. Un'IMU con
/// `INS_USEn` = 0 non si confronta (`use_accel`), e con un solo
/// accelerometro il controllo passa sempre. Questo numero è istantaneo, su
/// campioni interi in mG a 25 Hz; quello della scheda vuole 10 s di fila
/// (vedi `within_arming_threshold`).
pub fn arming_accel_difference(a1_ms2: V3, a2_ms2: V3) -> f64 {
    let [x, y, z] = sub(a2_ms2, a1_ms2);
    norm([x, y, z * 0.5])
}

/// Vero se la differenza è entro `ARMING_ACCTHRESH` (m/s², predefinito
/// 0,75, da 0,25 a 3): il firmware dà «Accels inconsistent» con
/// `vec_diff.length() > threshold`, e vuole la coerenza per 10 s di fila
/// (`CONSISTENCY_HOLD_MS`). Il confronto di G-Controller è istantaneo: sulla
/// pagina sta accanto ai 10 s della scheda. Falso per NaN.
pub fn within_arming_threshold(difference: f64, threshold: f64) -> bool {
    difference <= threshold
}

/// Le tolleranze della verifica delle pose dopo la calibrazione.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VerifyTolerance {
    /// Angolo massimo dalla gravità attesa, in gradi.
    pub angle_deg: f64,
    /// Scarto massimo del modulo da 1000 mG, in mG.
    pub norm_mg: f64,
}

/// Tolleranza della procedura (decisione 14 del piano), da tarare al banco:
/// 3° e 30 mG, estremi compresi. L'angolo misura anche la posa a mano e il
/// montaggio della FC nel telaio, non solo la calibrazione; il modulo
/// dipende solo da offset e scale. Non è un limite di ArduPilot.
pub const VERIFY: VerifyTolerance = VerifyTolerance {
    angle_deg: 3.0,
    norm_mg: 30.0,
};

/// Il modulo della gravità attesa, in mG.
const ONE_G_MG: f64 = 1000.0;

/// La verifica di una media nella posa `pose` (`COMPUTED_SOURCE`): l'angolo
/// dalla gravità attesa in gradi, lo scarto del modulo da 1000 mG in mG
/// (positivo se più lungo) e l'esito con `VERIFY`. `None` per una media
/// nulla o non finita, che non ha direzione.
///
/// Un esito vero dice che la lettura è giusta in questa posa, non che la
/// calibrazione nuova sia stata salvata: quello lo dice la scheda.
pub fn verify_reading(pose: AccelPose, mean_mg: V3) -> Option<(f64, f64, bool)> {
    if !mean_mg.iter().all(|c| c.is_finite()) {
        return None;
    }
    let angle = angle_deg(mean_mg, pose.expected_mg())?;
    let deviation = norm(mean_mg) - ONE_G_MG;
    let ok = angle <= VERIFY.angle_deg && deviation.abs() <= VERIFY.norm_mg;
    Some((angle, deviation, ok))
}

/// Per quanto la scheda vuole le IMU coerenti di fila prima di non dire più
/// «Accels inconsistent», in ms: `AP_ARMING_IMU_CONSISTENCY_CHECK_TIME_MS`
/// in `libraries/AP_Arming/AP_Arming.cpp` (master 4.8.0-dev, 70526ecd,
/// letto il 01/12/2026; in Copter-4.7.3 è il numero 10000 scritto nel
/// codice). `ins_accels_consistent` parte da `last_accel_pass_ms` = 0, lo
/// fissa alla prima verifica coerente e lo azzera a ogni disaccordo: dopo
/// l'avvio, con più di un accelerometro, il testo esce per 10 s anche con le
/// IMU d'accordo.
pub const CONSISTENCY_HOLD_MS: u64 = 10_000;

/// I testi PreArm della scheda sugli accelerometri: quello che dice la
/// scheda, il verdetto, non un calcolo. È l'unico elenco di questi testi:
/// `ACCEL_TRIGGERS` di `gc-app` (`calib_ui.rs`) lo usa.
///
/// Da `ins_checks` in `libraries/AP_Arming/AP_Arming.cpp` (master 4.8.0-dev,
/// 70526ecd, letto il 01/12/2026; uguale in Copter-4.7.3), con il prefisso
/// "PreArm: " o, durante l'armamento, "Arm: ". **Nessun testo ricevuto non
/// vuol dire «ok»**: per esempio
/// - `ins_checks` si ferma al primo controllo fallito, e prima di questi
///   vengono «Gyros not healthy», «Gyros not calibrated» e «Accels not
///   healthy», che li nascondono;
/// - con il bit INS di `ARMING_SKIPCHK` questi controlli non si fanno;
/// - i PreArm si mostrano ogni 30 s (`PREARM_DISPLAY_PERIOD` in
///   `AP_Arming::update`), e mai con l'opzione `DISABLE_PREARM_DISPLAY` di
///   `ARMING_OPTIONS`;
/// - `master` toglie il controllo della coerenza se
///   `AP_ARMING_IMU_CONSISTENCY_CHECK_TIME_MS` vale 0.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AccelPrearm {
    /// «3D Accel calibration needed»: `accel_calibrated_ok_all` falso (vedi
    /// `partial_param_check`).
    CalibrationNeeded,
    /// «Accels calibrated requires reboot»: calibrazione salvata, serve il
    /// riavvio.
    RequiresReboot,
    /// «Accels inconsistent»: le IMU non sono coerenti da 10 s di fila (vedi
    /// `CONSISTENCY_HOLD_MS`), anche subito dopo l'avvio.
    Inconsistent,
}

impl AccelPrearm {
    pub const ALL: [AccelPrearm; 3] = [
        AccelPrearm::CalibrationNeeded,
        AccelPrearm::RequiresReboot,
        AccelPrearm::Inconsistent,
    ];

    /// Il testo del firmware, senza prefisso.
    pub const fn firmware_text(self) -> &'static str {
        match self {
            AccelPrearm::CalibrationNeeded => "3D Accel calibration needed",
            AccelPrearm::RequiresReboot => "Accels calibrated requires reboot",
            AccelPrearm::Inconsistent => "Accels inconsistent",
        }
    }

    /// Il testo di uno STATUSTEXT; `None` per ogni altro testo. La regola è
    /// quella di `need` in `gc-app`: il testo contiene la frase del
    /// firmware.
    pub fn from_statustext(text: &str) -> Option<AccelPrearm> {
        Self::ALL
            .into_iter()
            .find(|p| text.contains(p.firmware_text()))
    }

    /// La frase per il pilota: quello che ha detto la scheda.
    pub fn sentence(self) -> &'static str {
        match self {
            AccelPrearm::CalibrationNeeded => {
                "La scheda segnala \"3D Accel calibration needed\": chiede la calibrazione degli accelerometri."
            }
            AccelPrearm::RequiresReboot => {
                "La scheda segnala \"Accels calibrated requires reboot\": chiede un riavvio per usare la nuova calibrazione."
            }
            AccelPrearm::Inconsistent => {
                "La scheda segnala \"Accels inconsistent\"; nei primi 10 s dopo l'avvio lo segnala comunque."
            }
        }
    }
}

/// Un PreArm sugli accelerometri ricevuto dalla scheda, con l'istante.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PrearmHeard {
    pub text: AccelPrearm,
    /// Il tempo della scheda dall'avvio, in ms, quando è arrivato il testo
    /// (il `time_boot_ms` dell'ultimo messaggio della scheda); `None` se non
    /// si sa.
    pub board_ms: Option<u64>,
}

impl PrearmHeard {
    /// Per «Accels inconsistent»: vero se è arrivato nei primi 10 s dopo
    /// l'avvio (`CONSISTENCY_HOLD_MS`), quando la scheda lo segnala
    /// comunque. Falso non vuol dire che il disaccordo sia vero: la finestra
    /// parte dalla prima verifica coerente, che viene dopo l'avvio, e
    /// riparte dopo ogni disaccordo. `None` per gli altri testi o senza
    /// tempo.
    pub fn in_first_10_s(&self) -> Option<bool> {
        if self.text != AccelPrearm::Inconsistent {
            return None;
        }
        self.board_ms.map(|t| t < CONSISTENCY_HOLD_MS)
    }
}

#[cfg(test)]
mod tests {
    use std::collections::HashMap;

    use super::*;
    use crate::params::meta::MetaDb;

    type Imu = ([f32; 3], [f32; 3], f32);

    /// Gli ID di due sensori realistici (SPI, due bus).
    const ID_1: f32 = 3_866_634.0;
    const ID_2: f32 = 5_898_506.0;

    /// I parametri di una scheda con due IMU usate e il terzo slot vuoto,
    /// come li rilegge G-Controller dopo l'avvio.
    fn board(imu0: Imu, imu1: Imu) -> HashMap<String, f32> {
        let mut p = HashMap::new();
        let unused: Imu = ([0.0; 3], [1.0; 3], -300.0);
        for (prefix, id_name, id, caltemp, (offs, scal, temp)) in [
            ("INS_ACC", "INS_ACC_ID", ID_1, "INS_ACC1_CALTEMP", imu0),
            ("INS_ACC2", "INS_ACC2_ID", ID_2, "INS_ACC2_CALTEMP", imu1),
            ("INS_ACC3", "INS_ACC3_ID", 0.0, "INS_ACC3_CALTEMP", unused),
        ] {
            for (i, axis) in ["X", "Y", "Z"].into_iter().enumerate() {
                p.insert(format!("{prefix}OFFS_{axis}"), offs[i]);
                p.insert(format!("{prefix}SCAL_{axis}"), scal[i]);
            }
            p.insert(id_name.to_string(), id);
            p.insert(caltemp.to_string(), temp);
        }
        p
    }

    /// Una scheda con i valori predefiniti, come appena installata.
    fn baseline() -> HashMap<String, f32> {
        board(([0.0; 3], [1.0; 3], -300.0), ([0.0; 3], [1.0; 3], -300.0))
    }

    /// Una calibrazione realistica di due IMU (ICM-45686 e LSM6DSV16X).
    fn calibrated_board() -> HashMap<String, f32> {
        board(
            ([0.112, -0.087, 0.245], [0.9983, 1.0021, 0.9964], 38.4),
            ([-0.054, 0.131, -0.297], [1.0012, 0.9978, 1.0047], 41.2),
        )
    }

    fn set3(p: &mut HashMap<String, f32>, prefix: &str, v: [f32; 3]) {
        for (i, axis) in ["X", "Y", "Z"].into_iter().enumerate() {
            p.insert(format!("{prefix}{axis}"), v[i]);
        }
    }

    #[test]
    fn reads_the_parameters_of_both_imus() {
        let p = calibrated_board();
        let a = read_accel_params(&p, 0).unwrap();
        assert_eq!(a.offs, [0.112, -0.087, 0.245]);
        assert_eq!(a.scal, [0.9983, 1.0021, 0.9964]);
        assert_eq!(a.caltemp, Some(38.4));
        let b = read_accel_params(&p, 1).unwrap();
        assert_eq!(b.offs, [-0.054, 0.131, -0.297]);
        assert_eq!(b.scal, [1.0012, 0.9978, 1.0047]);
        assert_eq!(b.caltemp, Some(41.2));
    }

    #[test]
    fn a_missing_offset_or_scale_is_not_read() {
        for name in ["INS_ACCOFFS_Y", "INS_ACCSCAL_Z"] {
            let mut p = calibrated_board();
            p.remove(name);
            assert_eq!(read_accel_params(&p, 0), None, "{name}");
            assert!(read_accel_params(&p, 1).is_some(), "{name}");
        }
        let mut p = calibrated_board();
        p.remove("INS_ACC2OFFS_X");
        assert_eq!(read_accel_params(&p, 1), None);
    }

    #[test]
    fn a_missing_caltemp_leaves_the_offsets() {
        let mut p = calibrated_board();
        p.remove("INS_ACC1_CALTEMP");
        let a = read_accel_params(&p, 0).unwrap();
        assert_eq!(a.caltemp, None);
        assert_eq!(a.offs, [0.112, -0.087, 0.245]);
    }

    #[test]
    fn only_two_imus_are_read() {
        assert_eq!(read_accel_params(&calibrated_board(), 2), None);
    }

    #[test]
    fn baseline_is_never_calibrated() {
        let p = baseline();
        for imu in 0..2 {
            let a = read_accel_params(&p, imu).unwrap();
            assert!(offsets_within_firmware(a.offs));
            assert!(scales_within_firmware(a.scal));
            assert!(within_range(a.offs, (-3.5, 3.5)));
            assert_eq!(
                CaltempRecord::from_param(a.caltemp),
                CaltempRecord::NotRecorded
            );
        }
        assert_eq!(
            partial_param_check(&p),
            PartialCheck::Findings(vec![
                ParamFinding::ZeroOffsets { imu: 0 },
                ParamFinding::ZeroOffsets { imu: 1 },
            ])
        );
    }

    #[test]
    fn a_calibrated_board_passes_every_limit() {
        let p = calibrated_board();
        for imu in 0..2 {
            let a = read_accel_params(&p, imu).unwrap();
            assert!(offsets_within_firmware(a.offs));
            assert!(scales_within_firmware(a.scal));
            assert!(within_range(a.offs, (-3.5, 3.5)));
            assert!(matches!(
                CaltempRecord::from_param(a.caltemp),
                CaltempRecord::Recorded(_)
            ));
        }
        assert_eq!(partial_param_check(&p), PartialCheck::NoFindingInReadParams);
    }

    #[test]
    fn caltemp_record_on_both_sides_of_the_factory_value() {
        use CaltempRecord::*;
        let above = f32::from_bits(CALTEMP_UNSET.to_bits() - 1);
        let below = f32::from_bits(CALTEMP_UNSET.to_bits() + 1);
        assert_eq!(CaltempRecord::from_param(Some(-300.0)), NotRecorded);
        assert_eq!(CaltempRecord::from_param(Some(above)), Recorded(above));
        assert_eq!(CaltempRecord::from_param(Some(below)), Recorded(below));
        assert_eq!(CaltempRecord::from_param(Some(21.0)), Recorded(21.0));
        assert_eq!(CaltempRecord::from_param(None), Unread);
        assert_eq!(CaltempRecord::from_param(Some(f32::NAN)), Unread);
    }

    #[test]
    fn caltemp_sentences_never_say_never_calibrated() {
        assert_eq!(
            CaltempRecord::NotRecorded.sentence(),
            "Temperatura di calibrazione non registrata (−300)."
        );
        assert_eq!(
            CaltempRecord::Recorded(38.4).sentence(),
            "Temperatura di calibrazione registrata: 38,4 °C."
        );
        assert_eq!(
            CaltempRecord::Unread.sentence(),
            "Temperatura di calibrazione non letta."
        );
        for r in [
            CaltempRecord::NotRecorded,
            CaltempRecord::Recorded(20.0),
            CaltempRecord::Unread,
        ] {
            assert!(!r.sentence().contains("mai calibrat"), "{r:?}");
        }
    }

    /// I due casi in cui la temperatura registrata e il controllo parziale
    /// dicono cose opposte: nessuno dei due è il verdetto.
    #[test]
    fn caltemp_and_partial_check_can_disagree() {
        // CALTEMP registrata, offset nulli (per esempio caricati da un file).
        let mut p = calibrated_board();
        set3(&mut p, "INS_ACCOFFS_", [0.0; 3]);
        let a = read_accel_params(&p, 0).unwrap();
        assert!(matches!(
            CaltempRecord::from_param(a.caltemp),
            CaltempRecord::Recorded(_)
        ));
        assert_eq!(
            partial_param_check(&p),
            PartialCheck::Findings(vec![ParamFinding::ZeroOffsets { imu: 0 }])
        );
        // CALTEMP −300 con offset validi (calibrazione fatta prima di CALTEMP).
        let mut p = calibrated_board();
        p.insert("INS_ACC1_CALTEMP".into(), -300.0);
        let a = read_accel_params(&p, 0).unwrap();
        assert_eq!(
            CaltempRecord::from_param(a.caltemp),
            CaltempRecord::NotRecorded
        );
        assert_eq!(partial_param_check(&p), PartialCheck::NoFindingInReadParams);
    }

    #[test]
    fn partial_check_says_what_it_is() {
        assert!(PARTIAL_CHECK_LABEL.starts_with("Controllo parziale dai parametri"));
        assert!(PARTIAL_CHECK_LABEL.contains("non si legge dai parametri"));
        let s = PartialCheck::NoFindingInReadParams.sentences();
        assert_eq!(
            s,
            ["Nessun problema nei parametri letti. Solo la scheda dà il verdetto (PreArm)."]
        );
    }

    #[test]
    fn partial_check_with_a_missing_parameter_is_unread() {
        for name in [
            "INS_ACC3_ID",
            "INS_ACC2SCAL_Y",
            "INS_ACC3OFFS_Z",
            "INS_ACC_ID",
        ] {
            let mut p = calibrated_board();
            p.remove(name);
            assert_eq!(
                partial_param_check(&p),
                PartialCheck::Unread {
                    missing: name.to_string()
                },
                "{name}"
            );
        }
        let unread = PartialCheck::Unread {
            missing: "INS_ACC3_ID".into(),
        };
        assert_eq!(
            unread.sentences(),
            ["Controllo parziale non fatto: INS_ACC3_ID non letto."]
        );
        // La temperatura non entra nel controllo.
        let mut p = calibrated_board();
        p.remove("INS_ACC1_CALTEMP");
        assert_eq!(partial_param_check(&p), PartialCheck::NoFindingInReadParams);
    }

    #[test]
    fn partial_check_zero_scales_of_a_used_slot() {
        let mut p = calibrated_board();
        set3(&mut p, "INS_ACC2SCAL_", [0.0; 3]);
        assert_eq!(
            partial_param_check(&p),
            PartialCheck::Findings(vec![ParamFinding::ZeroScales { imu: 1 }])
        );
    }

    #[test]
    fn partial_check_on_both_sides_of_the_epsilon() {
        // Il firmware conta come zero ogni componente sotto FLT_EPSILON.
        let below = f32::from_bits(f32::EPSILON.to_bits() - 1);
        let mut p = calibrated_board();
        set3(&mut p, "INS_ACCOFFS_", [below, -below, below]);
        assert_eq!(
            partial_param_check(&p),
            PartialCheck::Findings(vec![ParamFinding::ZeroOffsets { imu: 0 }])
        );
        set3(&mut p, "INS_ACCOFFS_", [0.0, f32::EPSILON, 0.0]);
        assert_eq!(partial_param_check(&p), PartialCheck::NoFindingInReadParams);
        set3(&mut p, "INS_ACCSCAL_", [below; 3]);
        assert_eq!(
            partial_param_check(&p),
            PartialCheck::Findings(vec![ParamFinding::ZeroScales { imu: 0 }])
        );
        set3(&mut p, "INS_ACCSCAL_", [f32::EPSILON, 0.0, 0.0]);
        assert_eq!(partial_param_check(&p), PartialCheck::NoFindingInReadParams);
    }

    #[test]
    fn partial_check_offsets_of_the_unused_slot() {
        let below = f32::from_bits(f32::EPSILON.to_bits() - 1);
        let mut p = calibrated_board();
        set3(&mut p, "INS_ACC3OFFS_", [0.0, below, 0.0]);
        assert_eq!(partial_param_check(&p), PartialCheck::NoFindingInReadParams);
        set3(&mut p, "INS_ACC3OFFS_", [0.0, f32::EPSILON, 0.0]);
        assert_eq!(
            partial_param_check(&p),
            PartialCheck::Findings(vec![ParamFinding::UnusedSlotOffsets { imu: 2 }])
        );
    }

    #[test]
    fn partial_check_scales_of_the_unused_slot_on_both_sides_of_one() {
        // `is_equal(s, 1.0f)`: |s − 1| < FLT_EPSILON. Sotto 1 il passo di un
        // f32 è EPSILON/2, sopra è EPSILON.
        let just_below_one = f32::from_bits(1.0f32.to_bits() - 1);
        let just_above_one = f32::from_bits(1.0f32.to_bits() + 1);
        for (scale, want) in [
            (1.0, true),
            (0.0, true),
            (just_below_one, true),
            (just_above_one, false),
            (0.5, false),
        ] {
            let mut p = calibrated_board();
            set3(&mut p, "INS_ACC3SCAL_", [1.0, scale, 1.0]);
            let got = partial_param_check(&p) == PartialCheck::NoFindingInReadParams;
            assert_eq!(got, want, "{scale}");
        }
        let mut p = calibrated_board();
        set3(&mut p, "INS_ACC3SCAL_", [1.0, 0.0, 0.5]);
        assert_eq!(
            partial_param_check(&p),
            PartialCheck::Findings(vec![ParamFinding::UnusedSlotScales { imu: 2 }])
        );
    }

    #[test]
    fn partial_check_id_after_an_empty_slot() {
        // Lo slot 2 vuoto e il 3 con un ID: il firmware riempie gli slot in
        // ordine, quindi l'IMU 2 è inutilizzata e ha ancora la calibrazione.
        let mut p = calibrated_board();
        p.insert("INS_ACC2_ID".into(), 0.0);
        p.insert("INS_ACC3_ID".into(), ID_2);
        assert_eq!(
            partial_param_check(&p),
            PartialCheck::Findings(vec![
                ParamFinding::UnusedSlotOffsets { imu: 1 },
                ParamFinding::UnusedSlotScales { imu: 1 },
                ParamFinding::UnusedSlotId { imu: 2 },
            ])
        );
    }

    #[test]
    fn partial_check_without_any_sensor_id() {
        let mut p = calibrated_board();
        p.insert("INS_ACC_ID".into(), 0.0);
        p.insert("INS_ACC2_ID".into(), 0.0);
        let PartialCheck::Findings(f) = partial_param_check(&p) else {
            panic!("servono dei problemi");
        };
        assert_eq!(f[0], ParamFinding::NoSensorId);
    }

    #[test]
    fn finding_sentences_are_whole_italian_sentences() {
        let all = [
            ParamFinding::NoSensorId,
            ParamFinding::ZeroOffsets { imu: 0 },
            ParamFinding::ZeroScales { imu: 1 },
            ParamFinding::UnusedSlotId { imu: 2 },
            ParamFinding::UnusedSlotOffsets { imu: 2 },
            ParamFinding::UnusedSlotScales { imu: 2 },
        ];
        for f in all {
            let s = f.sentence();
            assert!(s.ends_with('.'), "{s}");
            assert!(s.starts_with(char::is_uppercase), "{s}");
        }
        assert_eq!(
            ParamFinding::ZeroOffsets { imu: 0 }.sentence(),
            "IMU 1: offset tutti nulli, come senza calibrazione."
        );
    }

    #[test]
    fn firmware_limits() {
        assert!(!offsets_within_firmware([9.9, 0.0, 0.0]));
        assert!(!scales_within_firmware([0.79, 1.0, 1.0]));
        assert!(scales_within_firmware([1.2, 1.0, 0.8]));
    }

    #[test]
    fn offset_limit_on_both_sides() {
        assert!(offsets_within_firmware([GRAVITY_MSS, -GRAVITY_MSS, 0.0]));
        let over = f32::from_bits(GRAVITY_MSS.to_bits() + 1);
        assert!(!offsets_within_firmware([0.0, over, 0.0]));
        assert!(!offsets_within_firmware([0.0, 0.0, -over]));
        assert!(!offsets_within_firmware([f32::NAN, 0.0, 0.0]));
        assert!(!offsets_within_firmware([f32::INFINITY, 0.0, 0.0]));
    }

    #[test]
    fn scale_limits_on_both_sides() {
        let below = f32::from_bits(SCALE_MIN.to_bits() - 1);
        let above = f32::from_bits(SCALE_MAX.to_bits() + 1);
        assert!(scales_within_firmware([SCALE_MIN, SCALE_MAX, 1.0]));
        assert!(!scales_within_firmware([1.0, below, 1.0]));
        assert!(!scales_within_firmware([1.0, 1.0, above]));
        assert!(!scales_within_firmware([1.0, f32::NAN, 1.0]));
        assert!(!scales_within_firmware([0.0, 1.0, 1.0]));
    }

    #[test]
    fn meta_range_of_the_offsets() {
        let meta = MetaDb::embedded();
        for name in ["INS_ACCOFFS_X", "INS_ACC2OFFS_Z"] {
            let range = meta.get(name).and_then(|m| m.range);
            assert_eq!(range, Some((-3.5, 3.5)), "{name}");
        }
        assert!(!within_range([3.6, 0., 0.], (-3.5, 3.5)));
    }

    #[test]
    fn meta_range_on_both_sides() {
        assert!(within_range([3.5, -3.5, 0.0], (-3.5, 3.5)));
        assert!(!within_range([0.0, -3.51, 0.0], (-3.5, 3.5)));
        assert!(!within_range([0.0, 0.0, 3.51], (-3.5, 3.5)));
        assert!(!within_range([f32::NAN, 0.0, 0.0], (-3.5, 3.5)));
    }

    #[test]
    fn arming_formula() {
        let a1 = [0.0, 0.0, -9.80665];
        let a2 = [0.3, 0.4, -8.80665];
        let d = arming_accel_difference(a1, a2);
        // 0,7071: √(0,09 + 0,16 + 0,25) = 1/√2.
        assert!((d - std::f64::consts::FRAC_1_SQRT_2).abs() < 1e-4, "{d}");
        // ARMING_ACCTHRESH predefinito: 0,75 m/s².
        assert!(within_arming_threshold(d, 0.75));
        let d = arming_accel_difference(a1, [0.5, 0.4, -8.80665]);
        assert!((d - 0.8124).abs() < 1e-4, "{d}");
        assert!(!within_arming_threshold(d, 0.75));
    }

    #[test]
    fn arming_formula_halves_only_z() {
        let d = arming_accel_difference([0.0; 3], [0.0, 0.0, 1.0]);
        assert!((d - 0.5).abs() < 1e-12, "{d}");
        let d = arming_accel_difference([0.0; 3], [1.0, 0.0, 0.0]);
        assert!((d - 1.0).abs() < 1e-12, "{d}");
        let d = arming_accel_difference([1.0, 0.0, 0.0], [0.0; 3]);
        assert!((d - 1.0).abs() < 1e-12, "{d}");
    }

    #[test]
    fn arming_threshold_on_both_sides() {
        assert!(within_arming_threshold(0.75, 0.75));
        assert!(!within_arming_threshold(0.750_001, 0.75));
        assert!(!within_arming_threshold(f64::NAN, 0.75));
    }

    #[test]
    fn verify_tolerance_is_the_procedure_choice() {
        assert_eq!(VERIFY.angle_deg, 3.0);
        assert_eq!(VERIFY.norm_mg, 30.0);
    }

    #[test]
    fn verify_reading() {
        let (angle, dev, ok) =
            super::verify_reading(AccelPose::NoseUp, [1000.0, 0.0, 20.0]).unwrap();
        assert!((angle - 1.146).abs() < 0.01, "{angle}");
        assert!(dev.abs() < 0.3, "{dev}");
        assert!(ok);
        let (angle, _, ok) = super::verify_reading(AccelPose::NoseUp, [1000.0, 0.0, 60.0]).unwrap();
        assert!((angle - 3.43).abs() < 0.01, "{angle}");
        assert!(!ok);
        let (angle, dev, ok) =
            super::verify_reading(AccelPose::NoseUp, [1040.0, 0.0, 0.0]).unwrap();
        assert_eq!(angle, 0.0);
        assert!((dev - 40.0).abs() < 1e-9, "{dev}");
        assert!(!ok);
    }

    /// 1000 mG con direzione `base` inclinati di `deg` gradi verso `toward`
    /// (assi unitari perpendicolari).
    fn tilted(base: V3, toward: V3, deg: f64) -> V3 {
        let (s, c) = deg.to_radians().sin_cos();
        [
            1000.0 * (base[0] * c + toward[0] * s),
            1000.0 * (base[1] * c + toward[1] * s),
            1000.0 * (base[2] * c + toward[2] * s),
        ]
    }

    #[test]
    fn verify_angle_on_both_sides() {
        let down = [0.0, 0.0, -1.0];
        let forward = [1.0, 0.0, 0.0];
        let (_, _, ok) =
            super::verify_reading(AccelPose::Level, tilted(down, forward, 2.999)).unwrap();
        assert!(ok);
        let (_, _, ok) =
            super::verify_reading(AccelPose::Level, tilted(down, forward, 3.001)).unwrap();
        assert!(!ok);
    }

    #[test]
    fn verify_angle_on_both_sides_on_a_support_pose() {
        // Fianco sinistro giù: gravità orizzontale su Y, inclinata verso X.
        let right = [0.0, 1.0, 0.0];
        let forward = [1.0, 0.0, 0.0];
        let (angle, _, ok) =
            super::verify_reading(AccelPose::LeftDown, tilted(right, forward, 2.999)).unwrap();
        assert!((angle - 2.999).abs() < 1e-6, "{angle}");
        assert!(ok);
        let (_, _, ok) =
            super::verify_reading(AccelPose::LeftDown, tilted(right, forward, 3.001)).unwrap();
        assert!(!ok);
    }

    #[test]
    fn verify_norm_on_both_sides() {
        for (norm_mg, want) in [
            (1029.9, true),
            (1030.1, false),
            (970.1, true),
            (969.9, false),
        ] {
            let (_, dev, ok) = super::verify_reading(AccelPose::Back, [0.0, 0.0, norm_mg]).unwrap();
            assert_eq!(ok, want, "{norm_mg}");
            assert!((dev - (norm_mg - 1000.0)).abs() < 1e-9, "{dev}");
        }
    }

    #[test]
    fn verify_every_pose_on_its_own_axis() {
        for pose in AccelPose::ALL {
            let (angle, dev, ok) = super::verify_reading(pose, pose.expected_mg()).unwrap();
            assert_eq!((angle, dev, ok), (0.0, 0.0, true), "{pose:?}");
        }
        // La lettura di una posa vale niente per la posa opposta.
        let (angle, _, ok) =
            super::verify_reading(AccelPose::NoseDown, [1000.0, 0.0, 0.0]).unwrap();
        assert!((angle - 180.0).abs() < 1e-9);
        assert!(!ok);
    }

    #[test]
    fn verify_without_a_reading_is_none() {
        assert_eq!(super::verify_reading(AccelPose::Level, [0.0; 3]), None);
        assert_eq!(
            super::verify_reading(AccelPose::Level, [f64::NAN, 0.0, -1000.0]),
            None
        );
        assert_eq!(
            super::verify_reading(AccelPose::Level, [0.0, f64::INFINITY, -1000.0]),
            None
        );
    }

    #[test]
    fn prearm_texts_of_the_board() {
        use AccelPrearm::*;
        let cases = [
            (
                "PreArm: 3D Accel calibration needed",
                Some(CalibrationNeeded),
            ),
            ("Arm: 3D Accel calibration needed", Some(CalibrationNeeded)),
            (
                "PreArm: Accels calibrated requires reboot",
                Some(RequiresReboot),
            ),
            ("PreArm: Accels inconsistent", Some(Inconsistent)),
            ("Arm: Accels inconsistent", Some(Inconsistent)),
            (
                "PreArm: 3D Accel calibration needed\0\0\0",
                Some(CalibrationNeeded),
            ),
            ("PreArm: Compass not calibrated", None),
            ("PreArm: Gyros inconsistent", None),
            ("PreArm: Accels not healthy", None),
        ];
        for (text, want) in cases {
            assert_eq!(AccelPrearm::from_statustext(text), want, "{text:?}");
        }
    }

    #[test]
    fn prearm_sentences_say_what_the_board_said() {
        assert_eq!(
            AccelPrearm::Inconsistent.sentence(),
            "La scheda segnala \"Accels inconsistent\"; nei primi 10 s dopo l'avvio lo segnala comunque."
        );
        for p in AccelPrearm::ALL {
            let s = p.sentence();
            assert!(s.starts_with("La scheda segnala \""), "{s}");
            assert!(s.contains(p.firmware_text()), "{s}");
            assert!(s.ends_with('.'), "{s}");
        }
    }

    #[test]
    fn the_consistency_hold_is_ten_seconds() {
        assert_eq!(CONSISTENCY_HOLD_MS, 10_000);
    }

    #[test]
    fn inconsistent_inside_the_first_10_s() {
        let heard = |text, board_ms| PrearmHeard { text, board_ms };
        let inc = AccelPrearm::Inconsistent;
        assert_eq!(heard(inc, Some(9_999)).in_first_10_s(), Some(true));
        assert_eq!(heard(inc, Some(10_000)).in_first_10_s(), Some(false));
        assert_eq!(heard(inc, None).in_first_10_s(), None);
        // La finestra riguarda solo "Accels inconsistent".
        let cal = AccelPrearm::CalibrationNeeded;
        assert_eq!(heard(cal, Some(1_000)).in_first_10_s(), None);
    }
}
