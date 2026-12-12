//! Bussole: DEV_ID, maschera delle bussole da calibrare, soglie, rapporto della
//! calibrazione e cause di fallimento.
//!
//! La scheda monta ArduCopter V4.8.0-dev, una versione di sviluppo di
//! `master` (detto dal proprietario il 01/12/2026). Ogni regola del firmware
//! qui sotto è letta sul sorgente di ArduPilot `master` (4.8.0-dev) il
//! 01/12/2026, con il file da cui viene, e confrontata con il tag
//! Copter-4.7.3: dove le due versioni differiscono il commento lo dice. Il
//! codice segue `master` prima di tutto e resta corretto anche con la 4.7.3.
//! Le bussole si descrivono dai parametri letti, mai da valori scritti qui, e
//! un parametro che manca è un dato ignoto (`None`), mai un valore di
//! ripiego.
//!
//! Per i task 15 e 21: il crate `mavlink` 0.21 non conosce le rotazioni 41-43
//! (`ROTATION_PITCH_7`, `ROTATION_ROLL_45`, `ROTATION_ROLL_315`) né 101-102
//! (`ROTATION_CUSTOM_1`, `ROTATION_CUSTOM_2`) di
//! `libraries/AP_Math/rotations.h`, e un valore che non conosce in un campo
//! enum fa scartare l'intero messaggio (`ParserError::InvalidEnum`). Il
//! calibratore può proporre 42 e 43 (`auto_rotation_index`): il worker deve
//! leggere MAG_CAL_REPORT dal payload grezzo, senza il parser del crate, e
//! riempire `MagReport` con le rotazioni come `u8`. Le rotazioni
//! personalizzate 100-102 nel rapporto non arrivano: con una di quelle il
//! firmware non controlla l'orientamento (vedi `orientation_checked`).
//!
//! L'esito è quello della scheda (`board_sentence`, `judge`); quello che
//! calcola G-Controller sui numeri del rapporto è tenuto a parte, con la sua
//! provenienza (`COMPUTED_SOURCE`), e non cambia mai l'esito.

use mavlink::dialects::ardupilotmega::{MagCalStatus, MAG_CAL_REPORT_DATA};

use super::norm;
use crate::checks::ParamLookup;
use crate::text::it_num;

/// Il `DEV_ID` di un sensore scomposto nei suoi campi.
///
/// `DeviceStructure` in `libraries/AP_HAL/Device.h` (master 4.8.0-dev, letto
/// il 01/12/2026; uguale in Copter-4.7.3): tipo di bus a 3 bit, numero del
/// bus a 5 bit, indirizzo a 8 bit e tipo del chip a 8 bit, dal bit meno
/// significativo. Il byte più alto non si usa.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DevId {
    pub bus_type: u8,
    pub bus: u8,
    pub address: u8,
    pub devtype: u8,
}

/// Bit 0-2 tipo di bus, 3-7 bus, 8-15 indirizzo, 16-23 tipo del chip.
pub fn decode_dev_id(id: u32) -> DevId {
    let [low, address, devtype, _] = id.to_le_bytes();
    DevId {
        bus_type: low & 0x07,
        bus: low >> 3,
        address,
        devtype,
    }
}

/// Il nome del chip, solo per quello di bordo: `DEVTYPE_IST8310` = 0x0A in
/// `libraries/AP_Compass/AP_Compass_Backend.h` (master 4.8.0-dev, letto il
/// 01/12/2026; uguale in Copter-4.7.3). Vale solo su I2C e SPI (vedi
/// `describe_dev_id`).
pub fn chip_name(devtype: u8) -> Option<&'static str> {
    (devtype == 0x0A).then_some("IST8310")
}

/// Il nome del tipo di bus, da `enum BusType` di `libraries/AP_HAL/Device.h`
/// (master 4.8.0-dev, letto il 01/12/2026; uguale in Copter-4.7.3): 3 è
/// `BUS_TYPE_UAVCAN`, cioè DroneCAN.
pub fn bus_name(bus_type: u8) -> &'static str {
    match bus_type {
        1 => "I2C",
        2 => "SPI",
        3 => "DroneCAN",
        4 => "SITL",
        5 => "MSP",
        6 => "seriale",
        7 => "WSPI",
        _ => "sconosciuto",
    }
}

/// Per esempio "IST8310 · I2C bus 1 · 0x0E", oppure "tipo 0x0B · …" per un
/// chip senza nome. Il nome del chip si dà solo su I2C (1) e SPI (2): su
/// DroneCAN il tipo è il numero del sensore più uno (`make_bus_id` in
/// `AP_Compass_DroneCAN.cpp`, master 4.8.0-dev, letto il 01/12/2026), e non
/// dice il chip.
pub fn describe_dev_id(id: u32) -> String {
    let d = decode_dev_id(id);
    let chip = matches!(d.bus_type, 1 | 2)
        .then(|| chip_name(d.devtype))
        .flatten()
        .map(str::to_string)
        .unwrap_or_else(|| format!("tipo 0x{:02X}", d.devtype));
    format!(
        "{chip} · {} bus {} · 0x{:02X}",
        bus_name(d.bus_type),
        d.bus,
        d.address
    )
}

/// Una bussola nell'elenco delle priorità della scheda.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CompassSlot {
    /// Indice di priorità, da 0: il bit della maschera di calibrazione e il
    /// `compass_id` di MAG_CAL_REPORT.
    pub priority: u8,
    pub dev_id: u32,
    /// L'istanza (0…2) con lo stesso `COMPASS_DEV_ID*`; `None` se nessuna.
    pub instance: Option<u8>,
    /// `COMPASS_EXTERNAL`/`EXTERN2`/`EXTERN3` dell'istanza ≠ 0 (0 interna,
    /// 1 esterna, 2 esterna forzata); `None` senza istanza o senza il
    /// parametro.
    pub external: Option<bool>,
    /// `COMPASS_USE`/`USE2`/`USE3` della priorità ≠ 0; `None` senza il
    /// parametro.
    pub used: Option<bool>,
}

const PRIO_IDS: [&str; 3] = ["COMPASS_PRIO1_ID", "COMPASS_PRIO2_ID", "COMPASS_PRIO3_ID"];
const DEV_IDS: [&str; 3] = ["COMPASS_DEV_ID", "COMPASS_DEV_ID2", "COMPASS_DEV_ID3"];
const EXTERNS: [&str; 3] = ["COMPASS_EXTERNAL", "COMPASS_EXTERN2", "COMPASS_EXTERN3"];
const USES: [&str; 3] = ["COMPASS_USE", "COMPASS_USE2", "COMPASS_USE3"];

/// Un parametro intero senza segno; `None` se manca o non è un intero
/// rappresentabile.
fn param_u32(p: &dyn ParamLookup, name: &str) -> Option<u32> {
    let v = p.value(name)?;
    (v.is_finite() && v >= 0.0 && v.fract() == 0.0 && v <= u32::MAX as f32).then_some(v as u32)
}

/// Un parametro reale finito; `None` se manca o non è finito.
fn param_finite(p: &dyn ParamLookup, name: &str) -> Option<f32> {
    p.value(name).filter(|v| v.is_finite())
}

/// Le bussole in ordine di priorità, dai `COMPASS_PRIOn_ID` ≠ 0.
///
/// Da `libraries/AP_Compass/AP_Compass.cpp` (master 4.8.0-dev, letto il
/// 01/12/2026; uguale in Copter-4.7.3):
/// - `init()` chiude i buchi dell'elenco: un `PRIOn_ID` a 0 lascia il posto
///   al successivo diverso da zero, e qui si fa lo stesso;
/// - `_use_for_yaw` (`COMPASS_USE`, `USE2`, `USE3`) è indicizzato per
///   priorità;
/// - `external` (`COMPASS_EXTERNAL`, `EXTERN2`, `EXTERN3`) è dello stato
///   dell'istanza. Il firmware la trova confrontando l'ID di priorità col
///   `detected_dev_id` (`_get_state_id`), qui col parametro `COMPASS_DEV_ID*`:
///   coincidono per una bussola rilevata all'avvio. Per una bussola in elenco
///   ma non rilevata il firmware usa uno stato vuoto (interna, non sana).
pub fn compass_slots(p: &dyn ParamLookup) -> Vec<CompassSlot> {
    let ids = PRIO_IDS
        .iter()
        .filter_map(|name| param_u32(p, name))
        .filter(|&id| id != 0);
    ids.zip(0u8..)
        .map(|(dev_id, priority)| {
            let instance = (0u8..)
                .zip(DEV_IDS)
                .find(|&(_, name)| param_u32(p, name) == Some(dev_id))
                .map(|(i, _)| i);
            let external = instance
                .and_then(|i| p.value(EXTERNS[usize::from(i)]))
                .map(|v| v != 0.0);
            let used = p.value(USES[usize::from(priority)]).map(|v| v != 0.0);
            CompassSlot {
                priority,
                dev_id,
                instance,
                external,
                used,
            }
        })
        .collect()
}

/// Il parametro da cui si legge se la bussola dell'istanza `instance` (0…2) è
/// esterna (`CompassSlot::external`); `None` per un'altra istanza.
pub fn external_param(instance: u8) -> Option<&'static str> {
    EXTERNS.get(usize::from(instance)).copied()
}

/// La maschera di `MAV_CMD_DO_START_MAG_CAL`: il bit della priorità per ogni
/// bussola che risulta usata (`used == Some(true)`). Il firmware avvia il
/// calibratore della priorità `i` per il bit `1 << i` (`_start_calibration_mask`
/// in `libraries/AP_Compass/AP_Compass_Calibration.cpp`, master 4.8.0-dev,
/// letto il 01/12/2026; uguale in Copter-4.7.3).
///
/// - **Con 0 il comando non si manda:** per il firmware la maschera 0 vuol dire
///   "tutte le bussole" (`handle_mag_cal_command`, `start_calibration_all`).
/// - Il firmware vuole anche `COMPASS_ENABLE` ≠ 0, `COMPASS_LEARN` ≠ 3 e la
///   bussola sana (`use_for_yaw` e `healthy` in `_start_calibration`): se una
///   bussola della maschera non parte, il firmware annulla tutta la maschera
///   e il comando dà un rifiuto. Quel rifiuto si mostra, non si previene qui.
/// - Una priorità oltre il bit 7 non entra nella maschera a 8 bit.
pub fn cal_mask(slots: &[CompassSlot]) -> u8 {
    slots
        .iter()
        .filter(|s| s.used == Some(true))
        .filter_map(|s| 1u8.checked_shl(s.priority.into()))
        .fold(0, |m, bit| m | bit)
}

/// La soglia della fitness: `cal_fit` (`COMPASS_CAL_FIT`, predefinito 16,
/// da 4 a 32) per la bussola di priorità 0 esterna, il doppio per le altre.
/// Da `_start_calibration` in `libraries/AP_Compass/AP_Compass_Calibration.cpp`
/// (master 4.8.0-dev, letto il 01/12/2026; uguale in Copter-4.7.3):
/// `i == 0 && _get_state(prio).external != 0`. `None` per la priorità 0 senza
/// il flag esterno, che decide la soglia.
pub fn fitness_threshold(cal_fit: f32, slot: &CompassSlot) -> Option<f32> {
    threshold_doubled(slot).map(|doubled| if doubled { 2.0 * cal_fit } else { cal_fit })
}

/// Vero se la soglia della bussola è il doppio di `COMPASS_CAL_FIT` (vedi
/// `fitness_threshold`); `None` per la priorità 0 senza il flag esterno.
fn threshold_doubled(slot: &CompassSlot) -> Option<bool> {
    if slot.priority != 0 {
        return Some(true);
    }
    slot.external.map(|external| !external)
}

/// I limiti con cui si giudica il rapporto di una bussola, e i parametri che
/// dicono se il firmware ne ha controllato l'orientamento. Ognuno è `None`
/// se il parametro che lo dà manca. Si leggono per la bussola con
/// `slot.priority == report.compass_id` (vedi `slot_of`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Limits {
    /// Soglia della fitness in mG (`fitness_threshold` su `COMPASS_CAL_FIT`).
    pub threshold: Option<f32>,
    /// La soglia è il doppio di `COMPASS_CAL_FIT` (bussola interna o di
    /// priorità successiva); `None` se non si sa.
    pub threshold_doubled: Option<bool>,
    /// `COMPASS_OFFS_MAX` in mG (predefinito 1800, da 500 a 3000).
    pub offs_max: Option<f32>,
    /// `COMPASS_AUTO_ROT` (predefinito 2): 0 nessun controllo
    /// dell'orientamento, 1 solo controllo, 2 controllo e correzione delle
    /// bussole esterne, 3 come 2 con la stessa tolleranza anche per le
    /// rotazioni di 45° (`AP_Compass.cpp`, master 4.8.0-dev, letto il
    /// 01/12/2026; uguale in Copter-4.7.3).
    pub auto_rot: Option<u8>,
    /// La bussola è esterna (`CompassSlot::external`).
    pub external: Option<bool>,
    /// `COMPASS_ORIENT`/`ORIENT2`/`ORIENT3` dell'istanza: la rotazione
    /// configurata di una bussola esterna (`_state[i].orientation`,
    /// `AP_Compass.cpp`, master 4.8.0-dev, letto il 01/12/2026; uguale in
    /// Copter-4.7.3). `None` senza istanza o senza il parametro.
    pub orient: Option<u8>,
}

const ORIENTS: [&str; 3] = ["COMPASS_ORIENT", "COMPASS_ORIENT2", "COMPASS_ORIENT3"];

impl Limits {
    /// I limiti della bussola `slot` letti da `p`.
    pub fn from_params(p: &dyn ParamLookup, slot: &CompassSlot) -> Limits {
        Limits {
            threshold: param_finite(p, "COMPASS_CAL_FIT")
                .and_then(|cal_fit| fitness_threshold(cal_fit, slot)),
            threshold_doubled: threshold_doubled(slot),
            offs_max: param_finite(p, "COMPASS_OFFS_MAX"),
            auto_rot: param_u8(p, "COMPASS_AUTO_ROT"),
            external: slot.external,
            orient: slot
                .instance
                .and_then(|i| param_u8(p, ORIENTS[usize::from(i)])),
        }
    }
}

/// Un parametro intero da 0 a 255; `None` altrimenti.
fn param_u8(p: &dyn ParamLookup, name: &str) -> Option<u8> {
    param_u32(p, name).and_then(|v| u8::try_from(v).ok())
}

/// La bussola a cui appartiene un rapporto: quella con la priorità uguale a
/// `compass_id`.
pub fn slot_of<'a>(slots: &'a [CompassSlot], r: &MagReport) -> Option<&'a CompassSlot> {
    slots.iter().find(|s| s.priority == r.compass_id)
}

/// Un MAG_CAL_REPORT letto. Le rotazioni sono il valore grezzo `u8` di
/// `enum Rotation` (`libraries/AP_Math/rotations.h`), non l'enum del crate
/// `mavlink`, che non le conosce tutte.
#[derive(Debug, Clone, PartialEq)]
pub struct MagReport {
    /// L'indice di **priorità** della bussola (`CompassSlot::priority`), non
    /// l'istanza: `send_mag_cal_report` manda l'indice del calibratore, che
    /// è la priorità (`AP_Compass_Calibration.cpp`, master 4.8.0-dev, letto
    /// il 01/12/2026; uguale in Copter-4.7.3). Il salvataggio va sui
    /// parametri dell'istanza dietro a quella priorità.
    pub compass_id: u8,
    pub status: MagCalStatus,
    /// `_cal_saved[compass_id]` in `send_mag_cal_report`
    /// (`AP_Compass_Calibration.cpp`, master 4.8.0-dev, letto il 01/12/2026;
    /// uguale in Copter-4.7.3). In pratica è vero solo con l'autosave chiesto
    /// all'avvio (`cal_update`): dopo `MAV_CMD_DO_ACCEPT_MAG_CAL` il firmware
    /// salva e ferma subito il calibratore (`_accept_calibration_mask` chiama
    /// `stop()`), e nessun rapporto parte più. Con autosave 0, come nella
    /// procedura, la conferma del salvataggio è il COMMAND_ACK dell'"Accetta",
    /// non questo campo.
    pub autosaved: bool,
    /// Residuo RMS in mG: il firmware manda `sqrtf(_fitness)`
    /// (`update_cal_report`, `CompassCalibrator.cpp`, master 4.8.0-dev, letto
    /// il 01/12/2026; uguale in Copter-4.7.3).
    pub fitness: f32,
    pub ofs: [f32; 3],
    pub diag: [f32; 3],
    pub offdiag: [f32; 3],
    pub orientation_confidence: f32,
    pub old_orientation: u8,
    pub new_orientation: u8,
    pub scale_factor: f32,
}

impl From<&MAG_CAL_REPORT_DATA> for MagReport {
    fn from(m: &MAG_CAL_REPORT_DATA) -> Self {
        MagReport {
            compass_id: m.compass_id,
            status: m.cal_status,
            autosaved: m.autosaved != 0,
            fitness: m.fitness,
            ofs: [m.ofs_x, m.ofs_y, m.ofs_z],
            diag: [m.diag_x, m.diag_y, m.diag_z],
            offdiag: [m.offdiag_x, m.offdiag_y, m.offdiag_z],
            orientation_confidence: m.orientation_confidence,
            // Le voci del crate vanno da 0 a 100: entrano in un `u8`.
            old_orientation: m.old_orientation as u8,
            new_orientation: m.new_orientation as u8,
            scale_factor: m.scale_factor,
        }
    }
}

/// Soglia empirica del wiki di ArduPilot sulla lunghezza dell'offset, in mG.
pub const OFFS_WIKI_MG: f32 = 600.0;

/// Ordine di grandezza dell'offset atteso su questo drone (misura del
/// 01/12), in mG: si mostra accanto al valore, non giudica.
pub const OFFS_EXPECTED_MG: f32 = 90.0;

/// Limite inferiore della diagonale, **escluso**: `fit_acceptable_status` in
/// `libraries/AP_Compass/CompassCalibrator.cpp` (master 4.8.0-dev, letto il
/// 01/12/2026) dà FAILED_DIAG_SCALING con `diag <= 0.2f`. Copter-4.7.3:
/// stesso limite in `fit_acceptable`, con il FAILED generico. Una componente
/// NaN: in `master` passa (i confronti sono girati), e arriva il codice 10
/// per la fitness NaN; nella 4.7.3 non passa. G-Controller la dà fuori
/// limite in tutti e due i casi.
pub const DIAG_MIN: f32 = 0.2;

/// Limite superiore della diagonale, **escluso**: FAILED_DIAG_SCALING con
/// `diag >= 5.0f` (`fit_acceptable_status`, master 4.8.0-dev, letto il
/// 01/12/2026; Copter-4.7.3: stesso limite, FAILED generico). Per una
/// componente NaN vedi `DIAG_MIN`.
pub const DIAG_MAX: f32 = 5.0;

/// Il limite del modulo di ogni fuori diagonale, escluso: FAILED_DIAG_SCALING
/// con `fabsf(offdiag) >= 1.0f` (`fit_acceptable_status`, master 4.8.0-dev,
/// letto il 01/12/2026; Copter-4.7.3: stesso limite, FAILED generico). Per
/// una componente NaN vedi `DIAG_MIN`.
pub const OFFDIAG_MAX: f32 = 1.0;

/// La soglia della fiducia nella regola del firmware, esclusa; conta solo
/// per il caso di fallimento.
///
/// Da `calculate_orientation` (`CompassCalibrator.cpp`, master 4.8.0-dev,
/// letto il 01/12/2026; uguale in Copter-4.7.3): la fiducia è il rapporto fra
/// la seconda e la prima varianza. Se fra tutte le rotazioni vince quella
/// configurata il controllo passa con qualsiasi fiducia. Altrimenti passa
/// oltre 4,0, oppure oltre 2,0 con `COMPASS_AUTO_ROT` = 3; se no, la fiducia
/// si **ricalcola** fra le sole rotazioni di 90° e passa oltre 2,0, anche
/// quando la migliore a 90° è quella configurata. La fiducia che arriva nel
/// rapporto è quella ricalcolata quando il firmware è sceso a quel ramo.
///
/// Quindi:
/// - in SUCCESS il controllo è passato anche con una fiducia sotto 2,0 (vince
///   la rotazione configurata): lì il numero si mostra, non si giudica;
/// - in FAILED_ORIENTATION la nuova rotazione è diversa dalla vecchia solo
///   con la fiducia oltre 2,0: la scheda l'ha trovata ma non la applica
///   (bussola interna, o `COMPASS_AUTO_ROT` 1). Con il controllo non passato
///   il rapporto porta **nuova = vecchia**: "invariata" lì non vuol dire
///   "confermata".
pub const CONFIDENCE_MIN: f32 = 2.0;

/// Il primo valore che non è una rotazione fissa (`ROTATION_MAX` in
/// `libraries/AP_Math/rotations.h`, master 4.8.0-dev, letto il 01/12/2026;
/// uguale in Copter-4.7.3).
const ROTATION_MAX: u8 = 44;

/// Il testo per un giudizio impossibile perché manca il limite.
pub const UNKNOWN_LIMIT: &str = "Soglia non nota";

/// La provenienza dei giudizi calcolati da G-Controller.
pub const COMPUTED_SOURCE: &str = "calcolato da G-Controller sui numeri del rapporto";

/// La provenienza di `advice`.
pub const ADVICE_SOURCE: &str = "consiglio di G-Controller";

/// La frase per un calcolo di G-Controller che non coincide con l'esito
/// della scheda (vedi `judge`).
pub const DISAGREEMENT: &str =
    "Il calcolo di G-Controller non coincide con l'esito della scheda: vale la scheda.";

/// Il rapporto confrontato con i limiti da G-Controller (`COMPUTED_SOURCE`).
/// Un giudizio è `None` quando manca il limite o quando il firmware non ha
/// fatto quel controllo. L'esito vero è quello della scheda (`judge`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ReportCheck {
    pub threshold: Option<f32>,
    /// `fitness ≤ threshold`, come il firmware sul quadrato (master
    /// 4.8.0-dev: FAILED_RESIDUALS_HIGH con `_fitness > sq(_tolerance)` o
    /// NaN; Copter-4.7.3: `_fitness <= sq(_tolerance)` in `fit_acceptable`);
    /// `None` senza soglia.
    pub fitness_ok: Option<bool>,
    pub offset_len: f32,
    /// Ogni componente strettamente sotto `COMPASS_OFFS_MAX`, come il
    /// firmware: la lunghezza può superarlo. `None` senza il parametro. Una
    /// componente NaN è fuori limite (in `master` passerebbe: vedi
    /// `DIAG_MIN`).
    pub offset_ok: Option<bool>,
    /// Lunghezza oltre `OFFS_WIKI_MG`.
    pub offset_over_wiki: bool,
    pub diag_ok: bool,
    pub offdiag_ok: bool,
    /// (`scale_factor` − 1) × 100; `None` con `scale_factor` 0, che il
    /// firmware manda senza posizione ("nessuna posizione"). Il firmware
    /// accetta una correzione da 1/1,5 a 1,5 (`COMPASS_MIN/MAX_SCALE_FACTOR`
    /// in `AP_Compass_config.h`, master 4.8.0-dev, letto il 01/12/2026;
    /// uguale in Copter-4.7.3); fuori dà FAILED_RADIUS.
    pub scale_pct: Option<f32>,
    /// Rotazione nuova diversa dalla vecchia; `None` se il firmware non ha
    /// controllato l'orientamento in questa corsa (vedi `orientation_checked`).
    pub orientation_changed: Option<bool>,
    /// Controllo dell'orientamento superato (`Some(true)`, SUCCESS), non
    /// superato (`Some(false)`, FAILED_ORIENTATION) o non eseguito (`None`):
    /// l'esito pubblicato dalla scheda. Non è un confronto della fiducia con
    /// `CONFIDENCE_MIN`, e non è il `pass` interno di `calculate_orientation`
    /// (vero anche per una rotazione trovata ma non applicabile, che si legge
    /// da `orientation_changed`).
    pub orientation_pass: Option<bool>,
}

/// Vero se in questa corsa il firmware ha controllato l'orientamento, cioè
/// se `orientation_confidence` e `new_orientation` sono di questa corsa.
///
/// Da `_start_calibration` (`AP_Compass_Calibration.cpp`) e da
/// `CompassCalibrator.cpp`, master 4.8.0-dev, letto il 01/12/2026; uguale in
/// Copter-4.7.3:
/// - il controllo si prepara solo con `COMPASS_AUTO_ROT` ≠ 0, sulla rotazione
///   `r` = `COMPASS_ORIENTn` per una bussola esterna e `ROTATION_NONE` per una
///   interna, e solo se `r` è una rotazione fissa (`r < ROTATION_MAX`): con
///   una rotazione personalizzata (100-102) il firmware non controlla;
/// - si fa per ultimo, dopo il fit e il raggio (`update()`). I codici 5, 7,
///   8, 9 e 10 possono venire sia dal primo fit, senza controllo, sia dal fit
///   rifatto dopo una correzione dell'orientamento: dal rapporto non si
///   distinguono, e la risposta è falso;
/// - `reset_state` non azzera fiducia e rotazione trovata, quindi senza
///   controllo il rapporto porta i valori di una corsa precedente.
///
/// Vero solo con stato SUCCESS o FAILED_ORIENTATION, `COMPASS_AUTO_ROT` noto
/// e diverso da 0, e una bussola interna oppure esterna con `COMPASS_ORIENTn`
/// noto e fisso.
pub fn orientation_checked(r: &MagReport, limits: &Limits) -> bool {
    let status_ok = matches!(
        r.status,
        MagCalStatus::MAG_CAL_SUCCESS | MagCalStatus::MAG_CAL_FAILED_ORIENTATION
    );
    let fixed_rotation = match limits.external {
        Some(false) => true,
        Some(true) => limits.orient.is_some_and(|o| o < ROTATION_MAX),
        None => false,
    };
    status_ok && limits.auto_rot.is_some_and(|a| a != 0) && fixed_rotation
}

/// Confronta il rapporto con i limiti (`COMPUTED_SOURCE`).
pub fn check_report(r: &MagReport, limits: &Limits) -> ReportCheck {
    let offset_len = norm(r.ofs.map(f64::from)) as f32;
    let checked = orientation_checked(r, limits);
    ReportCheck {
        threshold: limits.threshold,
        fitness_ok: limits.threshold.map(|t| r.fitness <= t),
        offset_len,
        offset_ok: limits
            .offs_max
            .map(|max| r.ofs.iter().all(|c| c.abs() < max)),
        offset_over_wiki: offset_len > OFFS_WIKI_MG,
        diag_ok: r.diag.iter().all(|&d| d > DIAG_MIN && d < DIAG_MAX),
        offdiag_ok: r.offdiag.iter().all(|o| o.abs() < OFFDIAG_MAX),
        scale_pct: (r.scale_factor.is_finite() && r.scale_factor != 0.0)
            .then_some((r.scale_factor - 1.0) * 100.0),
        orientation_changed: checked.then_some(r.old_orientation != r.new_orientation),
        orientation_pass: checked.then_some(r.status == MagCalStatus::MAG_CAL_SUCCESS),
    }
}

/// "Ok", "Fuori limite" o `UNKNOWN_LIMIT` per un giudizio.
pub fn limit_word(ok: Option<bool>) -> &'static str {
    match ok {
        Some(true) => "Ok",
        Some(false) => "Fuori limite",
        None => UNKNOWN_LIMIT,
    }
}

/// La fiducia con due decimali e la virgola; "—" se non è finita.
fn confidence_text(c: f32) -> String {
    if c.is_finite() {
        format!("{c:.2}").replace('.', ",")
    } else {
        "—".to_string()
    }
}

/// Una rotazione nominata in una frase: la 0 per esteso, "nessuna rotazione
/// (ROTATION_NONE)", le altre con `orientation_words`.
fn rotation_name(o: u8) -> String {
    if o == 0 {
        "nessuna rotazione (ROTATION_NONE)".to_string()
    } else {
        orientation_words(o)
    }
}

/// La riga dell'orientamento: superato, non superato o non eseguito, con la
/// fiducia come numero a due decimali.
pub fn orientation_sentence(r: &MagReport, check: &ReportCheck) -> String {
    let old = rotation_name(r.old_orientation);
    let new = rotation_name(r.new_orientation);
    let conf = confidence_text(r.orientation_confidence);
    let min = it_num(CONFIDENCE_MIN);
    match (check.orientation_pass, check.orientation_changed) {
        (Some(true), Some(false)) => format!(
            "Controllo dell'orientamento superato: la scheda conferma la rotazione configurata, «{old}» (fiducia {conf})."
        ),
        (Some(true), _) => format!(
            "Controllo dell'orientamento superato: la scheda corregge la rotazione da «{old}» a «{new}» (fiducia {conf}) e la salva con «Accetta»."
        ),
        (Some(false), Some(true)) => format!(
            "Controllo dell'orientamento non superato: la scheda ha trovato «{new}» al posto di «{old}» (fiducia {conf}, oltre {min}) ma non la applica."
        ),
        (Some(false), _) => format!(
            "Controllo dell'orientamento non superato: nessuna rotazione attendibile (fiducia {conf}, non oltre {min})."
        ),
        (None, _) => {
            "Controllo dell'orientamento non eseguito, o non riconoscibile da questo rapporto."
                .to_string()
        }
    }
}

/// Quello che ha detto la scheda con il suo codice, una frase per codice
/// finale (4-10, `send_mag_cal_report` in `AP_Compass_Calibration.cpp`,
/// master 4.8.0-dev, letto il 01/12/2026; Copter-4.7.3 manda solo 4-7);
/// `None` per gli stati intermedi 0-3.
pub fn board_sentence(status: MagCalStatus) -> Option<&'static str> {
    use MagCalStatus::*;
    match status {
        MAG_CAL_SUCCESS => Some("La scheda: calibrazione riuscita."),
        MAG_CAL_FAILED => Some("La scheda: calibrazione fallita, senza indicare il criterio."),
        MAG_CAL_FAILED_ORIENTATION => Some("La scheda: orientamento non accettato."),
        MAG_CAL_FAILED_RADIUS => Some("La scheda: raggio del campo fuori dai limiti."),
        MAG_CAL_FAILED_OFFSETS => Some("La scheda: offset oltre il limite."),
        MAG_CAL_FAILED_DIAG_SCALING => {
            Some("La scheda: diagonale o fuori diagonale fuori dai limiti.")
        }
        MAG_CAL_FAILED_RESIDUALS_HIGH => Some("La scheda: residui oltre la soglia."),
        MAG_CAL_NOT_STARTED
        | MAG_CAL_WAITING_TO_START
        | MAG_CAL_RUNNING_STEP_ONE
        | MAG_CAL_RUNNING_STEP_TWO => None,
    }
}

/// Perché una calibrazione è fallita.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FailureCause {
    Radius,
    Orientation,
    ResidualsHigh,
    Offsets,
    DiagScaling,
    Other,
}

/// Un criterio giudicato da G-Controller sui numeri del rapporto
/// (`COMPUTED_SOURCE`), con il limite usato.
#[derive(Debug, Clone, PartialEq)]
pub struct ComputedCriterion {
    /// `Offsets`, `DiagScaling` o `ResidualsHigh`.
    pub cause: FailureCause,
    /// `None` senza limite.
    pub ok: Option<bool>,
    /// Il limite usato, per esempio "componenti sotto 1800 mG
    /// (COMPASS_OFFS_MAX)", o `UNKNOWN_LIMIT`.
    pub limit: String,
}

/// Il limite della fitness in parole, con la sua provenienza: "fino a 16 mG
/// (COMPASS_CAL_FIT)", "fino a 32 mG (2 × COMPASS_CAL_FIT)", o
/// `UNKNOWN_LIMIT`. Lo stesso testo per il criterio del rapporto e per la
/// bussola nelle condizioni.
pub fn fitness_limit(threshold: Option<f32>, doubled: Option<bool>) -> String {
    match (threshold, doubled) {
        (Some(t), Some(false)) => format!("fino a {} mG (COMPASS_CAL_FIT)", it_num(t)),
        (Some(t), Some(true)) => format!("fino a {} mG (2 × COMPASS_CAL_FIT)", it_num(t)),
        (Some(t), None) => format!("fino a {} mG", it_num(t)),
        (None, _) => UNKNOWN_LIMIT.to_string(),
    }
}

/// I tre criteri del fit che G-Controller giudica dai numeri, nell'ordine di
/// `fit_acceptable_status` di `master`: offset, diagonale, fitness.
pub fn computed_criteria(check: &ReportCheck, limits: &Limits) -> [ComputedCriterion; 3] {
    let offs = limits.offs_max.map_or(UNKNOWN_LIMIT.to_string(), |m| {
        format!("componenti sotto {} mG (COMPASS_OFFS_MAX)", it_num(m))
    });
    let fit = fitness_limit(check.threshold, limits.threshold_doubled);
    [
        ComputedCriterion {
            cause: FailureCause::Offsets,
            ok: check.offset_ok,
            limit: offs,
        },
        ComputedCriterion {
            cause: FailureCause::DiagScaling,
            ok: Some(check.diag_ok && check.offdiag_ok),
            limit: format!(
                "diagonale fra {} e {}, fuori diagonale sotto {} (estremi esclusi)",
                it_num(DIAG_MIN),
                it_num(DIAG_MAX),
                it_num(OFFDIAG_MAX)
            ),
        },
        ComputedCriterion {
            cause: FailureCause::ResidualsHigh,
            ok: check.fitness_ok,
            limit: fit,
        },
    ]
}

/// L'esito della scheda e il calcolo di G-Controller, tenuti separati.
#[derive(Debug, Clone, PartialEq)]
pub struct Judgement {
    /// L'esito della scheda, che è l'esito: `Some(true)` per SUCCESS,
    /// `Some(false)` per i codici 5-10, `None` per gli stati intermedi 0-3.
    pub board_success: Option<bool>,
    /// La causa nominata dal codice della scheda (6-10); `None` per 4 e 5.
    pub board_cause: Option<FailureCause>,
    /// I criteri che il calcolo di G-Controller trova non rispettati e che la
    /// scheda non ha giudicato (`COMPUTED_SOURCE`), nell'ordine di
    /// `computed_criteria`: sono cause in più.
    pub computed_failures: Vec<FailureCause>,
    /// I criteri su cui il calcolo contraddice la scheda (vedi `judge`): la
    /// loro riga porta `DISAGREEMENT`.
    pub disagreements: Vec<FailureCause>,
}

impl Judgement {
    /// Vero se la riga del criterio `cause` porta la frase `DISAGREEMENT`.
    pub fn disagrees(&self, cause: FailureCause) -> bool {
        self.disagreements.contains(&cause)
    }

    /// Vero se almeno un criterio contraddice la scheda.
    pub fn any_disagreement(&self) -> bool {
        !self.disagreements.is_empty()
    }

    /// Le cause da spiegare con `advice` e da dare a `RepeatTracker`: vuoto
    /// se la scheda non ha dato un fallimento. Prima la causa della scheda,
    /// poi quelle calcolate che la scheda non ha giudicato, senza doppioni;
    /// `Other` se non ce n'è nessuna. Un criterio in disaccordo non è una
    /// causa in più, e non cambia mai l'esito: dopo un SUCCESS non c'è
    /// nessuna causa.
    pub fn causes(&self) -> Vec<FailureCause> {
        if self.board_success != Some(false) {
            return Vec::new();
        }
        let mut causes: Vec<FailureCause> = self.board_cause.into_iter().collect();
        for c in &self.computed_failures {
            if !causes.contains(c) {
                causes.push(*c);
            }
        }
        if causes.is_empty() {
            causes.push(FailureCause::Other);
        }
        causes
    }
}

/// I criteri del fit che la scheda ha già superato quando manda `r`.
///
/// `fit_acceptable_status` (`CompassCalibrator.cpp`, master 4.8.0-dev, letto
/// il 01/12/2026) li giudica in quest'ordine e si ferma al primo che fallisce:
/// fitness NaN, raggio, offset, diagonale, fitness oltre la soglia; il
/// controllo dell'orientamento viene dopo. Quindi:
/// - SUCCESS e FAILED_ORIENTATION: tutti e tre;
/// - FAILED_DIAG_SCALING: l'offset;
/// - FAILED_RESIDUALS_HIGH con fitness non NaN: offset e diagonale;
/// - FAILED, FAILED_RADIUS, FAILED_OFFSETS e il 10 con fitness NaN: nessuno
///   (il 7 può venire anche da `fix_radius` dopo il fit, ma dal rapporto non
///   si distingue).
///
/// Copter-4.7.3: SUCCESS e FAILED_ORIENTATION arrivano anche lì dopo
/// `fit_acceptable`, quindi con tutti e tre superati; gli altri codici
/// l'ordine non lo dicono.
fn passed_by_board(r: &MagReport) -> &'static [FailureCause] {
    use FailureCause::*;
    use MagCalStatus::*;
    match r.status {
        MAG_CAL_SUCCESS | MAG_CAL_FAILED_ORIENTATION => &[Offsets, DiagScaling, ResidualsHigh],
        MAG_CAL_FAILED_DIAG_SCALING => &[Offsets],
        MAG_CAL_FAILED_RESIDUALS_HIGH if !r.fitness.is_nan() => &[Offsets, DiagScaling],
        MAG_CAL_FAILED_RESIDUALS_HIGH
        | MAG_CAL_FAILED
        | MAG_CAL_FAILED_RADIUS
        | MAG_CAL_FAILED_OFFSETS
        | MAG_CAL_NOT_STARTED
        | MAG_CAL_WAITING_TO_START
        | MAG_CAL_RUNNING_STEP_ONE
        | MAG_CAL_RUNNING_STEP_TWO => &[],
    }
}

/// Mette accanto l'esito della scheda e il calcolo di G-Controller
/// (decisione 4 del piano).
///
/// **Vale la scheda.** Il calcolo è in disaccordo su un criterio in due casi:
/// - la scheda l'ha già superato (`passed_by_board`: tutti e tre in SUCCESS e
///   FAILED_ORIENTATION, l'offset nel codice 9, offset e diagonale nel 10 con
///   fitness non NaN) e il calcolo lo trova fuori limite;
/// - il codice della scheda lo nomina (8, 9, 10) e il calcolo lo trova
///   rispettato.
///
/// Succede con limiti letti adesso diversi da quelli dell'avvio (parametro
/// cambiato, non riletto, bussola sbagliata) o all'arrotondamento della
/// fitness sul bordo: il firmware confronta `_fitness` con `sq(_tolerance)`
/// e manda `sqrtf(_fitness)`. Con un limite ignoto non c'è disaccordo. Un
/// criterio fuori limite che la scheda non ha giudicato, perché si è fermata
/// prima (`fit_acceptable_status`, master 4.8.0-dev, letto il 01/12/2026; nella
/// 4.7.3 il FAILED generico non ne nomina nessuno), non è un disaccordo: è una
/// causa in più.
pub fn judge(r: &MagReport, limits: &Limits) -> Judgement {
    use MagCalStatus::*;
    let check = check_report(r, limits);
    let criteria = computed_criteria(&check, limits);
    let board_cause = match r.status {
        MAG_CAL_FAILED_ORIENTATION => Some(FailureCause::Orientation),
        MAG_CAL_FAILED_RADIUS => Some(FailureCause::Radius),
        MAG_CAL_FAILED_OFFSETS => Some(FailureCause::Offsets),
        MAG_CAL_FAILED_DIAG_SCALING => Some(FailureCause::DiagScaling),
        MAG_CAL_FAILED_RESIDUALS_HIGH => Some(FailureCause::ResidualsHigh),
        MAG_CAL_FAILED
        | MAG_CAL_SUCCESS
        | MAG_CAL_NOT_STARTED
        | MAG_CAL_WAITING_TO_START
        | MAG_CAL_RUNNING_STEP_ONE
        | MAG_CAL_RUNNING_STEP_TWO => None,
    };
    let board_success = match r.status {
        MAG_CAL_SUCCESS => Some(true),
        MAG_CAL_NOT_STARTED
        | MAG_CAL_WAITING_TO_START
        | MAG_CAL_RUNNING_STEP_ONE
        | MAG_CAL_RUNNING_STEP_TWO => None,
        MAG_CAL_FAILED
        | MAG_CAL_FAILED_ORIENTATION
        | MAG_CAL_FAILED_RADIUS
        | MAG_CAL_FAILED_OFFSETS
        | MAG_CAL_FAILED_DIAG_SCALING
        | MAG_CAL_FAILED_RESIDUALS_HIGH => Some(false),
    };
    let passed = passed_by_board(r);
    let mut computed_failures = Vec::new();
    let mut disagreements = Vec::new();
    for c in &criteria {
        let named_by_board = board_cause == Some(c.cause);
        match c.ok {
            Some(false) if passed.contains(&c.cause) => disagreements.push(c.cause),
            Some(false) if !named_by_board => computed_failures.push(c.cause),
            Some(true) if named_by_board => disagreements.push(c.cause),
            _ => {}
        }
    }
    Judgement {
        board_success,
        board_cause,
        computed_failures,
        disagreements,
    }
}

/// Il consiglio di G-Controller per ogni causa (`ADVICE_SOURCE`): dove
/// guardare. Non è un messaggio della scheda.
pub fn advice(c: FailureCause) -> &'static str {
    match c {
        FailureCause::Radius => "Fix GPS e disturbi",
        FailureCause::Orientation => "AHRS_ORIENTATION o COMPASS_ORIENTx",
        FailureCause::ResidualsHigh => "Disturbi, copertura, cavi che si muovono",
        FailureCause::Offsets => "Parti magnetizzate o COMPASS_OFFS_MAX troppo basso",
        FailureCause::DiagScaling => {
            "Diagonale fuori dai limiti del firmware: disturbi o copertura"
        }
        FailureCause::Other => "Calibrazione fallita: leggi i messaggi della scheda",
    }
}

/// Rollio, beccheggio e imbardata in decimi di grado delle rotazioni fisse
/// 0-43 di `enum Rotation` (`libraries/AP_Math/rotations.h`, master
/// 4.8.0-dev, letto il 01/12/2026; uguale in Copter-4.7.3); `None` per ogni
/// altro valore. La 38 è "rollio 90, beccheggio 68,8, imbardata 293,3"
/// (commento del firmware).
fn rotation_tenths(o: u8) -> Option<[u16; 3]> {
    Some(match o {
        0 => [0, 0, 0],
        1 => [0, 0, 450],
        2 => [0, 0, 900],
        3 => [0, 0, 1350],
        4 => [0, 0, 1800],
        5 => [0, 0, 2250],
        6 => [0, 0, 2700],
        7 => [0, 0, 3150],
        8 => [1800, 0, 0],
        9 => [1800, 0, 450],
        10 => [1800, 0, 900],
        11 => [1800, 0, 1350],
        12 => [0, 1800, 0],
        13 => [1800, 0, 2250],
        14 => [1800, 0, 2700],
        15 => [1800, 0, 3150],
        16 => [900, 0, 0],
        17 => [900, 0, 450],
        18 => [900, 0, 900],
        19 => [900, 0, 1350],
        20 => [2700, 0, 0],
        21 => [2700, 0, 450],
        22 => [2700, 0, 900],
        23 => [2700, 0, 1350],
        24 => [0, 900, 0],
        25 => [0, 2700, 0],
        26 => [0, 1800, 900],
        27 => [0, 1800, 2700],
        28 => [900, 900, 0],
        29 => [1800, 900, 0],
        30 => [2700, 900, 0],
        31 => [900, 1800, 0],
        32 => [2700, 1800, 0],
        33 => [900, 2700, 0],
        34 => [1800, 2700, 0],
        35 => [2700, 2700, 0],
        36 => [900, 1800, 900],
        37 => [900, 0, 2700],
        38 => [900, 688, 2933],
        39 => [0, 3150, 0],
        40 => [900, 3150, 0],
        41 => [0, 70, 0],
        42 => [450, 0, 0],
        43 => [3150, 0, 0],
        _ => return None,
    })
}

/// Decimi di grado in gradi con la virgola: 688 → "68,8", 900 → "90".
fn tenths_text(t: u16) -> String {
    match t % 10 {
        0 => format!("{}", t / 10),
        d => format!("{},{d}", t / 10),
    }
}

/// Una rotazione di `enum Rotation` a parole: "nessuna", "rollio 180° ·
/// imbardata 90°", "personalizzata" (100), "personalizzata 1" e
/// "personalizzata 2" (101, 102), "sconosciuta (n)" per gli altri valori.
pub fn orientation_words(o: u8) -> String {
    match o {
        100 => return "personalizzata".to_string(),
        101 => return "personalizzata 1".to_string(),
        102 => return "personalizzata 2".to_string(),
        _ => {}
    }
    let Some(tenths) = rotation_tenths(o) else {
        return format!("sconosciuta ({o})");
    };
    let words: Vec<String> = ["rollio", "beccheggio", "imbardata"]
        .into_iter()
        .zip(tenths)
        .filter(|&(_, t)| t != 0)
        .map(|(axis, t)| format!("{axis} {}°", tenths_text(t)))
        .collect();
    if words.is_empty() {
        "nessuna".to_string()
    } else {
        words.join(" · ")
    }
}

/// Ricorda le cause dell'ultimo fallimento: le alternative si mostrano dal
/// secondo fallimento consecutivo con una causa in comune (decisione 4 del
/// piano; scelta della procedura: un fallimento solo può essere un caso, due
/// di fila con la stessa causa no).
#[derive(Debug, Clone, Default)]
pub struct RepeatTracker {
    last: Vec<FailureCause>,
}

impl RepeatTracker {
    /// Registra un fallimento con le sue cause; vero se almeno una c'era
    /// anche nel fallimento precedente.
    pub fn record(&mut self, causes: &[FailureCause]) -> bool {
        let repeated = causes.iter().any(|c| self.last.contains(c));
        self.last = causes.to_vec();
        repeated
    }

    /// Dimentica i fallimenti, per esempio dopo una riuscita.
    pub fn clear(&mut self) {
        self.last.clear();
    }
}

/// La frequenza del flusso EXTRA3 del primo canale, che porta
/// MAG_CAL_PROGRESS e MAG_CAL_REPORT (`STREAM_EXTRA3_msgs` in
/// `GCS_MAVLink_Parameters.cpp`, master 4.8.0-dev, letto il 01/12/2026;
/// uguale in Copter-4.7.3), col nome del parametro letto: prima
/// `MAV1_EXTRA3`, poi il vecchio `SR0_EXTRA3`; `None` senza nessuno dei due.
pub fn extra3_rate(p: &dyn ParamLookup) -> Option<(&'static str, f32)> {
    ["MAV1_EXTRA3", "SR0_EXTRA3"]
        .into_iter()
        .find_map(|name| p.value(name).map(|v| (name, v)))
}

#[cfg(test)]
mod tests {
    use std::collections::HashMap;

    use mavlink::dialects::ardupilotmega::{MagCalStatus, MavSensorOrientation};

    use super::*;
    use crate::params::file::parse_param_file;

    /// Dati di prova: il dump dei parametri della scheda del 18/11/2026. Non
    /// è lo stato di oggi: per esempio dal 19/11 la bussola è dichiarata
    /// interna (`COMPASS_EXTERNAL` 0), mentre nel dump vale 1.
    fn dump_18_11() -> HashMap<String, f32> {
        parse_param_file(include_str!("../../data/params_2026-11-18.txt"))
            .expect("file dei parametri leggibile")
            .into_iter()
            .collect()
    }

    fn with(changes: &[(&str, f32)]) -> HashMap<String, f32> {
        let mut p = dump_18_11();
        for (n, v) in changes {
            p.insert(n.to_string(), *v);
        }
        p
    }

    /// Un MAG_CAL_REPORT di esempio, costruito a mano con valori plausibili
    /// per una IST8310 (non registrato dalla scheda), non ancora salvato.
    fn wire_report(status: MagCalStatus) -> MAG_CAL_REPORT_DATA {
        MAG_CAL_REPORT_DATA {
            fitness: 12.0,
            ofs_x: 60.0,
            ofs_y: -50.0,
            ofs_z: 40.0,
            diag_x: 1.02,
            diag_y: 0.98,
            diag_z: 1.01,
            offdiag_x: 0.01,
            offdiag_y: -0.02,
            offdiag_z: 0.0,
            compass_id: 0,
            cal_mask: 1,
            cal_status: status,
            autosaved: 0,
            orientation_confidence: 12.0,
            old_orientation: MavSensorOrientation::MAV_SENSOR_ROTATION_NONE,
            new_orientation: MavSensorOrientation::MAV_SENSOR_ROTATION_NONE,
            scale_factor: 1.03,
        }
    }

    fn report(status: MagCalStatus) -> MagReport {
        MagReport::from(&wire_report(status))
    }

    /// Bussola esterna di priorità 0 con `COMPASS_ORIENT` 0: soglia 16
    /// (`COMPASS_CAL_FIT`), `COMPASS_OFFS_MAX` 1800, `COMPASS_AUTO_ROT` 2.
    /// L'orientamento si controlla e si può correggere.
    const LIMITS: Limits = Limits {
        threshold: Some(16.0),
        threshold_doubled: Some(false),
        offs_max: Some(1800.0),
        auto_rot: Some(2),
        external: Some(true),
        orient: Some(0),
    };

    /// Bussola interna con `COMPASS_CAL_FIT` 16: soglia 32, il doppio.
    const INTERNAL: Limits = Limits {
        threshold: Some(32.0),
        threshold_doubled: Some(true),
        external: Some(false),
        ..LIMITS
    };

    /// Nessun parametro letto.
    const NO_LIMITS: Limits = Limits {
        threshold: None,
        threshold_doubled: None,
        offs_max: None,
        auto_rot: None,
        external: None,
        orient: None,
    };

    fn check(r: &MagReport) -> ReportCheck {
        check_report(r, &LIMITS)
    }

    fn slot(priority: u8, external: Option<bool>) -> CompassSlot {
        CompassSlot {
            priority,
            dev_id: 658953,
            instance: Some(0),
            external,
            used: Some(true),
        }
    }

    #[test]
    fn external_param_names_the_instance_flag() {
        assert_eq!(external_param(0), Some("COMPASS_EXTERNAL"));
        assert_eq!(external_param(2), Some("COMPASS_EXTERN3"));
        assert_eq!(external_param(3), None);
    }

    #[test]
    fn dev_id_of_the_board() {
        assert_eq!(
            decode_dev_id(658953),
            DevId {
                bus_type: 1,
                bus: 1,
                address: 0x0E,
                devtype: 0x0A
            }
        );
        assert_eq!(describe_dev_id(658953), "IST8310 · I2C bus 1 · 0x0E");
    }

    #[test]
    fn dev_id_fields_and_names() {
        // ICM20948 (0x0B) su SPI bus 2, indirizzo 0x05: 0x0B_05_12.
        let id = 0x0B_05_12;
        assert_eq!(
            decode_dev_id(id),
            DevId {
                bus_type: 2,
                bus: 2,
                address: 0x05,
                devtype: 0x0B
            }
        );
        assert_eq!(describe_dev_id(id), "tipo 0x0B · SPI bus 2 · 0x05");
        // IST8310 su SPI: il nome vale.
        assert_eq!(describe_dev_id(0x0A_00_02), "IST8310 · SPI bus 0 · 0x00");
        // Su DroneCAN il tipo 0x0A è il sensore numero 9, non un IST8310.
        assert_eq!(
            describe_dev_id(0x0A_7D_03),
            "tipo 0x0A · DroneCAN bus 0 · 0x7D"
        );
        // Il byte più alto non fa parte del DEV_ID.
        assert_eq!(decode_dev_id(0xFF00_0000 | 658953), decode_dev_id(658953));
        assert_eq!(chip_name(0x0A), Some("IST8310"));
        assert_eq!(chip_name(0x0B), None);
        let names: Vec<_> = (0..=8).map(bus_name).collect();
        assert_eq!(
            names,
            [
                "sconosciuto",
                "I2C",
                "SPI",
                "DroneCAN",
                "SITL",
                "MSP",
                "seriale",
                "WSPI",
                "sconosciuto"
            ]
        );
    }

    #[test]
    fn dump_of_18_11_lists_one_compass_flagged_external() {
        // Nel dump del 18/11 COMPASS_EXTERNAL vale 1; corretto il 19/11,
        // oggi la bussola è interna. Qui conta solo la lettura dei parametri.
        let slots = compass_slots(&dump_18_11());
        assert_eq!(
            slots,
            [CompassSlot {
                priority: 0,
                dev_id: 658953,
                instance: Some(0),
                external: Some(true),
                used: Some(true),
            }]
        );
        assert_eq!(cal_mask(&slots), 1);
        assert_eq!(fitness_threshold(16.0, &slots[0]), Some(16.0));

        let internal = compass_slots(&with(&[("COMPASS_EXTERNAL", 0.0)]));
        assert_eq!(fitness_threshold(16.0, &internal[0]), Some(32.0));
        assert_eq!(fitness_threshold(16.0, &slot(1, Some(true))), Some(32.0));
        // ForcedExternal (2) è esterna come 1.
        let forced = compass_slots(&with(&[("COMPASS_EXTERNAL", 2.0)]));
        assert_eq!(forced[0].external, Some(true));
    }

    #[test]
    fn threshold_follows_cal_fit() {
        // COMPASS_CAL_FIT 8: 8 per la primaria esterna, 16 per le altre.
        assert_eq!(fitness_threshold(8.0, &slot(0, Some(true))), Some(8.0));
        assert_eq!(fitness_threshold(8.0, &slot(0, Some(false))), Some(16.0));
        assert_eq!(fitness_threshold(8.0, &slot(1, Some(true))), Some(16.0));

        let p = with(&[("COMPASS_CAL_FIT", 8.0), ("COMPASS_EXTERNAL", 0.0)]);
        let slots = compass_slots(&p);
        assert_eq!(Limits::from_params(&p, &slots[0]).threshold, Some(16.0));
        let p = with(&[("COMPASS_CAL_FIT", 8.0), ("COMPASS_EXTERNAL", 1.0)]);
        let slots = compass_slots(&p);
        assert_eq!(Limits::from_params(&p, &slots[0]).threshold, Some(8.0));
    }

    #[test]
    fn threshold_unknown_without_the_external_flag() {
        assert_eq!(fitness_threshold(16.0, &slot(0, None)), None);
        // Per le priorità successive il flag non conta: sempre il doppio.
        assert_eq!(fitness_threshold(16.0, &slot(2, None)), Some(32.0));
    }

    #[test]
    fn limits_from_params() {
        let p = with(&[("COMPASS_EXTERNAL", 0.0)]);
        let s = compass_slots(&p)[0];
        assert_eq!(Limits::from_params(&p, &s), INTERNAL);
        // Senza parametri ogni limite è ignoto; il flag esterno, e quindi il
        // raddoppio della soglia, vengono dalla bussola.
        assert_eq!(
            Limits::from_params(&HashMap::new(), &s),
            Limits {
                external: Some(false),
                threshold_doubled: Some(true),
                ..NO_LIMITS
            }
        );
        let p = with(&[
            ("COMPASS_AUTO_ROT", 300.0),
            ("COMPASS_OFFS_MAX", f32::NAN),
            ("COMPASS_ORIENT", 101.0),
        ]);
        let l = Limits::from_params(&p, &compass_slots(&p)[0]);
        assert_eq!((l.auto_rot, l.offs_max, l.orient), (None, None, Some(101)));
        // ORIENT2 per la bussola dell'istanza 1.
        let p = with(&[("COMPASS_ORIENT2", 6.0)]);
        let mut second = slot(1, Some(true));
        second.instance = Some(1);
        assert_eq!(Limits::from_params(&p, &second).orient, Some(6));
    }

    impl Limits {
        fn with_threshold(self, t: f32) -> Limits {
            Limits {
                threshold: Some(t),
                ..self
            }
        }
    }

    #[test]
    fn slots_follow_priorities_and_instances() {
        // Seconda bussola esterna in priorità 1, non usata.
        let p = with(&[
            ("COMPASS_DEV_ID2", 97539.0),
            ("COMPASS_EXTERN2", 1.0),
            ("COMPASS_EXTERNAL", 0.0),
            ("COMPASS_PRIO2_ID", 97539.0),
            ("COMPASS_USE2", 0.0),
        ]);
        let slots = compass_slots(&p);
        assert_eq!(slots.len(), 2);
        assert_eq!(slots[1].priority, 1);
        assert_eq!(slots[1].instance, Some(1));
        assert_eq!(slots[1].external, Some(true));
        assert_eq!(slots[1].used, Some(false));
        assert_eq!(slots[0].external, Some(false));
        assert_eq!(cal_mask(&slots), 0b001);

        // Un buco nell'elenco delle priorità si chiude come nel firmware.
        let p = with(&[("COMPASS_PRIO1_ID", 0.0), ("COMPASS_PRIO2_ID", 658953.0)]);
        let slots = compass_slots(&p);
        assert_eq!(slots.len(), 1);
        assert_eq!(slots[0].priority, 0);
        assert_eq!(cal_mask(&slots), 1);

        // Un ID di priorità senza istanza: istanza e flag esterno ignoti.
        let p = with(&[("COMPASS_PRIO1_ID", 1234.0)]);
        let slots = compass_slots(&p);
        assert_eq!(slots[0].instance, None);
        assert_eq!(slots[0].external, None);

        // Tutte e tre usate: tre bit.
        let p = with(&[("COMPASS_PRIO2_ID", 5.0), ("COMPASS_PRIO3_ID", 6.0)]);
        assert_eq!(cal_mask(&compass_slots(&p)), 0b111);

        // Senza parametri nessuna bussola; un ID non intero non è un ID.
        assert!(compass_slots(&HashMap::new()).is_empty());
        let p = with(&[("COMPASS_PRIO1_ID", 1.5)]);
        assert!(compass_slots(&p).is_empty());

        // COMPASS_USE mancante: uso ignoto, fuori dalla maschera.
        let mut p = dump_18_11();
        p.remove("COMPASS_USE");
        let slots = compass_slots(&p);
        assert_eq!(slots[0].used, None);
        assert_eq!(cal_mask(&slots), 0);
    }

    #[test]
    fn report_belongs_to_the_slot_with_its_priority() {
        let slots = [slot(0, Some(false)), slot(1, Some(true))];
        let mut r = report(MagCalStatus::MAG_CAL_SUCCESS);
        r.compass_id = 1;
        assert_eq!(slot_of(&slots, &r), Some(&slots[1]));
        r.compass_id = 2;
        assert_eq!(slot_of(&slots, &r), None);
    }

    #[test]
    fn mask_keeps_to_eight_bits() {
        assert_eq!(cal_mask(&[slot(7, Some(true))]), 0x80);
        assert_eq!(cal_mask(&[slot(8, Some(true))]), 0);
        let mut unused = slot(0, Some(true));
        unused.used = Some(false);
        assert_eq!(cal_mask(&[unused]), 0);
    }

    #[test]
    fn report_from_the_wire() {
        let mut wire = wire_report(MagCalStatus::MAG_CAL_SUCCESS);
        wire.autosaved = 1;
        wire.compass_id = 2;
        wire.new_orientation = MavSensorOrientation::MAV_SENSOR_ROTATION_YAW_90;
        let r = MagReport::from(&wire);
        assert_eq!(
            r,
            MagReport {
                compass_id: 2,
                status: MagCalStatus::MAG_CAL_SUCCESS,
                autosaved: true,
                fitness: 12.0,
                ofs: [60.0, -50.0, 40.0],
                diag: [1.02, 0.98, 1.01],
                offdiag: [0.01, -0.02, 0.0],
                orientation_confidence: 12.0,
                old_orientation: 0,
                new_orientation: 2,
                scale_factor: 1.03,
            }
        );
        assert!(!report(MagCalStatus::MAG_CAL_SUCCESS).autosaved);
    }

    #[test]
    fn check_report_against_the_limits() {
        let c = check(&report(MagCalStatus::MAG_CAL_SUCCESS));
        assert_eq!(c.threshold, Some(16.0));
        assert_eq!(c.fitness_ok, Some(true));
        assert!((c.offset_len - 87.75).abs() < 0.01, "{}", c.offset_len);
        assert_eq!(c.offset_ok, Some(true));
        assert!(!c.offset_over_wiki);
        assert!(c.diag_ok);
        assert!(c.offdiag_ok);
        let pct = c.scale_pct.expect("scale_factor presente");
        assert!((pct - 3.0).abs() < 1e-4, "{pct}");
        assert_eq!(c.orientation_changed, Some(false));
        assert_eq!(c.orientation_pass, Some(true));

        let mut r = report(MagCalStatus::MAG_CAL_SUCCESS);
        r.scale_factor = 0.0;
        assert_eq!(check(&r).scale_pct, None);
    }

    #[test]
    fn unknown_limits_are_not_judged() {
        let c = check_report(&report(MagCalStatus::MAG_CAL_SUCCESS), &NO_LIMITS);
        assert_eq!(c.threshold, None);
        assert_eq!(c.fitness_ok, None);
        assert_eq!(c.offset_ok, None);
        assert_eq!(c.orientation_changed, None);
        assert_eq!(c.orientation_pass, None);
        // Quello che non dipende dai parametri si giudica lo stesso.
        assert!(c.diag_ok && c.offdiag_ok);
        assert_eq!(limit_word(c.fitness_ok), "Soglia non nota");
        assert_eq!(limit_word(Some(true)), "Ok");
        assert_eq!(limit_word(Some(false)), "Fuori limite");
    }

    #[test]
    fn fitness_boundary_with_any_cal_fit() {
        let mut r = report(MagCalStatus::MAG_CAL_SUCCESS);
        for t in [8.0_f32, 16.0, 32.0] {
            let l = LIMITS.with_threshold(t);
            r.fitness = t;
            assert_eq!(check_report(&r, &l).fitness_ok, Some(true), "{t}");
            r.fitness = t + 0.001;
            assert_eq!(check_report(&r, &l).fitness_ok, Some(false), "{t}");
        }
        r.fitness = f32::NAN;
        assert_eq!(check(&r).fitness_ok, Some(false));
    }

    #[test]
    fn offset_boundaries() {
        let mut r = report(MagCalStatus::MAG_CAL_SUCCESS);
        // Il firmware giudica ogni componente, strettamente sotto il massimo.
        r.ofs = [1799.9, -1799.9, 1799.9];
        let c = check(&r);
        assert_eq!(c.offset_ok, Some(true));
        assert!(c.offset_len > 1800.0);
        r.ofs = [0.0, -1800.0, 0.0];
        assert_eq!(check(&r).offset_ok, Some(false));
        r.ofs = [f32::NAN, 0.0, 0.0];
        assert_eq!(check(&r).offset_ok, Some(false));
        // Con un altro COMPASS_OFFS_MAX il limite segue il parametro.
        r.ofs = [900.0, 0.0, 0.0];
        let l = Limits {
            offs_max: Some(900.0),
            ..LIMITS
        };
        assert_eq!(check_report(&r, &l).offset_ok, Some(false));

        // Soglia del wiki sulla lunghezza: 600 non la supera, 600,1 sì.
        r.ofs = [0.0, 0.0, 600.0];
        assert!(!check(&r).offset_over_wiki);
        r.ofs = [0.0, 0.0, 600.1];
        assert!(check(&r).offset_over_wiki);
    }

    #[test]
    fn diag_and_offdiag_boundaries() {
        let mut r = report(MagCalStatus::MAG_CAL_SUCCESS);
        // Gli estremi 0,2 e 5,0 sono esclusi, come nel firmware.
        for (d, ok) in [
            (0.2, false),
            (0.2001, true),
            (4.999, true),
            (5.0, false),
            (f32::NAN, false),
        ] {
            r.diag = [1.0, d, 1.0];
            assert_eq!(check(&r).diag_ok, ok, "{d}");
        }
        r.diag = [1.0; 3];
        for (o, ok) in [
            (0.999, true),
            (-0.999, true),
            (1.0, false),
            (-1.0, false),
            (f32::NAN, false),
        ] {
            r.offdiag = [0.0, 0.0, o];
            assert_eq!(check(&r).offdiag_ok, ok, "{o}");
        }
    }

    #[test]
    fn orientation_is_judged_only_when_checked() {
        use MagCalStatus::*;
        // Una corsa precedente ha lasciato rollio 180° come rotazione
        // trovata: in FAILED, FAILED_RADIUS e nei codici 8-10 di master non
        // si sa se vale.
        for status in [
            MAG_CAL_FAILED,
            MAG_CAL_FAILED_RADIUS,
            MAG_CAL_FAILED_OFFSETS,
            MAG_CAL_FAILED_DIAG_SCALING,
            MAG_CAL_FAILED_RESIDUALS_HIGH,
        ] {
            let mut r = report(status);
            r.new_orientation = 8;
            let c = check(&r);
            assert_eq!(c.orientation_changed, None, "{status:?}");
            assert_eq!(c.orientation_pass, None, "{status:?}");
        }
        let r = report(MAG_CAL_SUCCESS);
        let checked = |l: Limits| orientation_checked(&r, &l);
        // COMPASS_AUTO_ROT 0 o ignoto: nessun controllo.
        assert!(!checked(Limits {
            auto_rot: Some(0),
            ..LIMITS
        }));
        assert!(!checked(Limits {
            auto_rot: None,
            ..LIMITS
        }));
        // Interna: rotazione ROTATION_NONE, controllo fatto, ORIENT non conta.
        assert!(checked(Limits {
            orient: Some(101),
            ..INTERNAL
        }));
        // Esterna: conta COMPASS_ORIENT dell'istanza.
        let external = Limits {
            external: Some(true),
            ..LIMITS
        };
        for (orient, ok) in [
            (Some(43), true),
            (Some(44), false),
            (Some(100), false),
            (Some(101), false),
            (Some(102), false),
            (None, false),
        ] {
            assert_eq!(checked(Limits { orient, ..external }), ok, "{orient:?}");
        }
        // Flag esterno ignoto: non si sa.
        assert!(!checked(Limits {
            external: None,
            ..LIMITS
        }));
        // Esterna con COMPASS_ORIENT personalizzato: rapporto non giudicato.
        let c = check_report(
            &r,
            &Limits {
                orient: Some(101),
                ..external
            },
        );
        assert_eq!((c.orientation_pass, c.orientation_changed), (None, None));
    }

    #[test]
    fn orientation_sentences() {
        use MagCalStatus::*;
        let sentence = |r: &MagReport| orientation_sentence(r, &check(r));
        let internal = |r: &MagReport| orientation_sentence(r, &check_report(r, &INTERNAL));

        // Riuscita con la rotazione configurata: superato anche con fiducia
        // sotto 2, che si mostra e non si giudica.
        let mut r = report(MAG_CAL_SUCCESS);
        r.orientation_confidence = 1.13;
        assert_eq!(check(&r).orientation_pass, Some(true));
        assert_eq!(
            sentence(&r),
            "Controllo dell'orientamento superato: la scheda conferma la rotazione configurata, «nessuna rotazione (ROTATION_NONE)» (fiducia 1,13)."
        );
        // Riuscita con la correzione: bussola esterna e AUTO_ROT 2 (`LIMITS`).
        r.new_orientation = 42;
        r.orientation_confidence = 5.0;
        assert_eq!(
            sentence(&r),
            "Controllo dell'orientamento superato: la scheda corregge la rotazione da «nessuna rotazione (ROTATION_NONE)» a «rollio 45°» (fiducia 5,00) e la salva con «Accetta»."
        );

        // FAILED_ORIENTATION con una rotazione trovata ma non applicata
        // (bussola interna): il firmware la manda solo con fiducia oltre 2.
        let mut r = report(MAG_CAL_FAILED_ORIENTATION);
        r.new_orientation = 2;
        r.orientation_confidence = 2.04;
        let c = check_report(&r, &INTERNAL);
        assert_eq!(c.orientation_pass, Some(false));
        assert_eq!(c.orientation_changed, Some(true));
        assert_eq!(
            internal(&r),
            "Controllo dell'orientamento non superato: la scheda ha trovato «imbardata 90°» al posto di «nessuna rotazione (ROTATION_NONE)» (fiducia 2,04, oltre 2) ma non la applica."
        );
        // Controllo non passato: nuova = vecchia, che non vuol dire
        // confermata.
        r.new_orientation = 0;
        r.orientation_confidence = 1.5;
        assert_eq!(check(&r).orientation_changed, Some(false));
        assert_eq!(
            sentence(&r),
            "Controllo dell'orientamento non superato: nessuna rotazione attendibile (fiducia 1,50, non oltre 2)."
        );

        // Non eseguito.
        let r = report(MAG_CAL_FAILED_RESIDUALS_HIGH);
        assert_eq!(
            sentence(&r),
            "Controllo dell'orientamento non eseguito, o non riconoscibile da questo rapporto."
        );
    }

    #[test]
    fn scale_pct_needs_a_finite_factor() {
        let mut r = report(MagCalStatus::MAG_CAL_SUCCESS);
        r.scale_factor = 0.85;
        let pct = check(&r).scale_pct.expect("presente");
        assert!((pct + 15.0).abs() < 1e-4, "{pct}");
        r.scale_factor = f32::NAN;
        assert_eq!(check(&r).scale_pct, None);
    }

    #[test]
    fn board_sentences() {
        use MagCalStatus::*;
        for (status, text) in [
            (MAG_CAL_SUCCESS, "La scheda: calibrazione riuscita."),
            (
                MAG_CAL_FAILED,
                "La scheda: calibrazione fallita, senza indicare il criterio.",
            ),
            (
                MAG_CAL_FAILED_ORIENTATION,
                "La scheda: orientamento non accettato.",
            ),
            (
                MAG_CAL_FAILED_RADIUS,
                "La scheda: raggio del campo fuori dai limiti.",
            ),
            (MAG_CAL_FAILED_OFFSETS, "La scheda: offset oltre il limite."),
            (
                MAG_CAL_FAILED_DIAG_SCALING,
                "La scheda: diagonale o fuori diagonale fuori dai limiti.",
            ),
            (
                MAG_CAL_FAILED_RESIDUALS_HIGH,
                "La scheda: residui oltre la soglia.",
            ),
        ] {
            assert_eq!(board_sentence(status), Some(text));
        }
        for status in [
            MAG_CAL_NOT_STARTED,
            MAG_CAL_WAITING_TO_START,
            MAG_CAL_RUNNING_STEP_ONE,
            MAG_CAL_RUNNING_STEP_TWO,
        ] {
            assert_eq!(board_sentence(status), None);
        }
    }

    #[test]
    fn computed_criteria_carry_their_limits() {
        let c = check(&report(MagCalStatus::MAG_CAL_SUCCESS));
        let rows = computed_criteria(&c, &LIMITS);
        assert_eq!(
            rows.map(|r| (r.cause, r.ok, r.limit)),
            [
                (
                    FailureCause::Offsets,
                    Some(true),
                    "componenti sotto 1800 mG (COMPASS_OFFS_MAX)".to_string()
                ),
                (
                    FailureCause::DiagScaling,
                    Some(true),
                    "diagonale fra 0,2 e 5, fuori diagonale sotto 1 (estremi esclusi)".to_string()
                ),
                (
                    FailureCause::ResidualsHigh,
                    Some(true),
                    "fino a 16 mG (COMPASS_CAL_FIT)".to_string()
                ),
            ]
        );
        // Bussola interna: soglia doppia, e la fonte lo dice.
        let c = check_report(&report(MagCalStatus::MAG_CAL_SUCCESS), &INTERNAL);
        assert_eq!(
            computed_criteria(&c, &INTERNAL)[2].limit,
            "fino a 32 mG (2 × COMPASS_CAL_FIT)"
        );
        let c = check_report(&report(MagCalStatus::MAG_CAL_SUCCESS), &NO_LIMITS);
        let rows = computed_criteria(&c, &NO_LIMITS);
        assert_eq!((rows[0].ok, rows[0].limit.as_str()), (None, UNKNOWN_LIMIT));
        assert_eq!((rows[2].ok, rows[2].limit.as_str()), (None, UNKNOWN_LIMIT));
        assert_eq!(
            COMPUTED_SOURCE,
            "calcolato da G-Controller sui numeri del rapporto"
        );
        assert_eq!(ADVICE_SOURCE, "consiglio di G-Controller");
    }

    #[test]
    fn judgement_lists_every_unmet_criterion() {
        use FailureCause::*;
        use MagCalStatus::*;
        let causes = |r: &MagReport| judge(r, &LIMITS).causes();

        // Copter-4.7.3: il FAILED generico si spiega dai numeri.
        let mut r = report(MAG_CAL_FAILED);
        r.fitness = 20.0;
        assert_eq!(causes(&r), [ResidualsHigh]);

        let mut r = report(MAG_CAL_FAILED);
        r.ofs = [1900.0, 0.0, 0.0];
        assert_eq!(causes(&r), [Offsets]);

        let mut r = report(MAG_CAL_FAILED);
        r.diag = [6.0, 1.0, 1.0];
        assert_eq!(causes(&r), [DiagScaling]);

        let mut r = report(MAG_CAL_FAILED);
        r.offdiag = [0.0, 1.2, 0.0];
        assert_eq!(causes(&r), [DiagScaling]);

        assert_eq!(causes(&report(MAG_CAL_FAILED)), [Other]);

        // Più numeri fuori limite: tutti, senza un "primo".
        let mut r = report(MAG_CAL_FAILED);
        r.fitness = 20.0;
        r.ofs = [1900.0, 0.0, 0.0];
        r.diag = [6.0, 1.0, 1.0];
        assert_eq!(causes(&r), [Offsets, DiagScaling, ResidualsHigh]);
        let j = judge(&r, &LIMITS);
        assert_eq!(j.board_success, Some(false));
        assert_eq!(j.board_cause, None);
        assert!(!j.any_disagreement());

        // La prima fase che non migliora lascia una fitness enorme o NaN.
        let mut r = report(MAG_CAL_FAILED);
        r.fitness = f32::NAN;
        assert_eq!(causes(&r), [ResidualsHigh]);

        // Limiti ignoti: si giudica solo quello che si può.
        let mut r = report(MAG_CAL_FAILED);
        r.fitness = 20.0;
        r.ofs = [1900.0, 0.0, 0.0];
        assert_eq!(judge(&r, &NO_LIMITS).causes(), [Other]);
        r.diag = [6.0, 1.0, 1.0];
        assert_eq!(judge(&r, &NO_LIMITS).causes(), [DiagScaling]);

        // Nessuna causa senza un fallimento della scheda.
        for status in [
            MAG_CAL_SUCCESS,
            MAG_CAL_NOT_STARTED,
            MAG_CAL_WAITING_TO_START,
            MAG_CAL_RUNNING_STEP_ONE,
            MAG_CAL_RUNNING_STEP_TWO,
        ] {
            assert!(causes(&report(status)).is_empty(), "{status:?}");
        }
        assert_eq!(
            judge(&report(MAG_CAL_RUNNING_STEP_TWO), &LIMITS).board_success,
            None
        );
    }

    /// I codici che manda `master` (4.8.0-dev, la versione della scheda):
    /// `fit_acceptable_status` dà il primo criterio che fallisce, nell'ordine
    /// NaN, raggio, offset, diagonale, fitness.
    #[test]
    fn master_failure_codes() {
        use FailureCause::*;
        use MagCalStatus::*;

        // Ogni codice da solo: la causa della scheda e il consiglio.
        for (status, cause, sentence) in [
            (
                MAG_CAL_FAILED_ORIENTATION,
                Orientation,
                "AHRS_ORIENTATION o COMPASS_ORIENTx",
            ),
            (MAG_CAL_FAILED_RADIUS, Radius, "Fix GPS e disturbi"),
            (
                MAG_CAL_FAILED_OFFSETS,
                Offsets,
                "Parti magnetizzate o COMPASS_OFFS_MAX troppo basso",
            ),
            (
                MAG_CAL_FAILED_DIAG_SCALING,
                DiagScaling,
                "Diagonale fuori dai limiti del firmware: disturbi o copertura",
            ),
            (
                MAG_CAL_FAILED_RESIDUALS_HIGH,
                ResidualsHigh,
                "Disturbi, copertura, cavi che si muovono",
            ),
        ] {
            let mut r = report(status);
            // I numeri confermano il codice della scheda.
            match cause {
                Offsets => r.ofs = [1900.0, 0.0, 0.0],
                DiagScaling => r.diag = [6.0, 1.0, 1.0],
                ResidualsHigh => r.fitness = 20.0,
                _ => {}
            }
            let j = judge(&r, &LIMITS);
            assert_eq!(j.board_success, Some(false), "{status:?}");
            assert_eq!(j.board_cause, Some(cause), "{status:?}");
            assert!(!j.any_disagreement(), "{status:?}");
            assert_eq!(j.causes(), [cause], "{status:?}");
            assert_eq!(advice(cause), sentence);
        }

        // FAILED_OFFSETS: la scheda si ferma agli offset, ma anche la
        // diagonale e la fitness sono fuori: si elencano tutte, senza doppi.
        let mut r = report(MAG_CAL_FAILED_OFFSETS);
        r.ofs = [0.0, 1850.0, 0.0];
        r.diag = [1.0, 0.1, 1.0];
        r.fitness = 40.0;
        let j = judge(&r, &LIMITS);
        assert_eq!(j.computed_failures, [DiagScaling, ResidualsHigh]);
        assert!(!j.any_disagreement());
        assert_eq!(j.causes(), [Offsets, DiagScaling, ResidualsHigh]);

        // FAILED_RADIUS dal raggio fuori da 150-950: offset fuori anche loro.
        let mut r = report(MAG_CAL_FAILED_RADIUS);
        r.ofs = [1900.0, 0.0, 0.0];
        assert_eq!(judge(&r, &LIMITS).causes(), [Radius, Offsets]);

        // FAILED_RESIDUALS_HIGH per una fitness NaN: una sola causa.
        let mut r = report(MAG_CAL_FAILED_RESIDUALS_HIGH);
        r.fitness = f32::NAN;
        assert_eq!(judge(&r, &LIMITS).causes(), [ResidualsHigh]);
    }

    #[test]
    fn the_board_verdict_wins() {
        use FailureCause::*;
        use MagCalStatus::*;

        // SUCCESS, ma con la soglia letta adesso la fitness è fuori: il
        // calcolo non coincide, l'esito resta riuscito e senza cause.
        let mut r = report(MAG_CAL_SUCCESS);
        r.fitness = 20.0;
        let j = judge(&r, &LIMITS);
        assert_eq!(j.board_success, Some(true));
        assert!(j.computed_failures.is_empty());
        assert!(j.disagrees(ResidualsHigh));
        assert!(!j.disagrees(Offsets));
        assert!(j.causes().is_empty());

        // Codice 10 con la fitness che il rapporto arrotonda alla soglia
        // (`sqrtf` di un valore appena sopra 256 dà 16): il calcolo la trova
        // rispettata, vale la scheda.
        let mut r = report(MAG_CAL_FAILED_RESIDUALS_HIGH);
        r.fitness = 16.0;
        let j = judge(&r, &LIMITS);
        assert!(j.disagrees(ResidualsHigh));
        assert_eq!(j.causes(), [ResidualsHigh]);

        // Codici 8 e 9 con i numeri nei limiti letti adesso.
        for (status, cause) in [
            (MAG_CAL_FAILED_OFFSETS, Offsets),
            (MAG_CAL_FAILED_DIAG_SCALING, DiagScaling),
        ] {
            let j = judge(&report(status), &LIMITS);
            assert!(j.disagrees(cause), "{status:?}");
            assert_eq!(j.board_success, Some(false));
            assert_eq!(j.causes(), [cause]);
        }

        // Limite ignoto: nessun disaccordo da dichiarare.
        let mut r = report(MAG_CAL_SUCCESS);
        r.fitness = 20.0;
        assert!(!judge(&r, &NO_LIMITS).any_disagreement());
        let j = judge(&report(MAG_CAL_FAILED_RESIDUALS_HIGH), &NO_LIMITS);
        assert!(!j.any_disagreement());

        // Orientamento: un SUCCESS con fiducia bassa non è un disaccordo.
        let mut r = report(MAG_CAL_SUCCESS);
        r.orientation_confidence = 1.1;
        assert!(!judge(&r, &LIMITS).any_disagreement());

        assert_eq!(
            DISAGREEMENT,
            "Il calcolo di G-Controller non coincide con l'esito della scheda: vale la scheda."
        );
    }

    /// Un criterio che la scheda ha già superato, per il suo codice, e che il
    /// calcolo trova fuori limite è un disaccordo, non una causa in più.
    #[test]
    fn criteria_the_board_already_passed() {
        use FailureCause::*;
        use MagCalStatus::*;
        let far = |status: MagCalStatus| {
            let mut r = report(status);
            r.ofs = [1900.0, 0.0, 0.0];
            r
        };

        // 6: fit superato prima del controllo dell'orientamento.
        let j = judge(&far(MAG_CAL_FAILED_ORIENTATION), &LIMITS);
        assert!(j.disagrees(Offsets));
        assert_eq!(j.causes(), [Orientation]);
        let mut r = report(MAG_CAL_FAILED_ORIENTATION);
        r.diag = [6.0, 1.0, 1.0];
        r.fitness = 20.0;
        let j = judge(&r, &LIMITS);
        assert!(j.disagrees(DiagScaling) && j.disagrees(ResidualsHigh));
        assert_eq!(j.causes(), [Orientation]);

        // 9: l'offset era già superato.
        let mut r = far(MAG_CAL_FAILED_DIAG_SCALING);
        r.diag = [6.0, 1.0, 1.0];
        let j = judge(&r, &LIMITS);
        assert!(j.disagrees(Offsets));
        assert!(!j.disagrees(DiagScaling));
        assert_eq!(j.causes(), [DiagScaling]);

        // 10 con fitness non NaN: offset e diagonale già superati.
        let mut r = far(MAG_CAL_FAILED_RESIDUALS_HIGH);
        r.fitness = 20.0;
        r.offdiag = [0.0, 1.5, 0.0];
        let j = judge(&r, &LIMITS);
        assert_eq!(j.disagreements, [Offsets, DiagScaling]);
        assert_eq!(j.causes(), [ResidualsHigh]);

        // 10 con fitness NaN: la scheda si è fermata subito, l'offset è una
        // causa in più.
        let mut r = far(MAG_CAL_FAILED_RESIDUALS_HIGH);
        r.fitness = f32::NAN;
        let j = judge(&r, &LIMITS);
        assert!(!j.any_disagreement());
        assert_eq!(j.causes(), [ResidualsHigh, Offsets]);

        // 5, 7 e 8: nessun criterio superato prima, quindi cause in più.
        assert_eq!(judge(&far(MAG_CAL_FAILED), &LIMITS).causes(), [Offsets]);
        let mut r = far(MAG_CAL_FAILED_OFFSETS);
        r.diag = [6.0, 1.0, 1.0];
        let j = judge(&r, &LIMITS);
        assert!(!j.any_disagreement());
        assert_eq!(j.causes(), [Offsets, DiagScaling]);
        let j = judge(&far(MAG_CAL_FAILED_RADIUS), &LIMITS);
        assert!(!j.any_disagreement());
        assert_eq!(j.causes(), [Radius, Offsets]);
    }

    #[test]
    fn advice_texts() {
        assert_eq!(advice(FailureCause::Radius), "Fix GPS e disturbi");
        assert_eq!(
            advice(FailureCause::Orientation),
            "AHRS_ORIENTATION o COMPASS_ORIENTx"
        );
        assert_eq!(
            advice(FailureCause::ResidualsHigh),
            "Disturbi, copertura, cavi che si muovono"
        );
        assert_eq!(
            advice(FailureCause::Offsets),
            "Parti magnetizzate o COMPASS_OFFS_MAX troppo basso"
        );
        assert_eq!(
            advice(FailureCause::DiagScaling),
            "Diagonale fuori dai limiti del firmware: disturbi o copertura"
        );
        assert_eq!(
            advice(FailureCause::Other),
            "Calibrazione fallita: leggi i messaggi della scheda"
        );
    }

    #[test]
    fn orientation_words() {
        use MavSensorOrientation::*;
        let words = |o: MavSensorOrientation| super::orientation_words(o as u8);
        assert_eq!(words(MAV_SENSOR_ROTATION_NONE), "nessuna");
        assert_eq!(
            words(MAV_SENSOR_ROTATION_ROLL_180_YAW_90),
            "rollio 180° · imbardata 90°"
        );
        assert_eq!(words(MAV_SENSOR_ROTATION_PITCH_270), "beccheggio 270°");
        assert_eq!(words(MAV_SENSOR_ROTATION_CUSTOM), "personalizzata");
        assert_eq!(words(MAV_SENSOR_ROTATION_YAW_45), "imbardata 45°");
        assert_eq!(
            words(MAV_SENSOR_ROTATION_ROLL_90_PITCH_68_YAW_293),
            "rollio 90° · beccheggio 68,8° · imbardata 293,3°"
        );
        assert_eq!(
            words(MAV_SENSOR_ROTATION_ROLL_90_PITCH_315),
            "rollio 90° · beccheggio 315°"
        );
    }

    #[test]
    fn rotations_the_crate_does_not_know() {
        assert_eq!(super::orientation_words(41), "beccheggio 7°");
        assert_eq!(super::orientation_words(42), "rollio 45°");
        assert_eq!(super::orientation_words(43), "rollio 315°");
        assert_eq!(super::orientation_words(101), "personalizzata 1");
        assert_eq!(super::orientation_words(102), "personalizzata 2");
        assert_eq!(super::orientation_words(44), "sconosciuta (44)");
        assert_eq!(super::orientation_words(255), "sconosciuta (255)");

        // Un rapporto con rotazioni 42 e 43 si giudica come gli altri.
        let mut r = report(MagCalStatus::MAG_CAL_FAILED_ORIENTATION);
        r.old_orientation = 42;
        r.new_orientation = 43;
        r.orientation_confidence = 5.0;
        let c = check(&r);
        assert_eq!(c.orientation_changed, Some(true));
        assert_eq!(c.orientation_pass, Some(false));
        assert!(orientation_sentence(&r, &c).contains("«rollio 315°» al posto di «rollio 45°»"));
    }

    #[test]
    fn repeat_tracker_after_two() {
        use FailureCause::*;
        let mut t = RepeatTracker::default();
        assert!(!t.record(&[Radius]));
        assert!(t.record(&[Radius]));
        assert!(t.record(&[Radius]));

        let mut t = RepeatTracker::default();
        assert!(!t.record(&[Radius]));
        assert!(!t.record(&[Orientation]));
        assert!(t.record(&[Orientation]));

        // Basta una causa in comune fra due fallimenti di fila.
        let mut t = RepeatTracker::default();
        assert!(!t.record(&[ResidualsHigh, Offsets]));
        assert!(t.record(&[Offsets]));
        assert!(!t.record(&[DiagScaling]));

        t.clear();
        assert!(!t.record(&[DiagScaling]));
    }

    #[test]
    fn extra3_rate_reads_either_name() {
        assert_eq!(extra3_rate(&dump_18_11()), Some(("MAV1_EXTRA3", 2.0)));
        let only_sr0: HashMap<String, f32> = [("SR0_EXTRA3".to_string(), 0.0)].into();
        assert_eq!(extra3_rate(&only_sr0), Some(("SR0_EXTRA3", 0.0)));
        assert_eq!(extra3_rate(&HashMap::new()), None);
    }
}
