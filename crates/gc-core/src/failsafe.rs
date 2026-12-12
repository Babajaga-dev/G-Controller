//! I failsafe scritti per esteso: per ognuno l'evento che lo fa scattare (con i
//! numeri letti dalla scheda), l'azione che il firmware compie e se è attivo.
//! I valori vengono dai metadati incorporati (`params::meta`); cause, azioni e
//! ripieghi sono quelli del sorgente di ArduCopter master: `read_radio` e
//! `set_throttle_and_failsafe` (`ArduCopter/radio.cpp`), `failsafe_*_on_event`,
//! `handle_battery_failsafe` e `do_failsafe_action` (`ArduCopter/events.cpp`),
//! `update_failsafes` e `check_failsafe_types`
//! (`libraries/AP_BattMonitor/AP_BattMonitor_Backend.cpp`), `ekf_check` e
//! `ekf_over_threshold` (`ArduCopter/ekf_check.cpp`), `fence_check`
//! (`ArduCopter/fence.cpp`), `crash_check` (`ArduCopter/crash_check.cpp`) e
//! `Copter::set_mode` (`ArduCopter/mode.cpp`). Ciò che non è stato verificato
//! porta a schermo «da verificare al banco».
//!
//! Un valore che qui non ha un testo dà `None`: chi mostra usa il nome dei
//! metadati e dice «nome del firmware, senza traduzione», mai una parola
//! inventata. Una soglia che per il firmware vuol dire «spento» (0) si dice
//! «soglia disattivata», mai come un numero.
//!
//! Il recinto si mostra e si consiglia, ma non entra nel giudizio del pezzo
//! «Failsafe» (`checks`): qui non c'è nessun giudizio, solo descrizione e consigli.
//! Le parole per un valore non letto, in dubbio o assente sono quelle di
//! `config::hold_text`.

use crate::calc::battery::threshold_advice;
use crate::checks::ParamLookup;
use crate::config::{hold_text, known, Hold};
use crate::text::it_num;

/// Che cosa fa scattare un failsafe.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Trigger {
    Radio,
    BatteryLow,
    BatteryCritical,
    Gcs,
    Ekf,
    Fence,
    /// Il controllo d'urto (`FS_CRASH_CHECK`): spegne i motori in volo.
    Crash,
}

impl Trigger {
    pub fn title(self) -> &'static str {
        match self {
            Trigger::Radio => "Joypad perso (radio)",
            Trigger::BatteryLow => "Batteria bassa",
            Trigger::BatteryCritical => "Batteria critica",
            Trigger::Gcs => "G-Controller perso",
            Trigger::Ekf => "Stima della posizione (EKF)",
            Trigger::Fence => "Recinto",
            Trigger::Crash => "Urto rilevato",
        }
    }
}

const ALL: [Trigger; 7] = [
    Trigger::Radio,
    Trigger::BatteryLow,
    Trigger::BatteryCritical,
    Trigger::Gcs,
    Trigger::Ekf,
    Trigger::Fence,
    Trigger::Crash,
];

/// Il parametro che sceglie l'azione di `t`.
pub fn action_param(t: Trigger) -> &'static str {
    match t {
        Trigger::Radio => "FS_THR_ENABLE",
        Trigger::BatteryLow => "BATT_FS_LOW_ACT",
        Trigger::BatteryCritical => "BATT_FS_CRT_ACT",
        Trigger::Gcs => "FS_GCS_ENABLE",
        Trigger::Ekf => "FS_EKF_ACTION",
        Trigger::Fence => "FENCE_ACTION",
        Trigger::Crash => "FS_CRASH_CHECK",
    }
}

/// Un valore di azione: il numero, che cosa fa la scheda e, per le azioni che
/// chiedono la posizione, dove ripiega il firmware quando non c'è (il cambio di
/// modo fallisce con «requires position»: `Copter::set_mode`).
type Entry = (i32, &'static str, Option<&'static str>);

const RTL: &str = "rientra al punto di decollo e atterra (RTL)";
const LAND: &str = "atterra (Land)";
const SMART_RTL: &str = "rientra per la stessa strada (SmartRTL); se non può, rientra al punto di decollo e atterra (RTL)";
const SMART_LAND: &str = "rientra per la stessa strada (SmartRTL); se non può, atterra (Land)";
const BRAKE_LAND: &str = "frena e si ferma (Brake); se non può, atterra (Land)";
const AUTO_DO: &str = "in una missione Auto raggiunge l'atterraggio della missione (DO_LAND_START o DO_RETURN_PATH_START), altrimenti rientra come RTL";
const TERMINATE: &str = "spegne subito i motori, anche in volo (Terminate)";
const DISABLED: &str = "non fa niente (failsafe disattivato)";
/// Il valore 2 di `FS_THR_ENABLE` e di `FS_GCS_ENABLE` (`CONTINUE_MISSION`,
/// tolto nella 4.0): il firmware fa RTL; la missione in Auto continua solo con
/// i bit di `FS_OPTIONS`, qualunque sia il valore.
const RETIRED: &str = "rientra come RTL (valore non più in uso dalla 4.0: la missione in Auto si fa continuare con FS_OPTIONS)";

const FALL_LAND: Option<&str> = Some("senza posizione ripiega: atterra (Land)");
const FALL_RTL_LAND: Option<&str> = Some("senza posizione ripiega: prova RTL, poi atterra (Land)");

/// `FS_THR_ENABLE` (`FS_THR_Action`).
const RADIO: &[Entry] = &[
    (0, DISABLED, None),
    (1, RTL, FALL_LAND),
    (2, RETIRED, FALL_LAND),
    (3, LAND, None),
    (4, SMART_RTL, FALL_RTL_LAND),
    (5, SMART_LAND, FALL_LAND),
    (6, AUTO_DO, FALL_RTL_LAND),
    (7, BRAKE_LAND, FALL_LAND),
];

/// `FS_GCS_ENABLE` (`FS_GCS_Action`).
const GCS: &[Entry] = &[
    (0, DISABLED, None),
    (1, RTL, FALL_LAND),
    (2, RETIRED, FALL_LAND),
    (3, SMART_RTL, FALL_RTL_LAND),
    (4, SMART_LAND, FALL_LAND),
    (5, LAND, None),
    (6, AUTO_DO, FALL_RTL_LAND),
    (7, BRAKE_LAND, FALL_LAND),
];

/// `BATT_FS_LOW_ACT` e `BATT_FS_CRT_ACT` (`FailsafeAction`).
const BATTERY: &[Entry] = &[
    (0, "avvisa soltanto, non agisce", None),
    (1, LAND, None),
    (2, RTL, FALL_LAND),
    (3, SMART_RTL, FALL_RTL_LAND),
    (4, SMART_LAND, FALL_LAND),
    (5, TERMINATE, None),
    (6, AUTO_DO, FALL_RTL_LAND),
    (7, BRAKE_LAND, FALL_LAND),
];

/// `FS_EKF_ACTION` (`failsafe_ekf_event`).
const EKF: &[Entry] = &[
    (0, "segnala soltanto", None),
    (
        1,
        "atterra (Land) se il modo in uso richiede la posizione",
        None,
    ),
    (
        2,
        "passa ad AltHold se il modo in uso richiede la posizione; con il joypad perso, o se AltHold non entra, atterra (Land)",
        None,
    ),
    (3, "atterra (Land) da qualunque modo", None),
];

/// `FENCE_ACTION` (`AC_Fence::Action`, `fence_check`).
const FENCE: &[Entry] = &[
    (0, "segnala soltanto", None),
    (1, RTL, FALL_LAND),
    (2, LAND, None),
    (3, SMART_RTL, FALL_RTL_LAND),
    (4, BRAKE_LAND, FALL_LAND),
    (5, SMART_LAND, FALL_LAND),
];

/// `FS_CRASH_CHECK` (`crash_check`: ogni valore diverso da 0 lo accende).
const CRASH: &[Entry] = &[
    (0, "non fa niente (controllo disattivato)", None),
    (1, "spegne i motori (disarma)", None),
];

fn table(param: &str) -> Option<&'static [Entry]> {
    match param {
        "FS_THR_ENABLE" => Some(RADIO),
        "FS_GCS_ENABLE" => Some(GCS),
        "BATT_FS_LOW_ACT" | "BATT_FS_CRT_ACT" => Some(BATTERY),
        "FS_EKF_ACTION" => Some(EKF),
        "FENCE_ACTION" => Some(FENCE),
        "FS_CRASH_CHECK" => Some(CRASH),
        _ => None,
    }
}

/// Un intero da un valore di parametro; `None` se ha decimali o non è finito.
fn int(value: f32) -> Option<i32> {
    (value.is_finite() && value.fract() == 0.0 && value.abs() < 1.0e6).then_some(value as i32)
}

fn entry(param: &str, value: f32) -> Option<&'static Entry> {
    let n = int(value)?;
    table(param)?.iter().find(|e| e.0 == n)
}

/// Che cosa fa la scheda con `value` di `param`; `None` se il valore o il
/// parametro non hanno un testo (la pagina mostra allora il nome dei metadati).
pub fn action_text(param: &str, value: f32) -> Option<&'static str> {
    entry(param, value).map(|e| e.1)
}

/// Dove ripiega il firmware con `value` di `param` quando non c'è la posizione
/// (nessun fix 3D); `None` se l'azione non la chiede.
pub fn position_fallback(param: &str, value: f32) -> Option<&'static str> {
    entry(param, value).and_then(|e| e.2)
}

/// Un failsafe descritto.
#[derive(Debug, Clone, PartialEq)]
pub struct Line {
    pub trigger: Trigger,
    /// L'evento con i numeri letti: un numero non noto è «— (motivo)», una
    /// soglia che il firmware tratta come spenta è «soglia disattivata».
    pub when: String,
    /// L'azione. `None` sia se il parametro dell'azione non è noto sia se il
    /// valore non ha un testo: li distingue `action`.
    pub then: Option<String>,
    /// Se scatta davvero (`None` se non si sa).
    pub active: Option<bool>,
    /// Il valore del parametro dell'azione (`action_param`), o perché non è
    /// noto. Con `then` a `None` e un valore, la pagina mostra il nome dei
    /// metadati di quel valore.
    pub action: Result<f32, Hold>,
}

/// Il valore di `name` (`known` lo dà sempre finito), o la parola del motivo per cui non c'è.
fn value(p: &dyn ParamLookup, name: &str) -> Result<f32, &'static str> {
    match known(p, name) {
        Ok((v, _)) => Ok(v),
        Err(h) => Err(hold_text(h)),
    }
}

fn read(p: &dyn ParamLookup, name: &str) -> Option<f32> {
    value(p, name).ok()
}

/// Il valore di `name` con l'unità, o «— (motivo)» se non è noto.
fn num(p: &dyn ParamLookup, name: &str, unit: &str) -> String {
    match value(p, name) {
        Ok(v) => format!("{} {unit}", it_num(v)).trim_end().to_string(),
        Err(why) => format!("— ({why})"),
    }
}

/// Una causa di un failsafe a più cause (la batteria).
enum Cause {
    /// Accesa: può far scattare il failsafe.
    On(String),
    /// Forse accesa: un numero non è noto, o dipende da ciò che i parametri
    /// non dicono.
    Maybe(String),
    /// Spenta dal firmware: il nome e il valore che la spengono.
    Off(String),
}

fn off(name: &str, v: f32) -> Cause {
    Cause::Off(format!("{name} = {}", it_num(v)))
}

/// La causa a tensione: `volt` sotto la soglia per più di `BATT_LOW_TIMER`. Il
/// firmware la spegne con soglia o timer a 0 o meno (`update_failsafes`,
/// `check_failsafe_types`); la tensione è quella misurata o, con
/// `BATT_FS_VOLTSRC` 1, quella stimata a riposo (ogni altro valore: misurata).
fn voltage_cause(p: &dyn ParamLookup, volt: &str) -> Cause {
    let source = match value(p, "BATT_FS_VOLTSRC") {
        Ok(1.0) => "tensione stimata a riposo (BATT_FS_VOLTSRC = 1)".to_string(),
        Ok(_) => "tensione".to_string(),
        Err(why) => format!("tensione misurata o stimata a riposo (BATT_FS_VOLTSRC {why})"),
    };
    let text = format!(
        "{source} sotto {} per più di {} ({volt}, BATT_LOW_TIMER)",
        num(p, volt, "V"),
        num(p, "BATT_LOW_TIMER", "s")
    );
    match (value(p, volt), value(p, "BATT_LOW_TIMER")) {
        (Ok(v), _) if v <= 0.0 => off(volt, v),
        (_, Ok(t)) if t <= 0.0 => off("BATT_LOW_TIMER", t),
        (Ok(_), Ok(_)) => Cause::On(text),
        _ => Cause::Maybe(text),
    }
}

/// La causa a capacità: carica residua (capacità meno il consumato) sotto
/// `mah`. Il firmware la guarda solo se il sensore misura la corrente, cosa
/// che i parametri non dicono: accesa resta «forse».
fn capacity_cause(p: &dyn ParamLookup, mah: &str) -> Cause {
    match value(p, mah) {
        Ok(m) if m <= 0.0 => off(mah, m),
        Ok(m) => Cause::Maybe(format!(
            "carica residua sotto {} mAh ({mah}; solo se la scheda misura la corrente)",
            it_num(m)
        )),
        Err(why) => Cause::Maybe(format!("carica residua sotto — ({why}) ({mah})")),
    }
}

fn battery_causes(p: &dyn ParamLookup, t: Trigger) -> [Cause; 2] {
    let (volt, mah) = match t {
        Trigger::BatteryCritical => ("BATT_CRT_VOLT", "BATT_CRT_MAH"),
        _ => ("BATT_LOW_VOLT", "BATT_LOW_MAH"),
    };
    [voltage_cause(p, volt), capacity_cause(p, mah)]
}

const MONITOR_OFF: &str = "sensore della batteria disattivato (BATT_MONITOR = 0)";

fn battery_when(p: &dyn ParamLookup, t: Trigger) -> String {
    if read(p, "BATT_MONITOR") == Some(0.0) {
        return MONITOR_OFF.to_string();
    }
    let causes = battery_causes(p, t);
    let live: Vec<&str> = causes
        .iter()
        .filter_map(|c| match c {
            Cause::On(s) | Cause::Maybe(s) => Some(s.as_str()),
            Cause::Off(_) => None,
        })
        .collect();
    let dead: Vec<&str> = causes
        .iter()
        .filter_map(|c| match c {
            Cause::Off(s) => Some(s.as_str()),
            _ => None,
        })
        .collect();
    match (live.is_empty(), dead.is_empty()) {
        (true, _) => format!("soglia disattivata ({})", dead.join(", ")),
        (false, true) => live.join(", oppure "),
        (false, false) => format!(
            "{}; soglia disattivata ({})",
            live.join(", oppure "),
            dead.join(", ")
        ),
    }
}

/// Il failsafe di batteria scatta davvero: con il sensore acceso e una causa
/// accesa; spento senza sensore (`BATT_MONITOR` 0: nessun driver) o con tutte
/// le cause spente.
fn battery_active(p: &dyn ParamLookup, t: Trigger) -> Option<bool> {
    let monitor = read(p, "BATT_MONITOR");
    if monitor == Some(0.0) {
        return Some(false);
    }
    let causes = battery_causes(p, t);
    if causes.iter().all(|c| matches!(c, Cause::Off(_))) {
        return Some(false);
    }
    let on = causes.iter().any(|c| matches!(c, Cause::On(_)));
    (on && monitor.is_some()).then_some(true)
}

/// Il failsafe radio (`read_radio`, `set_throttle_and_failsafe`): nessun
/// ingresso (ricevitore o RC_CHANNELS_OVERRIDE) per `RC_FS_TIMEOUT`, oppure gas
/// a `FS_THR_VALUE` o meno per 3 letture di fila.
fn radio_when(p: &dyn ParamLookup) -> String {
    format!(
        "nessun comando dal joypad per {} (RC_FS_TIMEOUT), oppure gas a {} o meno per 3 letture di fila (FS_THR_VALUE)",
        num(p, "RC_FS_TIMEOUT", "s"),
        num(p, "FS_THR_VALUE", "µs")
    )
}

/// Il failsafe di G-Controller (`failsafe_gcs_check`): l'ultimo messaggio dal
/// sysid di G-Controller (heartbeat, RC_CHANNELS_OVERRIDE o MANUAL_CONTROL:
/// `sysid_mygcs_seen`) più vecchio di `FS_GCS_TIMEOUT`.
fn gcs_when(p: &dyn ParamLookup) -> String {
    format!(
        "nessun messaggio di G-Controller (heartbeat o comandi del joypad) per più di {} (FS_GCS_TIMEOUT)",
        num(p, "FS_GCS_TIMEOUT", "s")
    )
}

/// Il failsafe dell'EKF (`ekf_check` a 10 Hz: un contatore che sale a ogni
/// controllo fallito e scende a ogni riuscito, a 10 scatta, quindi circa 1 s e
/// non 10 di fila; `ekf_over_threshold`): due varianze fra bussola, velocità e
/// posizione alla soglia, o la velocità al doppio senza flusso ottico, oppure
/// nessuna posizione. Il controllo non conta finché la stima non ha un'origine
/// (`ekf_check` esce subito). Soglia a 0 o meno: spento.
fn ekf_when(p: &dyn ParamLookup) -> String {
    match value(p, "FS_EKF_THRESH") {
        Ok(t) if t <= 0.0 => format!("soglia disattivata (FS_EKF_THRESH = {})", it_num(t)),
        Ok(t) => format!(
            "per circa 1 s almeno due varianze fra bussola, velocità e posizione raggiungono {} (la velocità da sola se raggiunge {}, senza flusso ottico), oppure la stima perde la posizione (FS_EKF_THRESH); non conta finché la stima non ha un'origine",
            it_num(t),
            it_num(2.0 * t)
        ),
        Err(why) => format!(
            "per circa 1 s le varianze della stima oltre la soglia — ({why}), oppure la stima perde la posizione (FS_EKF_THRESH); non conta finché la stima non ha un'origine"
        ),
    }
}

/// Il controllo d'urto (`crash_check`): costanti del firmware, nessun parametro.
const CRASH_WHEN: &str = "in volo (non in Acro né in Flip), per 2 s inclinato oltre 15° e più di 30° fuori dall'assetto voluto, con accelerazione sotto 3 m/s² e velocità sotto 10 m/s";

fn when(trigger: Trigger, p: &dyn ParamLookup) -> String {
    match trigger {
        Trigger::Radio => radio_when(p),
        Trigger::BatteryLow | Trigger::BatteryCritical => battery_when(p, trigger),
        Trigger::Gcs => gcs_when(p),
        Trigger::Ekf => ekf_when(p),
        Trigger::Fence => fence_when(p),
        Trigger::Crash => CRASH_WHEN.to_string(),
    }
}

/// Una voce del recinto per il bit `bit` di `FENCE_TYPE`, col suo numero.
fn fence_part(p: &dyn ParamLookup, bit: u8) -> String {
    let Some(label) = FENCE_TYPES.iter().find(|(b, _)| *b == bit).map(|e| e.1) else {
        return format!("tipo {bit} (non riconosciuto)");
    };
    match bit {
        0 => format!("{label} {} (FENCE_ALT_MAX)", num(p, "FENCE_ALT_MAX", "m")),
        1 => format!(
            "{label}, raggio {} (FENCE_RADIUS)",
            num(p, "FENCE_RADIUS", "m")
        ),
        3 => format!(
            "{label} {} (FENCE_ALT_MIN), attiva solo dopo averla raggiunta",
            num(p, "FENCE_ALT_MIN", "m")
        ),
        _ => label.to_string(),
    }
}

/// Con `FENCE_ENABLE` 0 il recinto può accendersi da solo: l'auto-accensione di
/// `AC_Fence` (`auto_enable_fence_after_takeoff` per `FENCE_AUTOENABLE` 1 e 2,
/// `auto_enable_fence_on_arming` per 3) non guarda `FENCE_ENABLE`. Il valore
/// letto di `FENCE_AUTOENABLE` o il motivo per cui non c'è.
enum AutoEnable {
    /// 0: mai da solo.
    Never,
    /// 1, 2 o 3: dice a parole quando.
    When(&'static str, f32),
    /// Un valore che il firmware non prevede.
    Unknown(f32),
    /// Non letto.
    Unread(&'static str),
}

fn auto_enable(p: &dyn ParamLookup) -> AutoEnable {
    match value(p, "FENCE_AUTOENABLE") {
        Err(why) => AutoEnable::Unread(why),
        Ok(0.0) => AutoEnable::Never,
        Ok(v) if v == 1.0 || v == 2.0 => AutoEnable::When("a fine decollo automatico", v),
        Ok(v) if v == 3.0 => AutoEnable::When("all'armamento", v),
        Ok(v) => AutoEnable::Unknown(v),
    }
}

/// Ciò che si aggiunge alla frase del recinto: vuoto se `FENCE_ENABLE` è
/// acceso, non è letto o l'auto-accensione è spenta.
fn fence_auto_clause(p: &dyn ParamLookup) -> String {
    if read(p, "FENCE_ENABLE") != Some(0.0) {
        return String::new();
    }
    match auto_enable(p) {
        AutoEnable::Never => String::new(),
        AutoEnable::When(when, v) => format!(
            "; con FENCE_ENABLE = 0 si accende da solo {when} (FENCE_AUTOENABLE = {})",
            it_num(v)
        ),
        AutoEnable::Unknown(v) => format!(
            "; con FENCE_ENABLE = 0 non si sa se si accende da solo: FENCE_AUTOENABLE = {}: valore non riconosciuto",
            it_num(v)
        ),
        AutoEnable::Unread(why) => format!(
            "; con FENCE_ENABLE = 0 non si sa se si accende da solo: FENCE_AUTOENABLE — ({why})"
        ),
    }
}

fn fence_when(p: &dyn ParamLookup) -> String {
    let types = match value(p, "FENCE_TYPE") {
        Ok(v) => v,
        Err(why) => {
            return format!(
                "esce dal recinto; tipo — ({why}) (FENCE_TYPE){}",
                fence_auto_clause(p)
            )
        }
    };
    let Some(mask) = bits(types) else {
        return format!(
            "esce dal recinto; tipo {}: {NOT_A_MASK} (FENCE_TYPE){}",
            it_num(types),
            fence_auto_clause(p)
        );
    };
    if mask == 0 {
        return "nessun recinto scelto (FENCE_TYPE = 0)".to_string();
    }
    let parts: Vec<String> = (0..MASK_BITS)
        .filter(|b| mask & (1 << b) != 0)
        .map(|b| fence_part(p, b))
        .collect();
    format!(
        "esce dal recinto: {}{}",
        parts.join("; "),
        fence_auto_clause(p)
    )
}

/// Oltre 100 m fuori dal recinto il firmware atterra comunque
/// (`AC_FENCE_GIVE_UP_DISTANCE` in `fence_check`).
const FENCE_FAR: &str = "oltre 100 m fuori dal recinto atterra (Land)";

/// Con l'Advanced Failsafe nella build, Terminate passa da `gcs_terminate`,
/// che senza `AFS_ENABLE` non fa niente; senza, è `disarm` (`do_failsafe_action`).
const TERMINATE_AFS: &str =
    "con l'Advanced Failsafe nella build decidono AFS_ENABLE e AFS_TERM_ACTION (da verificare al banco)";

/// L'azione per esteso: il testo del valore più ciò che dipende da altri
/// parametri (il recinto lontano, Terminate con l'Advanced Failsafe).
fn then(trigger: Trigger, p: &dyn ParamLookup, action: f32) -> Option<String> {
    let text = action_text(action_param(trigger), action)?;
    let extra = match (trigger, int(action)) {
        (Trigger::Fence, Some(1 | 3 | 4 | 5)) => Some(FENCE_FAR),
        (Trigger::BatteryLow | Trigger::BatteryCritical, Some(5))
            if known(p, "AFS_ENABLE") != Err(Hold::Absent) =>
        {
            Some(TERMINATE_AFS)
        }
        _ => None,
    };
    Some(match extra {
        Some(e) => format!("{text}; {e}"),
        None => text.to_string(),
    })
}

fn active(t: Trigger, p: &dyn ParamLookup, action: Option<f32>) -> Option<bool> {
    let action = action?;
    if action == 0.0 {
        return Some(false);
    }
    match t {
        Trigger::BatteryLow | Trigger::BatteryCritical => battery_active(p, t),
        Trigger::Ekf => read(p, "FS_EKF_THRESH").map(|th| th > 0.0),
        Trigger::Fence => {
            // Spento da `FENCE_ENABLE` ma con l'auto-accensione scatta lo
            // stesso (`AC_Fence`: `auto_enable_fence_*` non guardano
            // `_enabled`); «non attivo» solo con entrambi spenti.
            if read(p, "FENCE_ENABLE")? == 0.0 {
                match auto_enable(p) {
                    AutoEnable::Never => return Some(false),
                    AutoEnable::Unknown(_) | AutoEnable::Unread(_) => return None,
                    AutoEnable::When(..) => {}
                }
            }
            bits(read(p, "FENCE_TYPE")?).map(|m| m != 0)
        }
        Trigger::Radio | Trigger::Gcs | Trigger::Crash => Some(true),
    }
}

/// Tutti i failsafe, nell'ordine di `Trigger`.
pub fn lines(p: &dyn ParamLookup) -> Vec<Line> {
    ALL.iter()
        .map(|&trigger| {
            let action = read(p, action_param(trigger));
            Line {
                trigger,
                when: when(trigger, p),
                then: action.and_then(|v| then(trigger, p, v)),
                active: active(trigger, p, action),
                action: known(p, action_param(trigger)).map(|(v, _)| v),
            }
        })
        .collect()
}

/// I bit di `FS_OPTIONS` (numero del bit, testo).
const OPTIONS: &[(u8, &str)] = &[
    (0, "continua la missione in Auto se si perde il joypad"),
    (1, "continua la missione in Auto se si perde G-Controller"),
    (2, "continua in Guided se si perde il joypad"),
    (3, "continua un atterraggio in corso, qualunque failsafe"),
    (4, "continua nei modi pilotati se si perde G-Controller"),
    (5, "rilascia la pinza (Gripper) a ogni failsafe"),
];

/// I bit di `FENCE_TYPE`.
const FENCE_TYPES: &[(u8, &str)] = &[
    (0, "quota massima"),
    (1, "cerchio attorno al punto di decollo"),
    (2, "cerchi e poligoni di inclusione ed esclusione"),
    (3, "quota minima"),
];

/// Quanti bit di una maschera si guardano.
const MASK_BITS: u8 = 24;

/// La parola per un valore a maschera che non si scompone in bit.
const NOT_A_MASK: &str = "valore non scomponibile in bit";

/// Un valore a maschera come intero: `None` se ha decimali, è negativo o non
/// finito.
fn bits(value: f32) -> Option<u32> {
    (value.is_finite() && value.fract() == 0.0 && (0.0..16_777_216.0).contains(&value))
        .then_some(value as u32)
}

/// Perché `value` non si legge come maschera di bit (`FS_OPTIONS`,
/// `FENCE_TYPE`); `None` se si scompone. Con un valore così `options_text` e
/// `fence_types_text` danno un elenco vuoto, come per «nessun bit acceso»: la
/// pagina mostra questa parola al posto dell'elenco.
pub fn not_a_mask(value: f32) -> Option<&'static str> {
    bits(value).is_none().then_some(NOT_A_MASK)
}

fn bits_text(value: f32, table: &[(u8, &'static str)]) -> Vec<&'static str> {
    let Some(mask) = bits(value) else {
        return Vec::new();
    };
    table
        .iter()
        .filter(|(b, _)| mask & (1 << b) != 0)
        .map(|(_, t)| *t)
        .collect()
}

/// I bit accesi che la tabella non conosce.
fn unknown_bits(value: f32, table: &[(u8, &str)]) -> Vec<u8> {
    let Some(mask) = bits(value) else {
        return Vec::new();
    };
    (0..MASK_BITS)
        .filter(|b| mask & (1 << b) != 0 && !table.iter().any(|(t, _)| t == b))
        .collect()
}

/// I bit accesi di `FS_OPTIONS` in italiano. Vuoto se nessun bit è acceso o se
/// il valore non si scompone (lo dice `not_a_mask`); i bit senza testo li dà
/// `options_unknown`.
pub fn options_text(value: f32) -> Vec<&'static str> {
    bits_text(value, OPTIONS)
}

/// I bit accesi di `FS_OPTIONS` che non hanno un testo.
pub fn options_unknown(value: f32) -> Vec<u8> {
    unknown_bits(value, OPTIONS)
}

/// I bit accesi di `FENCE_TYPE` in italiano. I bit senza testo li dà
/// `fence_types_unknown` (`lines` li nomina «tipo N (non riconosciuto)»).
pub fn fence_types_text(value: f32) -> Vec<&'static str> {
    bits_text(value, FENCE_TYPES)
}

/// I bit accesi di `FENCE_TYPE` che non hanno un testo.
pub fn fence_types_unknown(value: f32) -> Vec<u8> {
    unknown_bits(value, FENCE_TYPES)
}

fn has_fix(gps_fix_type: Option<u8>) -> bool {
    gps_fix_type.is_some_and(|f| f >= 3)
}

/// Il recinto chiede la posizione per armare se ha un cerchio o un poligono ed
/// è acceso o ad accensione automatica (`AC_Fence::pre_arm_check`, chiamato da
/// `AP_Arming::fence_checks`).
fn fence_position_advice(p: &dyn ParamLookup) -> Option<&'static str> {
    let on = |name| read(p, name).is_some_and(|v| v != 0.0);
    if !on("FENCE_ENABLE") && !on("FENCE_AUTOENABLE") {
        return None;
    }
    match read(p, "FENCE_TYPE").and_then(bits) {
        Some(m) if m & 0b110 != 0 => {
            Some("il recinto con un cerchio o un poligono chiede la posizione per armare")
        }
        Some(_) => None,
        None => Some(
            "se il recinto ha un cerchio o un poligono chiede la posizione per armare (FENCE_TYPE non noto)",
        ),
    }
}

/// Consigli, mai blocchi. `gps_fix_type` è il fix del GPS (`None` se non si sa:
/// vale come nessun fix 3D confermato); `cells` le celle della batteria del
/// profilo (`Airframe::cells`), per i consigli sulle soglie della batteria fuori
/// ordine (`calc::battery::threshold_advice`). Niente sui mAh consumati: il
/// sensore di corrente della scheda non vede il ramo degli ESC.
pub fn advice(p: &dyn ParamLookup, gps_fix_type: Option<u8>, cells: u8) -> Vec<String> {
    let mut out = Vec::new();
    if read(p, "BATT_FS_LOW_ACT") == Some(0.0) {
        out.push("con batteria bassa la scheda avvisa soltanto".to_string());
    }
    if read(p, "FS_GCS_ENABLE") == Some(0.0) {
        out.push("se G-Controller si perde la scheda non fa niente".to_string());
    }
    if !has_fix(gps_fix_type) {
        if let Some(a) = fence_position_advice(p) {
            out.push(a.to_string());
        }
        let falls: Vec<String> = ALL
            .iter()
            .filter(|&&t| lines_active(p, t))
            .filter_map(|&t| {
                let v = read(p, action_param(t))?;
                let fall = position_fallback(action_param(t), v)?;
                Some(format!("{}: {fall}", t.title()))
            })
            .collect();
        if !falls.is_empty() {
            out.push(format!(
                "senza fix 3D del GPS il firmware può ripiegare (decide la posizione della stima, non il solo GPS): {}",
                falls.join("; ")
            ));
        }
    }
    out.extend(threshold_advice(p, cells));
    out
}

fn lines_active(p: &dyn ParamLookup, t: Trigger) -> bool {
    active(t, p, read(p, action_param(t))) == Some(true)
}
