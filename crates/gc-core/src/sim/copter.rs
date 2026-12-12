//! Le decisioni di ArduCopter nel veicolo finto: che cosa fa la scheda con
//! MANUAL_CONTROL, con i modi, con l'armamento, con il comando di volo del finto
//! (`fly`) e con i failsafe della radio, della GCS, dell'EKF e della batteria. È il solo
//! proprietario di armato, modo, `system_status` e failsafe del finto: tiene la cellula del
//! volo (`sim::flight::Airframe`: moto, GPS, EKF, batteria), la comanda (decollo, ritorno,
//! Land, fermo sul punto, disarmo) e legge da lei `land_complete`, i `flags` dell'EKF, la
//! casa e la batteria. Il modello è puro: gli istanti arrivano da fuori (`on_manual`,
//! `on_gcs_heartbeat`, `on_command`, `tick`), senza thread e senza un orologio suo, e i
//! parametri si leggono a ogni chiamata, come la scheda li legge a ogni giro. I fatti del
//! firmware del volo e dei failsafe dell'EKF e della batteria, con le loro fonti su master,
//! stanno nel commento di `sim::flight`.
//!
//! I PWM e gli ingressi dei canali vengono da `pilot::board::BoardModel`, l'unica copia
//! della catena di ArduCopter (`manual_override`, `pwm_to_angle_dz_trim`,
//! `pwm_to_range_dz`, banda della salita). La scheda ha ArduCopter V4.8.0-dev, cioè master
//! (01/12/2026). Le regole sono state lette nel codice di ArduCopter-stable V4.7.3
//! (`.superpowers/sdd/Piano_Joypad/firmware-facts-arming.md` e
//! `Piano_Calibrazioni/firmware-facts.md`, punti 8 e 9) e riverificate su master
//! (`Piano_Base_G-Controller/firmware-4.8-dev-facts.md`): `GCS_Common.cpp`
//! (`handle_manual_control`, `handle_command_do_set_mode`,
//! `handle_command_component_arm_disarm`), `RC_Channel.cpp`, `RC_Channels.cpp`, `radio.cpp`,
//! `events.cpp`, `mode.cpp`, `AP_Arming.cpp`, `AP_Arming_Copter.cpp`, `motors.cpp` e
//! `GCS_MAVLink_Copter.cpp`. Dove master e la 4.7.3 differiscono il modello segue master, e
//! il commento lo dice con «master (4.8.0-dev)» e con quello che faceva la 4.7.3. Il modello
//! manda solo testi e ACK che la scheda manda: i rifiuti di un comando di armamento hanno
//! tutti il prefisso «Arm: » e la gravità CRITICAL (i «PreArm: » sono solo i testi
//! periodici, fuori dal modello), «RC overrides cleared by pilot input» è NOTICE, gli altri
//! testi WARNING.
//!
//! Il modello parte come la scheda appena accesa: disarmata, a terra, in Stabilize
//! (`INITIAL_MODE` di fabbrica), senza ingresso RC né GPS. La cellula si accende al primo
//! istante che il modello vede: già allineata se il fix dell'ambiente è 3D (il modello
//! nuovo, e il finto con `start_aligned`), a freddo con `set_cold` (il finto di
//! fabbrica). È l'unica fonte dell'armamento
//! del finto: `SimState::copter` ne è la copia a ogni giro, e `set_armed` (anche quello di
//! `FakeVehicle`) è il gancio dei test. Il tempo
//! dall'accensione parte dal primo istante che il modello vede. Un parametro che manca vale
//! il suo valore di fabbrica (vedi `firmware_default`: quelli letti sono gli stessi nella
//! 4.7.3 e su master).
//!
//! La scheda ha due segni di «RC visto»: «has had override», acceso subito da
//! `set_override` (spegne «RC not found»), e «ha mai visto un ingresso», acceso al
//! `read_input` che segue, prima del failsafe sul gas di quel pacchetto. Il modello li
//! unisce in `rc_seen`, acceso dal primo pacchetto che aggiorna almeno un canale.
//!
//! Il failsafe sul gas e il rifiuto «Arm: Throttle below failsafe» valgono con il gas
//! **uguale o sotto** `FS_THR_VALUE`: master (4.8.0-dev) confronta con `<=`
//! (`Copter::set_throttle_and_failsafe` in `radio.cpp`,
//! `AP_Arming_Copter::rc_throttle_failsafe_checks`), la 4.7.3 con `<`.
//!
//! L'armamento con la levetta (`RC_Channels::rudder_arm_disarm_check`, chiamato da
//! `read_input` a ogni ingresso nuovo, override compresi; uguale nella 4.7.3): con
//! `ARMING_RUDDER` ≠ 0 (2 di fabbrica in Copter; ogni valore diverso da 0 arma) l'imbardata
//! tenuta oltre +4000 per 3 s arma la scheda con i controlli dell'armamento; con 2 sotto
//! −4000 per 3 s la disarma, con il gas a 0, a terra o anche in volo nei modi con il gas
//! manuale (Stabilize, Acro, SystemId, Turtle: `AP_Arming_Copter::disarm`); con 0 niente.
//! Con il joypad vuol dire che la levetta dell'imbardata a fondo corsa arma: il cancello
//! vuole `ARMING_RUDDER` 0.
//!
//! «Check FS_THR_VALUE» (`AP_Arming_Copter::parameter_checks`, uguale nella 4.7.3): con
//! `FS_THR_ENABLE` ≠ 0 l'armamento si rifiuta se `RC3_MIN` ≤ `FS_THR_VALUE` + 10 o
//! `FS_THR_VALUE` < 910, primo testo del blocco dei controlli.
//!
//! Il bit 14 di `RC_OPTIONS` («Clear MAVLink overrides on any stick input», nuovo su master
//! (4.8.0-dev), assente nella 4.7.3, spento di fabbrica): con il bit acceso e gli override
//! attivi, una levetta della radio fuori dal centro (`!in_raw_trim_dz()` sul valore grezzo
//! del ricevitore) fa dire alla scheda «RC overrides cleared by pilot input» (NOTICE) e
//! spegne gli override della GCS (`RC_Channels::read_input`, `should_ignore_overrides`,
//! `set_gcs_overrides_enabled(false)`, che li azzera). Da lì ogni MANUAL_CONTROL si scarta
//! in silenzio (`RC_Channel::set_override` esce subito): nessun canale si muove e nessun
//! ingresso nuovo arriva, ma il pacchetto conta ancora come contatto con la GCS. Senza
//! ricevente il valore grezzo è 0 (`Linux::RCInput::read` dà 0 per un canale che non ha
//! mai ricevuto), fuori dal centro: la scheda spegne gli override **al primo
//! MANUAL_CONTROL** (che vale ancora), e così il modello, che non ha ricevente. Confidenza
//! media: dipende da quale `RCInput` usa la scheda, da confermare al banco; il modello sta
//! sul lato severo. Il gancio `pilot_stick_moved` è la levetta di una radio con la
//! ricevente, fra due pacchetti. Gli override tornano solo con un interruttore della radio
//! con la funzione `RC_OVERRIDE_ENABLE` alto, che il modello non ha: tornano con un modello
//! nuovo (il riavvio della scheda).
//!
//! Semplificazioni del finto. Ognuna sta dal lato più severo della scheda, o non può
//! nascondere un errore di G-Controller per il motivo detto:
//! - i due segni di «RC visto» sono uno solo: con `RC_OVERRIDE_TIME` 0 o il bit 1 di
//!   `RC_OPTIONS` la scheda direbbe «Throttle below failsafe» (radio_in 0) e il modello «RC
//!   not found»: rifiutano tutti e due, cambia solo il testo, e il cancello vieta quei
//!   valori;
//! - la posizione è quella dell'EKF della cellula (`position_ok`: i `flags`, come
//!   `ekf_has_absolute_position`, e nessun failsafe dell'EKF, `system.cpp`); la home nasce
//!   quando l'EKF la fissa e resta fino al riavvio (un modello nuovo);
//! - nessuna stima dell'altitudine: «Need Alt Estimate» e «need alt estimate» non escono
//!   mai. La scheda ha il barometro, e al banco la stima c'è sempre;
//! - nessuno stato «non inizializzata»: `system_status` non vale mai BOOT. Il finto parte
//!   già pronto, come la scheda pochi secondi dopo l'accensione;
//! - l'azione dei failsafe: per la radio quella di `flight::thr_action` (1 e 2 RTL, 3 e
//!   ogni valore oltre 7 Land, 4-7 non modellati e segnati da `not_modelled`); per la GCS
//!   RTL con `FS_GCS_ENABLE` 1, Land con 5, ogni altro valore «non modellato»
//!   (`FsAction::NotModelled`): il failsafe scatta lo stesso, con i suoi testi, e il finto
//!   atterra. RTL è `set_mode_RTL_or_land_with_pause`, Land `set_mode_land_with_pause`: un
//!   Land di un failsafe sta fermo 4 s (`LAND_WITH_DELAY_MS`) prima di scendere;
//! - `set_mode` non conosce `FLTMODE_GCSBLOCK` («GCS entry disabled»): quel parametro vale
//!   0 di fabbrica. Non nasconde un errore di G-Controller, che tratta ogni ACK FAILED allo
//!   stesso modo qualunque sia il motivo (il rifiuto si prova con `refuse_mode`). Il
//!   recupero dal recinto («in fence recovery») è stato tolto da `Copter::set_mode` sulla
//!   testa di master il 01/12/2026 (commit «Copter: remove the fence recovery mode-change
//!   lock»; c'era nella 4.7.3): può esserci sulla scheda, il cui build è precedente. Non
//!   modellato: il finto non ha recinto;
//! - niente ritardo dell'armamento: la scheda tiene i motori al minimo per i primi istanti
//!   dopo l'armamento, e in quel tempo `should_disarm_on_failsafe` è vero. A terra il modello
//!   disarma lo stesso; solo un decollo nei primi istanti (che la scheda non permette)
//!   cambierebbe, e G-Controller non decolla mai così presto;
//! - il failsafe della batteria è solo quello della tensione bassa (`BATT_LOW_VOLT`,
//!   `BATT_LOW_TIMER`, `BATT_FS_LOW_ACT`, come master: vedi `sim::flight`); quelli critici e
//!   dei mAh non ci sono, e `not_modelled` lo dice. Nessuna pinza (bit 5 di `FS_OPTIONS`
//!   senza effetto): la scheda non ha pinza;
//! - i controlli dell'armamento che il modello non ha non rifiutano mai: «Safety Switch»
//!   (su master al posto di «Hardware safety switch» della 4.7.3), «Mission: Zero takeoff
//!   altitude», «Power off pending» (su master anche fra i controlli obbligatori, quindi
//!   anche nell'armamento forzato), «Duplicate Aux Switch Options» e «Mode channel and
//!   RC%d_OPTION conflict» (su master anche fra i testi periodici «PreArm: »), tutti nuovi
//!   o cambiati su master (4.8.0-dev). Il lato permissivo: il finto arma dove la scheda
//!   potrebbe rifiutare. Non nasconde un errore di G-Controller, che mostra il testo del
//!   rifiuto com'è e tratta ogni ACK FAILED allo stesso modo; il cancello vuole `RC1..4_OPTION`
//!   a 0 e `FLTMODE_CH` 0;
//! - il bit 14 di `RC_OPTIONS`: il modello non ha ricevente, quindi dopo «RC overrides
//!   cleared by pilot input» i canali tengono l'ultimo `radio_in` e nessun ingresso nuovo
//!   arriva: il failsafe radio scatta `RC_FS_TIMEOUT` dopo, dove una scheda con la radio
//!   accesa volerebbe con le levette della radio. Il lato severo per G-Controller, che vede
//!   il flusso perso in ogni caso. Gli override «attivi» del gancio `pilot_stick_moved`
//!   sono quelli dell'ultimo ingresso entro `RC_OVERRIDE_TIME` (negativo: per sempre), non
//!   azzerati dal failsafe GCS; sulla scheda canale per canale;
//! - «in atterraggio» (bit 3 di `FS_OPTIONS`) è `is_landing` di master: il modo Land e il
//!   sottomodo LAND dell'RTL (`mode.h`, `mode_rtl.cpp`), letto dalla cellula;
//! - in Auto `should_disarm_on_failsafe` vale «a terra» (la scheda guarda anche
//!   `auto_armed`); Auto non si usa con il joypad;
//! - il failsafe GCS azzera gli override (`clear_overrides`, fatto A3): nel modello non sono
//!   più attivi (il gancio `pilot_stick_moved` non spegne più niente) e i canali tengono
//!   `radio_in` come sulla scheda; il failsafe radio conta comunque dall'ultimo ingresso
//!   nuovo, che senza contatto con la GCS non arriva;
//! - RC_CHANNELS_OVERRIDE non esiste nel modello: G-Controller non lo manda, e senza di lui
//!   il modello va in failsafe prima della scheda;
//! - il volo: armata, con la salita sopra la banda tenuta 0,5 s (fuori da RTL, Land,
//!   SmartRTL e Auto RTL), con NAV_TAKEOFF accettato o con `fly(true)` la cellula decolla e
//!   fa la rotta fissa di `sim::flight`; in RTL e in Land la cellula fa il ritorno e la
//!   discesa di master, e il modello disarma con `land_complete`; un disarmo in volo fa
//!   cadere la cellula sul punto;
//! - NAV_TAKEOFF si accetta in AltHold, Loiter e PosHold (la rotta fissa) e in Guided
//!   (dritto alla quota sopra casa e fermo lì, il «Decolla» della schermata di volo,
//!   `flight::ClimbPlan`); gli altri modi con il decollo dell'utente (Auto e i modi che il
//!   finto non vola) no, il lato severo;
//! - `ARMING_SKIPCHK` e `PILOT_SPD_UP` non si leggono: i controlli si fanno sempre tutti
//!   (il cancello vuole `ARMING_SKIPCHK` 0), e la salita sopra la banda chiede sempre di
//!   salire. Anche in Guided e Auto il gas si controlla all'armamento (più severo);
//! - i controlli all'armamento sono quelli del pilota («Check FS_THR_VALUE», failsafe, RC,
//!   posizione, modo, gas, levette) più i motivi del finto che il modello non conosce (le
//!   calibrazioni,
//!   vedi `set_other_reasons`), messi nel blocco della libreria fra «RC not found» e
//!   «Need Position Estimate»; «Leaning» non c'è (il finto è sempre in piano);
//! - i modi che una scheda quadricottero non ha sono i numeri senza nome e
//!   Heli_Autorotate; il gancio `set_mode` non li prende.
//!
//! Da confermare al banco (o in SITL), perché i file dei fatti non li fissano:
//! - DO_AUX_FUNCTION accetta ogni funzione, anche una che Copter non ha, e rifiuta (DENIED)
//!   param2 oltre 2;
//! - DO_SET_MODE senza `MAV_MODE_FLAG_CUSTOM_MODE_ENABLED` in param1 è DENIED, e un numero
//!   senza modo dà «No such mode N»;
//! - NAV_TAKEOFF: con param3 0 AltHold rifiuta, e una quota ≤ 0 si rifiuta;
//! - Auto RTL ha `is_autopilot` vero (è un sottomodo di Auto);
//! - con il bit 14 di `RC_OPTIONS` acceso e nessuna ricevente, che la scheda spenga gli
//!   override al primo MANUAL_CONTROL (letto in `Linux::RCInput::read`; dipende dalla
//!   sottoclasse di `RCInput` della scheda): il modello lo fa, il lato severo, e il
//!   cancello vuole il bit spento;
//! - le azioni dei failsafe con i valori «non modellati» di `FS_THR_ENABLE` e
//!   `FS_GCS_ENABLE` (vedi le semplificazioni);
//! - il valore iniziale di `throttle_zero`: falso, perché sulla scheda `ap` è una struttura
//!   azzerata all'avvio. Il modello lo tiene falso: prima del primo ingresso non disarma una
//!   scheda in volo in Stabilize o Acro per un failsafe, e non conta il disarmo automatico
//!   senza gas a molla; il primo pacchetto lo aggiorna comunque;
//! - il conto di «throttle too high» in `set_mode`: la formula di
//!   `get_pilot_desired_throttle` (metà corsa all'hover, expo da `MOT_THST_HOVER`) e i
//!   limiti 0,125-0,6875 dell'hover vengono dal codice, non dai file dei fatti.

use std::collections::{BTreeSet, VecDeque};
use std::sync::Arc;
use std::time::{Duration, Instant};

use mavlink::dialects::ardupilotmega::{
    EkfStatusFlags, MavCmd, MavParamType, MavResult, MavSeverity, MavState, COMMAND_LONG_DATA,
    MANUAL_CONTROL_DATA,
};

use super::dynamics::{self, PilotInput};
use super::flight::{
    self, Airframe, GpsEnv, Snapshot, ACTION_LAND, ACTION_NONE, ACTION_RTL, LAND_PAUSE_S,
};
use crate::checks::ParamLookup;
use crate::pilot::board::{BoardModel, Ch};
use crate::pilot::returning;
use crate::training::World;

const STABILIZE: u32 = dynamics::STABILIZE;
const ACRO: u32 = 1;
const ALT_HOLD: u32 = 2;
const AUTO: u32 = 3;
const GUIDED: u32 = 4;
const LOITER: u32 = 5;
const RTL: u32 = 6;
const LAND: u32 = 9;
const DRIFT: u32 = 11;
const THROW: u32 = 18;
const GUIDED_NOGPS: u32 = 20;
const SMART_RTL: u32 = 21;

/// Modi in cui `allows_arming` è falso: AutoTune, Brake, Circle, Flip, Land, RTL,
/// SmartRTL, SystemID, Avoid_ADSB, Follow, Auto RTL. Auto a parte (bit 0 di
/// `AUTO_OPTIONS`).
const NOT_ARMABLE: [u32; 11] = [15, 17, 7, 14, LAND, RTL, SMART_RTL, 25, 19, 23, 27];
/// Modi con `requires_GPS`: Auto, Guided, Loiter, RTL, Circle, Drift, PosHold, Brake,
/// Throw, Avoid_ADSB, SmartRTL, Follow, ZigZag, Auto RTL.
const NEEDS_POSITION: [u32; 14] = [
    AUTO, GUIDED, 5, RTL, 7, DRIFT, 16, 17, THROW, 19, SMART_RTL, 23, 24, 27,
];
/// Modi che la 4.7 rifiuta durante il failsafe radio: Stabilize, Acro, Drift, Turtle.
const NEED_RC: [u32; 4] = [STABILIZE, ACRO, DRIFT, 28];
/// I modi che `Copter::should_disarm_on_failsafe` nomina (`case STABILIZE: case ACRO:`):
/// lì disarma anche in volo con il gas a zero. Non è `has_manual_throttle()`, che vale
/// anche per SystemId e Turtle (vedi `HAS_MANUAL_THROTTLE`).
const FAILSAFE_DISARM_MODES: [u32; 2] = [STABILIZE, ACRO];
/// Modi con `is_autopilot` nella 4.7: Auto, Circle, Guided, Guided_NoGPS, Land, RTL,
/// SmartRTL, Avoid_ADSB, Follow, ZigZag, Brake, Auto RTL.
const AUTOPILOT: [u32; 12] = [
    AUTO,
    7,
    GUIDED,
    GUIDED_NOGPS,
    LAND,
    RTL,
    SMART_RTL,
    19,
    23,
    24,
    17,
    27,
];
/// Modi in cui NAV_TAKEOFF decolla: AltHold, Loiter, PosHold.
const TAKEOFF_MODES: [u32; 3] = [ALT_HOLD, LOITER, 16];
/// Il margine sull'hover sotto cui il gas non solleva il drone con le levette: la metà
/// corsa dà l'hover con un errore di `f32`.
const TAKEOFF_THRUST_MARGIN: f32 = 1.001;
/// La salita sopra la banda, tenuta così a lungo, fa decollare il finto.
const TAKEOFF_CLIMB: Duration = Duration::from_millis(500);
/// `ekf_check`: 10 giri a 10 Hz per accendere e per spegnere il failsafe dell'EKF.
const EKF_CHECK: Duration = Duration::from_secs(1);
/// `EKF_CHECK_WARNING_TIME`: il testo «EKF variance» al più ogni tanto.
const EKF_WARNING: Duration = Duration::from_secs(30);
/// `rc_arm_checks` guarda le levette solo con un ingresso non più vecchio di così.
const RC_ARM_INPUT_AGE: Duration = Duration::from_secs(1);
/// `THROTTLE_ZERO_DEBOUNCE_TIME_MS`: il gas è «a zero» dopo così tanto dall'ultimo
/// pacchetto con il gas sopra 0.
const THROTTLE_ZERO_DEBOUNCE: Duration = Duration::from_millis(400);
/// `FS_COUNTER`: letture di fila con il gas uguale o sotto `FS_THR_VALUE`.
const FS_COUNTER: u8 = 3;
/// I due param2 dell'armamento forzato.
const FORCE_MAGIC: [f32; 2] = [2989.0, 21196.0];
/// Param2 dello spegnimento forzato.
const FORCE_DISARM: f32 = 21196.0;
/// `MAV_MODE_FLAG_CUSTOM_MODE_ENABLED`.
const CUSTOM_MODE_ENABLED: u32 = 1;

/// Bit di `FS_OPTIONS`: il failsafe radio continua in Auto.
const FS_RC_CONTINUE_IF_AUTO: u32 = 0;
/// Bit di `FS_OPTIONS`: il failsafe GCS continua in Auto.
const FS_GCS_CONTINUE_IF_AUTO: u32 = 1;
/// Bit di `FS_OPTIONS`: il failsafe radio continua in Guided.
const FS_RC_CONTINUE_IF_GUIDED: u32 = 2;
/// Bit di `FS_OPTIONS`: ogni failsafe continua se sta atterrando.
const FS_CONTINUE_IF_LANDING: u32 = 3;
/// Bit di `FS_OPTIONS`: il failsafe GCS continua se il pilota ha il comando.
const FS_GCS_CONTINUE_IF_PILOT: u32 = 4;
/// Bit di `RC_OPTIONS`: ignora gli override.
const RC_IGNORE_OVERRIDES: u32 = 1;
/// Bit di `RC_OPTIONS`: all'armamento il gas deve essere a zero.
const RC_ARMING_CHECK_THROTTLE: u32 = 5;
/// Bit di `RC_OPTIONS`: niente controllo di rollio, beccheggio e imbardata all'armamento.
const RC_ARMING_SKIP_RPY: u32 = 6;
/// Bit di `RC_OPTIONS` (`CLEAR_OVERRIDES_BY_RC`, master 4.8.0-dev): una levetta vera mossa
/// spegne gli override della GCS.
const RC_CLEAR_OVERRIDES_BY_RC: u32 = 14;
/// Il testo della scheda quando il bit 14 di `RC_OPTIONS` spegne gli override.
pub const OVERRIDES_CLEARED: &str = "RC overrides cleared by pilot input";
/// Bit di `PILOT_THR_BHV`: gas a molla, «feedback from mid stick».
const THR_FEEDBACK_FROM_MID: u32 = 0;
/// Bit di `AUTO_OPTIONS`: Auto si può armare.
const AUTO_ALLOW_ARMING: u32 = 0;
/// `ARMING_RUDDER` `ARMDISARM`: la levetta dell'imbardata arma e disarma.
const RUDDER_ARM_DISARM: i64 = 2;
/// `control_in` dell'imbardata oltre il quale `rudder_arm_disarm_check` conta (su ±4500),
/// uguale nella 4.7.3.
const RUDDER_THRESHOLD: i32 = 4000;
/// Quanto l'imbardata va tenuta oltre la soglia per armare o disarmare: il letterale
/// 3000 ms di `RC_Channels::rudder_arm_disarm_check`, uguale nella 4.7.3.
const RUDDER_HOLD: Duration = Duration::from_millis(3000);
/// I modi con `has_manual_throttle()` vero (`mode.h`): Stabilize, Acro, SystemId, Turtle.
/// Il modello li usa dove master chiama `has_manual_throttle()`: il disarmo con la levetta
/// (`AP_Arming_Copter::disarm`), «Throttle too high» all'armamento
/// (`AP_Arming_Copter::arm_checks`), «throttle too high» del cambio di modo
/// (`Copter::set_mode`) e il gas basso del disarmo automatico (`Copter::auto_disarm_check`).
const HAS_MANUAL_THROTTLE: [u32; 4] = [STABILIZE, ACRO, 25, 28];
/// Bit di `GUID_OPTIONS`: Guided si arma anche senza la GCS (`ModeGuided::allows_arming`).
const GUID_ALLOW_ARMING_FROM_TX: u32 = 0;
/// `FS_THR_VALUE` più basso che «Check FS_THR_VALUE» accetta.
const FS_THR_VALUE_LOWEST: i64 = 910;

/// Lo stato del modello, per i test e per il finto.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CopterView {
    pub armed: bool,
    /// `custom_mode` di ArduCopter.
    pub mode: u32,
    /// In volo (il contrario di `land_complete`).
    pub flying: bool,
    pub radio_failsafe: bool,
    pub gcs_failsafe: bool,
    pub ekf_failsafe: bool,
    pub battery_failsafe: bool,
    /// `radio_in` di RC1..RC4 in µs: 0 finché il canale non ha mai avuto un override.
    pub channels: [u16; 4],
    /// La scheda ha visto un ingresso RC (vedi il commento del modulo).
    pub rc_seen: bool,
    /// Gli override della GCS valgono: falso dopo «RC overrides cleared by pilot input»
    /// (bit 14 di `RC_OPTIONS`, vedi il commento del modulo).
    pub gcs_overrides: bool,
    pub gps_fix: u8,
    pub home: bool,
}

/// Una risposta della scheda alla GCS.
#[derive(Debug, Clone, PartialEq)]
pub enum Reply {
    /// COMMAND_ACK.
    Ack(MavCmd, MavResult),
    /// STATUSTEXT.
    Text(MavSeverity, String),
}

/// Il valore di fabbrica dei parametri che il modello legge: lo stesso nella 4.7.3 e su
/// master (4.8.0-dev).
fn firmware_default(name: &str) -> Option<f32> {
    Some(match name {
        "MAV_SYSID" => 1.0,
        "MAV_GCS_SYSID" => 255.0,
        "MAV_GCS_SYSID_HI" => 0.0,
        "FS_THR_ENABLE" => 1.0,
        "FS_THR_VALUE" => 975.0,
        "RC_FS_TIMEOUT" => 1.0,
        "FS_GCS_ENABLE" => 0.0,
        "FS_GCS_TIMEOUT" => 5.0,
        "FS_OPTIONS" => 16.0,
        "RC_OVERRIDE_TIME" => 3.0,
        "RC_OPTIONS" => 32.0,
        "PILOT_THR_BHV" => 0.0,
        "DISARM_DELAY" => 10.0,
        "AUTO_OPTIONS" => 0.0,
        // `ARMING_RUDDER_DEFAULT` fuori da Plane: `ARMDISARM`.
        "ARMING_RUDDER" => 2.0,
        "GUID_OPTIONS" => 0.0,
        "MOT_THST_HOVER" => 0.35,
        "THR_DZ" => 100.0,
        "RC1_MIN" | "RC2_MIN" | "RC3_MIN" | "RC4_MIN" => 1100.0,
        "RC1_MAX" | "RC2_MAX" | "RC3_MAX" | "RC4_MAX" => 1900.0,
        "RC1_TRIM" | "RC2_TRIM" | "RC3_TRIM" | "RC4_TRIM" => 1500.0,
        // `set_default_dead_zone` di radio.cpp.
        "RC1_DZ" | "RC2_DZ" | "RC4_DZ" => 20.0,
        "RC3_DZ" => 30.0,
        _ => return None,
    })
}

/// I parametri dati, con il valore di fabbrica per quelli che mancano.
struct WithDefaults<'a>(&'a dyn ParamLookup);

impl ParamLookup for WithDefaults<'_> {
    fn value(&self, name: &str) -> Option<f32> {
        self.0.value(name).or_else(|| firmware_default(name))
    }

    fn kind(&self, name: &str) -> Option<MavParamType> {
        self.0
            .kind(name)
            .or_else(|| firmware_default(name).map(|_| MavParamType::MAV_PARAM_TYPE_REAL32))
    }

    fn all_read(&self) -> bool {
        self.0.all_read()
    }

    fn doubt(&self, name: &str) -> Option<crate::checks::Doubt> {
        self.0.doubt(name)
    }
}

fn bit(n: i64, b: u32) -> bool {
    (n >> b) & 1 == 1
}

/// Secondi di un parametro come durata: i negativi valgono 0, un valore enorme è «mai».
fn seconds(v: f32) -> Duration {
    Duration::try_from_secs_f32(v.max(0.0)).unwrap_or(Duration::MAX)
}

/// I parametri che il modello usa, letti una volta per chiamata.
struct Settings {
    mav_sysid: i64,
    gcs_sysid: i64,
    gcs_sysid_hi: i64,
    fs_thr_enable: i64,
    fs_thr_value: i64,
    rc_fs_timeout: Duration,
    fs_gcs_enable: i64,
    fs_gcs_timeout: Duration,
    fs_options: i64,
    rc_options: i64,
    /// Gli override valgono: `RC_OVERRIDE_TIME` non 0 (negativo: per sempre) e il bit 1 di
    /// `RC_OPTIONS` spento.
    overrides: bool,
    /// Quanto resta attivo un override dopo l'ultimo valore (`get_override_timeout_ms`);
    /// `None` con `RC_OVERRIDE_TIME` negativo, che non scade mai.
    override_timeout: Option<Duration>,
    thr_bhv: i64,
    disarm_delay: Duration,
    auto_options: i64,
    /// `ARMING_RUDDER`: 0 spento, 2 arma e disarma, ogni altro valore arma (vedi
    /// `rudder_check`).
    arming_rudder: i64,
    /// `GUID_OPTIONS`: il bit 0 lascia armare in Guided anche senza la GCS.
    guid_options: i64,
    /// `RC3_MIN`, il minimo del canale del gas (`RCMAP_THROTTLE` 3, voluto dal cancello).
    rc3_min: i64,
    /// `MOT_THST_HOVER`, la spinta di hover (0..1).
    thst_hover: f32,
    /// `None` con parametri che la scheda non può avere (non interi a 16 bit): allora
    /// MANUAL_CONTROL non muove nessun canale.
    board: Option<BoardModel>,
    /// I parametri del volo, dell'EKF e della batteria (`sim::flight`).
    flight: flight::Settings,
}

impl Settings {
    fn read(p: &dyn ParamLookup) -> Settings {
        let p = WithDefaults(p);
        let num = |name: &str| p.value(name).unwrap_or(0.0);
        // Interi della scheda: il cast satura, NaN dà 0.
        let int = |name: &str| num(name) as i64;
        let rc_options = int("RC_OPTIONS");
        let override_time = num("RC_OVERRIDE_TIME");
        Settings {
            mav_sysid: int("MAV_SYSID"),
            gcs_sysid: int("MAV_GCS_SYSID"),
            gcs_sysid_hi: int("MAV_GCS_SYSID_HI"),
            fs_thr_enable: int("FS_THR_ENABLE"),
            fs_thr_value: int("FS_THR_VALUE"),
            rc_fs_timeout: seconds(num("RC_FS_TIMEOUT")),
            fs_gcs_enable: int("FS_GCS_ENABLE"),
            fs_gcs_timeout: seconds(num("FS_GCS_TIMEOUT")),
            fs_options: int("FS_OPTIONS"),
            rc_options,
            // `get_override_timeout_ms`: un tempo che in millisecondi vale 0 spegne gli
            // override.
            overrides: (override_time < 0.0 || (override_time * 1000.0) as u32 > 0)
                && !bit(rc_options, RC_IGNORE_OVERRIDES),
            override_timeout: (override_time >= 0.0).then(|| seconds(override_time)),
            thr_bhv: int("PILOT_THR_BHV"),
            // `constrain_int16(disarm_delay, 0, INT8_MAX)` secondi.
            disarm_delay: Duration::from_secs(int("DISARM_DELAY").clamp(0, 127) as u64),
            auto_options: int("AUTO_OPTIONS"),
            arming_rudder: int("ARMING_RUDDER"),
            guid_options: int("GUID_OPTIONS"),
            rc3_min: int("RC3_MIN"),
            thst_hover: num("MOT_THST_HOVER"),
            board: BoardModel::from_params(&p).ok(),
            flight: flight::Settings::read(p.0),
        }
    }

    /// La «mia GCS» (`GCS::sysid_is_gcs`): con `MAV_GCS_SYSID_HI` ≤ `MAV_GCS_SYSID` il solo
    /// sysid, altrimenti l'intervallo chiuso fra i due. Su master (4.8.0-dev) i due
    /// parametri e `MAV_SYSID` sono a 32 bit (fino a 4294967295; nella 4.7.3 il confronto era
    /// lo stesso): letti come `i64`, un valore oltre 255 non è mai uguale al sysid a 8 bit di
    /// un pacchetto, come sulla scheda.
    fn is_gcs(&self, sysid: u8) -> bool {
        let id = i64::from(sysid);
        if self.gcs_sysid_hi <= self.gcs_sysid {
            id == self.gcs_sysid
        } else {
            (self.gcs_sysid..=self.gcs_sysid_hi).contains(&id)
        }
    }
}

/// Il nome del modo nei testi della scheda (`Mode::name()`, uguale nella 4.7.3 e su master);
/// `None` per un modo
/// che un quadricottero non ha («No such mode»).
fn fw_mode_name(mode: u32) -> Option<&'static str> {
    Some(match mode {
        0 => "Stabilize",
        1 => "Acro",
        2 => "Altitude Hold",
        3 => "Auto",
        4 => "Guided",
        5 => "Loiter",
        6 => "RTL",
        7 => "Circle",
        9 => "Land",
        11 => "Drift",
        13 => "Sport",
        14 => "Flip",
        15 => "Autotune",
        16 => "Position Hold",
        17 => "Brake",
        18 => "Throw",
        19 => "Avoid ADSB",
        20 => "Guided No GPS",
        21 => "Smart RTL",
        22 => "Flow Hold",
        23 => "Follow",
        24 => "ZigZag",
        25 => "SystemID",
        27 => "Auto RTL",
        28 => "Turtle",
        _ => return None,
    })
}

/// `AP_MOTORS_THST_HOVER_MIN` e `AP_MOTORS_THST_HOVER_MAX`: i limiti di
/// `get_throttle_hover`.
const THST_HOVER_MIN: f32 = 0.125;
const THST_HOVER_MAX: f32 = 0.6875;

/// L'azione di un failsafe secondo il suo parametro.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum FsAction {
    /// RTL, oppure Land se l'RTL è rifiutato.
    RtlOrLand,
    Land,
    /// Un valore che il finto non modella (SmartRTL, Brake, Auto_RTL, …): il failsafe
    /// scatta lo stesso e il finto atterra, il lato severo. Da confermare al banco.
    NotModelled,
}

/// L'azione del failsafe radio per `FS_THR_ENABLE` (`flight::thr_action`, l'unica
/// lettura): RTL o Land.
fn radio_action(fs_thr_enable: i64) -> FsAction {
    if flight::thr_action(fs_thr_enable as f64).1 == ACTION_RTL {
        FsAction::RtlOrLand
    } else {
        FsAction::Land
    }
}

/// L'azione del failsafe GCS per `FS_GCS_ENABLE`: 1 RTL, 5 Land.
fn gcs_action(fs_gcs_enable: i64) -> FsAction {
    match fs_gcs_enable {
        1 => FsAction::RtlOrLand,
        5 => FsAction::Land,
        _ => FsAction::NotModelled,
    }
}

/// Il gestore di un COMMAND_LONG del modello.
type Handler = fn(&mut CopterModel, &COMMAND_LONG_DATA, &Settings, Instant) -> MavResult;

/// ArduCopter dal lato del pilota. Vedi il commento del modulo.
#[derive(Debug, Clone)]
pub struct CopterModel {
    armed: bool,
    mode: u32,
    flying: bool,
    radio_failsafe: bool,
    gcs_failsafe: bool,
    /// `failsafe.radio_counter`: letture con il gas sotto `FS_THR_VALUE`.
    low_throttle: u8,
    channels: [u16; 4],
    /// `control_in` di RC1..RC4 all'ultimo aggiornamento del canale: angolo su rollio,
    /// beccheggio e imbardata, 0..1000 sul gas.
    control_in: [i32; 4],
    /// Da quando la salita chiede di salire (`climb` +1); `None` se non lo chiede.
    climb_up_since: Option<Instant>,
    /// L'ultimo override (`has_active_overrides`); `None` dopo `clear_overrides`.
    last_override: Option<Instant>,
    /// `rudder_arm_timer`: da quando l'imbardata è oltre la soglia dell'armamento con la
    /// levetta; `None` se non lo è.
    rudder_since: Option<Instant>,
    /// `ap.throttle_zero`, aggiornato a ogni ingresso nuovo. Parte falso: sulla scheda sta
    /// in una struttura azzerata all'avvio (da confermare al banco, vedi il commento del
    /// modulo).
    throttle_zero: bool,
    /// L'ultimo ingresso con il gas sopra 0 (`last_nonzero_throttle_ms`).
    last_nonzero_throttle: Option<Instant>,
    rc_seen: bool,
    /// `gcs_overrides_enabled` di `RC_Channels`: spento dal bit 14 di `RC_OPTIONS` (vedi il
    /// commento del modulo), riacceso solo da un modello nuovo.
    gcs_overrides: bool,
    gps_fix: u8,
    home: bool,
    /// SmartRTL ha il suo percorso.
    smart_rtl_path: bool,
    /// I modi che il gancio `refuse_mode` fa rifiutare.
    refused: BTreeSet<u32>,
    /// I motivi del finto che il modello non conosce (vedi `set_other_reasons`).
    other_reasons: Vec<String>,
    /// L'accensione: il primo istante visto.
    boot: Option<Instant>,
    /// L'ultimo ingresso RC nuovo (`last_radio_update_ms`).
    last_rc: Option<Instant>,
    /// L'ultimo contatto con la GCS (`sysid_mygcs_last_seen_time_ms`).
    last_gcs: Option<Instant>,
    /// Da quando è armata; `None` da armata vuol dire «dal prossimo istante» (i ganci non
    /// hanno l'ora).
    armed_at: Option<Instant>,
    /// Da quando è nel modo; `None` come per `armed_at`.
    mode_since: Option<Instant>,
    /// Da quando il disarmo automatico conta (a terra, gas basso).
    low_since: Option<Instant>,
    /// Le risposte già dovute, che il prossimo `tick` o `on_command` restituisce.
    pending: Vec<Reply>,
    /// La cellula del volo: moto, GPS, EKF, batteria (vedi `sim::flight`).
    air: Airframe,
    /// Gli ordini alla cellula dati senza l'istante (dai ganci e dai cambi di modo), fatti
    /// al prossimo istante, nell'ordine.
    air_orders: Vec<AirOrder>,
    /// Il prossimo Land è di un failsafe: con la pausa (`set_mode_land_with_pause`).
    land_pause: bool,
    /// La cellula si accende a freddo (`set_cold`).
    cold: bool,
    /// L'ultimo istante visto; `None` prima dell'accensione della cellula.
    last: Option<Instant>,
    /// La prua del banco al giro in corso (`set_ground_yaw`): la prua a terra.
    ground_yaw: f64,
    /// I parametri del volo dell'ultimo istante, per i messaggi.
    flight_settings: flight::Settings,
    /// `position_ok` all'ultimo istante: l'EKF ha la posizione e nessun failsafe dell'EKF.
    position: bool,
    /// L'ambiente dei ganci: ricevitore GPS che non riceve, ricevente della radio spenta,
    /// batteria bassa, varianza della bussola.
    gps_lost: bool,
    radio_lost: bool,
    battery_low: bool,
    compass_variance: Option<f32>,
    /// Una ricevente della radio accesa (da `fly(true)`): un ingresso nuovo a ogni istante
    /// finché `radio_lost` non la spegne.
    receiver: bool,
    /// Il comando di volo da fare al prossimo istante (`fly`).
    fly_order: Option<bool>,
    /// Il failsafe dell'EKF (`ekf_check.cpp`): un controllo passato, da quando la posizione
    /// manca o è tornata, il failsafe, il suo avviso (solo da armata) e l'ultimo testo.
    ekf_passed: bool,
    ekf_bad_since: Option<Instant>,
    ekf_good_since: Option<Instant>,
    ekf_failsafe: bool,
    ekf_notified: bool,
    variance_text_at: Option<Instant>,
    /// Il failsafe della batteria: da quando, da armata, la tensione è sotto
    /// `BATT_LOW_VOLT`; il failsafe (fino al riavvio) e la sua azione.
    batt_low_since: Option<Instant>,
    battery_failsafe: bool,
    battery_failsafe_action: u8,
    /// I motori armati dalla prova motori (`SimState::test_armed`, di `MotorSim`): il
    /// ciclo lo copia prima di ogni messaggio della GCS (`set_test_armed`).
    test_armed: bool,
    /// In Stabilize, AltHold e Loiter il volo è delle levette (`set_sticks_flight`), non
    /// del copione.
    sticks_flight: bool,
    /// Da quando il gas non è più a zero (l'avvio dei motori); `None` se è a zero.
    throttle_up_since: Option<Instant>,
    /// Da quando i motori si avviano per il decollo di AltHold e Loiter (armata, a terra,
    /// con la levetta del gas non sotto la banda morta: lì `get_alt_hold_state_D_ms` chiede
    /// THROTTLE_UNLIMITED, sotto il minimo a terra); `None` negli altri casi.
    climb_spool_since: Option<Instant>,
    /// Il ritardo del collegamento (`set_link_delay`) e i MANUAL_CONTROL arrivati che non
    /// hanno ancora agito: l'istante in cui agiscono, il mittente e il messaggio, nell'ordine
    /// d'arrivo.
    link_delay: Duration,
    delayed: VecDeque<(Instant, u8, MANUAL_CONTROL_DATA)>,
}

/// Un ordine alla cellula, fatto al prossimo istante.
#[derive(Debug, Clone, Copy, PartialEq)]
enum AirOrder {
    /// Il decollo dei ganci e di NAV_TAKEOFF in AltHold, Loiter e PosHold: la rotta fissa,
    /// salvo in Stabilize con le levette.
    TakeOff,
    /// NAV_TAKEOFF in Guided: dritto in su fino alla quota sopra casa, poi fermo
    /// (`flight::ClimbPlan`).
    Climb {
        alt_m: f64,
    },
    /// Il decollo di AltHold e Loiter con le levette (`takeoff.triggered_ms`).
    TakeOffSticks,
    Park,
    Return,
    Land {
        pause: bool,
    },
    Hold,
}

impl Default for CopterModel {
    fn default() -> Self {
        Self::new()
    }
}

impl CopterModel {
    pub fn new() -> Self {
        CopterModel {
            armed: false,
            mode: STABILIZE,
            flying: false,
            radio_failsafe: false,
            gcs_failsafe: false,
            low_throttle: 0,
            channels: [0; 4],
            control_in: [0; 4],
            climb_up_since: None,
            last_override: None,
            rudder_since: None,
            throttle_zero: false,
            last_nonzero_throttle: None,
            rc_seen: false,
            gcs_overrides: true,
            gps_fix: 0,
            home: false,
            smart_rtl_path: false,
            refused: BTreeSet::new(),
            other_reasons: Vec::new(),
            boot: None,
            last_rc: None,
            last_gcs: None,
            armed_at: None,
            mode_since: None,
            low_since: None,
            pending: Vec::new(),
            air: Airframe::new(),
            air_orders: Vec::new(),
            land_pause: false,
            cold: false,
            last: None,
            ground_yaw: 0.0,
            flight_settings: flight::Settings::BASELINE,
            position: false,
            gps_lost: false,
            radio_lost: false,
            battery_low: false,
            compass_variance: None,
            receiver: false,
            fly_order: None,
            ekf_passed: false,
            ekf_bad_since: None,
            ekf_good_since: None,
            ekf_failsafe: false,
            ekf_notified: false,
            variance_text_at: None,
            batt_low_since: None,
            battery_failsafe: false,
            battery_failsafe_action: ACTION_NONE,
            test_armed: false,
            sticks_flight: false,
            throttle_up_since: None,
            climb_spool_since: None,
            link_delay: Duration::ZERO,
            delayed: VecDeque::new(),
        }
    }

    /// La scheda ripartita a `now` (un riavvio): un modello nuovo (disarmato, in
    /// Stabilize, senza ingresso RC, failsafe spenti) con la cellula di prima, ferma a
    /// terra dove era e da riaccendere al primo istante, e con l'ambiente di prima (fix e
    /// perdita del GPS, ricevente spenta, batteria bassa, varianza della bussola, freddo, volo
    /// con le levette).
    pub fn rebooted(&self, now: Instant) -> CopterModel {
        let mut air = self.air.clone();
        air.park(now, self.ground_yaw);
        CopterModel {
            air,
            cold: self.cold,
            gps_fix: self.gps_fix,
            gps_lost: self.gps_lost,
            radio_lost: self.radio_lost,
            battery_low: self.battery_low,
            compass_variance: self.compass_variance,
            ground_yaw: self.ground_yaw,
            sticks_flight: self.sticks_flight,
            link_delay: self.link_delay,
            ..CopterModel::new()
        }
    }

    /// La cellula si accende a freddo (fix dopo `COLD_FIX_S`, l'EKF dopo l'allineamento),
    /// anche dopo ogni riavvio: da chiamare prima del primo istante.
    pub fn set_cold(&mut self, on: bool) {
        self.cold = on;
    }

    /// La prua del banco a questo giro: la prua del drone a terra.
    pub fn set_ground_yaw(&mut self, yaw: f64) {
        self.ground_yaw = yaw;
    }

    /// Il comando di volo del finto, valido una volta, al prossimo istante: con `true` a
    /// terra, con la posizione e senza failsafe, accende la ricevente della radio, passa in
    /// Loiter, arma e decolla (senza i controlli dell'armamento: vedi `sim::flight`);
    /// altrimenti niente, anche dopo. Con `false`, in andata in Loiter, RTL (o Land con la
    /// pausa senza posizione). Un comando dato prima che il modello lo veda e non ancora
    /// fatto è sostituito dal nuovo.
    pub fn fly(&mut self, on: bool) {
        self.fly_order = Some(on);
    }

    /// Con `true` il volo in Stabilize, AltHold e Loiter è delle levette (`sim::dynamics`)
    /// e non del copione: in Stabilize il drone decolla quando il gas passa l'hover, in
    /// AltHold e Loiter quando la salita chiesta supera la banda morta e i motori sono
    /// avviati; risponde a rollio, beccheggio, imbardata e gas, e a terra non decolla da
    /// solo. Di fabbrica `false`: ogni decollo fa la rotta fissa di `sim::flight`. Il volo
    /// scritto e le levette non guidano mai insieme: un decollo dei ganci (`fly(true)`,
    /// NAV_TAKEOFF) in AltHold o Loiter, o con un altro modo, è del copione, e un modo che
    /// le levette non guidano (Acro, Guided, Auto...), un RTL o un Land dati in volo
    /// riportano il drone al copione dal punto dove era; Stabilize, AltHold e Loiter si
    /// danno il cambio senza il copione, e da un RTL, un Land o una sosta del copione che
    /// volano ancora le levette riprendono dallo stato che il copione ha in quel momento
    /// (task 26c). Resta dopo un riavvio: è l'ambiente
    /// dell'addestramento (come il fix del GPS o la radio), non un gancio di una prova
    /// sola; lo spegne chi l'ha acceso. Spento mentre le levette guidano il drone in volo
    /// (la vista di addestramento lasciata con il drone in aria), il corpo non resta alle
    /// levette: dal prossimo istante frena e resta alla quota, come per un modo che le
    /// levette non guidano (`AirOrder::Hold`), e riacceso le levette riprendono dallo stato
    /// del copione. Lato più sicuro: niente volo di levette senza chi lo guida a schermo.
    pub fn set_sticks_flight(&mut self, on: bool) {
        if !on && self.sticks_flight && self.air.sticks() {
            self.air_orders.push(AirOrder::Hold);
        }
        self.sticks_flight = on;
    }

    /// Il volo con le levette è acceso (`set_sticks_flight`).
    pub(super) fn sticks_flight(&self) -> bool {
        self.sticks_flight
    }

    /// Il ritardo del collegamento fra la GCS e la scheda (il joypad vero ha il suo, dal banco:
    /// task 30): un MANUAL_CONTROL arrivato a `t` agisce a `t + d`, nell'ordine d'arrivo.
    /// Di fabbrica zero. I comandi e gli HEARTBEAT della GCS non sono ritardati (lato più
    /// pronto: un cambio di modo agisce subito, e il contatto con la GCS non si ritarda).
    /// Resta dopo un riavvio, come il fix del GPS: è del collegamento, non della scheda; i
    /// messaggi ancora in attesa si perdono con la scheda.
    pub fn set_link_delay(&mut self, d: Duration) {
        self.link_delay = d;
    }

    /// Quando agisce il prossimo MANUAL_CONTROL in attesa del ritardo del collegamento, se
    /// ce n'è uno: il finto vi si sveglia (`has_timers` è vero finché ce ne sono).
    pub fn next_due(&self) -> Option<Instant> {
        self.delayed.front().map(|(due, _, _)| *due)
    }

    /// Il mondo dell'addestramento (`training::World`, assi NED attorno alla piazzola, che è
    /// su casa, l'origine del finto) o nessuno: con le levette il drone urta i solidi, e la
    /// terra a velocità di schianto lo schianta (vedi `sim::dynamics`). Di fabbrica nessuno:
    /// niente cambia. Vale dall'ultimo istante visto e resta dopo un riavvio; il finto non ha
    /// un recinto, il confine dell'area lo giudica l'esercizio. Il volo a copione (rotta
    /// fissa, RTL, Land, sosta) non urta niente e non si schianta: lato più gentile, solo le
    /// levette hanno il mondo.
    pub fn set_world(&mut self, world: Option<World>) {
        self.air.set_world(world.map(Arc::new));
    }

    /// Rimette il drone sulla piazzola, a terra su casa con la prua del banco (la cellula
    /// ferma): solo da disarmato, altrimenti `false` e niente cambia (niente teletrasporto di
    /// un drone in volo). Azzera i comandi, i MANUAL_CONTROL in ritardo e i tempi di volo in
    /// attesa; la batteria torna piena come a un collegamento nuovo (tensione, mAh usati e
    /// percentuale: ogni esercizio parte con la carica intera) e così il suo failsafe; il resto
    /// della scheda (modo, failsafe, GPS) non cambia.
    pub fn place_on_pad(&mut self) -> bool {
        if self.armed {
            return false;
        }
        self.air_orders.clear();
        // I MANUAL_CONTROL ancora in viaggio sul collegamento sono del volo finito: non
        // agiscono dopo il ritorno sulla piazzola.
        self.delayed.clear();
        // Niente di quanto era in attesa si esegue dopo il ritorno: né un comando di volo né
        // i tempi che contano gas e salita.
        self.fly_order = None;
        self.throttle_up_since = None;
        self.climb_spool_since = None;
        self.flying = false;
        self.air.place_on_pad(self.last, self.ground_yaw);
        // La batteria piena: il finto è l'ambiente dell'addestramento, dove ogni prova parte
        // con la carica intera (il proprietario, 08/12); da disarmati, come la piazzola.
        self.battery_failsafe = false;
        self.batt_low_since = None;
        true
    }

    /// Il ritardo del collegamento (`set_link_delay`). Consumatore: le prove.
    #[cfg(test)]
    pub(super) fn link_delay(&self) -> Duration {
        self.link_delay
    }

    /// C'è un mondo dell'addestramento (`set_world`).
    pub(super) fn has_world(&self) -> bool {
        self.air.has_world()
    }

    /// Il ricevitore GPS non riceve (`true`) o riceve di nuovo.
    pub fn set_gps_lost(&mut self, on: bool) {
        self.gps_lost = on;
    }

    /// La ricevente della radio non riceve (`true`) o riceve di nuovo.
    pub fn set_radio_lost(&mut self, on: bool) {
        self.radio_lost = on;
    }

    /// La tensione della batteria è quella bassa (`true`) o quella del volo.
    pub fn set_battery_low(&mut self, on: bool) {
        self.battery_low = on;
    }

    /// La varianza della bussola di EKF_STATUS_REPORT al posto di quella del finto.
    pub fn set_compass_variance(&mut self, v: Option<f32>) {
        self.compass_variance = v;
    }

    pub fn view(&self) -> CopterView {
        CopterView {
            armed: self.armed,
            mode: self.mode,
            flying: self.flying,
            radio_failsafe: self.radio_failsafe,
            gcs_failsafe: self.gcs_failsafe,
            ekf_failsafe: self.ekf_failsafe,
            battery_failsafe: self.battery_failsafe,
            channels: self.channels,
            rc_seen: self.rc_seen,
            gcs_overrides: self.gcs_overrides,
            gps_fix: self.gps_fix,
            home: self.home,
        }
    }

    /// Il fix del GPS dell'ambiente (il `fix_type` di GPS_RAW_INT quando il ricevitore lo
    /// usa): dal prossimo istante la cellula lo vede, e sotto il 3D il ricevitore non serve
    /// all'EKF. La home la fissa l'EKF (vedi `sim::flight`), e la home appena fissata fa
    /// partire il percorso di SmartRTL.
    pub fn set_gps_fix(&mut self, fix: u8) {
        self.gps_fix = fix;
    }

    /// Gancio dei test: in volo o a terra (la cellula decolla o si posa sul punto al
    /// prossimo istante). Da disarmata la scheda non vola, e `true` non ha effetto; in RTL e in
    /// Land non decolla (la rotta d'andata resterebbe sotto un modo che porta a terra): si
    /// decolla in un altro modo e poi si dà il modo.
    pub fn set_flying(&mut self, on: bool) {
        if on && self.armed && !self.flying && !matches!(self.mode, RTL | LAND) {
            self.flying = true;
            self.air_orders.push(AirOrder::TakeOff);
        } else if !on && self.flying {
            self.flying = false;
            self.air_orders.push(AirOrder::Park);
        }
    }

    /// Gancio dei test: il modo, senza controlli. Il tempo nel modo parte dal prossimo
    /// istante che il modello vede. Un modo che la scheda non ha non si prende.
    pub fn set_mode(&mut self, mode: u32) {
        if mode != self.mode && fw_mode_name(mode).is_some() {
            self.mode = mode;
            self.mode_since = None;
            self.entered(mode);
        }
    }

    /// Gancio dei test: armata o disarmata, senza i controlli dell'armamento. Con un
    /// failsafe attivo non arma: la scheda non si arma e, a terra, il failsafe l'avrebbe
    /// disarmata. Disarmata non vola più.
    pub fn set_armed(&mut self, on: bool) {
        if on && !self.armed && !self.radio_failsafe && !self.gcs_failsafe {
            self.arm(None);
        } else if !on {
            self.disarm();
        }
    }

    /// Gancio dei test: con `on` il cambio verso `mode` si rifiuta, con il testo di una
    /// posizione che manca.
    pub fn refuse_mode(&mut self, mode: u32, on: bool) {
        if on {
            self.refused.insert(mode);
        } else {
            self.refused.remove(&mode);
        }
    }

    /// I motori armati dalla prova motori (`SimState::test_armed`). Master,
    /// `ArduCopter/AP_Arming_Copter.cpp` `AP_Arming_Copter::arm`: «return true if already
    /// armed» con `copter.motors->armed()`, prima di ogni controllo. Con la prova in corso
    /// un armamento (comando o levetta) riesce senza armare: il modello resta disarmato,
    /// non decolla, e le uscite restano della prova (`MotorSim`, l'unico padrone).
    pub fn set_test_armed(&mut self, on: bool) {
        self.test_armed = on;
    }

    /// I motivi per cui la scheda non si arma che il modello non conosce (nel finto: le
    /// calibrazioni), senza prefisso. Un comando di armamento li dice con «Arm: » nel
    /// blocco della libreria, dopo «RC not found» e prima di «Need Position Estimate»;
    /// l'armamento forzato li salta, come la scheda (non sono controlli obbligatori).
    pub fn set_other_reasons(&mut self, reasons: Vec<String>) {
        self.other_reasons = reasons;
    }

    /// MANUAL_CONTROL dal sysid `sender`. Vale solo dalla «mia GCS» e con `target` uguale a
    /// `MAV_SYSID`. Con il ritardo del collegamento (`set_link_delay`) il messaggio entra in
    /// coda, sempre dietro i più vecchi; un istante oltre la fine dell'orologio non esiste e
    /// il messaggio si scarta (il lato che manda meno alla scheda). Con z negativo, o con gli
    /// override spenti dal bit 14 di `RC_OPTIONS`, gli assi si scartano tutti, ma il pacchetto
    /// conta comunque come contatto con la GCS.
    pub fn on_manual(
        &mut self,
        sender: u8,
        m: &MANUAL_CONTROL_DATA,
        p: &dyn ParamLookup,
        now: Instant,
    ) {
        let s = Settings::read(p);
        self.advance(&s, now);
        if self.link_delay.is_zero() && self.delayed.is_empty() {
            self.take_manual(sender, m, &s, now);
        } else if let Some(due) = now.checked_add(self.link_delay) {
            // Mai prima di un messaggio più vecchio ancora in coda, anche se il ritardo è
            // stato ridotto o azzerato nel frattempo: l'ordine d'arrivo si conserva.
            let due = self
                .delayed
                .back()
                .map_or(due, |(last, _, _)| due.max(*last));
            self.delayed.push_back((due, sender, m.clone()));
        }
    }

    /// Un MANUAL_CONTROL che agisce a `now` (arrivato, o uscito dal ritardo del collegamento).
    fn take_manual(&mut self, sender: u8, m: &MANUAL_CONTROL_DATA, s: &Settings, now: Instant) {
        if !s.is_gcs(sender) || i64::from(m.target) != s.mav_sysid {
            return;
        }
        // «Copter doesn't do negative thrust»; con gli override spenti `set_override` esce
        // subito, per ogni asse.
        if m.z >= 0 && self.gcs_overrides {
            self.override_axes(m, s, now);
        }
        self.last_gcs = Some(now);
        self.settle(s, now);
    }

    /// Gancio dei test: il pilota muove una levetta vera di una radio con la ricevente
    /// (`has_pilot_input_for_override_clear` vero). Con il bit 14 di `RC_OPTIONS` acceso e
    /// gli override attivi la scheda dice «RC overrides cleared by pilot input» (NOTICE, al
    /// prossimo `tick` o `on_command`) e da lì scarta ogni MANUAL_CONTROL; altrimenti niente.
    /// Senza ricevente il modello lo fa già al primo override (vedi `override_axes`): il
    /// gancio serve solo prima di un ingresso nuovo.
    pub fn pilot_stick_moved(&mut self, p: &dyn ParamLookup, now: Instant) {
        let s = Settings::read(p);
        self.advance(&s, now);
        if bit(s.rc_options, RC_CLEAR_OVERRIDES_BY_RC) && self.overrides_active(&s, now) {
            self.clear_overrides_by_pilot();
        }
    }

    /// `set_gcs_overrides_enabled(false)` con il suo testo: gli override si azzerano e da lì
    /// ogni MANUAL_CONTROL si scarta.
    fn clear_overrides_by_pilot(&mut self) {
        self.gcs_overrides = false;
        self.last_override = None;
        self.pending.push(Reply::Text(
            MavSeverity::MAV_SEVERITY_NOTICE,
            OVERRIDES_CLEARED.into(),
        ));
    }

    /// `has_active_overrides`: un override arrivato entro `RC_OVERRIDE_TIME` (negativo: per
    /// sempre) e non azzerato (`clear_overrides`: il failsafe GCS e gli override spenti).
    fn overrides_active(&self, s: &Settings, now: Instant) -> bool {
        let Some(last) = self.last_override else {
            return false;
        };
        s.override_timeout
            .is_none_or(|t| now.saturating_duration_since(last) < t)
    }

    /// HEARTBEAT dal sysid `sender`: dalla «mia GCS» rinfresca il contatto.
    pub fn on_gcs_heartbeat(&mut self, sender: u8, p: &dyn ParamLookup, now: Instant) {
        let s = Settings::read(p);
        self.advance(&s, now);
        if s.is_gcs(sender) {
            self.last_gcs = Some(now);
        }
    }

    /// DO_SET_MODE, COMPONENT_ARM_DISARM, DO_AUX_FUNCTION e NAV_TAKEOFF: i testi dovuti
    /// fino a `now`, quelli del comando e per ultimo l'ACK. Un altro comando non è del
    /// modello: la risposta è vuota e il modello non cambia.
    pub fn on_command(
        &mut self,
        c: &COMMAND_LONG_DATA,
        p: &dyn ParamLookup,
        now: Instant,
    ) -> Vec<Reply> {
        let handler: Handler = match c.command {
            MavCmd::MAV_CMD_DO_SET_MODE => Self::mode_command,
            MavCmd::MAV_CMD_COMPONENT_ARM_DISARM => Self::arm_command,
            MavCmd::MAV_CMD_DO_AUX_FUNCTION => Self::aux_command,
            MavCmd::MAV_CMD_NAV_TAKEOFF => Self::takeoff_command,
            _ => return Vec::new(),
        };
        let s = Settings::read(p);
        self.advance(&s, now);
        let result = handler(self, c, &s, now);
        self.settle(&s, now);
        self.pending.push(Reply::Ack(c.command, result));
        std::mem::take(&mut self.pending)
    }

    /// Il tempo passa fino a `now`: failsafe, decollo, atterraggio, disarmo automatico. Dà i
    /// testi dovuti, anche quelli nati dentro `on_manual` e `on_gcs_heartbeat`. Il finto
    /// lo chiama a ogni giro: i failsafe scattano al primo `tick` dopo la loro ora.
    pub fn tick(&mut self, p: &dyn ParamLookup, now: Instant) -> Vec<Reply> {
        let s = Settings::read(p);
        self.advance(&s, now);
        std::mem::take(&mut self.pending)
    }

    /// `system_status` dell'HEARTBEAT (`vehicle_system_status`): CRITICAL con un failsafe
    /// attivo (anche da disarmata), STANDBY a terra (anche armata: `land_complete`), ACTIVE
    /// in volo.
    pub fn system_status(&self) -> MavState {
        if self.any_failsafe() {
            MavState::MAV_STATE_CRITICAL
        } else if self.flying {
            MavState::MAV_STATE_ACTIVE
        } else {
            MavState::MAV_STATE_STANDBY
        }
    }

    /// «RC not found» (`rc_throttle_failsafe_checks`): con `FS_THR_ENABLE` ≠ 0 la scheda non
    /// ha mai visto un ingresso RC. Vale per il rifiuto dell'armamento e per i testi
    /// periodici del finto.
    pub fn rc_not_found(&self, p: &dyn ParamLookup) -> bool {
        Settings::read(p).fs_thr_enable != 0 && !self.rc_seen
    }

    /// Il modello ha un'ora che può scadere senza nessun messaggio: armata (volo,
    /// atterraggio, disarmo automatico, failsafe radio), un ingresso RC che può mancare
    /// (il failsafe radio, anche da disarmata), una GCS che può sparire (il failsafe GCS) o
    /// testi ancora da dare. Senza, un `tick` non cambia niente e non dà niente finché non
    /// arriva un messaggio: il finto chiama `tick` almeno ogni 100 ms solo con questo vero.
    pub fn has_timers(&self, p: &dyn ParamLookup) -> bool {
        let s = Settings::read(p);
        let radio = s.fs_thr_enable != 0 && !self.radio_failsafe && (self.armed || self.rc_seen);
        let gcs = s.fs_gcs_enable != 0 && self.last_gcs.is_some() && !self.gcs_failsafe;
        // La cellula: l'accensione, un allineamento, i `flags` dopo una perdita del GPS; il
        // controllo dell'EKF che conta; un comando di volo o un ordine in attesa.
        let air = self.last.is_none_or(|now| self.air.has_changes(now));
        let ekf = self.ekf_bad_since.is_some() || self.ekf_good_since.is_some();
        let orders =
            self.fly_order.is_some() || !self.air_orders.is_empty() || !self.delayed.is_empty();
        self.armed || radio || gcs || air || ekf || orders || !self.pending.is_empty()
    }

    /// Quello che i messaggi leggono a `now`: la cellula e le decisioni. Prima del primo
    /// istante la cellula come si accenderebbe adesso.
    pub(super) fn snapshot(&self, now: Instant) -> Snapshot {
        let env = GpsEnv {
            fix_type: self.gps_fix,
            gps_lost: self.gps_lost,
            battery_low: self.battery_low,
            compass_variance: self.compass_variance,
        };
        let mut snap = if self.last.is_some() {
            self.air.snapshot(now, &self.flight_settings, &env)
        } else {
            let mut air = self.air.clone();
            air.power_on(now, self.cold, self.receiving());
            air.snapshot(now, &self.flight_settings, &env)
        };
        snap.armed = self.armed;
        snap.rc_receiver = self.rc_seen.then_some(!self.radio_failsafe);
        snap.battery_failsafe = self.battery_failsafe;
        snap
    }

    /// `position_ok` (`system.cpp`): l'EKF ha la posizione assoluta e il failsafe dell'EKF
    /// è spento (giro 3, M3). All'ultimo istante visto.
    fn position_ok(&self) -> bool {
        self.position
    }

    /// Il ricevitore GPS dà all'EKF un fix 3D.
    fn receiving(&self) -> bool {
        self.gps_fix >= 3 && !self.gps_lost
    }

    /// `ekf_has_absolute_position` (senza flusso ottico né odometria la posizione relativa
    /// non conta): da armata `HORIZ_POS_ABS` e non `CONST_POS_MODE`, da disarmata
    /// `HORIZ_POS_ABS` o `PRED_HORIZ_POS_ABS`.
    fn has_position(&self, flags: u16) -> bool {
        let abs = EkfStatusFlags::EKF_POS_HORIZ_ABS.bits();
        let pred = EkfStatusFlags::EKF_PRED_POS_HORIZ_ABS.bits();
        let constant = EkfStatusFlags::EKF_CONST_POS_MODE.bits();
        if self.armed {
            flags & abs != 0 && flags & constant == 0
        } else {
            flags & (abs | pred) != 0
        }
    }

    /// `position_ok` e la home a `now`, dalla cellula.
    fn refresh_position(&mut self, now: Instant) {
        let flags = self.air.gps_view(now).flags;
        self.position = self.has_position(flags) && !self.ekf_failsafe;
        if self.air.home_set() && !self.home {
            self.home = true;
            self.smart_rtl_path = true;
        }
    }

    fn any_failsafe(&self) -> bool {
        self.radio_failsafe || self.gcs_failsafe || self.ekf_failsafe || self.battery_failsafe
    }

    /// Il modo sta atterrando (`is_landing`: Land, il sottomodo LAND dell'RTL).
    fn is_landing(&self, now: Instant) -> bool {
        self.mode == LAND || (self.mode == RTL && self.air.rtl_landing(now))
    }

    /// Il modo nuovo comanda la cellula: RTL il ritorno, Land la discesa (con la pausa se è
    /// di un failsafe), un altro modo dopo un ritorno o un Land fermo sul punto.
    fn entered(&mut self, mode: u32) {
        let order = match mode {
            RTL => AirOrder::Return,
            LAND => AirOrder::Land {
                pause: self.land_pause,
            },
            // Con il volo con le levette, Stabilize, AltHold e Loiter non fermano il drone: se
            // le levette guidano il corpo continua e il nuovo modo parte da lì, e se guida il
            // copione (RTL, Land, sosta) le levette lo riprendono dal suo stato (`settle`).
            _ if self.sticks_flight && dynamics::is_sticks_mode(mode) => return,
            _ => AirOrder::Hold,
        };
        self.air_orders.push(order);
    }

    /// Gli ordini in attesa alla cellula, a `now`, poi in volo vuol dire non a terra.
    fn settle(&mut self, s: &Settings, now: Instant) {
        let tuning = s.flight.tuning;
        let input = self.pilot_input(s);
        for order in std::mem::take(&mut self.air_orders) {
            // Con le levette: il gas del pilota in Stabilize, e in AltHold e Loiter il
            // decollo che la scheda ha visto (`AirOrder::TakeOffSticks`); i ganci e
            // NAV_TAKEOFF in AltHold e Loiter restano la rotta fissa (la scheda sale alla
            // quota chiesta, che il moto con le levette non conosce).
            let sticks_takeoff =
                self.sticks_drive() && (order == AirOrder::TakeOffSticks || self.mode == STABILIZE);
            match order {
                AirOrder::TakeOff | AirOrder::TakeOffSticks if sticks_takeoff => {
                    let since = if self.mode == STABILIZE {
                        self.throttle_up_since
                    } else {
                        self.climb_spool_since
                    };
                    let spool_s = since.map_or(0.0, |since| {
                        now.saturating_duration_since(since).as_secs_f64()
                    });
                    self.air.take_off_with_sticks(
                        now,
                        self.ground_yaw,
                        (input, self.mode),
                        spool_s,
                        &tuning,
                    );
                }
                AirOrder::TakeOff | AirOrder::TakeOffSticks => {
                    self.air.take_off(now, self.ground_yaw);
                }
                AirOrder::Climb { alt_m } => {
                    self.air.climb_to(now, self.ground_yaw, alt_m, &tuning);
                }
                AirOrder::Park => self.air.park(now, self.ground_yaw),
                AirOrder::Return => self.air.return_home(now, &tuning),
                AirOrder::Land { pause } => {
                    let pause_s = if pause { LAND_PAUSE_S } else { 0.0 };
                    self.air.land_here(now, pause_s, self.position, &tuning);
                }
                AirOrder::Hold => self.air.hold(now, self.position, &tuning),
            }
        }
        // Con le levette alla guida un RTL, un Land o una sosta del copione che volano ancora
        // passano alle levette dal loro stato (la scheda fa riprendere i comandi subito).
        if self.sticks_drive() {
            self.air
                .resume_with_sticks(now, (input, self.mode), &tuning);
        }
        // Le levette, se guidano, valgono da adesso.
        self.air.drive(now, (input, self.mode), &tuning);
        self.flying = self.air.airborne() && !self.air.land_complete(now);
        self.refresh_position(now);
    }

    /// Le levette guidano il drone: il volo in Stabilize, AltHold e Loiter è delle levette
    /// (`set_sticks_flight`).
    fn sticks_drive(&self) -> bool {
        self.sticks_flight && dynamics::is_sticks_mode(self.mode)
    }

    /// Le levette come le vedono i controllori (`sim::dynamics`); neutre e col gas a zero
    /// se i parametri dei canali non valgono.
    fn pilot_input(&self, s: &Settings) -> PilotInput {
        s.board.map_or(PilotInput::NEUTRAL, |board| {
            PilotInput::from_board(
                &board,
                self.channels,
                self.throttle_zero,
                !self.radio_failsafe,
            )
        })
    }

    fn critical(&mut self, text: impl Into<String>) {
        self.pending
            .push(Reply::Text(MavSeverity::MAV_SEVERITY_CRITICAL, text.into()));
    }

    fn warn(&mut self, text: impl Into<String>) {
        self.pending
            .push(Reply::Text(MavSeverity::MAV_SEVERITY_WARNING, text.into()));
    }

    fn arm_refusal(&mut self, text: impl AsRef<str>) {
        self.pending.push(Reply::Text(
            MavSeverity::MAV_SEVERITY_CRITICAL,
            format!("Arm: {}", text.as_ref()),
        ));
    }

    /// Arma a `now`, o dal prossimo istante se `None`. Il timer del disarmo automatico
    /// parte dall'armamento, come `auto_disarm_begin` che da disarmata si azzera sempre. Il
    /// percorso di SmartRTL riparte, e c'è solo con la posizione buona.
    fn arm(&mut self, now: Option<Instant>) {
        self.armed = true;
        self.flying = false;
        self.armed_at = now;
        self.low_since = now;
        self.smart_rtl_path = self.position_ok();
    }

    /// Disarma: la cellula, se vola, si posa sul punto al prossimo istante.
    fn disarm(&mut self) {
        self.armed = false;
        self.flying = false;
        self.armed_at = None;
        self.low_since = None;
        self.air_orders.push(AirOrder::Park);
    }

    /// Gli override di MANUAL_CONTROL (`handle_manual_control_axes`), poi `read_input` e il
    /// pezzo di `read_radio` che segue un ingresso nuovo.
    fn override_axes(&mut self, m: &MANUAL_CONTROL_DATA, s: &Settings, now: Instant) {
        let Some(board) = s.board.filter(|_| s.overrides) else {
            return;
        };
        let axes = [
            (Ch::Roll, m.y),
            (Ch::Pitch, m.x),
            (Ch::Throttle, m.z),
            (Ch::Yaw, m.r),
        ];
        let mut updated = false;
        for (i, (ch, v)) in axes.into_iter().enumerate() {
            let pwm = board.pwm_channel(ch, v);
            // Override 0 (anche da INT16_MAX): il canale non si aggiorna e tiene il valore.
            if pwm == 0 {
                continue;
            }
            self.channels[i] = pwm;
            // radio_in è un int16_t.
            self.control_in[i] = board.angle_in(ch, i32::from(pwm as i16));
            if ch == Ch::Throttle {
                self.throttle_up_since = if self.control_in[2] > 0 {
                    self.throttle_up_since.or(Some(now))
                } else {
                    None
                };
                if board.climb(v) == 1 {
                    self.climb_up_since.get_or_insert(now);
                } else {
                    self.climb_up_since = None;
                }
            }
            updated = true;
        }
        // Nessun canale aggiornato: `read_input` dà falso, non è un ingresso nuovo.
        if !updated {
            return;
        }
        self.last_override = Some(now);
        // «Ha mai visto un ingresso» si accende prima del failsafe sul gas; dentro
        // `read_input`, prima, l'armamento con la levetta e il bit 14 di `RC_OPTIONS`.
        self.rc_seen = true;
        self.rudder_check(s, now);
        // Bit 14 senza ricevente: `raw_radio_in` vale 0 (`Linux::RCInput::read` senza
        // canali), fuori dalla zona morta del centro, e `has_pilot_input_for_override_clear`
        // è vero già al primo override. Questo pacchetto vale ancora; i prossimi no.
        if bit(s.rc_options, RC_CLEAR_OVERRIDES_BY_RC) {
            self.clear_overrides_by_pilot();
        }
        self.throttle_failsafe(s, now);
        self.throttle_zero_flag(now);
        self.last_rc = Some(now);
    }

    /// `RC_Channels::rudder_arm_disarm_check` a ogni ingresso nuovo, che con il joypad è
    /// l'override di MANUAL_CONTROL (uguale nella 4.7.3): con `ARMING_RUDDER` ≠ 0 (ogni
    /// valore: `AP_Arming::arm` rifiuta solo `IS_DISABLED`), l'imbardata (`control_in`) oltre
    /// +4000 per 3 s arma con i controlli dell'armamento (le levette senza l'imbardata, e in
    /// Guided serve il bit 0 di `GUID_OPTIONS`); con `ARMING_RUDDER` 2, sotto −4000 per 3 s
    /// disarma a terra, o in volo nei modi con `has_manual_throttle()` (Stabilize, Acro,
    /// SystemId, Turtle: `AP_Arming_Copter::disarm`), sempre con il gas a 0
    /// (`AP_Arming::disarm`). Per armare il gas deve essere a 0 solo se Copter fa il controllo
    /// del gas all'armamento (`arming_check_throttle`: bit 5 di `RC_OPTIONS` e gas non a
    /// molla); con il gas a molla resta «Throttle too high» di `arm_checks`. Con
    /// `ARMING_RUDDER` 0 la scheda esce prima e il conto resta com'era, come qui.
    fn rudder_check(&mut self, s: &Settings, now: Instant) {
        if s.arming_rudder == 0 {
            return;
        }
        let yaw = self.control_in[3];
        let check_throttle =
            bit(s.rc_options, RC_ARMING_CHECK_THROTTLE) && !bit(s.thr_bhv, THR_FEEDBACK_FROM_MID);
        if yaw.abs() <= RUDDER_THRESHOLD
            || (yaw > RUDDER_THRESHOLD && check_throttle && self.control_in[2] != 0)
        {
            self.rudder_since = None;
            return;
        }
        let since = *self.rudder_since.get_or_insert(now);
        if now.saturating_duration_since(since) < RUDDER_HOLD {
            return;
        }
        self.rudder_since = None;
        if yaw > RUDDER_THRESHOLD {
            if !self.armed && !self.test_armed && self.arming_checks(s, now, true) {
                self.arm(Some(now));
            }
        } else if s.arming_rudder == RUDDER_ARM_DISARM
            && self.armed
            && (HAS_MANUAL_THROTTLE.contains(&self.mode) || !self.flying)
            && self.control_in[2] <= 0
        {
            self.disarm();
        }
    }

    /// `set_throttle_and_failsafe`: il failsafe sul valore del gas, e l'uscita dal failsafe
    /// radio con un gas buono. Master (4.8.0-dev) conta le letture con il gas uguale o sotto
    /// `FS_THR_VALUE` (`<=`); la 4.7.3 solo quelle sotto (`<`).
    fn throttle_failsafe(&mut self, s: &Settings, now: Instant) {
        if s.fs_thr_enable == 0 {
            return;
        }
        let pwm = i64::from(self.channels[2] as i16);
        if pwm <= s.fs_thr_value {
            if self.radio_failsafe || !(self.rc_seen || self.armed) {
                return;
            }
            self.low_throttle = (self.low_throttle + 1).min(FS_COUNTER);
            if self.low_throttle >= FS_COUNTER {
                self.radio_failsafe_on(s, now);
            }
        } else {
            self.low_throttle = self.low_throttle.saturating_sub(1);
            if self.low_throttle == 0 && self.radio_failsafe {
                self.radio_failsafe = false;
                self.warn("Radio Failsafe Cleared");
            }
        }
    }

    /// `set_throttle_zero_flag`: a ogni ingresso nuovo; «a zero» dopo 400 ms dall'ultimo
    /// gas sopra 0 (dall'accensione, se non c'è mai stato).
    fn throttle_zero_flag(&mut self, now: Instant) {
        if self.control_in[2] > 0 {
            self.last_nonzero_throttle = Some(now);
            self.throttle_zero = false;
        } else {
            let since = self.last_nonzero_throttle.or(self.boot).unwrap_or(now);
            if now.saturating_duration_since(since) > THROTTLE_ZERO_DEBOUNCE {
                self.throttle_zero = true;
            }
        }
    }

    /// Tutto quello che il tempo fa fino a `now`: prima i MANUAL_CONTROL che il ritardo del
    /// collegamento trattiene, ognuno al suo istante, poi il resto.
    fn advance(&mut self, s: &Settings, now: Instant) {
        while self.delayed.front().is_some_and(|(due, _, _)| *due <= now) {
            let Some((due, sender, m)) = self.delayed.pop_front() else {
                break;
            };
            self.advance_to(s, due);
            self.take_manual(sender, &m, s, due);
        }
        self.advance_to(s, now);
    }

    /// Il tempo passa fino a `now`, senza guardare i messaggi in ritardo.
    fn advance_to(&mut self, s: &Settings, now: Instant) {
        let boot = *self.boot.get_or_insert(now);
        if self.last.is_none() {
            self.air.power_on(now, self.cold, self.receiving());
        }
        self.last = Some(now);
        // Le levette hanno posato il drone: a terra, armato (`auto_disarm_check` farà il
        // resto).
        if self.air.sticks_landed(now) {
            self.air.park(now, self.ground_yaw);
        }
        self.flight_settings = s.flight;
        if self.armed && self.armed_at.is_none() {
            self.armed_at = Some(now);
        }
        if self.mode_since.is_none() {
            self.mode_since = Some(now);
        }
        self.air.track_gps(!self.receiving(), now);
        self.settle(s, now);
        if self.receiver && !self.radio_lost {
            self.receiver_input(now);
        }
        // `land_complete`: il Land e l'RTL finiscono con il disarmo, subito (`ModeLand::gps_run`,
        // `ModeRTL::land_run`), anche se a terra e armata si dà Land o l'RTL è già nel sottomodo
        // LAND.
        if self.armed
            && self.air.land_complete(now)
            && (self.air.airborne() || self.is_landing(now))
        {
            self.disarm();
            self.settle(s, now);
        }
        self.fly_command(s, now);
        self.radio_check(s, now, boot);
        self.gcs_check(s, now);
        self.ekf_check(s, now);
        self.battery_check(s, now);
        self.flight(s, now);
        self.settle(s, now);
    }

    /// Un ingresso nuovo della ricevente (`read_radio` con un gas buono): la radio è vista,
    /// e il failsafe della radio finisce («Radio Failsafe Cleared», il modo resta).
    fn receiver_input(&mut self, now: Instant) {
        self.rc_seen = true;
        self.last_rc = Some(now);
        self.low_throttle = self.low_throttle.saturating_sub(1);
        if self.low_throttle == 0 && self.radio_failsafe {
            self.radio_failsafe = false;
            self.warn("Radio Failsafe Cleared");
        }
    }

    /// Il comando di volo (`fly`), una volta.
    fn fly_command(&mut self, s: &Settings, now: Instant) {
        let Some(on) = self.fly_order.take() else {
            return;
        };
        if on {
            if self.air.airborne() || !self.position_ok() || self.any_failsafe() {
                return;
            }
            self.receiver = true;
            self.receiver_input(now);
            if self.mode != LOITER {
                self.mode = LOITER;
                self.mode_since = Some(now);
            }
            self.arm(Some(now));
            self.flying = true;
            self.air.take_off(now, self.ground_yaw);
        } else if self.air.outbound() && self.mode == LOITER {
            self.failsafe_action(FsAction::RtlOrLand, s, now);
        }
    }

    /// `read_radio` senza un ingresso nuovo: il failsafe radio a `RC_FS_TIMEOUT`, anche da
    /// disarmata se un ingresso c'è mai stato.
    fn radio_check(&mut self, s: &Settings, now: Instant, boot: Instant) {
        if self.radio_failsafe || s.fs_thr_enable == 0 || !(self.armed || self.rc_seen) {
            return;
        }
        let last = self.last_rc.unwrap_or(boot);
        // `elapsed_ms < timeout` non è ancora scaduto.
        if now.saturating_duration_since(last) >= s.rc_fs_timeout {
            self.radio_failsafe_on(s, now);
        }
    }

    /// `Copter::should_disarm_on_failsafe`: in Stabilize e Acro (i due `case` della funzione,
    /// non `has_manual_throttle()`) con il gas a zero o a terra, altrimenti a terra (sempre
    /// vero da disarmata).
    fn should_disarm_on_failsafe(&self) -> bool {
        !self.flying || (FAILSAFE_DISARM_MODES.contains(&self.mode) && self.throttle_zero)
    }

    /// `failsafe_radio_on_event`. «Radio + Battery»: atterrando con un failsafe della
    /// batteria di priorità Land o più alta (`get_highest_failsafe_priority() <=
    /// FAILSAFE_LAND_PRIORITY`; Terminate il finto lo fa come Land).
    fn radio_failsafe_on(&mut self, s: &Settings, now: Instant) {
        self.radio_failsafe = true;
        let landing = self.is_landing(now);
        let battery_lands = self.battery_failsafe && self.battery_failsafe_action == ACTION_LAND;
        if self.should_disarm_on_failsafe() {
            self.warn("Radio Failsafe - Disarming");
            self.disarm();
        } else if landing && battery_lands {
            self.warn("Radio + Battery Failsafe - Continuing Landing");
            self.land_with_pause(s, now);
        } else if landing && bit(s.fs_options, FS_CONTINUE_IF_LANDING) {
            self.warn("Radio Failsafe - Continuing Landing");
            self.land_with_pause(s, now);
        } else if self.mode == AUTO && bit(s.fs_options, FS_RC_CONTINUE_IF_AUTO) {
            self.warn("Radio Failsafe - Continuing Auto");
        } else if [GUIDED, GUIDED_NOGPS].contains(&self.mode)
            && bit(s.fs_options, FS_RC_CONTINUE_IF_GUIDED)
        {
            self.warn("Radio Failsafe - Continuing Guided Mode");
        } else {
            self.warn("Radio Failsafe");
            self.failsafe_action(radio_action(s.fs_thr_enable), s, now);
        }
    }

    /// `failsafe_gcs_check`: anche da disarmata, se la GCS si è mai vista; scatta oltre
    /// `FS_GCS_TIMEOUT` e si chiude sotto.
    fn gcs_check(&mut self, s: &Settings, now: Instant) {
        if s.fs_gcs_enable == 0 {
            return;
        }
        let Some(last) = self.last_gcs else {
            return;
        };
        let since = now.saturating_duration_since(last);
        if since < s.fs_gcs_timeout && self.gcs_failsafe {
            self.gcs_failsafe = false;
            self.warn("GCS Failsafe Cleared");
        } else if since > s.fs_gcs_timeout && !self.gcs_failsafe {
            self.gcs_failsafe_on(s, now);
        }
    }

    /// `failsafe_gcs_on_event`. Gli override si azzerano sempre (vedi il commento del
    /// modulo); da disarmata nessuna azione.
    fn gcs_failsafe_on(&mut self, s: &Settings, now: Instant) {
        self.gcs_failsafe = true;
        // `RC_Channels::clear_overrides`: nessun override resta attivo.
        self.last_override = None;
        if !self.armed {
            self.warn("GCS Failsafe");
        } else if self.should_disarm_on_failsafe() {
            self.warn("GCS Failsafe - Disarming");
            self.disarm();
        } else if self.is_landing(now) && bit(s.fs_options, FS_CONTINUE_IF_LANDING) {
            self.warn("GCS Failsafe - Continuing Landing");
            self.land_with_pause(s, now);
        } else if self.mode == AUTO && bit(s.fs_options, FS_GCS_CONTINUE_IF_AUTO) {
            self.warn("GCS Failsafe - Continuing Auto Mode");
        } else if bit(s.fs_options, FS_GCS_CONTINUE_IF_PILOT) && !AUTOPILOT.contains(&self.mode) {
            self.warn("GCS Failsafe - Continuing Pilot Control");
        } else {
            self.warn("GCS Failsafe");
            self.failsafe_action(gcs_action(s.fs_gcs_enable), s, now);
        }
    }

    /// `do_failsafe_action` per le azioni che il modello conosce; RTL o Land è
    /// `set_mode_RTL_or_land_with_pause`, Land `set_mode_land_with_pause`.
    fn failsafe_action(&mut self, action: FsAction, s: &Settings, now: Instant) {
        match action {
            FsAction::RtlOrLand => {
                if !self.change_mode(RTL, s, now) {
                    self.land_with_pause(s, now);
                }
            }
            FsAction::Land | FsAction::NotModelled => self.land_with_pause(s, now),
        }
    }

    /// `set_mode_land_with_pause`: Land, fermo `LAND_WITH_DELAY_MS` prima di scendere; nello
    /// stesso modo niente cambia.
    fn land_with_pause(&mut self, s: &Settings, now: Instant) {
        self.land_pause = true;
        self.change_mode(LAND, s, now);
        self.land_pause = false;
    }

    /// Il failsafe dell'EKF (`ekf_check.cpp`, vedi `sim::flight`).
    fn ekf_check(&mut self, s: &Settings, now: Instant) {
        if !self.air.has_origin() {
            return;
        }
        if s.flight.fs_ekf_thresh <= 0.0 {
            // Controllo spento: il failsafe si spegne (`failsafe_ekf_off_event`).
            self.ekf_bad_since = None;
            self.ekf_good_since = None;
            self.clear_ekf_failsafe();
            return;
        }
        let has_position = self.has_position(self.air.gps_view(now).flags);
        self.ekf_passed |= has_position;
        if !self.ekf_passed {
            return;
        }
        if has_position {
            self.ekf_bad_since = None;
            if self.ekf_failsafe {
                let good = *self.ekf_good_since.get_or_insert(now);
                if now.saturating_duration_since(good) >= EKF_CHECK {
                    self.ekf_good_since = None;
                    self.clear_ekf_failsafe();
                }
            }
            return;
        }
        self.ekf_good_since = None;
        let bad = *self.ekf_bad_since.get_or_insert(now);
        if self.ekf_failsafe || now.saturating_duration_since(bad) < EKF_CHECK {
            return;
        }
        if self
            .variance_text_at
            .is_none_or(|at| now.saturating_duration_since(at) >= EKF_WARNING)
        {
            self.variance_text_at = Some(now);
            self.critical("EKF variance: position lost");
        }
        self.ekf_failsafe = true;
        self.refresh_position(now);
        if !self.armed {
            return;
        }
        self.ekf_notified = true;
        let act = match s.flight.fs_ekf_action {
            0 => false,
            3 => self.mode != LAND,
            _ => NEEDS_POSITION.contains(&self.mode),
        };
        if act {
            self.land_with_pause(s, now);
            self.critical("EKF Failsafe: changed to Land Mode");
        } else {
            self.critical("EKF Failsafe");
        }
    }

    /// `failsafe_ekf_off_event`: il testo solo con l'avviso acceso.
    fn clear_ekf_failsafe(&mut self) {
        if !self.ekf_failsafe {
            return;
        }
        self.ekf_failsafe = false;
        if self.ekf_notified {
            self.ekf_notified = false;
            self.critical("EKF Failsafe Cleared");
        }
    }

    /// Il failsafe della batteria (`AP_BattMonitor::check_failsafes`, solo da armata, e
    /// `Copter::handle_battery_failsafe`; vedi `sim::flight`).
    fn battery_check(&mut self, s: &Settings, now: Instant) {
        if !self.armed {
            // `check_failsafes` non gira: il conto resta com'è.
            return;
        }
        let f = &s.flight;
        let e = self.air.energy(now, f, self.battery_low);
        let low = f.batt_low_volt > 0.0 && e.volt < f.batt_low_volt;
        if !low {
            self.batt_low_since = None;
            return;
        }
        let since = *self.batt_low_since.get_or_insert(now);
        let timer = Duration::try_from_secs_f64(f.batt_low_timer_s).unwrap_or(Duration::MAX);
        if self.battery_failsafe
            || f.batt_low_timer_s <= 0.0
            || now.saturating_duration_since(since) < timer
        {
            return;
        }
        self.battery_failsafe = true;
        let action = f.batt_fs_low_act;
        self.battery_failsafe_action = action;
        self.warn(format!(
            "Battery 1 is low {:.2}V used {:.0} mAh",
            e.volt, e.consumed_mah
        ));
        if self.should_disarm_on_failsafe() && action != ACTION_NONE {
            self.warn("Battery Failsafe - Disarming");
            self.disarm();
        } else if self.is_landing(now)
            && bit(s.fs_options, FS_CONTINUE_IF_LANDING)
            && action != ACTION_NONE
        {
            self.warn("Battery Failsafe - Continuing Landing");
            self.land_with_pause(s, now);
        } else {
            self.warn("Battery Failsafe");
            match action {
                ACTION_LAND => self.land_with_pause(s, now),
                ACTION_RTL => self.failsafe_action(FsAction::RtlOrLand, s, now),
                _ => {}
            }
        }
    }

    /// Il decollo con la salita del joypad e il disarmo automatico (`auto_disarm_check`).
    /// L'atterraggio è della cellula (`land_complete`, in `advance`).
    fn flight(&mut self, s: &Settings, now: Instant) {
        if !self.armed {
            self.low_since = None;
            self.climb_spool_since = None;
            return;
        }
        let armed_at = self.armed_at.unwrap_or(now);
        // AltHold e Loiter: i motori si avviano per il decollo finché la levetta non chiede
        // la discesa (`get_alt_hold_state_D_ms`: con il gas sotto la banda morta a terra
        // restano al minimo di terra).
        let climb = self.pilot_input(s).climb;
        self.climb_spool_since =
            if !self.flying && self.sticks_drive() && self.mode != STABILIZE && climb >= 0.0 {
                self.climb_spool_since.or(Some(now))
            } else {
                None
            };
        if !self.flying && !self.radio_failsafe && self.sticks_drive() {
            if self.mode == STABILIZE {
                // Con le levette il drone decolla quando la spinta supera il peso: il gas
                // oltre l'hover (`MOT_THST_HOVER`); la metà corsa, che lo dà con un
                // errore di arrotondamento, non solleva.
                let hover = s.thst_hover.clamp(THST_HOVER_MIN, THST_HOVER_MAX);
                if self.pilot_desired_throttle(hover, s) > hover * TAKEOFF_THRUST_MARGIN {
                    self.flying = true;
                    self.air_orders.push(AirOrder::TakeOff);
                }
            } else if climb > 0.0
                && self.climb_spool_since.is_some_and(|since| {
                    now.saturating_duration_since(since).as_secs_f64()
                        >= s.flight.tuning.takeoff_spool_s()
                })
            {
                // `takeoff.triggered_ms`: la salita chiesta, a terra, con i motori
                // avviati (THROTTLE_UNLIMITED).
                self.flying = true;
                self.air_orders.push(AirOrder::TakeOffSticks);
            }
        } else if !self.flying && !self.radio_failsafe && !returning(self.mode) {
            if let Some(since) = self.climb_up_since {
                if now.saturating_duration_since(since.max(armed_at)) >= TAKEOFF_CLIMB {
                    self.flying = true;
                    self.air_orders.push(AirOrder::TakeOff);
                }
            }
        }
        // `auto_disarm_check` (master e 4.7): con i motori avviati per il decollo il timer
        // riparte. In AltHold e Loiter, a terra, la levetta non sotto la banda morta li avvia
        // (`get_alt_hold_state_D_ms`), anche senza il volo delle levette.
        let spooled = !self.flying && matches!(self.mode, ALT_HOLD | LOITER) && climb >= 0.0;
        let low = !self.flying
            && !spooled
            && !s.disarm_delay.is_zero()
            && self.mode != THROW
            && self.throttle_low(s);
        if low {
            let start = *self.low_since.get_or_insert(now);
            if now.saturating_duration_since(start) >= s.disarm_delay {
                self.disarm();
            }
        } else {
            self.low_since = None;
        }
    }

    /// Il gas basso del disarmo automatico (`Copter::auto_disarm_check`): «a zero» nei modi
    /// con `has_manual_throttle()` o senza il gas a molla, altrimenti sotto la cima della
    /// banda.
    fn throttle_low(&self, s: &Settings) -> bool {
        let sprung = bit(s.thr_bhv, THR_FEEDBACK_FROM_MID);
        match &s.board {
            Some(b) if sprung && !HAS_MANUAL_THROTTLE.contains(&self.mode) => {
                self.control_in[2] <= b.throttle_mid() + b.thr_dz
            }
            _ => self.throttle_zero,
        }
    }

    /// `Copter::set_mode` con i controlli che il modello conosce. Un rifiuto manda il testo
    /// della scheda.
    fn change_mode(&mut self, mode: u32, s: &Settings, now: Instant) -> bool {
        if mode == self.mode {
            return true;
        }
        let Some(name) = fw_mode_name(mode) else {
            self.warn(format!("No such mode {mode}"));
            return false;
        };
        // Da disarmata la scheda non controlla la posizione (`ignore_checks`); il rifiuto
        // dei modi senza RC vale anche da disarmata.
        let reason = if self.refused.contains(&mode) {
            Some("requires position")
        } else if self.radio_failsafe && NEED_RC.contains(&mode) {
            Some("in RC failsafe")
        } else if self.throttle_too_high_for(mode, s) {
            Some("throttle too high")
        } else if self.armed && NEEDS_POSITION.contains(&mode) && !self.position_ok() {
            Some("requires position")
        } else if mode == SMART_RTL && !self.smart_rtl_path {
            Some("init failed")
        } else {
            None
        };
        if let Some(reason) = reason {
            self.warn(format!("Mode change to {name} failed: {reason}"));
            return false;
        }
        self.mode = mode;
        self.mode_since = Some(now);
        self.entered(mode);
        true
    }

    /// Il controllo di `Copter::set_mode` contro il salto da terra: armata e a terra, verso
    /// un modo con `has_manual_throttle()` o Drift da uno senza `has_manual_throttle()`, il
    /// gas chiesto (`get_pilot_desired_throttle`) non deve superare
    /// `get_non_takeoff_throttle`, metà dell'hover.
    fn throttle_too_high_for(&self, mode: u32, s: &Settings) -> bool {
        let user_throttle = HAS_MANUAL_THROTTLE.contains(&mode) || mode == DRIFT;
        if !self.armed || self.flying || !user_throttle || HAS_MANUAL_THROTTLE.contains(&self.mode)
        {
            return false;
        }
        let hover = s.thst_hover.clamp(THST_HOVER_MIN, THST_HOVER_MAX);
        self.pilot_desired_throttle(hover, s) > (hover / 2.0).max(0.0)
    }

    /// `Mode::get_pilot_desired_throttle`: il gas del canale (0..1000) in 0..1, con la metà
    /// corsa all'hover e l'expo che ne viene.
    fn pilot_desired_throttle(&self, hover: f32, s: &Settings) -> f32 {
        // Senza i canali, o con un `mid` che non vale, `stick_throttle` usa 500.
        let mid = s.board.map_or(500, |b| b.throttle_mid());
        dynamics::expo_throttle(dynamics::stick_throttle(self.control_in[2], mid), hover)
    }

    /// DO_SET_MODE: param1 con `MAV_MODE_FLAG_CUSTOM_MODE_ENABLED`, param2 il modo.
    fn mode_command(&mut self, c: &COMMAND_LONG_DATA, s: &Settings, now: Instant) -> MavResult {
        if (c.param1 as u32) & CUSTOM_MODE_ENABLED == 0 {
            return MavResult::MAV_RESULT_DENIED;
        }
        if self.change_mode(c.param2 as u32, s, now) {
            MavResult::MAV_RESULT_ACCEPTED
        } else {
            MavResult::MAV_RESULT_FAILED
        }
    }

    /// COMPONENT_ARM_DISARM: (1, 0) arma con i controlli, (1, 2989 o 21196) con i soli
    /// controlli obbligatori, (0, 0) disarma solo a terra, (0, 21196) spegne sempre.
    fn arm_command(&mut self, c: &COMMAND_LONG_DATA, s: &Settings, now: Instant) -> MavResult {
        if c.param1 == 1.0 {
            // `motors->armed()`: armata dal pilota o dalla prova motori.
            if self.armed || self.test_armed {
                return MavResult::MAV_RESULT_ACCEPTED;
            }
            let forced = FORCE_MAGIC.contains(&c.param2);
            // Forzato: solo i controlli obbligatori; se falliscono, quelli completi.
            if (forced && self.mandatory_checks()) || self.arming_checks(s, now, false) {
                self.arm(Some(now));
                MavResult::MAV_RESULT_ACCEPTED
            } else {
                MavResult::MAV_RESULT_FAILED
            }
        } else if c.param1 == 0.0 {
            if !self.armed {
                return MavResult::MAV_RESULT_ACCEPTED;
            }
            // Il disarmo da GCS non passa se la scheda pensa di volare.
            if c.param2 == FORCE_DISARM || !self.flying {
                self.disarm();
                MavResult::MAV_RESULT_ACCEPTED
            } else {
                MavResult::MAV_RESULT_FAILED
            }
        } else {
            MavResult::MAV_RESULT_UNSUPPORTED
        }
    }

    /// `mandatory_checks` per quello che il modello conosce: la posizione, se il modo la
    /// vuole. Senza testi: se falliscono parlano i controlli completi.
    fn mandatory_checks(&self) -> bool {
        !NEEDS_POSITION.contains(&self.mode) || self.position_ok()
    }

    /// I controlli completi dell'armamento, nell'ordine della scheda: prima il blocco in cui
    /// girano tutti (più testi in un tentativo), poi, solo se è passato, il modo, il gas e
    /// per ultime le levette (il primo che fallisce chiude, le levette dicono tutte). Con
    /// `rudder` (l'armamento con la levetta) `rc_arm_checks` salta l'imbardata.
    fn arming_checks(&mut self, s: &Settings, now: Instant, rudder: bool) -> bool {
        let mut block: Vec<String> = Vec::new();
        // `parameter_checks`, il primo del blocco: con FS_THR_ENABLE ≠ 0 la scheda vuole
        // RC3_MIN > FS_THR_VALUE + 10 e FS_THR_VALUE ≥ 910 (uguale nella 4.7.3).
        if s.fs_thr_enable != 0
            && (s.rc3_min <= s.fs_thr_value + 10 || s.fs_thr_value < FS_THR_VALUE_LOWEST)
        {
            block.push("Check FS_THR_VALUE".into());
        }
        if self.gcs_failsafe {
            block.push("GCS failsafe on".into());
        }
        // `rc_throttle_failsafe_checks`: solo con FS_THR_ENABLE ≠ 0. Master (4.8.0-dev)
        // rifiuta con il gas uguale o sotto FS_THR_VALUE (`<=`), la 4.7.3 solo sotto (`<`).
        if s.fs_thr_enable != 0 {
            if !self.rc_seen {
                block.push("RC not found".into());
            } else if i64::from(self.channels[2] as i16) <= s.fs_thr_value {
                block.push("Throttle below failsafe".into());
            }
        }
        // I controlli della libreria che il modello non conosce (le calibrazioni).
        block.extend(self.other_reasons.iter().cloned());
        if NEEDS_POSITION.contains(&self.mode) && !self.position_ok() {
            block.push("Need Position Estimate".into());
        }
        if self.radio_failsafe {
            block.push("Radio failsafe on".into());
        }
        if !block.is_empty() {
            for text in block {
                self.arm_refusal(text);
            }
            return false;
        }
        let allows = if self.mode == AUTO {
            bit(s.auto_options, AUTO_ALLOW_ARMING)
        } else if rudder && [GUIDED, GUIDED_NOGPS].contains(&self.mode) {
            // `ModeGuided::allows_arming`: dalla GCS sempre, con la levetta solo con il
            // bit 0 di `GUID_OPTIONS`.
            bit(s.guid_options, GUID_ALLOW_ARMING_FROM_TX)
        } else {
            !NOT_ARMABLE.contains(&self.mode)
        };
        if !allows {
            // Il gancio `set_mode` prende solo modi con un nome.
            if let Some(name) = fw_mode_name(self.mode) {
                self.arm_refusal(format!("{name} mode not armable"));
            }
            return false;
        }
        let throttle = self.control_in[2];
        // `AP_Arming_Copter::arm_checks`: `has_manual_throttle()` o Drift, con il gas sopra 0.
        let manual = HAS_MANUAL_THROTTLE.contains(&self.mode) || self.mode == DRIFT;
        if self.climb_up_since.is_some() || (manual && throttle > 0) {
            self.arm_refusal("Throttle too high");
            return false;
        }
        // `rc_arm_checks`: solo con un ingresso valido dell'ultimo secondo.
        let fresh = self
            .last_rc
            .is_some_and(|t| now.saturating_duration_since(t) <= RC_ARM_INPUT_AGE);
        if !fresh {
            return true;
        }
        let mut ok = true;
        if !bit(s.rc_options, RC_ARMING_SKIP_RPY) {
            for (i, name, n) in [(0, "Roll", 1), (1, "Pitch", 2), (3, "Yaw", 4)] {
                if self.control_in[i] != 0 && !(rudder && i == 3) {
                    self.arm_refusal(format!("{name} (RC{n}) is not neutral"));
                    ok = false;
                }
            }
        }
        // Con il gas a molla Copter salta questo controllo (`arming_check_throttle`).
        if bit(s.rc_options, RC_ARMING_CHECK_THROTTLE)
            && !bit(s.thr_bhv, THR_FEEDBACK_FROM_MID)
            && throttle != 0
        {
            self.arm_refusal("Throttle (RC3) is not neutral");
            ok = false;
        }
        ok
    }

    /// DO_AUX_FUNCTION: param2 (posizione) oltre 2 non è valido.
    fn aux_command(&mut self, c: &COMMAND_LONG_DATA, _s: &Settings, _now: Instant) -> MavResult {
        if c.param2 > 2.0 {
            MavResult::MAV_RESULT_DENIED
        } else {
            MavResult::MAV_RESULT_ACCEPTED
        }
    }

    /// NAV_TAKEOFF (`Mode::do_user_takeoff_U_m`, `ArduCopter/takeoff.cpp`): armata, a
    /// terra, in un modo con il decollo dell'utente, con una quota sopra quella attuale
    /// sopra casa (0 a terra nel finto). AltHold, Loiter e PosHold fanno la rotta fissa; con
    /// param3 0 il decollo deve navigare, e AltHold non lo fa. Guided lo ha sempre
    /// (`ModeGuided::has_user_takeoff`) e sale dritto alla quota (`AirOrder::Climb`).
    fn takeoff_command(
        &mut self,
        c: &COMMAND_LONG_DATA,
        _s: &Settings,
        _now: Instant,
    ) -> MavResult {
        let must_navigate = c.param3 == 0.0;
        let guided = self.mode == GUIDED;
        let mode_ok = guided
            || (TAKEOFF_MODES.contains(&self.mode) && !(must_navigate && self.mode == ALT_HOLD));
        if self.armed && !self.flying && mode_ok && c.param7 > 0.0 {
            self.flying = true;
            self.air_orders.push(if guided {
                AirOrder::Climb {
                    alt_m: f64::from(c.param7),
                }
            } else {
                AirOrder::TakeOff
            });
            MavResult::MAV_RESULT_ACCEPTED
        } else {
            MavResult::MAV_RESULT_FAILED
        }
    }
}

#[cfg(test)]
mod tests {
    // Test del modello di ArduCopter: istanti virtuali costruiti da una base,
    // nessun thread, nessun orologio vero.

    use std::collections::HashMap;

    use super::*;
    use crate::modes::copter_mode_name;
    use crate::params::file::parse_param_file;

    const GCS: u8 = 255;

    fn ms(n: u64) -> Duration {
        Duration::from_millis(n)
    }

    /// I parametri della scheda (18/11/2026) con i valori del cancello del joypad.
    fn params() -> HashMap<String, f32> {
        let mut p: HashMap<String, f32> = parse_param_file(super::super::BASELINE_PARAMS)
            .expect("file dei parametri leggibile")
            .into_iter()
            .collect();
        for (n, v) in [
            ("FS_GCS_ENABLE", 1.0),
            ("FS_OPTIONS", 8.0),
            ("RC_OPTIONS", 33.0),
            ("FLTMODE_CH", 0.0),
            ("PILOT_THR_BHV", 1.0),
            ("ARMING_RUDDER", 0.0),
        ] {
            p.insert(n.into(), v);
        }
        p
    }

    fn with(changes: &[(&str, f32)]) -> HashMap<String, f32> {
        let mut p = params();
        for (n, v) in changes {
            p.insert((*n).into(), *v);
        }
        p
    }

    fn mc(x: i16, y: i16, z: i16, r: i16) -> MANUAL_CONTROL_DATA {
        MANUAL_CONTROL_DATA {
            x,
            y,
            z,
            r,
            target: 1,
            ..MANUAL_CONTROL_DATA::DEFAULT
        }
    }

    fn neutral() -> MANUAL_CONTROL_DATA {
        mc(0, 0, 500, 0)
    }

    fn cmd(command: MavCmd, param1: f32, param2: f32) -> COMMAND_LONG_DATA {
        COMMAND_LONG_DATA {
            command,
            param1,
            param2,
            target_system: 1,
            target_component: 1,
            ..COMMAND_LONG_DATA::DEFAULT
        }
    }

    fn arm() -> COMMAND_LONG_DATA {
        cmd(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, 1.0, 0.0)
    }

    fn disarm() -> COMMAND_LONG_DATA {
        cmd(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, 0.0, 0.0)
    }

    fn force_disarm() -> COMMAND_LONG_DATA {
        cmd(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, 0.0, 21196.0)
    }

    fn set_mode(mode: u32) -> COMMAND_LONG_DATA {
        cmd(MavCmd::MAV_CMD_DO_SET_MODE, 1.0, mode as f32)
    }

    fn takeoff(param3: f32, alt_m: f32) -> COMMAND_LONG_DATA {
        COMMAND_LONG_DATA {
            param3,
            param7: alt_m,
            ..cmd(MavCmd::MAV_CMD_NAV_TAKEOFF, 0.0, 0.0)
        }
    }

    fn texts(replies: &[Reply]) -> Vec<String> {
        replies
            .iter()
            .filter_map(|r| match r {
                Reply::Text(_, t) => Some(t.clone()),
                Reply::Ack(..) => None,
            })
            .collect()
    }

    /// L'esito dell'unico ACK, che chiude sempre la risposta a un comando.
    fn result(replies: &[Reply]) -> MavResult {
        let acks: Vec<_> = replies
            .iter()
            .filter_map(|r| match r {
                Reply::Ack(_, res) => Some(*res),
                Reply::Text(..) => None,
            })
            .collect();
        assert_eq!(acks.len(), 1, "{replies:?}");
        assert!(
            matches!(replies.last(), Some(Reply::Ack(..))),
            "{replies:?}"
        );
        acks[0]
    }

    /// Armata in volo in `mode`, con il fix 3 e il primo MANUAL_CONTROL a `t0`.
    fn flying_in(mode: u32, p: &HashMap<String, f32>, t0: Instant) -> CopterModel {
        flying_in_with_fix(mode, 3, p, t0)
    }

    /// Come `flying_in`, con il fix `fix` dall'accensione: sotto il 3D l'EKF non ha mai
    /// la posizione. In RTL o Land la scheda non decolla: si decolla in AltHold e il modo si
    /// dà dopo 10 s di volo, con il drone sulla rotta d'andata.
    fn flying_in_with_fix(
        mode: u32,
        fix: u8,
        p: &HashMap<String, f32>,
        t0: Instant,
    ) -> CopterModel {
        let mut c = CopterModel::new();
        c.set_gps_fix(fix);
        let up = if matches!(mode, RTL | LAND) {
            t0 - Duration::from_secs(10)
        } else {
            t0
        };
        c.set_mode(if up == t0 { mode } else { ALT_HOLD });
        c.set_armed(true);
        c.set_flying(true);
        // Il flusso del joypad dal decollo fino a `t0`.
        let mut at = up;
        while at < t0 {
            c.on_manual(GCS, &neutral(), p, at);
            assert!(c.tick(p, at).is_empty());
            at += Duration::from_millis(500);
        }
        c.set_mode(mode);
        c.on_manual(GCS, &neutral(), p, t0);
        assert!(c.tick(p, t0).is_empty());
        c
    }

    /// Disarmata a terra in AltHold, con il primo MANUAL_CONTROL (neutro) a `t0`, senza
    /// GPS.
    fn on_ground(p: &HashMap<String, f32>, t0: Instant) -> CopterModel {
        on_ground_with_fix(0, p, t0)
    }

    /// Come `on_ground`, con il fix `fix` dall'accensione (3: la cellula si accende
    /// allineata, con la posizione e la home a `t0`).
    fn on_ground_with_fix(fix: u8, p: &HashMap<String, f32>, t0: Instant) -> CopterModel {
        let mut c = CopterModel::new();
        c.set_gps_fix(fix);
        c.set_mode(2);
        c.on_manual(GCS, &neutral(), p, t0);
        c
    }

    /// Armata con il comando, a terra in AltHold, a `t0`, senza GPS.
    fn armed_on_ground(p: &HashMap<String, f32>, t0: Instant) -> CopterModel {
        arm_now(on_ground(p, t0), p, t0)
    }

    /// Come `armed_on_ground`, con il fix 3 dall'accensione.
    fn armed_on_ground_with_gps(p: &HashMap<String, f32>, t0: Instant) -> CopterModel {
        arm_now(on_ground_with_fix(3, p, t0), p, t0)
    }

    fn arm_now(mut c: CopterModel, p: &HashMap<String, f32>, t0: Instant) -> CopterModel {
        let r = c.on_command(&arm(), p, t0);
        assert_eq!(result(&r), MavResult::MAV_RESULT_ACCEPTED, "{r:?}");
        c
    }

    /// Un tick ogni 10 ms da `from` a `to` compresi: le risposte di tutti.
    fn ticks(
        c: &mut CopterModel,
        p: &HashMap<String, f32>,
        t0: Instant,
        from: u64,
        to: u64,
    ) -> Vec<Reply> {
        (from..=to)
            .step_by(10)
            .flat_map(|n| c.tick(p, t0 + ms(n)))
            .collect()
    }

    /// MANUAL_CONTROL `m` ogni 20 ms da `from` a `to` compresi, con un tick a ogni invio.
    fn stream(
        c: &mut CopterModel,
        p: &HashMap<String, f32>,
        m: &MANUAL_CONTROL_DATA,
        t0: Instant,
        from: u64,
        to: u64,
    ) -> Vec<Reply> {
        (from..=to)
            .step_by(20)
            .flat_map(|n| {
                c.on_manual(GCS, m, p, t0 + ms(n));
                c.tick(p, t0 + ms(n))
            })
            .collect()
    }

    // --- MANUAL_CONTROL ---

    #[test]
    fn manual_control_sets_channels_like_arducopter() {
        let p = params();
        let t0 = Instant::now();
        let mut c = CopterModel::new();
        assert_eq!(c.view().channels, [0; 4], "nessun ingresso: radio_in 0");
        assert!(!c.view().rc_seen);
        c.on_manual(GCS, &mc(0, 1000, 500, 0), &p, t0);
        assert_eq!(c.view().channels, [1900, 1500, 1500, 1500]);
        assert!(c.view().rc_seen);
        // Ogni asse al suo canale, il beccheggio invertito.
        c.on_manual(GCS, &mc(500, -1000, 750, 250), &p, t0 + ms(20));
        assert_eq!(c.view().channels, [1100, 1300, 1700, 1600]);
    }

    #[test]
    fn negative_z_discards_the_whole_packet() {
        let p = params();
        let t0 = Instant::now();
        let mut c = CopterModel::new();
        c.on_manual(GCS, &mc(1000, 1000, -1, 1000), &p, t0);
        assert_eq!(c.view().channels, [0; 4]);
        assert!(!c.view().rc_seen);
        c.on_manual(GCS, &neutral(), &p, t0 + ms(20));
        c.on_manual(GCS, &mc(1000, 1000, -1, 1000), &p, t0 + ms(40));
        assert_eq!(c.view().channels, [1500; 4]);
        // z 0 vale: il pacchetto passa.
        c.on_manual(GCS, &mc(0, 0, 0, 0), &p, t0 + ms(60));
        assert_eq!(c.view().channels, [1500, 1500, 1100, 1500]);
    }

    #[test]
    fn negative_z_does_not_refresh_rc_input_but_counts_as_gcs_contact() {
        // `handle_manual_control_axes` scarta gli assi, ma `handle_manual_control` chiama
        // comunque `sysid_mygcs_seen`.
        let p = with(&[("FS_OPTIONS", 0.0)]);
        let t0 = Instant::now();
        let mut c = flying_in(2, &p, t0);
        let r = stream(&mut c, &p, &mc(0, 0, -1, 0), t0, 20, 6000);
        assert_eq!(texts(&r), ["Radio Failsafe"], "nessun failsafe GCS");
        assert!(c.view().radio_failsafe);
        assert!(!c.view().gcs_failsafe);
    }

    #[test]
    fn int16_max_axis_keeps_previous_value() {
        let p = params();
        let t0 = Instant::now();
        let mut c = CopterModel::new();
        c.on_manual(GCS, &mc(300, -400, 700, 200), &p, t0);
        let before = c.view().channels;
        c.on_manual(GCS, &mc(i16::MAX, 0, i16::MAX, 0), &p, t0 + ms(20));
        assert_eq!(c.view().channels, [1500, before[1], before[2], 1500]);
        // Un asse mai valido resta a 0.
        let mut c = CopterModel::new();
        c.on_manual(GCS, &mc(0, i16::MAX, 500, 0), &p, t0);
        assert_eq!(c.view().channels, [0, 1500, 1500, 1500]);
    }

    #[test]
    fn all_invalid_axes_do_not_refresh_rc_input() {
        // Nessun override valido: `read_input` non aggiorna niente e il timer del failsafe
        // radio va avanti.
        let p = params();
        let t0 = Instant::now();
        let mut c = flying_in(2, &p, t0);
        let max = i16::MAX;
        let r = stream(&mut c, &p, &mc(max, max, max, max), t0, 20, 1100);
        assert_eq!(texts(&r), ["Radio Failsafe"]);
        // Il primo pacchetto tutto INT16_MAX non vale nemmeno come primo ingresso.
        let mut c = CopterModel::new();
        c.on_manual(GCS, &mc(max, max, max, max), &p, t0);
        assert!(!c.view().rc_seen);
    }

    #[test]
    fn wrong_sysid_or_target_is_ignored() {
        let p = params();
        let t0 = Instant::now();
        let mut c = CopterModel::new();
        c.on_manual(254, &mc(0, 1000, 500, 0), &p, t0);
        let mut other_target = mc(0, 1000, 500, 0);
        other_target.target = 2;
        c.on_manual(GCS, &other_target, &p, t0);
        other_target.target = 0;
        c.on_manual(GCS, &other_target, &p, t0);
        assert_eq!(c.view().channels, [0; 4]);
        assert!(!c.view().rc_seen);

        // Il sysid della GCS viene da MAV_GCS_SYSID.
        let p = with(&[("MAV_GCS_SYSID", 250.0)]);
        let mut c = CopterModel::new();
        c.on_manual(GCS, &mc(0, 1000, 500, 0), &p, t0);
        assert!(!c.view().rc_seen);
        c.on_manual(250, &mc(0, 1000, 500, 0), &p, t0);
        assert_eq!(c.view().channels, [1900, 1500, 1500, 1500]);
    }

    #[test]
    fn gcs_sysid_range_with_mav_gcs_sysid_hi() {
        let p = with(&[("MAV_GCS_SYSID", 250.0), ("MAV_GCS_SYSID_HI", 252.0)]);
        let t0 = Instant::now();
        for (sender, seen) in [(249, false), (250, true), (252, true), (253, false)] {
            let mut c = CopterModel::new();
            c.on_manual(sender, &neutral(), &p, t0);
            assert_eq!(c.view().rc_seen, seen, "sysid {sender}");
        }
    }

    #[test]
    fn overrides_disabled_move_nothing() {
        // RC_OVERRIDE_TIME 0 spegne gli override; il bit 1 di RC_OPTIONS li ignora.
        let t0 = Instant::now();
        for p in [
            with(&[("RC_OVERRIDE_TIME", 0.0)]),
            with(&[("RC_OPTIONS", 35.0)]),
        ] {
            let mut c = CopterModel::new();
            c.on_manual(GCS, &mc(0, 1000, 500, 0), &p, t0);
            assert_eq!(c.view().channels, [0; 4]);
            assert!(!c.view().rc_seen);
        }
        // Negativo: gli override non scadono mai, e valgono.
        let p = with(&[("RC_OVERRIDE_TIME", -1.0)]);
        let mut c = CopterModel::new();
        c.on_manual(GCS, &mc(0, 1000, 500, 0), &p, t0);
        assert!(c.view().rc_seen);
    }

    #[test]
    fn missing_parameters_take_the_firmware_defaults() {
        let p: HashMap<String, f32> = HashMap::new();
        let t0 = Instant::now();
        let mut c = CopterModel::new();
        c.on_manual(GCS, &mc(0, 1000, 500, 0), &p, t0);
        assert_eq!(c.view().channels, [1900, 1500, 1500, 1500]);
        // FS_THR_ENABLE 1 di fabbrica: senza ingresso «RC not found».
        let mut c = CopterModel::new();
        let r = c.on_command(&arm(), &p, t0);
        assert_eq!(texts(&r), ["Arm: RC not found"]);
    }

    // --- Failsafe radio ---

    #[test]
    fn radio_failsafe_after_rc_fs_timeout() {
        let p = params();
        let t0 = Instant::now();
        let mut c = flying_in(2, &p, t0);
        assert!(c.tick(&p, t0 + ms(990)).is_empty());
        assert!(c.tick(&p, t0 + ms(999)).is_empty());
        assert!(!c.view().radio_failsafe);
        assert_eq!(c.system_status(), MavState::MAV_STATE_ACTIVE);
        // `elapsed_ms < timeout` non è ancora scaduto: a 1,000 s sì.
        let r = c.tick(&p, t0 + ms(1000));
        assert_eq!(
            r,
            [Reply::Text(
                MavSeverity::MAV_SEVERITY_WARNING,
                "Radio Failsafe".into()
            )]
        );
        let v = c.view();
        assert!(v.radio_failsafe);
        assert_eq!(v.mode, 6);
        assert!(v.armed && v.flying);
        assert_eq!(c.system_status(), MavState::MAV_STATE_CRITICAL);
        // Una volta sola.
        assert!(ticks(&mut c, &p, t0, 1010, 1500).is_empty());
    }

    #[test]
    fn radio_failsafe_follows_rc_fs_timeout() {
        let p = with(&[("RC_FS_TIMEOUT", 2.0)]);
        let t0 = Instant::now();
        let mut c = flying_in(2, &p, t0);
        assert!(ticks(&mut c, &p, t0, 10, 1990).is_empty());
        assert_eq!(texts(&c.tick(&p, t0 + ms(2000))), ["Radio Failsafe"]);
    }

    #[test]
    fn radio_failsafe_needs_fs_thr_enable() {
        let p = with(&[("FS_THR_ENABLE", 0.0)]);
        let t0 = Instant::now();
        let mut c = flying_in(2, &p, t0);
        assert!(ticks(&mut c, &p, t0, 10, 3000).is_empty());
        assert!(!c.view().radio_failsafe);
    }

    #[test]
    fn radio_failsafe_disarmed_only_after_an_input() {
        let p = params();
        let t0 = Instant::now();
        // Mai un ingresso e disarmata: niente.
        let mut c = CopterModel::new();
        assert!(ticks(&mut c, &p, t0, 0, 3000).is_empty());
        assert!(!c.view().radio_failsafe);
        // Con un ingresso visto il failsafe scatta anche da disarmata, che è «a terra».
        let mut c = on_ground(&p, t0);
        let r = ticks(&mut c, &p, t0, 10, 1000);
        assert_eq!(texts(&r), ["Radio Failsafe - Disarming"]);
        assert!(c.view().radio_failsafe);
        assert!(!c.view().armed);
        assert_eq!(c.view().mode, 2);
        assert_eq!(c.system_status(), MavState::MAV_STATE_CRITICAL);
    }

    #[test]
    fn radio_failsafe_armed_without_any_input() {
        // Armata (dal gancio) senza mai un ingresso: il timer parte dal primo istante del
        // modello, come dall'accensione della scheda.
        let p = params();
        let t0 = Instant::now();
        let mut c = CopterModel::new();
        c.set_armed(true);
        c.set_flying(true);
        c.set_mode(2);
        assert!(ticks(&mut c, &p, t0, 0, 990).is_empty());
        assert_eq!(
            texts(&c.tick(&p, t0 + ms(1000))),
            [
                "Radio Failsafe",
                "Mode change to RTL failed: requires position"
            ]
        );
        assert_eq!(c.view().mode, 9, "senza GPS: Land");
    }

    #[test]
    fn radio_failsafe_on_ground_disarms() {
        let p = params();
        let t0 = Instant::now();
        let mut c = armed_on_ground(&p, t0);
        let r = ticks(&mut c, &p, t0, 10, 1000);
        assert_eq!(texts(&r), ["Radio Failsafe - Disarming"]);
        let v = c.view();
        assert!(!v.armed);
        assert!(v.radio_failsafe);
        assert_eq!(v.mode, 2, "a terra nessun cambio di modo");
    }

    #[test]
    fn radio_failsafe_without_gps_lands() {
        let p = params();
        let t0 = Instant::now();
        let mut c = flying_in_with_fix(2, 2, &p, t0);
        let r = c.tick(&p, t0 + ms(1000));
        assert_eq!(
            texts(&r),
            [
                "Radio Failsafe",
                "Mode change to RTL failed: requires position"
            ]
        );
        assert_eq!(c.view().mode, 9);
    }

    #[test]
    fn radio_failsafe_action_follows_fs_thr_enable() {
        let t0 = Instant::now();
        // Come master (`flight::thr_action`): 1 e 2 RTL; 3 Land anche con il GPS; 4-6 come
        // RTL e 7 come Land (non modellati, `not_modelled` li dice); ogni altro valore è il
        // `default`, Land.
        for v in [1, 2, 4, 5, 6] {
            assert_eq!(radio_action(v), FsAction::RtlOrLand, "{v}");
        }
        for v in [3, 7, 8, -1, 99] {
            assert_eq!(radio_action(v), FsAction::Land, "{v}");
        }
        for (fs_thr, mode) in [
            (1.0, 6),
            (3.0, 9),
            (2.0, 6),
            (4.0, 6),
            (5.0, 6),
            (6.0, 6),
            (7.0, 9),
            (8.0, 9),
        ] {
            let p = with(&[("FS_THR_ENABLE", fs_thr)]);
            let mut c = flying_in(5, &p, t0);
            assert_eq!(texts(&c.tick(&p, t0 + ms(1000))), ["Radio Failsafe"]);
            assert_eq!(c.view().mode, mode, "FS_THR_ENABLE {fs_thr}");
        }
    }

    #[test]
    fn armed_on_the_ground_in_land_disarms_at_once() {
        // `ModeLand::gps_run`: con `land_complete` disarma subito, anche a
        // terra e con `DISARM_DELAY` 0.
        for delay in [10.0, 0.0] {
            let p = with(&[("DISARM_DELAY", delay)]);
            let t0 = Instant::now();
            let mut c = armed_on_ground(&p, t0);
            assert!(c.view().armed);
            c.set_mode(LAND);
            c.on_manual(GCS, &neutral(), &p, t0 + ms(100));
            let _ = c.tick(&p, t0 + ms(100));
            assert!(!c.view().armed, "DISARM_DELAY {delay}");
        }
    }

    #[test]
    fn the_flying_hook_does_not_take_off_in_rtl_or_land() {
        // La scheda non decolla in RTL né in Land: l'ordine nullo non deve
        // lasciare la cellula sulla rotta d'andata per sempre.
        let p = params();
        let t0 = Instant::now();
        for mode in [RTL, LAND] {
            let mut c = CopterModel::new();
            c.set_gps_fix(3);
            c.set_mode(mode);
            c.set_armed(true);
            c.set_flying(true);
            assert!(!c.view().flying, "modo {mode}");
            c.on_manual(GCS, &neutral(), &p, t0);
            let _ = c.tick(&p, t0);
            assert!(c.snapshot(t0 + ms(5000)).air.is_none(), "modo {mode}");
        }
    }

    #[test]
    fn radio_failsafe_continues_landing_with_fs_options_bit_3() {
        let t0 = Instant::now();
        let p = params();
        let mut c = flying_in(9, &p, t0);
        let r = c.tick(&p, t0 + ms(1000));
        assert_eq!(texts(&r), ["Radio Failsafe - Continuing Landing"]);
        assert_eq!(c.view().mode, 9);
        // Senza il bit 3 un atterraggio diventa RTL.
        let p = with(&[("FS_OPTIONS", 0.0)]);
        let mut c = flying_in(9, &p, t0);
        assert_eq!(texts(&c.tick(&p, t0 + ms(1000))), ["Radio Failsafe"]);
        assert_eq!(c.view().mode, 6);
    }

    #[test]
    fn radio_failsafe_clears_when_input_returns_and_mode_stays() {
        let p = params();
        let t0 = Instant::now();
        let mut c = flying_in(2, &p, t0);
        c.tick(&p, t0 + ms(1000));
        assert!(c.view().radio_failsafe);
        c.on_manual(GCS, &neutral(), &p, t0 + ms(1500));
        let r = c.tick(&p, t0 + ms(1500));
        assert_eq!(
            r,
            [Reply::Text(
                MavSeverity::MAV_SEVERITY_WARNING,
                "Radio Failsafe Cleared".into()
            )]
        );
        assert!(!c.view().radio_failsafe);
        assert_eq!(c.view().mode, 6);
        assert_eq!(c.system_status(), MavState::MAV_STATE_ACTIVE);
    }

    #[test]
    fn a_late_packet_still_shows_the_failsafe_it_missed() {
        // Senza tick in mezzo: alla scheda il failsafe sarebbe scattato a 1 s, e il pacchetto
        // di 1,5 s lo chiude. Il modello li dà tutti e due, nell'ordine.
        let p = params();
        let t0 = Instant::now();
        let mut c = flying_in(2, &p, t0);
        c.on_manual(GCS, &neutral(), &p, t0 + ms(1500));
        assert_eq!(
            texts(&c.tick(&p, t0 + ms(1500))),
            ["Radio Failsafe", "Radio Failsafe Cleared"]
        );
    }

    #[test]
    fn low_throttle_failsafe_after_three_frames() {
        // RC3_MIN sotto FS_THR_VALUE: z 0 dà 900 µs, sotto 975. Tre pacchetti di fila.
        let p = with(&[("RC3_MIN", 900.0)]);
        let t0 = Instant::now();
        let mut c = flying_in(2, &p, t0);
        let low = mc(0, 0, 0, 0);
        c.on_manual(GCS, &low, &p, t0 + ms(20));
        c.on_manual(GCS, &low, &p, t0 + ms(40));
        assert!(c.tick(&p, t0 + ms(40)).is_empty());
        c.on_manual(GCS, &low, &p, t0 + ms(60));
        assert_eq!(texts(&c.tick(&p, t0 + ms(60))), ["Radio Failsafe"]);
        // Il gas torna sopra la soglia: il contatore scende di uno per pacchetto.
        for n in [80, 100] {
            c.on_manual(GCS, &neutral(), &p, t0 + ms(n));
            assert!(c.tick(&p, t0 + ms(n)).is_empty(), "{n} ms");
        }
        c.on_manual(GCS, &neutral(), &p, t0 + ms(120));
        assert_eq!(texts(&c.tick(&p, t0 + ms(120))), ["Radio Failsafe Cleared"]);
    }

    // --- Failsafe GCS ---

    #[test]
    fn factory_defaults_keep_flying_on_last_sticks() {
        let p = with(&[("FS_THR_ENABLE", 0.0), ("FS_OPTIONS", 16.0)]);
        let t0 = Instant::now();
        let mut c = flying_in(5, &p, t0);
        c.on_manual(GCS, &mc(200, -300, 600, 100), &p, t0 + ms(20));
        let sticks = c.view().channels;
        let r = ticks(&mut c, &p, t0, 30, 6000);
        assert_eq!(texts(&r), ["GCS Failsafe - Continuing Pilot Control"]);
        let v = c.view();
        assert_eq!(v.mode, 5);
        assert!(v.armed && v.flying);
        assert!(v.gcs_failsafe);
        assert!(!v.radio_failsafe);
        assert_eq!(v.channels, sticks, "le ultime levette restano");
    }

    #[test]
    fn gcs_failsafe_continues_only_in_pilot_modes() {
        let p = with(&[("FS_THR_ENABLE", 0.0), ("FS_OPTIONS", 16.0)]);
        let t0 = Instant::now();
        for mode in [0, 1, 2, 5, 11, 13, 16] {
            let mut c = flying_in(mode, &p, t0);
            let r = ticks(&mut c, &p, t0, 10, 5100);
            assert_eq!(
                texts(&r),
                ["GCS Failsafe - Continuing Pilot Control"],
                "modo {mode}"
            );
            assert_eq!(c.view().mode, mode);
        }
        // Brake (pilota nella 4.6, autopilota nella 4.7) e Circle: il failsafe agisce.
        for mode in [17, 7] {
            let mut c = flying_in(mode, &p, t0);
            let r = ticks(&mut c, &p, t0, 10, 5100);
            assert_eq!(texts(&r), ["GCS Failsafe"], "modo {mode}");
            assert_eq!(c.view().mode, 6);
        }
    }

    #[test]
    fn gcs_failsafe_takes_its_action_without_bit_4() {
        let p = with(&[("FS_THR_ENABLE", 0.0)]);
        let t0 = Instant::now();
        let mut c = flying_in(5, &p, t0);
        // Scatta solo oltre FS_GCS_TIMEOUT: a 5,000 s ancora niente.
        assert!(ticks(&mut c, &p, t0, 10, 5000).is_empty());
        let r = c.tick(&p, t0 + ms(5001));
        assert_eq!(
            r,
            [Reply::Text(
                MavSeverity::MAV_SEVERITY_WARNING,
                "GCS Failsafe".into()
            )]
        );
        assert!(c.view().gcs_failsafe);
        assert_eq!(c.view().mode, 6);
        assert_eq!(c.system_status(), MavState::MAV_STATE_CRITICAL);
        // Il contatto torna: «GCS Failsafe Cleared», il modo resta.
        c.on_gcs_heartbeat(GCS, &p, t0 + ms(6000));
        assert_eq!(texts(&c.tick(&p, t0 + ms(6000))), ["GCS Failsafe Cleared"]);
        assert!(!c.view().gcs_failsafe);
        assert_eq!(c.view().mode, 6);
    }

    #[test]
    fn gcs_failsafe_action_follows_fs_gcs_enable() {
        let t0 = Instant::now();
        // 1: RTL, Land senza posizione; 5: Land. Gli altri valori non sono modellati: il
        // failsafe scatta lo stesso e il finto atterra (lato severo, da confermare).
        assert_eq!(gcs_action(1), FsAction::RtlOrLand);
        assert_eq!(gcs_action(5), FsAction::Land);
        for v in [2, 3, 4, 6, 7, -1, 99] {
            assert_eq!(gcs_action(v), FsAction::NotModelled, "{v}");
        }
        for (fs_gcs, fix, mode) in [
            (1.0, 3, 6),
            (1.0, 0, 9),
            (5.0, 3, 9),
            (2.0, 3, 9),
            (3.0, 3, 9),
            (4.0, 3, 9),
            (6.0, 3, 9),
            (7.0, 3, 9),
        ] {
            let p = with(&[("FS_THR_ENABLE", 0.0), ("FS_GCS_ENABLE", fs_gcs)]);
            let mut c = flying_in_with_fix(2, fix, &p, t0);
            ticks(&mut c, &p, t0, 10, 5100);
            assert_eq!(c.view().mode, mode, "FS_GCS_ENABLE {fs_gcs}, fix {fix}");
        }
    }

    #[test]
    fn gcs_failsafe_needs_enable_and_a_seen_gcs() {
        let t0 = Instant::now();
        let p = with(&[("FS_THR_ENABLE", 0.0), ("FS_GCS_ENABLE", 0.0)]);
        let mut c = flying_in(5, &p, t0);
        assert!(ticks(&mut c, &p, t0, 10, 8000).is_empty());
        // Disarmata scatta lo stesso: «GCS Failsafe», CRITICAL, nessuna azione.
        let p = with(&[("FS_THR_ENABLE", 0.0)]);
        let mut c = on_ground(&p, t0);
        assert!(ticks(&mut c, &p, t0, 10, 5000).is_empty());
        let r = c.tick(&p, t0 + ms(5001));
        assert_eq!(
            r,
            [Reply::Text(
                MavSeverity::MAV_SEVERITY_WARNING,
                "GCS Failsafe".into()
            )]
        );
        let v = c.view();
        assert!(v.gcs_failsafe && !v.armed);
        assert_eq!(v.mode, 2);
        assert_eq!(c.system_status(), MavState::MAV_STATE_CRITICAL);
        // L'armamento lo rifiuta.
        let r = c.on_command(&arm(), &p, t0 + ms(5010));
        assert_eq!(texts(&r), ["Arm: GCS failsafe on"]);
        // Il contatto torna: chiuso.
        c.on_gcs_heartbeat(GCS, &p, t0 + ms(5100));
        assert_eq!(texts(&c.tick(&p, t0 + ms(5100))), ["GCS Failsafe Cleared"]);
        assert_eq!(c.system_status(), MavState::MAV_STATE_STANDBY);
        // Armata ma senza mai un contatto con la GCS: niente.
        let mut c = CopterModel::new();
        c.set_armed(true);
        c.set_flying(true);
        c.set_mode(5);
        assert!(ticks(&mut c, &p, t0, 0, 8000).is_empty());
    }

    #[test]
    fn gcs_failsafe_on_ground_disarms() {
        let p = with(&[("FS_THR_ENABLE", 0.0), ("DISARM_DELAY", 0.0)]);
        let t0 = Instant::now();
        let mut c = armed_on_ground(&p, t0);
        let r = ticks(&mut c, &p, t0, 10, 5100);
        assert_eq!(texts(&r), ["GCS Failsafe - Disarming"]);
        assert!(!c.view().armed);
    }

    #[test]
    fn gcs_failsafe_continues_landing_with_fs_options_bit_3() {
        // FS_GCS_TIMEOUT 2 s: il failsafe arriva prima che Land tocchi terra (4 s).
        let p = with(&[("FS_THR_ENABLE", 0.0), ("FS_GCS_TIMEOUT", 2.0)]);
        let t0 = Instant::now();
        let mut c = flying_in(9, &p, t0);
        let r = ticks(&mut c, &p, t0, 10, 2100);
        assert_eq!(texts(&r), ["GCS Failsafe - Continuing Landing"]);
        assert_eq!(c.view().mode, 9);
        // Senza il bit 3 l'atterraggio diventa RTL.
        let p = with(&[
            ("FS_THR_ENABLE", 0.0),
            ("FS_GCS_TIMEOUT", 2.0),
            ("FS_OPTIONS", 0.0),
        ]);
        let mut c = flying_in(9, &p, t0);
        let r = ticks(&mut c, &p, t0, 10, 2100);
        assert_eq!(texts(&r), ["GCS Failsafe"]);
        assert_eq!(c.view().mode, 6);
    }

    #[test]
    fn manual_control_refreshes_gcs_contact() {
        // Senza failsafe radio, che porterebbe a terra prima dei 5 s.
        let p = with(&[("FS_OPTIONS", 0.0), ("FS_THR_ENABLE", 0.0)]);
        let t0 = Instant::now();
        let mut c = flying_in(5, &p, t0);
        // Solo MANUAL_CONTROL, nessun HEARTBEAT, per 8 s: nessun failsafe.
        assert!(stream(&mut c, &p, &neutral(), t0, 20, 8000).is_empty());
        assert!(!c.view().gcs_failsafe);
        // MANUAL_CONTROL ignorato (altro target): non è un contatto.
        let mut other = neutral();
        other.target = 7;
        let mut c = flying_in(5, &p, t0);
        let r = stream(&mut c, &p, &other, t0, 20, 5100);
        assert!(texts(&r).contains(&"GCS Failsafe".to_string()), "{r:?}");
    }

    #[test]
    fn gcs_heartbeat_refreshes_contact_only_from_the_gcs_sysid() {
        let p = with(&[("FS_THR_ENABLE", 0.0)]);
        let t0 = Instant::now();
        let mut c = flying_in(5, &p, t0);
        let r: Vec<Reply> = (100..=8000)
            .step_by(100)
            .flat_map(|n| {
                c.on_gcs_heartbeat(GCS, &p, t0 + ms(n));
                c.tick(&p, t0 + ms(n))
            })
            .collect();
        assert!(r.is_empty(), "{r:?}");
        let mut c = flying_in(5, &p, t0);
        let r: Vec<Reply> = (100..=5100)
            .step_by(100)
            .flat_map(|n| {
                c.on_gcs_heartbeat(254, &p, t0 + ms(n));
                c.tick(&p, t0 + ms(n))
            })
            .collect();
        assert_eq!(texts(&r), ["GCS Failsafe"]);
    }

    // --- DO_SET_MODE ---

    #[test]
    fn mode_change_needs_position() {
        let p = params();
        let t0 = Instant::now();
        let mut c = armed_on_ground(&p, t0);
        for (mode, name) in [
            (5, "Loiter"),
            (16, "Position Hold"),
            (17, "Brake"),
            (6, "RTL"),
            (21, "Smart RTL"),
        ] {
            let r = c.on_command(&set_mode(mode), &p, t0 + ms(10));
            assert_eq!(result(&r), MavResult::MAV_RESULT_FAILED, "modo {mode}");
            assert_eq!(
                r[0],
                Reply::Text(
                    MavSeverity::MAV_SEVERITY_WARNING,
                    format!("Mode change to {name} failed: requires position")
                )
            );
            assert_eq!(c.view().mode, 2);
        }
        for mode in [9, 2] {
            let r = c.on_command(&set_mode(mode), &p, t0 + ms(20));
            assert_eq!(result(&r), MavResult::MAV_RESULT_ACCEPTED, "modo {mode}");
            assert_eq!(c.view().mode, mode);
        }
        // Con il fix 3 dall'accensione (e la home che ne viene) Loiter passa.
        let mut c = armed_on_ground_with_gps(&p, t0);
        assert!(c.view().home);
        let r = c.on_command(&set_mode(5), &p, t0 + ms(30));
        assert_eq!(result(&r), MavResult::MAV_RESULT_ACCEPTED);
        assert_eq!(c.view().mode, 5);
        // Fix 2 non basta: l'EKF non lo usa.
        let mut c = arm_now(on_ground_with_fix(2, &p, t0), &p, t0);
        let r = c.on_command(&set_mode(16), &p, t0 + ms(40));
        assert_eq!(result(&r), MavResult::MAV_RESULT_FAILED);
    }

    #[test]
    fn mode_change_while_disarmed_skips_the_position_check() {
        // `ignore_checks = !motors->armed()`: da disarmata la scheda accetta ogni modo, e il
        // controllo resta all'armamento.
        let p = params();
        let t0 = Instant::now();
        let mut c = on_ground(&p, t0);
        for mode in [5, 16, 17, 6] {
            let r = c.on_command(&set_mode(mode), &p, t0);
            assert_eq!(result(&r), MavResult::MAV_RESULT_ACCEPTED, "modo {mode}");
            assert_eq!(c.view().mode, mode);
        }
        // SmartRTL vuole il percorso, che senza posizione non c'è.
        let r = c.on_command(&set_mode(21), &p, t0);
        assert_eq!(texts(&r), ["Mode change to Smart RTL failed: init failed"]);
        assert_eq!(result(&r), MavResult::MAV_RESULT_FAILED);
    }

    #[test]
    fn smart_rtl_is_accepted_after_arming_with_position() {
        let p = params();
        let t0 = Instant::now();
        let mut c = armed_on_ground_with_gps(&p, t0);
        let r = c.on_command(&set_mode(21), &p, t0 + ms(10));
        assert_eq!(result(&r), MavResult::MAV_RESULT_ACCEPTED);
        assert_eq!(c.view().mode, 21);
    }

    #[test]
    fn stabilize_refused_in_radio_failsafe() {
        let p = params();
        let t0 = Instant::now();
        let mut c = flying_in(2, &p, t0);
        c.tick(&p, t0 + ms(1000));
        let names = [(0, "Stabilize"), (1, "Acro"), (11, "Drift"), (28, "Turtle")];
        for (mode, name) in names {
            let r = c.on_command(&set_mode(mode), &p, t0 + ms(1100));
            assert_eq!(result(&r), MavResult::MAV_RESULT_FAILED, "modo {mode}");
            assert_eq!(
                texts(&r),
                [format!("Mode change to {name} failed: in RC failsafe")]
            );
        }
        // Anche da disarmata.
        let mut c = on_ground(&p, t0);
        c.tick(&p, t0 + ms(1000));
        assert!(c.view().radio_failsafe && !c.view().armed);
        for (mode, name) in names {
            let r = c.on_command(&set_mode(mode), &p, t0 + ms(1100));
            assert_eq!(
                texts(&r),
                [format!("Mode change to {name} failed: in RC failsafe")]
            );
        }
        // Fuori dal failsafe Stabilize passa.
        let mut c = flying_in(2, &p, t0);
        let r = c.on_command(&set_mode(0), &p, t0 + ms(10));
        assert_eq!(result(&r), MavResult::MAV_RESULT_ACCEPTED);
    }

    #[test]
    fn refuse_mode_refuses_until_released() {
        let p = params();
        let t0 = Instant::now();
        let mut c = flying_in(2, &p, t0);
        c.refuse_mode(5, true);
        let r = c.on_command(&set_mode(5), &p, t0 + ms(10));
        assert_eq!(result(&r), MavResult::MAV_RESULT_FAILED);
        assert_eq!(
            texts(&r),
            ["Mode change to Loiter failed: requires position"]
        );
        assert_eq!(c.view().mode, 2);
        // Anche da disarmata.
        c.set_armed(false);
        assert_eq!(
            result(&c.on_command(&set_mode(5), &p, t0 + ms(20))),
            MavResult::MAV_RESULT_FAILED
        );
        c.refuse_mode(5, false);
        assert_eq!(
            result(&c.on_command(&set_mode(5), &p, t0 + ms(30))),
            MavResult::MAV_RESULT_ACCEPTED
        );
    }

    #[test]
    fn refused_rtl_in_a_failsafe_falls_back_to_land() {
        let p = params();
        let t0 = Instant::now();
        let mut c = flying_in(2, &p, t0);
        c.refuse_mode(6, true);
        let r = c.tick(&p, t0 + ms(1000));
        assert_eq!(
            texts(&r),
            [
                "Radio Failsafe",
                "Mode change to RTL failed: requires position"
            ]
        );
        assert_eq!(c.view().mode, 9);
    }

    #[test]
    fn unknown_mode_and_missing_custom_flag() {
        let p = params();
        let t0 = Instant::now();
        let mut c = on_ground(&p, t0);
        for mode in [8, 26, 29] {
            let r = c.on_command(&set_mode(mode), &p, t0);
            assert_eq!(result(&r), MavResult::MAV_RESULT_FAILED);
            assert_eq!(texts(&r), [format!("No such mode {mode}")]);
        }
        // Senza MAV_MODE_FLAG_CUSTOM_MODE_ENABLED in param1 il comando non è valido.
        let r = c.on_command(&cmd(MavCmd::MAV_CMD_DO_SET_MODE, 0.0, 5.0), &p, t0);
        assert_eq!(
            r,
            [Reply::Ack(
                MavCmd::MAV_CMD_DO_SET_MODE,
                MavResult::MAV_RESULT_DENIED
            )]
        );
        assert_eq!(c.view().mode, 2);
        // Lo stesso modo: accettato, senza testo.
        let r = c.on_command(&set_mode(2), &p, t0);
        assert_eq!(
            r,
            [Reply::Ack(
                MavCmd::MAV_CMD_DO_SET_MODE,
                MavResult::MAV_RESULT_ACCEPTED
            )]
        );
    }

    #[test]
    fn firmware_mode_names_cover_the_copter_modes() {
        // Stessi numeri di `modes::copter_mode_name`, meno Heli_Autorotate (solo elicotteri).
        for mode in 0..=40 {
            let expected = copter_mode_name(mode).is_some() && mode != 26;
            assert_eq!(fw_mode_name(mode).is_some(), expected, "modo {mode}");
        }
        assert_eq!(fw_mode_name(2), Some("Altitude Hold"));
        assert_eq!(fw_mode_name(20), Some("Guided No GPS"));
        assert_eq!(fw_mode_name(27), Some("Auto RTL"));
    }

    // --- COMPONENT_ARM_DISARM ---

    /// Unione dei task 9 e 20: con la prova motori in corso `motors->armed()` è vero e
    /// `AP_Arming_Copter::arm` torna `true` prima di ogni controllo: ACCEPTED senza armare,
    /// quindi niente decollo e niente uscite del volo contro quelle della prova. Vista
    /// fallire senza `test_armed` (il modello si armava).
    #[test]
    fn an_arm_during_the_motor_test_is_accepted_without_arming() {
        let p = with(&[("FS_THR_ENABLE", 0.0)]);
        let t0 = Instant::now();
        let mut c = CopterModel::new();
        c.set_mode(2);
        c.set_test_armed(true);
        assert_eq!(
            c.on_command(&arm(), &p, t0),
            [Reply::Ack(
                MavCmd::MAV_CMD_COMPONENT_ARM_DISARM,
                MavResult::MAV_RESULT_ACCEPTED
            )]
        );
        assert!(!c.view().armed);
        // Finita la prova, lo stesso comando arma.
        c.set_test_armed(false);
        assert_eq!(
            result(&c.on_command(&arm(), &p, t0)),
            MavResult::MAV_RESULT_ACCEPTED
        );
        assert!(c.view().armed);
    }

    #[test]
    fn arm_refused_without_rc_input() {
        let p = params();
        let t0 = Instant::now();
        let mut c = CopterModel::new();
        c.set_mode(2);
        let r = c.on_command(&arm(), &p, t0);
        assert_eq!(
            r,
            [
                Reply::Text(
                    MavSeverity::MAV_SEVERITY_CRITICAL,
                    "Arm: RC not found".into()
                ),
                Reply::Ack(
                    MavCmd::MAV_CMD_COMPONENT_ARM_DISARM,
                    MavResult::MAV_RESULT_FAILED
                ),
            ]
        );
        assert!(!c.view().armed);
        // Con FS_THR_ENABLE 0 la scheda non fa il controllo «RC not found».
        let p = with(&[("FS_THR_ENABLE", 0.0)]);
        let mut c = CopterModel::new();
        c.set_mode(2);
        assert_eq!(
            result(&c.on_command(&arm(), &p, t0)),
            MavResult::MAV_RESULT_ACCEPTED
        );
    }

    #[test]
    fn arm_refused_with_sticks_off_centre() {
        let p = params();
        let t0 = Instant::now();
        // Prime unità vive della scheda: rollio e imbardata 53, beccheggio 51 (invertito),
        // salita 598.
        for (m, text) in [
            (mc(0, 53, 500, 0), "Arm: Roll (RC1) is not neutral"),
            (mc(0, -51, 500, 0), "Arm: Roll (RC1) is not neutral"),
            (mc(51, 0, 500, 0), "Arm: Pitch (RC2) is not neutral"),
            (mc(0, 0, 500, 53), "Arm: Yaw (RC4) is not neutral"),
            (mc(0, 0, 598, 0), "Arm: Throttle too high"),
        ] {
            let mut c = CopterModel::new();
            c.set_mode(2);
            c.on_manual(GCS, &m, &p, t0);
            let r = c.on_command(&arm(), &p, t0);
            assert_eq!(result(&r), MavResult::MAV_RESULT_FAILED, "{m:?}");
            assert_eq!(texts(&r), [text], "{m:?}");
            assert!(!c.view().armed);
        }
        // Un'unità prima: tutto neutro, e la salita sotto la banda non è «too high».
        for m in [mc(50, 52, 597, 52), mc(-52, -50, 0, -50)] {
            let mut c = CopterModel::new();
            c.set_mode(2);
            c.on_manual(GCS, &m, &p, t0);
            let r = c.on_command(&arm(), &p, t0);
            assert_eq!(result(&r), MavResult::MAV_RESULT_ACCEPTED, "{m:?} {r:?}");
        }
        // Più levette storte: un testo per ciascuna.
        let mut c = CopterModel::new();
        c.set_mode(2);
        c.on_manual(GCS, &mc(300, 300, 500, 300), &p, t0);
        assert_eq!(
            texts(&c.on_command(&arm(), &p, t0)),
            [
                "Arm: Roll (RC1) is not neutral",
                "Arm: Pitch (RC2) is not neutral",
                "Arm: Yaw (RC4) is not neutral"
            ]
        );
    }

    #[test]
    fn arm_neutral_checks_need_a_recent_input() {
        // `rc_arm_checks` guarda le levette solo con un ingresso dell'ultimo secondo (qui senza
        // failsafe radio, che altrimenti rifiuta prima).
        let p = with(&[("FS_THR_ENABLE", 0.0)]);
        let t0 = Instant::now();
        let mut c = CopterModel::new();
        c.set_mode(2);
        c.on_manual(GCS, &mc(0, 300, 500, 0), &p, t0);
        assert_eq!(
            texts(&c.on_command(&arm(), &p, t0 + ms(1000))),
            ["Arm: Roll (RC1) is not neutral"]
        );
        assert_eq!(
            result(&c.on_command(&arm(), &p, t0 + ms(1001))),
            MavResult::MAV_RESULT_ACCEPTED
        );
    }

    #[test]
    fn arm_neutral_checks_follow_rc_options() {
        let t0 = Instant::now();
        // Bit 6: niente controllo di rollio, beccheggio e imbardata.
        let p = with(&[("RC_OPTIONS", 97.0)]);
        let mut c = CopterModel::new();
        c.set_mode(2);
        c.on_manual(GCS, &mc(300, 300, 500, 300), &p, t0);
        assert_eq!(
            result(&c.on_command(&arm(), &p, t0)),
            MavResult::MAV_RESULT_ACCEPTED
        );
        // Bit 5 senza il gas a molla (PILOT_THR_BHV bit 0): il gas deve essere a zero.
        let p = with(&[("PILOT_THR_BHV", 0.0)]);
        let mut c = CopterModel::new();
        c.set_mode(2);
        c.on_manual(GCS, &neutral(), &p, t0);
        assert_eq!(
            texts(&c.on_command(&arm(), &p, t0)),
            ["Arm: Throttle (RC3) is not neutral"]
        );
        // Senza il bit 5 il controllo non c'è.
        let p = with(&[("PILOT_THR_BHV", 0.0), ("RC_OPTIONS", 1.0)]);
        let mut c = CopterModel::new();
        c.set_mode(2);
        c.on_manual(GCS, &neutral(), &p, t0);
        assert_eq!(
            result(&c.on_command(&arm(), &p, t0)),
            MavResult::MAV_RESULT_ACCEPTED
        );
    }

    #[test]
    fn arm_in_a_manual_throttle_mode_needs_zero_throttle() {
        let p = params();
        let t0 = Instant::now();
        let mut c = CopterModel::new();
        c.on_manual(GCS, &neutral(), &p, t0);
        assert_eq!(c.view().mode, 0, "la scheda parte in Stabilize");
        assert_eq!(
            texts(&c.on_command(&arm(), &p, t0)),
            ["Arm: Throttle too high"]
        );
        c.on_manual(GCS, &mc(0, 0, 0, 0), &p, t0 + ms(20));
        assert_eq!(
            result(&c.on_command(&arm(), &p, t0 + ms(20))),
            MavResult::MAV_RESULT_ACCEPTED
        );
    }

    #[test]
    fn arm_refused_in_radio_failsafe() {
        let p = params();
        let t0 = Instant::now();
        let mut c = on_ground(&p, t0);
        c.tick(&p, t0 + ms(1000));
        let r = c.on_command(&arm(), &p, t0 + ms(1010));
        assert_eq!(texts(&r), ["Arm: Radio failsafe on"]);
        assert_eq!(result(&r), MavResult::MAV_RESULT_FAILED);
    }

    #[test]
    fn arm_refused_in_modes_not_armable() {
        let p = params();
        let t0 = Instant::now();
        let arm_in = |mode: u32, p: &HashMap<String, f32>| {
            let mut c = CopterModel::new();
            c.set_gps_fix(3);
            c.set_mode(mode);
            c.on_manual(GCS, &neutral(), p, t0);
            c.on_command(&arm(), p, t0)
        };
        for (mode, name) in [
            (15, "Autotune"),
            (17, "Brake"),
            (7, "Circle"),
            (14, "Flip"),
            (9, "Land"),
            (6, "RTL"),
            (21, "Smart RTL"),
            (25, "SystemID"),
            (19, "Avoid ADSB"),
            (23, "Follow"),
            (27, "Auto RTL"),
            (3, "Auto"),
        ] {
            let r = arm_in(mode, &p);
            assert_eq!(texts(&r), [format!("Arm: {name} mode not armable")]);
            assert_eq!(result(&r), MavResult::MAV_RESULT_FAILED);
        }
        // Auto si arma con il bit 0 di AUTO_OPTIONS.
        let r = arm_in(3, &with(&[("AUTO_OPTIONS", 1.0)]));
        assert_eq!(result(&r), MavResult::MAV_RESULT_ACCEPTED, "{r:?}");
        // Guided, Guided_NoGPS, Throw, Sport, FlowHold, ZigZag si armano dalla GCS; Turtle
        // anche, ma con il gas a zero (vedi `arming_in_turtle_needs_zero_throttle`).
        for mode in [4, 20, 18, 13, 22, 24, 2, 5, 16] {
            let r = arm_in(mode, &p);
            assert_eq!(
                result(&r),
                MavResult::MAV_RESULT_ACCEPTED,
                "modo {mode} {r:?}"
            );
        }
    }

    #[test]
    fn arm_in_a_position_mode_needs_position() {
        let p = params();
        let t0 = Instant::now();
        let mut c = CopterModel::new();
        c.set_mode(5);
        c.on_manual(GCS, &neutral(), &p, t0);
        let r = c.on_command(&arm(), &p, t0);
        assert_eq!(texts(&r), ["Arm: Need Position Estimate"]);
        // Con il fix 3 dall'accensione l'EKF ha la posizione.
        let mut c = CopterModel::new();
        c.set_gps_fix(3);
        c.set_mode(5);
        c.on_manual(GCS, &neutral(), &p, t0);
        assert_eq!(
            result(&c.on_command(&arm(), &p, t0)),
            MavResult::MAV_RESULT_ACCEPTED
        );
    }

    #[test]
    fn arm_reports_every_block_failure_and_stops_there() {
        let p = params();
        let t0 = Instant::now();
        let mut c = CopterModel::new();
        c.set_mode(6);
        let r = c.on_command(&arm(), &p, t0);
        assert_eq!(
            texts(&r),
            ["Arm: RC not found", "Arm: Need Position Estimate"]
        );
    }

    #[test]
    fn arm_refused_with_throttle_below_failsafe() {
        let p = with(&[("RC3_MIN", 900.0)]);
        let t0 = Instant::now();
        let mut c = CopterModel::new();
        c.set_mode(2);
        c.on_manual(GCS, &mc(0, 0, 0, 0), &p, t0);
        assert_eq!(
            texts(&c.on_command(&arm(), &p, t0)),
            ["Arm: Check FS_THR_VALUE", "Arm: Throttle below failsafe"]
        );
    }

    #[test]
    fn arm_accepted_in_althold_with_centred_sticks() {
        let p = params();
        let t0 = Instant::now();
        let mut c = on_ground(&p, t0);
        let r = c.on_command(&arm(), &p, t0);
        assert_eq!(
            r,
            [Reply::Ack(
                MavCmd::MAV_CMD_COMPONENT_ARM_DISARM,
                MavResult::MAV_RESULT_ACCEPTED
            )]
        );
        let v = c.view();
        assert!(v.armed);
        assert!(!v.flying);
        // A terra la scheda è STANDBY anche armata (`land_complete`).
        assert_eq!(c.system_status(), MavState::MAV_STATE_STANDBY);
        // Già armata: accettato di nuovo.
        assert_eq!(
            result(&c.on_command(&arm(), &p, t0)),
            MavResult::MAV_RESULT_ACCEPTED
        );
    }

    #[test]
    fn forced_arm_runs_only_the_mandatory_checks() {
        let p = params();
        let t0 = Instant::now();
        for magic in [2989.0, 21196.0] {
            let forced = cmd(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, 1.0, magic);
            // Niente ingresso RC, Land: tutto saltato, anche `allows_arming`.
            let mut c = CopterModel::new();
            c.set_mode(9);
            assert_eq!(
                result(&c.on_command(&forced, &p, t0)),
                MavResult::MAV_RESULT_ACCEPTED,
                "{magic}"
            );
            // Anche il failsafe radio e il gas alto.
            let mut c = on_ground(&p, t0);
            c.on_manual(GCS, &mc(0, 0, 1000, 0), &p, t0);
            c.tick(&p, t0 + ms(1000));
            assert!(c.view().radio_failsafe);
            assert_eq!(
                result(&c.on_command(&forced, &p, t0 + ms(1000))),
                MavResult::MAV_RESULT_ACCEPTED,
                "{magic}"
            );
            // La posizione per un modo che la vuole è obbligatoria: senza, i controlli
            // completi.
            let mut c = CopterModel::new();
            c.set_mode(5);
            let r = c.on_command(&forced, &p, t0);
            assert_eq!(
                texts(&r),
                ["Arm: RC not found", "Arm: Need Position Estimate"],
                "{magic}"
            );
            assert_eq!(result(&r), MavResult::MAV_RESULT_FAILED);
        }
    }

    #[test]
    fn gcs_disarm_refused_while_flying_and_accepted_on_ground() {
        let p = params();
        let t0 = Instant::now();
        let mut c = flying_in(2, &p, t0);
        let r = c.on_command(&disarm(), &p, t0 + ms(10));
        assert_eq!(
            r,
            [Reply::Ack(
                MavCmd::MAV_CMD_COMPONENT_ARM_DISARM,
                MavResult::MAV_RESULT_FAILED
            )]
        );
        assert!(c.view().armed);
        c.set_flying(false);
        let r = c.on_command(&disarm(), &p, t0 + ms(20));
        assert_eq!(result(&r), MavResult::MAV_RESULT_ACCEPTED);
        assert!(!c.view().armed);
        // Già disarmata: accettato.
        assert_eq!(
            result(&c.on_command(&disarm(), &p, t0 + ms(30))),
            MavResult::MAV_RESULT_ACCEPTED
        );
    }

    #[test]
    fn force_disarm_always_accepted() {
        let p = params();
        let t0 = Instant::now();
        let mut c = flying_in(5, &p, t0);
        let r = c.on_command(&force_disarm(), &p, t0 + ms(10));
        assert_eq!(result(&r), MavResult::MAV_RESULT_ACCEPTED);
        let v = c.view();
        assert!(!v.armed);
        assert!(!v.flying, "motori spenti: non vola più");
        assert_eq!(
            result(&c.on_command(&force_disarm(), &p, t0 + ms(20))),
            MavResult::MAV_RESULT_ACCEPTED
        );
    }

    #[test]
    fn arm_disarm_with_another_param1_is_unsupported() {
        let p = params();
        let t0 = Instant::now();
        let mut c = on_ground(&p, t0);
        let r = c.on_command(&cmd(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, 2.0, 0.0), &p, t0);
        assert_eq!(result(&r), MavResult::MAV_RESULT_UNSUPPORTED);
    }

    // --- Volo simulato, decollo e funzioni ausiliarie ---

    #[test]
    fn throttle_above_band_takes_off() {
        let p = params();
        let t0 = Instant::now();
        let mut c = armed_on_ground(&p, t0);
        // z 597 è ancora nella banda: mai in volo.
        stream(&mut c, &p, &mc(0, 0, 597, 0), t0, 20, 2000);
        assert!(!c.view().flying);
        // z 598 sale: in volo dopo 0,5 s.
        let t1 = t0 + ms(2020);
        c.on_manual(GCS, &mc(0, 0, 598, 0), &p, t1);
        c.tick(&p, t1 + ms(499));
        assert!(!c.view().flying);
        c.tick(&p, t1 + ms(500));
        assert!(c.view().flying);
        assert_eq!(c.system_status(), MavState::MAV_STATE_ACTIVE);
    }

    #[test]
    fn climb_must_last_half_a_second() {
        let p = params();
        let t0 = Instant::now();
        let mut c = armed_on_ground(&p, t0);
        c.on_manual(GCS, &mc(0, 0, 1000, 0), &p, t0 + ms(20));
        c.on_manual(GCS, &neutral(), &p, t0 + ms(400));
        c.on_manual(GCS, &mc(0, 0, 1000, 0), &p, t0 + ms(420));
        c.tick(&p, t0 + ms(900));
        assert!(
            !c.view().flying,
            "il conto riparte dopo la levetta al centro"
        );
        c.tick(&p, t0 + ms(920));
        assert!(c.view().flying);
    }

    #[test]
    fn climb_does_not_take_off_disarmed_or_returning() {
        let p = with(&[("FS_THR_ENABLE", 0.0)]);
        let t0 = Instant::now();
        let mut c = on_ground(&p, t0);
        stream(&mut c, &p, &mc(0, 0, 1000, 0), t0, 20, 2000);
        assert!(!c.view().flying);
        let mut c = armed_on_ground(&p, t0);
        c.set_mode(9);
        stream(&mut c, &p, &mc(0, 0, 1000, 0), t0, 20, 1000);
        assert!(!c.view().flying);
    }

    #[test]
    fn land_and_rtl_touch_down_and_disarm() {
        // La cellula scende come master e il modello disarma con `land_complete`: da 25 m
        // mai prima di 31 s (la discesa sola ne vuole più di 30, poi 1 s a terra).
        let p = params();
        let t0 = Instant::now();
        for mode in [6, 9] {
            let mut c = flying_in(2, &p, t0);
            stream(&mut c, &p, &neutral(), t0, 20, 10_000);
            let r = c.on_command(&set_mode(mode), &p, t0 + ms(10_000));
            assert_eq!(result(&r), MavResult::MAV_RESULT_ACCEPTED);
            let mut landed = None;
            for n in (10_020..=150_000).step_by(20) {
                stream(&mut c, &p, &neutral(), t0, n, n);
                if !c.view().armed {
                    landed = Some(n);
                    break;
                }
            }
            let n = landed.expect("atterrata");
            assert!(n >= 41_000, "modo {mode}: disarmata a {n} ms");
            let v = c.view();
            assert!(!v.flying && !v.armed, "modo {mode}");
            assert_eq!(v.mode, mode);
        }
        // In AltHold nessun atterraggio da solo.
        let mut c = flying_in(2, &p, t0);
        stream(&mut c, &p, &neutral(), t0, 20, 9000);
        assert!(c.view().flying && c.view().armed);
    }

    #[test]
    fn auto_disarm_on_ground_after_disarm_delay() {
        // In AltHold, a terra, la salita non sotto la banda morta avvia i motori per il
        // decollo e `auto_disarm_check` azzera il timer: con la levetta al centro la scheda
        // resta armata (log della scheda del 10/12/2026: armata 12 s, salita al centro).
        let p = params();
        let t0 = Instant::now();
        let low = mc(0, 0, 0, 0);
        let mut c = armed_on_ground(&p, t0);
        stream(&mut c, &p, &neutral(), t0, 20, 30000);
        assert!(c.view().armed && !c.view().flying);
        // Dentro la banda morta, sotto il centro: ancora nessuna discesa chiesta.
        let mut c = armed_on_ground(&p, t0);
        stream(&mut c, &p, &mc(0, 0, 450, 0), t0, 20, 30000);
        assert!(c.view().armed && !c.view().flying);
        // Con la discesa chiesta i motori restano al minimo di terra: disarma a
        // DISARM_DELAY (gas a molla, PILOT_THR_BHV bit 0: è anche «gas basso»).
        let mut c = armed_on_ground(&p, t0);
        stream(&mut c, &p, &low, t0, 20, 10000);
        assert!(c.view().armed);
        stream(&mut c, &p, &low, t0, 10020, 10020);
        assert!(!c.view().armed);
        // DISARM_DELAY 0 spegne il disarmo automatico.
        let p = with(&[("DISARM_DELAY", 0.0)]);
        let mut c = armed_on_ground(&p, t0);
        stream(&mut c, &p, &low, t0, 20, 20000);
        assert!(c.view().armed);
        // La levetta al centro per 200 ms: il timer riparte.
        let p = params();
        let mut c = armed_on_ground(&p, t0);
        stream(&mut c, &p, &low, t0, 20, 5000);
        stream(&mut c, &p, &neutral(), t0, 5020, 5200);
        stream(&mut c, &p, &low, t0, 5220, 15200);
        assert!(c.view().armed);
        stream(&mut c, &p, &low, t0, 15220, 15300);
        assert!(!c.view().armed);
        // Senza il gas a molla conta solo il gas a zero.
        let p = with(&[("PILOT_THR_BHV", 0.0), ("RC_OPTIONS", 1.0)]);
        let mut c = armed_on_ground(&p, t0);
        stream(&mut c, &p, &neutral(), t0, 20, 12000);
        assert!(c.view().armed);
        // L'ultimo gas non nullo è a 12000: «gas a zero» vale dal primo pacchetto oltre
        // 400 ms (12420), e il timer parte da lì.
        stream(&mut c, &p, &mc(0, 0, 0, 0), t0, 12020, 22400);
        assert!(c.view().armed);
        stream(&mut c, &p, &mc(0, 0, 0, 0), t0, 22420, 22420);
        assert!(!c.view().armed);
    }

    #[test]
    fn takeoff_command() {
        let p = params();
        let t0 = Instant::now();
        for mode in [2, 5, 16] {
            let mut c = armed_on_ground(&p, t0);
            c.set_gps_fix(3);
            c.set_mode(mode);
            let r = c.on_command(&takeoff(1.0, 2.0), &p, t0);
            assert_eq!(
                r,
                [Reply::Ack(
                    MavCmd::MAV_CMD_NAV_TAKEOFF,
                    MavResult::MAV_RESULT_ACCEPTED
                )],
                "modo {mode}"
            );
            assert!(c.view().flying);
            // In volo: rifiutato.
            assert_eq!(
                result(&c.on_command(&takeoff(1.0, 2.0), &p, t0)),
                MavResult::MAV_RESULT_FAILED
            );
        }
        // Disarmata, in Stabilize, con quota 0 o, in AltHold, con param3 0: rifiutato.
        let mut c = on_ground(&p, t0);
        assert_eq!(
            result(&c.on_command(&takeoff(1.0, 2.0), &p, t0)),
            MavResult::MAV_RESULT_FAILED
        );
        let mut c = armed_on_ground(&p, t0);
        for (mode, param3, alt) in [(0, 1.0, 2.0), (2, 1.0, 0.0), (2, 0.0, 2.0)] {
            c.set_mode(mode);
            let r = c.on_command(&takeoff(param3, alt), &p, t0);
            assert_eq!(
                result(&r),
                MavResult::MAV_RESULT_FAILED,
                "{mode} {param3} {alt}"
            );
            assert!(!c.view().flying);
        }
        // param3 0 va bene in Loiter, che naviga da sé.
        c.set_gps_fix(3);
        c.set_mode(5);
        assert_eq!(
            result(&c.on_command(&takeoff(0.0, 2.0), &p, t0)),
            MavResult::MAV_RESULT_ACCEPTED
        );
    }

    /// Task 32 del piano del volo: in Guided NAV_TAKEOFF è il decollo dell'utente di
    /// Guided (`ModeGuided::has_user_takeoff` sempre vero, anche con param3 0): sale dritto
    /// sul punto fino alla quota sopra casa e resta lì, senza la rotta fissa; un secondo
    /// NAV_TAKEOFF in volo è rifiutato. Disarmata o con la quota non sopra quella attuale
    /// (0 a terra), FAILED. Il joypad manda le levette al centro, come in volo: senza, il
    /// failsafe della radio porterebbe la scheda in RTL dopo `RC_FS_TIMEOUT`.
    #[test]
    fn guided_takeoff_climbs_to_the_altitude_and_holds() {
        let p = params();
        let t0 = Instant::now();
        let ms = |n: u64| t0 + Duration::from_millis(n);
        for param3 in [1.0, 0.0] {
            let mut c = armed_on_ground_with_gps(&p, t0);
            c.set_mode(GUIDED);
            let r = c.on_command(&takeoff(param3, 2.5), &p, t0);
            assert_eq!(
                result(&r),
                MavResult::MAV_RESULT_ACCEPTED,
                "param3 {param3}"
            );
            stream(&mut c, &p, &neutral(), t0, 20, 20);
            assert!(c.view().flying);
            assert_eq!(c.view().mode, GUIDED);
            assert_eq!(c.system_status(), MavState::MAV_STATE_ACTIVE);
            let start = c.snapshot(ms(20)).air.expect("in volo");
            let mut last = start.alt_m;
            for at in (120..4000).step_by(100) {
                stream(&mut c, &p, &neutral(), t0, at - 80, at);
                assert_eq!(c.view().mode, GUIDED);
                let air = c.snapshot(ms(at)).air.expect("in volo");
                assert!(air.alt_m >= last - 1e-9, "sale e non scende: {at}");
                assert!(air.alt_m <= 2.5 + 1e-9, "mai oltre la quota: {}", air.alt_m);
                assert!(
                    (air.north_m - start.north_m).hypot(air.east_m - start.east_m) < 0.01,
                    "sul punto"
                );
                last = air.alt_m;
            }
            assert!((last - 2.5).abs() < 1e-6, "{last}");
            // Non è un salto: a metà del primo secondo è ancora bassa (WP_ACC_Z 1 m/s²).
            let early = c.snapshot(ms(520)).air.expect("in volo");
            assert!(early.alt_m < 0.2, "{}", early.alt_m);
            assert_eq!(
                result(&c.on_command(&takeoff(1.0, 5.0), &p, ms(4000))),
                MavResult::MAV_RESULT_FAILED
            );
        }
        let mut c = on_ground_with_fix(3, &p, t0);
        c.set_mode(GUIDED);
        assert_eq!(
            result(&c.on_command(&takeoff(1.0, 2.0), &p, t0)),
            MavResult::MAV_RESULT_FAILED
        );
        let mut c = armed_on_ground_with_gps(&p, t0);
        c.set_mode(GUIDED);
        for alt in [0.0, -1.0] {
            assert_eq!(
                result(&c.on_command(&takeoff(1.0, alt), &p, t0)),
                MavResult::MAV_RESULT_FAILED,
                "{alt}"
            );
            assert!(!c.view().flying);
        }
    }

    /// Il drone salito in Guided risponde come la scheda: Land scende e disarma a terra,
    /// e il disarmo normale in volo è rifiutato.
    #[test]
    fn a_guided_takeoff_lands_with_land() {
        let p = params();
        let t0 = Instant::now();
        let ms = |n: u64| t0 + Duration::from_millis(n);
        let mut c = armed_on_ground_with_gps(&p, t0);
        c.set_mode(GUIDED);
        c.on_command(&takeoff(1.0, 2.0), &p, t0);
        stream(&mut c, &p, &neutral(), t0, 20, 5000);
        assert_eq!(c.view().mode, GUIDED);
        assert_eq!(
            result(&c.on_command(&disarm(), &p, ms(5000))),
            MavResult::MAV_RESULT_FAILED
        );
        assert_eq!(
            result(&c.on_command(&set_mode(LAND), &p, ms(5000))),
            MavResult::MAV_RESULT_ACCEPTED
        );
        stream(&mut c, &p, &neutral(), t0, 5020, 30000);
        assert_eq!(c.view().mode, LAND);
        assert!(!c.view().flying);
        assert!(!c.view().armed, "a terra il Land disarma");
    }

    #[test]
    fn aux_function_is_acknowledged() {
        let p = params();
        let t0 = Instant::now();
        let mut c = on_ground(&p, t0);
        for position in [0.0, 1.0, 2.0] {
            let r = c.on_command(&cmd(MavCmd::MAV_CMD_DO_AUX_FUNCTION, 9.0, position), &p, t0);
            assert_eq!(
                r,
                [Reply::Ack(
                    MavCmd::MAV_CMD_DO_AUX_FUNCTION,
                    MavResult::MAV_RESULT_ACCEPTED
                )]
            );
        }
        let r = c.on_command(&cmd(MavCmd::MAV_CMD_DO_AUX_FUNCTION, 9.0, 3.0), &p, t0);
        assert_eq!(result(&r), MavResult::MAV_RESULT_DENIED);
    }

    #[test]
    fn other_commands_are_not_the_models() {
        // Restano al finto: nessuna risposta, nemmeno i testi in attesa.
        let p = params();
        let t0 = Instant::now();
        let mut c = flying_in(2, &p, t0);
        let r = c.on_command(
            &cmd(MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION, 0.0, 0.0),
            &p,
            t0 + ms(1500),
        );
        assert!(r.is_empty());
        assert_eq!(texts(&c.tick(&p, t0 + ms(1500))), ["Radio Failsafe"]);
    }

    #[test]
    fn a_command_carries_the_texts_due_before_it() {
        let p = params();
        let t0 = Instant::now();
        let mut c = flying_in(2, &p, t0);
        let r = c.on_command(&disarm(), &p, t0 + ms(1500));
        assert_eq!(texts(&r), ["Radio Failsafe"]);
        assert_eq!(result(&r), MavResult::MAV_RESULT_FAILED);
    }

    #[test]
    fn hooks_keep_the_board_states_possible() {
        let mut c = CopterModel::new();
        let v = c.view();
        assert_eq!(
            (v.armed, v.mode, v.flying, v.gps_fix, v.home),
            (false, 0, false, 0, false)
        );
        assert_eq!(c.system_status(), MavState::MAV_STATE_STANDBY);
        // Disarmata non vola.
        c.set_flying(true);
        assert!(!c.view().flying);
        c.set_armed(true);
        c.set_flying(true);
        assert!(c.view().flying);
        c.set_armed(false);
        assert!(!c.view().flying);
        // Armata in un failsafe a terra: la scheda l'avrebbe disarmata, il gancio non arma.
        let p = params();
        let t0 = Instant::now();
        let mut c = on_ground(&p, t0);
        c.tick(&p, t0 + ms(1000));
        assert!(c.view().radio_failsafe);
        c.set_armed(true);
        assert!(!c.view().armed);
        let p = with(&[("FS_THR_ENABLE", 0.0)]);
        let mut c = on_ground(&p, t0);
        c.tick(&p, t0 + ms(5001));
        assert!(c.view().gcs_failsafe);
        c.set_armed(true);
        assert!(!c.view().armed);
        // Un modo che la scheda non ha: il gancio non lo prende.
        c.set_mode(26);
        assert_eq!(c.view().mode, 2);
        // La home nasce quando l'EKF si allinea al fix 3 (`GPS_ALIGN_S` dopo) e resta.
        let p = params();
        let mut c = CopterModel::new();
        c.set_gps_fix(2);
        c.tick(&p, t0);
        assert!(!c.view().home);
        c.set_gps_fix(3);
        let align = (flight::GPS_ALIGN_S * 1000.0) as u64;
        c.tick(&p, t0 + ms(100));
        assert!(!c.view().home);
        c.tick(&p, t0 + ms(100 + align));
        assert!(c.view().home);
        c.set_gps_fix(0);
        c.tick(&p, t0 + ms(200 + align));
        let v = c.view();
        assert_eq!((v.gps_fix, v.home), (0, true));
    }

    // --- Giro di correzione 1: fatti del firmware (firmware-facts-arming.md) ---

    /// Parametri del cancello con FS_GCS_TIMEOUT 2 s.
    fn gate_2s() -> HashMap<String, f32> {
        with(&[("FS_GCS_TIMEOUT", 2.0)])
    }

    #[test]
    fn stream_stops_flying_in_loiter_or_poshold() {
        let p = gate_2s();
        let t0 = Instant::now();
        for mode in [5, 16] {
            let mut c = flying_in(mode, &p, t0);
            assert!(stream(&mut c, &p, &neutral(), t0, 20, 500).is_empty());
            assert!(ticks(&mut c, &p, t0, 510, 1490).is_empty());
            assert_eq!(texts(&c.tick(&p, t0 + ms(1500))), ["Radio Failsafe"]);
            assert_eq!(c.view().mode, 6, "modo {mode}");
            assert!(ticks(&mut c, &p, t0, 1510, 2500).is_empty());
            assert_eq!(texts(&c.tick(&p, t0 + ms(2501))), ["GCS Failsafe"]);
            let v = c.view();
            assert_eq!(v.mode, 6, "il failsafe GCS non cambia il modo");
            assert!(v.radio_failsafe && v.gcs_failsafe && v.armed && v.flying);
            assert_eq!(c.system_status(), MavState::MAV_STATE_CRITICAL);
        }
    }

    #[test]
    fn stream_stops_flying_in_rtl() {
        let p = gate_2s();
        let t0 = Instant::now();
        let mut c = flying_in(6, &p, t0);
        stream(&mut c, &p, &neutral(), t0, 20, 500);
        assert_eq!(texts(&ticks(&mut c, &p, t0, 510, 1500)), ["Radio Failsafe"]);
        assert_eq!(c.view().mode, 6);
        assert_eq!(texts(&ticks(&mut c, &p, t0, 1510, 2510)), ["GCS Failsafe"]);
        assert_eq!(c.view().mode, 6);
    }

    #[test]
    fn stream_stops_landed_armed() {
        let p = gate_2s();
        let t0 = Instant::now();
        let mut c = armed_on_ground(&p, t0);
        stream(&mut c, &p, &neutral(), t0, 20, 500);
        assert_eq!(
            texts(&ticks(&mut c, &p, t0, 510, 1500)),
            ["Radio Failsafe - Disarming"]
        );
        assert!(!c.view().armed);
        assert_eq!(texts(&ticks(&mut c, &p, t0, 1510, 2510)), ["GCS Failsafe"]);
        assert_eq!(c.view().mode, 2);
    }

    #[test]
    fn stream_stops_disarmed_and_returns() {
        let p = gate_2s();
        let t0 = Instant::now();
        let mut c = on_ground(&p, t0);
        stream(&mut c, &p, &neutral(), t0, 20, 500);
        assert_eq!(c.system_status(), MavState::MAV_STATE_STANDBY);
        let r = ticks(&mut c, &p, t0, 510, 1500);
        assert_eq!(
            r,
            [Reply::Text(
                MavSeverity::MAV_SEVERITY_WARNING,
                "Radio Failsafe - Disarming".into()
            )]
        );
        assert_eq!(c.system_status(), MavState::MAV_STATE_CRITICAL);
        assert_eq!(texts(&ticks(&mut c, &p, t0, 1510, 2510)), ["GCS Failsafe"]);
        assert_eq!(
            texts(&stream(&mut c, &p, &neutral(), t0, 3000, 3000)),
            ["Radio Failsafe Cleared", "GCS Failsafe Cleared"]
        );
        let v = c.view();
        assert!(!v.radio_failsafe && !v.gcs_failsafe && !v.armed);
        assert_eq!(c.system_status(), MavState::MAV_STATE_STANDBY);
    }

    #[test]
    fn throttle_failsafe_boundary_includes_fs_thr_value() {
        // Master (4.8.0-dev): `throttle_pwm <= FS_THR_VALUE`. RC3_MIN 900: z 74 dà 974 µs
        // (FS_THR_VALUE − 1), z 75 dà 975 (= FS_THR_VALUE), z 76 dà 976 (+ 1).
        let p = with(&[("RC3_MIN", 900.0)]);
        let t0 = Instant::now();
        for (z, pwm, failsafe) in [(74, 974, true), (75, 975, true), (76, 976, false)] {
            let mut c = flying_in(2, &p, t0);
            let r = stream(&mut c, &p, &mc(0, 0, z, 0), t0, 20, 200);
            assert_eq!(c.view().channels[2], pwm, "z {z}");
            assert_eq!(c.view().radio_failsafe, failsafe, "z {z}");
            let atteso: &[&str] = if failsafe { &["Radio Failsafe"] } else { &[] };
            assert_eq!(texts(&r), atteso, "z {z}");
        }
        // Tre letture: alla terza a FS_THR_VALUE, non prima.
        let mut c = flying_in(2, &p, t0);
        let at = mc(0, 0, 75, 0);
        assert!(stream(&mut c, &p, &at, t0, 20, 40).is_empty());
        assert_eq!(
            texts(&stream(&mut c, &p, &at, t0, 60, 60)),
            ["Radio Failsafe"]
        );
    }

    #[test]
    fn arm_refusal_below_failsafe_includes_fs_thr_value() {
        // Master (4.8.0-dev): `get_radio_in() <= FS_THR_VALUE` rifiuta. Con z ≥ 0 il gas
        // scende sotto la soglia solo con RC3_MIN ≤ FS_THR_VALUE, che «Check FS_THR_VALUE»
        // rifiuta già: i due testi insieme, e al confine resta solo il primo.
        let p = with(&[("RC3_MIN", 900.0)]);
        let t0 = Instant::now();
        let arm_with = |z: i16| {
            let mut c = CopterModel::new();
            c.set_mode(2);
            c.on_manual(GCS, &mc(0, 0, z, 0), &p, t0);
            c.on_command(&arm(), &p, t0)
        };
        let both = ["Arm: Check FS_THR_VALUE", "Arm: Throttle below failsafe"];
        assert_eq!(texts(&arm_with(74)), both);
        assert_eq!(texts(&arm_with(75)), both);
        assert_eq!(texts(&arm_with(76)), ["Arm: Check FS_THR_VALUE"]);
    }

    #[test]
    fn arming_checks_fs_thr_value_like_the_board() {
        // `AP_Arming_Copter::parameter_checks`: RC3_MIN > FS_THR_VALUE + 10 e
        // FS_THR_VALUE ≥ 910, con FS_THR_ENABLE ≠ 0; il primo testo del blocco.
        let t0 = Instant::now();
        let arm_with = |changes: &[(&str, f32)]| {
            let p = with(changes);
            let mut c = on_ground(&p, t0);
            c.on_command(&arm(), &p, t0)
        };
        let refused = ["Arm: Check FS_THR_VALUE"];
        assert_eq!(texts(&arm_with(&[("FS_THR_VALUE", 909.0)])), refused);
        assert_eq!(
            result(&arm_with(&[("FS_THR_VALUE", 910.0)])),
            MavResult::MAV_RESULT_ACCEPTED
        );
        // RC3_MIN 1100: 1090 (= RC3_MIN − 10) rifiuta, 1089 arma.
        assert_eq!(texts(&arm_with(&[("FS_THR_VALUE", 1090.0)])), refused);
        assert_eq!(
            result(&arm_with(&[("FS_THR_VALUE", 1089.0)])),
            MavResult::MAV_RESULT_ACCEPTED
        );
        // Con FS_THR_ENABLE 0 il controllo non c'è.
        assert_eq!(
            result(&arm_with(&[
                ("FS_THR_VALUE", 909.0),
                ("FS_THR_ENABLE", 0.0)
            ])),
            MavResult::MAV_RESULT_ACCEPTED
        );
        // È nel blocco: insieme agli altri testi, per primo.
        let p = with(&[("FS_THR_VALUE", 909.0)]);
        let mut c = CopterModel::new();
        c.set_mode(5);
        assert_eq!(
            texts(&c.on_command(&arm(), &p, t0)),
            [
                "Arm: Check FS_THR_VALUE",
                "Arm: RC not found",
                "Arm: Need Position Estimate"
            ]
        );
        // L'armamento forzato lo salta (non è obbligatorio).
        let mut c = on_ground(&p, t0);
        let r = c.on_command(
            &cmd(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, 1.0, 2989.0),
            &p,
            t0,
        );
        assert_eq!(result(&r), MavResult::MAV_RESULT_ACCEPTED);
    }

    #[test]
    fn full_descent_never_trips_the_failsafe_with_the_gate_margin() {
        // Il cancello vuole FS_THR_VALUE < RC3_MIN − 10: al confine (RC3_MIN 986,
        // FS_THR_VALUE 975) z 0 dà 986 µs, sopra la soglia anche con `<=`.
        let p = with(&[("RC3_MIN", 986.0), ("RC3_TRIM", 1443.0)]);
        let t0 = Instant::now();
        let mut c = flying_in(2, &p, t0);
        assert!(stream(&mut c, &p, &mc(0, 0, 0, 0), t0, 20, 500).is_empty());
        assert_eq!(c.view().channels[2], 986);
        assert!(!c.view().radio_failsafe);
    }

    // --- `has_manual_throttle()`: anche SystemId e Turtle (master 4.8.0-dev, `mode.h`) ---

    #[test]
    fn arming_in_turtle_needs_zero_throttle() {
        // `AP_Arming_Copter::arm_checks`: `has_manual_throttle()` con il gas sopra 0 →
        // «Throttle too high». Il gas a molla al centro è sopra 0.
        let p = params();
        let t0 = Instant::now();
        let arm_with = |z: i16| {
            let mut c = CopterModel::new();
            c.set_mode(28);
            c.on_manual(GCS, &mc(0, 0, z, 0), &p, t0);
            c.on_command(&arm(), &p, t0)
        };
        assert_eq!(texts(&arm_with(500)), ["Arm: Throttle too high"]);
        assert_eq!(result(&arm_with(0)), MavResult::MAV_RESULT_ACCEPTED);
    }

    #[test]
    fn mode_change_to_turtle_on_the_ground_needs_low_throttle() {
        // `Copter::set_mode`: verso un modo con `has_manual_throttle()` da uno senza, a
        // terra e armata, «throttle too high» con il gas chiesto sopra metà dell'hover.
        let p = with(&[("MOT_THST_HOVER", 0.35)]);
        let t0 = Instant::now();
        let mut c = armed_on_ground(&p, t0);
        let r = c.on_command(&set_mode(28), &p, t0);
        assert_eq!(
            texts(&r),
            ["Mode change to Turtle failed: throttle too high"]
        );
        assert_eq!(result(&r), MavResult::MAV_RESULT_FAILED);
        c.on_manual(GCS, &mc(0, 0, 0, 0), &p, t0 + ms(20));
        let r = c.on_command(&set_mode(28), &p, t0 + ms(20));
        assert_eq!(result(&r), MavResult::MAV_RESULT_ACCEPTED);
    }

    #[test]
    fn auto_disarm_in_turtle_needs_zero_throttle() {
        // `Copter::auto_disarm_check`: con `has_manual_throttle()` il gas basso è «a zero»,
        // non la banda del gas a molla: in Turtle il gas al centro non disarma.
        let p = params();
        let t0 = Instant::now();
        let mut c = on_ground(&p, t0);
        c.set_mode(28);
        c.set_armed(true);
        stream(&mut c, &p, &neutral(), t0, 20, 12_000);
        assert!(c.view().armed, "Turtle, gas al centro");
        // In AltHold il gas al centro avvia i motori per il decollo e non disarma; con la
        // discesa chiesta sì.
        let mut c = armed_on_ground(&p, t0);
        stream(&mut c, &p, &neutral(), t0, 20, 12_000);
        assert!(c.view().armed, "AltHold, gas al centro");
        let mut c = armed_on_ground(&p, t0);
        stream(&mut c, &p, &mc(0, 0, 0, 0), t0, 20, 12_000);
        assert!(!c.view().armed, "AltHold, gas a zero");
        // In Turtle con il gas a zero disarma anche lì.
        let mut c = on_ground(&p, t0);
        c.set_mode(28);
        c.set_armed(true);
        stream(&mut c, &p, &mc(0, 0, 0, 0), t0, 20, 12_000);
        assert!(!c.view().armed, "Turtle, gas a zero");
    }

    // --- ARMING_RUDDER: armamento e disarmo con la levetta dell'imbardata ---

    /// `control_in` dell'imbardata per `r`, con il modello della scheda di `p`.
    fn yaw_in(p: &HashMap<String, f32>, r: i16) -> i32 {
        let b = BoardModel::from_params(&WithDefaults(p)).expect("canali validi");
        b.angle_in(Ch::Yaw, i32::from(b.pwm_channel(Ch::Yaw, r) as i16))
    }

    /// La r che dà esattamente `control_in` = `at` e la prima oltre, verso il segno di
    /// `at`. Con RC4_DZ 13 (400 − 13 = 387, multiplo di 9) ±4000 si raggiunge.
    fn rudder_edge(p: &HashMap<String, f32>, at: i32) -> (i16, i16) {
        let sign: i16 = if at > 0 { 1 } else { -1 };
        let exact = (0..=1000)
            .map(|r| r * sign)
            .find(|&r| yaw_in(p, r) == at)
            .expect("control_in esatto raggiungibile");
        let over = (0..=1000)
            .map(|r| r * sign)
            .find(|&r| yaw_in(p, r).abs() > at.abs())
            .expect("oltre la soglia");
        (exact, over)
    }

    #[test]
    fn rudder_threshold_is_strictly_beyond_4000_on_both_sides() {
        let t0 = Instant::now();
        let p = with(&[
            ("ARMING_RUDDER", 2.0),
            ("RC4_DZ", 13.0),
            ("DISARM_DELAY", 0.0),
        ]);
        let (at, over) = rudder_edge(&p, 4000);
        assert_eq!((yaw_in(&p, at), yaw_in(&p, over) > 4000), (4000, true));
        let mut c = on_ground(&p, t0);
        stream(&mut c, &p, &mc(0, 0, 500, at), t0, 20, 6000);
        assert!(!c.view().armed, "4000 non conta");
        let mut c = on_ground(&p, t0);
        stream(&mut c, &p, &mc(0, 0, 500, over), t0, 20, 3020);
        assert!(c.view().armed, "oltre 4000 arma");
        let (at, over) = rudder_edge(&p, -4000);
        assert_eq!(yaw_in(&p, at), -4000);
        let mut c = armed_on_ground(&p, t0);
        stream(&mut c, &p, &mc(0, 0, 0, at), t0, 20, 6000);
        assert!(c.view().armed, "−4000 non conta");
        let mut c = armed_on_ground(&p, t0);
        stream(&mut c, &p, &mc(0, 0, 0, over), t0, 20, 3020);
        assert!(!c.view().armed, "oltre −4000 disarma");
    }

    #[test]
    fn yaw_right_held_three_seconds_arms_with_arming_rudder_not_zero() {
        let t0 = Instant::now();
        // Ogni valore ≠ 0 arma: `AP_Arming::arm` rifiuta solo `IS_DISABLED`.
        for v in [1.0, 2.0, 3.0, -1.0] {
            let p = with(&[("ARMING_RUDDER", v)]);
            let mut c = on_ground(&p, t0);
            // Gas a molla al centro, imbardata tutta a destra.
            let right = mc(0, 0, 500, 1000);
            assert!(stream(&mut c, &p, &right, t0, 20, 3000).is_empty());
            assert!(
                !c.view().armed,
                "{v}: a 2,98 s dal primo pacchetto non ancora"
            );
            stream(&mut c, &p, &right, t0, 3020, 3020);
            assert!(c.view().armed, "{v}: armata a 3 s");
        }
        // Con 0 niente, anche tenuta a lungo; con il gas in salita i controlli rifiutano.
        let p = with(&[("ARMING_RUDDER", 0.0)]);
        let mut c = on_ground(&p, t0);
        stream(&mut c, &p, &mc(0, 0, 500, 1000), t0, 20, 10_000);
        assert!(!c.view().armed);
        let p = with(&[("ARMING_RUDDER", 2.0)]);
        let mut c = on_ground(&p, t0);
        let r = stream(&mut c, &p, &mc(0, 0, 1000, 1000), t0, 20, 3020);
        assert_eq!(texts(&r), ["Arm: Throttle too high"]);
        assert!(!c.view().armed);
        // Un'imbardata che torna sotto la soglia azzera il conto.
        let mut c = on_ground(&p, t0);
        stream(&mut c, &p, &mc(0, 0, 500, 1000), t0, 20, 2000);
        stream(&mut c, &p, &mc(0, 0, 500, 0), t0, 2020, 2020);
        stream(&mut c, &p, &mc(0, 0, 500, 1000), t0, 2040, 4000);
        assert!(!c.view().armed);
    }

    #[test]
    fn rudder_arming_checks_throttle_without_sprung_throttle() {
        // `arming_check_throttle`: con PILOT_THR_BHV 0 e il bit 5 di RC_OPTIONS il gas ≠ 0
        // azzera il conto in silenzio; a 0 arma (Stabilize).
        let t0 = Instant::now();
        let p = with(&[
            ("ARMING_RUDDER", 1.0),
            ("PILOT_THR_BHV", 0.0),
            ("RC_OPTIONS", 33.0),
        ]);
        let mut c = CopterModel::new();
        let r = stream(&mut c, &p, &mc(0, 0, 300, 1000), t0, 0, 5000);
        assert!(texts(&r).is_empty(), "{r:?}");
        assert!(!c.view().armed);
        let mut c = CopterModel::new();
        stream(&mut c, &p, &mc(0, 0, 0, 1000), t0, 0, 3000);
        assert!(c.view().armed);
        // Senza il bit 5 il conto non si azzera: tenuta 3 s, Stabilize rifiuta il gas.
        let p = with(&[
            ("ARMING_RUDDER", 1.0),
            ("PILOT_THR_BHV", 0.0),
            ("RC_OPTIONS", 1.0),
        ]);
        let mut c = CopterModel::new();
        let r = stream(&mut c, &p, &mc(0, 0, 300, 1000), t0, 0, 3000);
        assert_eq!(texts(&r), ["Arm: Throttle too high"]);
        assert!(!c.view().armed);
    }

    #[test]
    fn rudder_timer_is_kept_while_arming_rudder_is_zero() {
        // Con ARMING_RUDDER 0 la scheda esce prima e non azzera il conto: rimesso a 2 con la
        // levetta tenuta, il conto vecchio arma al primo pacchetto.
        let t0 = Instant::now();
        let on = with(&[("ARMING_RUDDER", 2.0)]);
        let off = with(&[("ARMING_RUDDER", 0.0)]);
        let right = mc(0, 0, 500, 1000);
        let mut c = on_ground(&on, t0);
        stream(&mut c, &on, &right, t0, 20, 2000);
        stream(&mut c, &off, &right, t0, 2020, 4000);
        assert!(!c.view().armed);
        stream(&mut c, &on, &right, t0, 4020, 4020);
        assert!(c.view().armed);
    }

    #[test]
    fn rudder_arming_in_guided_needs_guid_options_bit_0() {
        // `ModeGuided::allows_arming`: con la levetta solo con il bit 0 di GUID_OPTIONS.
        let t0 = Instant::now();
        for (guid, armed) in [(0.0, false), (1.0, true)] {
            let p = with(&[("ARMING_RUDDER", 1.0), ("GUID_OPTIONS", guid)]);
            let mut c = CopterModel::new();
            c.set_gps_fix(3);
            c.set_mode(4);
            let r = stream(&mut c, &p, &mc(0, 0, 500, 1000), t0, 0, 3000);
            assert_eq!(c.view().armed, armed, "GUID_OPTIONS {guid}");
            if !armed {
                assert_eq!(texts(&r), ["Arm: Guided mode not armable"]);
            }
        }
    }

    #[test]
    fn yaw_left_held_three_seconds_disarms_only_with_arming_rudder_2() {
        let t0 = Instant::now();
        let left_low = mc(0, 0, 0, -1000);
        for (v, disarmed) in [
            (0.0, false),
            (1.0, false),
            (3.0, false),
            (-1.0, false),
            (2.0, true),
        ] {
            let p = with(&[("ARMING_RUDDER", v), ("DISARM_DELAY", 0.0)]);
            let mut c = armed_on_ground(&p, t0);
            stream(&mut c, &p, &left_low, t0, 20, 3000);
            assert!(c.view().armed, "ARMING_RUDDER {v}: a 2,98 s non ancora");
            stream(&mut c, &p, &left_low, t0, 3020, 3020);
            assert_eq!(!c.view().armed, disarmed, "ARMING_RUDDER {v}");
        }
        let p = with(&[("ARMING_RUDDER", 2.0), ("DISARM_DELAY", 0.0)]);
        // Il gas sopra 0 (al centro, a molla) non disarma.
        let mut c = armed_on_ground(&p, t0);
        stream(&mut c, &p, &mc(0, 0, 500, -1000), t0, 20, 4000);
        assert!(c.view().armed);
        // In volo fuori dai modi con il gas manuale non disarma.
        let mut c = flying_in(2, &p, t0);
        stream(&mut c, &p, &left_low, t0, 20, 3500);
        assert!(c.view().armed);
    }

    #[test]
    fn yaw_left_disarms_in_flight_in_manual_throttle_modes() {
        // `AP_Arming_Copter::disarm`: con la levetta rifiuta solo fuori dai modi con
        // `has_manual_throttle()` e in volo. Stabilize, Acro, SystemId, Turtle: in aria.
        let t0 = Instant::now();
        let left_low = mc(0, 0, 0, -1000);
        for (v, disarmed) in [(0.0, false), (1.0, false), (2.0, true)] {
            let p = with(&[("ARMING_RUDDER", v)]);
            let mut c = flying_in(0, &p, t0);
            stream(&mut c, &p, &left_low, t0, 20, 3020);
            assert_eq!(!c.view().armed, disarmed, "Stabilize, ARMING_RUDDER {v}");
        }
        let p = with(&[("ARMING_RUDDER", 2.0)]);
        for mode in [1, 25, 28] {
            let mut c = flying_in(mode, &p, t0);
            stream(&mut c, &p, &left_low, t0, 20, 3020);
            assert!(!c.view().armed, "modo {mode}");
        }
    }

    // --- Bit 14 di RC_OPTIONS (master 4.8.0-dev) ---

    /// I parametri del cancello con il bit 14 di RC_OPTIONS acceso.
    fn clear_by_rc() -> HashMap<String, f32> {
        with(&[("RC_OPTIONS", 33.0 + 16384.0)])
    }

    fn cleared() -> Reply {
        Reply::Text(
            MavSeverity::MAV_SEVERITY_NOTICE,
            "RC overrides cleared by pilot input".into(),
        )
    }

    #[test]
    fn bit_14_without_receiver_drops_the_joypad_at_the_first_packet() {
        // Senza ricevente `raw_radio_in` vale 0: la scheda vede una levetta mossa già al
        // primo override. Quel pacchetto vale; i prossimi si scartano.
        let p = clear_by_rc();
        let t0 = Instant::now();
        let mut c = CopterModel::new();
        c.set_mode(2);
        c.on_manual(GCS, &mc(0, 1000, 500, 0), &p, t0);
        assert_eq!(c.view().channels, [1900, 1500, 1500, 1500], "il primo vale");
        assert!(c.view().rc_seen && !c.view().gcs_overrides);
        assert_eq!(c.tick(&p, t0), [cleared()]);
        // Ogni MANUAL_CONTROL si scarta: i canali non seguono più il flusso.
        assert!(stream(&mut c, &p, &mc(0, -1000, 500, 0), t0, 20, 980).is_empty());
        assert_eq!(c.view().channels, [1900, 1500, 1500, 1500], "nessun eco");
        // Nessun ingresso nuovo: il failsafe radio a RC_FS_TIMEOUT dal primo pacchetto.
        let r = stream(&mut c, &p, &neutral(), t0, 1000, 1000);
        assert_eq!(texts(&r), ["Radio Failsafe - Disarming"]);
        // I pacchetti contano ancora come contatto con la GCS.
        assert!(stream(&mut c, &p, &neutral(), t0, 1020, 8000).is_empty());
        assert!(!c.view().gcs_failsafe);
        // Bit spento: il flusso resta.
        let p = params();
        let mut c = CopterModel::new();
        assert!(stream(&mut c, &p, &mc(0, 1000, 500, 0), t0, 0, 500).is_empty());
        assert!(c.view().gcs_overrides);
        c.on_manual(GCS, &mc(0, -1000, 500, 0), &p, t0 + ms(520));
        assert_eq!(c.view().channels[0], 1100);
    }

    #[test]
    fn bit_14_turned_on_mid_stream_drops_the_joypad_at_the_next_packet() {
        let t0 = Instant::now();
        let off = params();
        let on = clear_by_rc();
        let mut c = flying_in(2, &off, t0);
        assert!(stream(&mut c, &off, &neutral(), t0, 20, 200).is_empty());
        c.on_manual(GCS, &mc(0, 1000, 500, 0), &on, t0 + ms(220));
        assert_eq!(c.view().channels[0], 1900, "questo pacchetto vale");
        assert_eq!(c.tick(&on, t0 + ms(220)), [cleared()]);
        c.on_manual(GCS, &mc(0, -1000, 500, 0), &on, t0 + ms(240));
        assert_eq!(c.view().channels[0], 1900);
    }

    #[test]
    fn stick_moved_hook_needs_bit_14_and_active_overrides() {
        // `pilot_stick_moved` (una radio con la ricevente) fra due pacchetti.
        let t0 = Instant::now();
        let off = params();
        let on = clear_by_rc();
        // Bit spento: niente.
        let mut c = flying_in(2, &off, t0);
        c.pilot_stick_moved(&off, t0 + ms(10));
        assert!(c.tick(&off, t0 + ms(10)).is_empty());
        assert!(c.view().gcs_overrides);
        // Bit acceso dopo l'ultimo pacchetto: subito, con il testo una volta sola.
        c.pilot_stick_moved(&on, t0 + ms(20));
        assert!(!c.view().gcs_overrides);
        assert_eq!(c.tick(&on, t0 + ms(20)), [cleared()]);
        c.pilot_stick_moved(&on, t0 + ms(30));
        assert!(c.tick(&on, t0 + ms(30)).is_empty());
        // Nessun override mai arrivato: niente.
        let mut c = CopterModel::new();
        c.pilot_stick_moved(&on, t0);
        assert!(c.tick(&on, t0).is_empty());
        assert!(c.view().gcs_overrides);
        // Override scaduti: RC_OVERRIDE_TIME 3 s dopo l'ultimo pacchetto non sono più attivi.
        let off = with(&[("FS_THR_ENABLE", 0.0)]);
        let on = with(&[("RC_OPTIONS", 33.0 + 16384.0), ("FS_THR_ENABLE", 0.0)]);
        let mut c = on_ground(&off, t0);
        c.pilot_stick_moved(&on, t0 + ms(2999));
        assert!(!c.view().gcs_overrides, "a 2,999 s sono ancora attivi");
        let mut c = on_ground(&off, t0);
        c.pilot_stick_moved(&on, t0 + ms(3000));
        assert!(c.view().gcs_overrides, "a 3 s sono scaduti");
        // RC_OVERRIDE_TIME negativo: non scadono mai (senza il failsafe GCS, che li azzera).
        let forever = |bit14: f32| {
            with(&[
                ("RC_OPTIONS", 33.0 + bit14),
                ("FS_THR_ENABLE", 0.0),
                ("FS_GCS_ENABLE", 0.0),
                ("RC_OVERRIDE_TIME", -1.0),
            ])
        };
        let mut c = on_ground(&forever(0.0), t0);
        c.pilot_stick_moved(&forever(16384.0), t0 + Duration::from_secs(3600));
        assert!(!c.view().gcs_overrides);
        // Il failsafe GCS azzera gli override (`clear_overrides`): dopo, niente da spegnere.
        let gcs = |bit14: f32| {
            with(&[
                ("RC_OPTIONS", 33.0 + bit14),
                ("FS_THR_ENABLE", 0.0),
                ("RC_OVERRIDE_TIME", -1.0),
                ("FS_GCS_TIMEOUT", 2.0),
            ])
        };
        let mut c = on_ground(&gcs(0.0), t0);
        assert_eq!(
            texts(&ticks(&mut c, &gcs(0.0), t0, 10, 2010)),
            ["GCS Failsafe"]
        );
        c.pilot_stick_moved(&gcs(16384.0), t0 + ms(2020));
        assert!(c.view().gcs_overrides);
    }

    #[test]
    fn overrides_cleared_stay_off_until_a_new_model() {
        // Gli override tornano solo con un interruttore RC_OVERRIDE_ENABLE, che il modello
        // non ha: restano spenti, anche con il bit 14 tolto, fino al riavvio.
        let p = clear_by_rc();
        let t0 = Instant::now();
        let mut c = on_ground(&p, t0);
        assert!(!c.view().gcs_overrides);
        let off = params();
        c.on_manual(GCS, &mc(0, 1000, 500, 0), &off, t0 + ms(20));
        assert_eq!(c.view().channels[0], 1500);
        assert!(!c.view().gcs_overrides);
        let mut c = CopterModel::new();
        c.on_manual(GCS, &mc(0, 1000, 500, 0), &off, t0);
        assert_eq!(c.view().channels[0], 1900);
    }

    #[test]
    fn gcs_sysid_parameters_are_32_bit() {
        // Master (4.8.0-dev): MAV_GCS_SYSID e MAV_GCS_SYSID_HI a 32 bit.
        let t0 = Instant::now();
        let seen = |p: &HashMap<String, f32>, sender: u8| {
            let mut c = CopterModel::new();
            c.on_manual(sender, &neutral(), p, t0);
            c.view().rc_seen
        };
        // Un solo sysid oltre 255: nessun pacchetto a 8 bit è della GCS.
        let p = with(&[("MAV_GCS_SYSID", 511.0)]);
        assert!(!seen(&p, 255) && !seen(&p, 1));
        // Un intervallo che va oltre 255 comprende i sysid a 8 bit da MAV_GCS_SYSID in su.
        let p = with(&[("MAV_GCS_SYSID", 250.0), ("MAV_GCS_SYSID_HI", 70_000.0)]);
        assert!(seen(&p, 250) && seen(&p, 255));
        assert!(!seen(&p, 249));
        let p = with(&[
            ("MAV_GCS_SYSID", 250.0),
            ("MAV_GCS_SYSID_HI", 4_294_967_295.0),
        ]);
        assert!(seen(&p, 255));
    }

    #[test]
    fn three_low_readings_from_cold_trigger_the_failsafe() {
        // Il primo override vale già come ingresso visto: tre letture basse, non quattro.
        let p = with(&[("RC3_MIN", 900.0)]);
        let t0 = Instant::now();
        let mut c = CopterModel::new();
        c.set_mode(2);
        let low = mc(0, 0, 74, 0);
        c.on_manual(GCS, &low, &p, t0);
        c.on_manual(GCS, &low, &p, t0 + ms(20));
        assert!(c.tick(&p, t0 + ms(20)).is_empty());
        c.on_manual(GCS, &low, &p, t0 + ms(40));
        assert_eq!(
            texts(&c.tick(&p, t0 + ms(40))),
            ["Radio Failsafe - Disarming"]
        );
    }

    #[test]
    fn non_int16_rc_parameter_moves_no_channel() {
        let p = with(&[("RC1_MIN", 1100.5)]);
        let t0 = Instant::now();
        let mut c = CopterModel::new();
        c.on_manual(GCS, &mc(0, 1000, 500, 0), &p, t0);
        assert_eq!(c.view().channels, [0; 4]);
        assert!(!c.view().rc_seen);
    }

    #[test]
    fn manual_control_target_is_the_mav_sysid_parameter() {
        let p = with(&[("MAV_SYSID", 7.0)]);
        let t0 = Instant::now();
        let mut c = CopterModel::new();
        c.on_manual(GCS, &neutral(), &p, t0);
        assert!(!c.view().rc_seen, "target 1 non è più la scheda");
        let mut m = neutral();
        m.target = 7;
        c.on_manual(GCS, &m, &p, t0);
        assert!(c.view().rc_seen);
    }

    #[test]
    fn fs_options_continue_in_auto_and_guided() {
        let t0 = Instant::now();
        // Failsafe radio: bit 0 Auto, bit 2 Guided e Guided_NoGPS.
        for (mode, fs_options, text, after) in [
            (3, 1.0, "Radio Failsafe - Continuing Auto", 3),
            (3, 0.0, "Radio Failsafe", 6),
            (4, 4.0, "Radio Failsafe - Continuing Guided Mode", 4),
            (20, 4.0, "Radio Failsafe - Continuing Guided Mode", 20),
            (4, 1.0, "Radio Failsafe", 6),
            // Bit 5 (pinza): la scheda non ne ha, nessun effetto.
            (5, 32.0, "Radio Failsafe", 6),
        ] {
            let p = with(&[("FS_OPTIONS", fs_options)]);
            let mut c = flying_in(mode, &p, t0);
            assert_eq!(
                texts(&c.tick(&p, t0 + ms(1000))),
                [text],
                "{mode} {fs_options}"
            );
            assert_eq!(c.view().mode, after, "{mode} {fs_options}");
        }
        // Failsafe GCS: bit 1 Auto; il bit 4 non vale in Auto, che è autopilota.
        for (fs_options, text, after) in [
            (2.0, "GCS Failsafe - Continuing Auto Mode", 3),
            (16.0, "GCS Failsafe", 6),
        ] {
            let p = with(&[("FS_THR_ENABLE", 0.0), ("FS_OPTIONS", fs_options)]);
            let mut c = flying_in(3, &p, t0);
            assert_eq!(texts(&ticks(&mut c, &p, t0, 10, 5010)), [text]);
            assert_eq!(c.view().mode, after);
        }
    }

    #[test]
    fn radio_failsafe_in_stabilize_with_zero_throttle_disarms_in_flight() {
        // `should_disarm_on_failsafe` in Stabilize e Acro: gas a zero (oltre 400 ms) o a
        // terra.
        let p = params();
        let t0 = Instant::now();
        for (mode, last_zero, text, armed) in [
            (0, 600, "Radio Failsafe - Disarming", false),
            (1, 600, "Radio Failsafe - Disarming", false),
            // Ultimo pacchetto a zero a 400 ms dall'ultimo gas: «a zero» non vale ancora.
            (0, 400, "Radio Failsafe", true),
            // In AltHold il gas a zero non conta.
            (2, 600, "Radio Failsafe", true),
        ] {
            let mut c = flying_in(mode, &p, t0);
            stream(&mut c, &p, &mc(0, 0, 0, 0), t0, 20, last_zero);
            let r = ticks(&mut c, &p, t0, last_zero + 10, last_zero + 1000);
            assert_eq!(texts(&r)[0], text, "{mode} {last_zero}");
            assert_eq!(c.view().armed, armed, "{mode} {last_zero}");
        }
    }

    #[test]
    fn arming_reports_every_check_of_the_block() {
        let p = gate_2s();
        let t0 = Instant::now();
        let mut c = on_ground(&p, t0);
        c.set_mode(5);
        ticks(&mut c, &p, t0, 10, 2010);
        assert!(c.view().radio_failsafe && c.view().gcs_failsafe);
        let r = c.on_command(&arm(), &p, t0 + ms(2020));
        assert_eq!(
            r,
            [
                Reply::Text(
                    MavSeverity::MAV_SEVERITY_CRITICAL,
                    "Arm: GCS failsafe on".into()
                ),
                Reply::Text(
                    MavSeverity::MAV_SEVERITY_CRITICAL,
                    "Arm: Need Position Estimate".into()
                ),
                Reply::Text(
                    MavSeverity::MAV_SEVERITY_CRITICAL,
                    "Arm: Radio failsafe on".into()
                ),
                Reply::Ack(
                    MavCmd::MAV_CMD_COMPONENT_ARM_DISARM,
                    MavResult::MAV_RESULT_FAILED
                ),
            ]
        );
    }

    #[test]
    fn smart_rtl_path_follows_home_and_arming() {
        let p = params();
        let t0 = Instant::now();
        // La home appena fissata fa partire il percorso, anche da disarmata.
        let mut c = on_ground_with_fix(3, &p, t0);
        let r = c.on_command(&set_mode(21), &p, t0);
        assert_eq!(result(&r), MavResult::MAV_RESULT_ACCEPTED);
        // Armando senza posizione il percorso si azzera; il fix che torna con la home già
        // fissata non lo rifà. La posizione va 7 s dopo la perdita del fix (`gps_lost_flags`).
        let mut c = on_ground_with_fix(3, &p, t0);
        c.set_gps_fix(0);
        stream(&mut c, &p, &neutral(), t0, 20, 8_000);
        assert_eq!(
            result(&c.on_command(&arm(), &p, t0 + ms(8_000))),
            MavResult::MAV_RESULT_ACCEPTED
        );
        c.set_gps_fix(3);
        let r = c.on_command(&set_mode(21), &p, t0 + ms(8_010));
        assert_eq!(texts(&r), ["Mode change to Smart RTL failed: init failed"]);
        // Armata senza posizione e senza home: l'EKF che si allinea al primo fix fissa la
        // home e il percorso (senza il disarmo automatico, che a terra verrebbe prima).
        let p = with(&[("DISARM_DELAY", 0.0)]);
        let mut c = armed_on_ground(&p, t0);
        c.set_gps_fix(3);
        let align = (flight::GPS_ALIGN_S * 1000.0) as u64;
        stream(&mut c, &p, &neutral(), t0, 20, align + 40);
        assert!(c.view().home && c.view().armed);
        let r = c.on_command(&set_mode(21), &p, t0 + ms(align + 60));
        assert_eq!(result(&r), MavResult::MAV_RESULT_ACCEPTED);
    }

    // --- Giro di chiusura ---

    #[test]
    fn mode_change_to_manual_throttle_on_the_ground_needs_low_throttle() {
        // `set_mode`: armata e a terra, verso Stabilize, Acro o Drift da un modo senza gas
        // manuale, «throttle too high» se il gas chiesto supera metà dell'hover.
        // MOT_THST_HOVER 0,35: soglia 0,175; control_in 266 (z 294) la passa, 267 (z 295) no.
        let p = with(&[("MOT_THST_HOVER", 0.35)]);
        let t0 = Instant::now();
        for (mode, name) in [(0, "Stabilize"), (1, "Acro"), (11, "Drift")] {
            let mut c = armed_on_ground_with_gps(&p, t0);
            let r = c.on_command(&set_mode(mode), &p, t0);
            assert_eq!(
                texts(&r),
                [format!("Mode change to {name} failed: throttle too high")]
            );
            assert_eq!(result(&r), MavResult::MAV_RESULT_FAILED);
            c.on_manual(GCS, &mc(0, 0, 295, 0), &p, t0 + ms(20));
            let r = c.on_command(&set_mode(mode), &p, t0 + ms(20));
            assert_eq!(result(&r), MavResult::MAV_RESULT_FAILED, "{name} z 295");
            c.on_manual(GCS, &mc(0, 0, 294, 0), &p, t0 + ms(40));
            let r = c.on_command(&set_mode(mode), &p, t0 + ms(40));
            assert_eq!(result(&r), MavResult::MAV_RESULT_ACCEPTED, "{name} z 294");
        }
        // Con l'hover a 0,5 la soglia è 0,25: z 294 ora è troppo.
        let p5 = with(&[("MOT_THST_HOVER", 0.5)]);
        let mut c = armed_on_ground(&p5, t0);
        c.on_manual(GCS, &mc(0, 0, 294, 0), &p5, t0 + ms(20));
        let r = c.on_command(&set_mode(0), &p5, t0 + ms(20));
        assert_eq!(result(&r), MavResult::MAV_RESULT_FAILED);
        // In volo, da disarmata o da un modo con il gas manuale il controllo non c'è.
        let mut c = flying_in(2, &p, t0);
        let r = c.on_command(&set_mode(0), &p, t0 + ms(10));
        assert_eq!(result(&r), MavResult::MAV_RESULT_ACCEPTED);
        let mut c = on_ground(&p, t0);
        let r = c.on_command(&set_mode(0), &p, t0);
        assert_eq!(result(&r), MavResult::MAV_RESULT_ACCEPTED);
        let mut c = armed_on_ground(&p, t0);
        c.set_mode(0);
        let r = c.on_command(&set_mode(1), &p, t0 + ms(10));
        assert_eq!(result(&r), MavResult::MAV_RESULT_ACCEPTED);
    }

    #[test]
    fn arm_checks_after_the_block_stop_at_the_first_failure() {
        // Ordine di `arm_checks`: il modo, poi «Throttle too high», per ultime le levette.
        let p = params();
        let t0 = Instant::now();
        let arm_with = |mode: u32, m: MANUAL_CONTROL_DATA| {
            let mut c = CopterModel::new();
            c.set_gps_fix(3);
            c.set_mode(mode);
            c.on_manual(GCS, &m, &p, t0);
            texts(&c.on_command(&arm(), &p, t0))
        };
        assert_eq!(
            arm_with(9, mc(0, 300, 1000, 0)),
            ["Arm: Land mode not armable"]
        );
        assert_eq!(arm_with(2, mc(0, 300, 1000, 0)), ["Arm: Throttle too high"]);
        assert_eq!(
            arm_with(2, mc(0, 300, 500, 0)),
            ["Arm: Roll (RC1) is not neutral"]
        );
    }

    // --- Collegamento al veicolo finto (task 12) ---

    #[test]
    fn other_reasons_refuse_arming_in_the_library_block() {
        let p = params();
        let t0 = Instant::now();
        let calibration = || vec!["3D Accel calibration needed".to_string()];
        // Da sole: rifiuto con «Arm: ».
        let mut c = on_ground(&p, t0);
        c.set_other_reasons(calibration());
        let r = c.on_command(&arm(), &p, t0);
        assert_eq!(result(&r), MavResult::MAV_RESULT_FAILED);
        assert_eq!(texts(&r), ["Arm: 3D Accel calibration needed"]);
        assert!(!c.view().armed);
        // Nel blocco: dopo «RC not found», prima della posizione, tutti nello stesso
        // tentativo.
        let mut c = CopterModel::new();
        c.set_mode(5);
        c.set_other_reasons(calibration());
        let r = c.on_command(&arm(), &p, t0);
        assert_eq!(
            texts(&r),
            [
                "Arm: RC not found",
                "Arm: 3D Accel calibration needed",
                "Arm: Need Position Estimate",
            ]
        );
        // L'armamento forzato li salta: non sono controlli obbligatori.
        let mut c = on_ground(&p, t0);
        c.set_other_reasons(calibration());
        let r = c.on_command(
            &cmd(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, 1.0, 2989.0),
            &p,
            t0,
        );
        assert_eq!(result(&r), MavResult::MAV_RESULT_ACCEPTED);
        // Tolti, l'armamento passa.
        let mut c = on_ground(&p, t0);
        c.set_other_reasons(calibration());
        c.set_other_reasons(Vec::new());
        assert_eq!(
            result(&c.on_command(&arm(), &p, t0)),
            MavResult::MAV_RESULT_ACCEPTED
        );
    }

    #[test]
    fn rc_not_found_needs_fs_thr_enable_and_no_input() {
        let p = params();
        let off = with(&[("FS_THR_ENABLE", 0.0)]);
        let t0 = Instant::now();
        let mut c = CopterModel::new();
        assert!(c.rc_not_found(&p));
        assert!(!c.rc_not_found(&off));
        c.on_manual(GCS, &neutral(), &p, t0);
        assert!(!c.rc_not_found(&p));
    }

    /// Un `tick` molto più tardi non cambia niente e non dà niente.
    fn idle_for_an_hour(c: &mut CopterModel, p: &HashMap<String, f32>, now: Instant) -> bool {
        let before = c.view();
        let replies = c.tick(p, now + Duration::from_secs(3600));
        replies.is_empty() && c.view() == before
    }

    #[test]
    fn without_timers_a_tick_changes_nothing() {
        let t0 = Instant::now();
        let no_gcs_fs = with(&[("FS_GCS_ENABLE", 0.0)]);
        // Appena accesa, senza ingresso RC: nessuna ora.
        let mut c = CopterModel::new();
        assert!(c.tick(&no_gcs_fs, t0).is_empty());
        assert!(!c.has_timers(&no_gcs_fs));
        assert!(idle_for_an_hour(&mut c, &no_gcs_fs, t0));
        // La GCS vista con il failsafe GCS acceso è un'ora; spento no.
        let mut c = CopterModel::new();
        c.on_gcs_heartbeat(GCS, &no_gcs_fs, t0);
        assert!(!c.has_timers(&no_gcs_fs));
        assert!(idle_for_an_hour(&mut c, &no_gcs_fs, t0));
        let p = params();
        let mut c = CopterModel::new();
        c.on_gcs_heartbeat(GCS, &p, t0);
        assert!(c.has_timers(&p));
        assert!(!idle_for_an_hour(&mut c, &p, t0));
        // Un ingresso RC visto è un'ora (il failsafe radio, anche da disarmata), ma non
        // con FS_THR_ENABLE 0.
        let mut c = on_ground(&no_gcs_fs, t0);
        assert!(c.has_timers(&no_gcs_fs));
        assert!(!idle_for_an_hour(&mut c, &no_gcs_fs, t0));
        // Dopo il failsafe, disarmata: nessuna ora finché non torna il flusso.
        assert!(!c.has_timers(&no_gcs_fs));
        assert!(idle_for_an_hour(&mut c, &no_gcs_fs, t0 + ms(10)));
        let thr_off = with(&[("FS_GCS_ENABLE", 0.0), ("FS_THR_ENABLE", 0.0)]);
        let mut c = on_ground(&thr_off, t0);
        assert!(!c.has_timers(&thr_off));
        assert!(idle_for_an_hour(&mut c, &thr_off, t0));
        // Failsafe GCS in corso da disarmata: nessuna ora finché la GCS non torna (la
        // chiusura arriva con un messaggio).
        let gcs_fs = with(&[("FS_GCS_ENABLE", 1.0), ("FS_THR_ENABLE", 0.0)]);
        let mut c = CopterModel::new();
        c.on_gcs_heartbeat(GCS, &gcs_fs, t0);
        assert!(!c.tick(&gcs_fs, t0 + Duration::from_secs(60)).is_empty());
        assert!(c.view().gcs_failsafe && !c.view().armed);
        assert!(!c.has_timers(&gcs_fs));
        assert!(idle_for_an_hour(
            &mut c,
            &gcs_fs,
            t0 + Duration::from_secs(60)
        ));
        // Armata è sempre un'ora: il disarmo automatico, il volo.
        let mut c = CopterModel::new();
        c.set_armed(true);
        assert!(c.has_timers(&thr_off));
    }

    use super::super::telemetry::{BENCH_LAT, BENCH_LON};

    // Il volo e i failsafe del task 9 (dall'`Autopilot` di `sim::flight`, ora
    // del modello), con istanti virtuali e i parametri della baseline.

    /// Il modello con la cellula, come lo fa girare il finto: un giro ogni
    /// 100 ms, i testi di tutti i giri raccolti.
    struct Board {
        c: CopterModel,
        p: HashMap<String, f32>,
        t0: Instant,
        texts: Vec<(MavSeverity, String)>,
    }

    impl Board {
        /// Una scheda già allineata con il GPS del banco e i parametri della
        /// baseline cambiati da `changes`.
        fn with(changes: &[(&str, f32)]) -> Board {
            let mut p: HashMap<String, f32> = parse_param_file(super::super::BASELINE_PARAMS)
                .expect("file dei parametri leggibile")
                .into_iter()
                .collect();
            for (n, v) in changes {
                p.insert((*n).into(), *v);
            }
            let mut c = CopterModel::new();
            c.set_gps_fix(3);
            Board {
                c,
                p,
                t0: Instant::now(),
                texts: Vec::new(),
            }
        }

        fn aligned() -> Board {
            Board::with(&[])
        }

        /// Una scheda appena accesa (a freddo).
        fn cold() -> Board {
            let mut b = Board::aligned();
            b.c.set_cold(true);
            b
        }

        fn at(&self, ms: u64) -> Instant {
            self.t0 + Duration::from_millis(ms)
        }

        fn step(&mut self, ms: u64) {
            let now = self.at(ms);
            for r in self.c.tick(&self.p, now) {
                if let Reply::Text(severity, text) = r {
                    self.texts.push((severity, text));
                }
            }
        }

        fn run(&mut self, from: u64, to: u64) {
            for ms in (from..=to).step_by(100) {
                self.step(ms);
            }
        }

        fn fly(&mut self, on: bool, ms: u64) {
            self.c.fly(on);
            self.step(ms);
        }

        fn armed(&self) -> bool {
            self.c.view().armed
        }

        fn look(&self) -> (u32, MavState) {
            (self.c.view().mode, self.c.system_status())
        }

        fn snap(&self, ms: u64) -> Snapshot {
            self.c.snapshot(self.at(ms))
        }

        fn alt(&self, ms: u64) -> f64 {
            self.snap(ms).air.map_or(0.0, |s| s.alt_m)
        }

        fn texts(&mut self) -> Vec<(MavSeverity, String)> {
            std::mem::take(&mut self.texts)
        }
    }

    const ACTIVE: MavState = MavState::MAV_STATE_ACTIVE;
    const STANDBY: MavState = MavState::MAV_STATE_STANDBY;
    const CRIT: MavState = MavState::MAV_STATE_CRITICAL;
    const WARN: MavSeverity = MavSeverity::MAV_SEVERITY_WARNING;
    const CRITICAL: MavSeverity = MavSeverity::MAV_SEVERITY_CRITICAL;

    fn said(severity: MavSeverity, text: &str) -> (MavSeverity, String) {
        (severity, text.to_string())
    }

    /// In volo da 0 a `to` ms, con un giro ogni 100 ms (la ricevente viva).
    fn flown(changes: &[(&str, f32)], to: u64) -> Board {
        let mut b = Board::with(changes);
        b.fly(true, 0);
        b.run(100, to);
        b
    }

    #[test]
    fn a_flight_arms_returns_and_disarms() {
        let mut b = Board::aligned();
        b.step(0);
        assert_eq!(b.look(), (STABILIZE, STANDBY));
        assert!(b.snap(0).air.is_none());
        b.fly(true, 0);
        assert!(b.armed());
        assert_eq!(b.look(), (LOITER, ACTIVE));
        b.run(100, 10_000);
        assert!((b.alt(10_000) - 25.0).abs() < 0.1);
        b.run(10_100, 60_000);
        b.fly(false, 60_000);
        assert_eq!(b.look().0, RTL);
        // Ritorno, sosta, discesa: il disarmo con `land_complete`, mai prima
        // di 40 s (la discesa da 25 m sola ne vuole più di 30).
        let mut disarmed = None;
        for ms in (60_100..=200_000).step_by(100) {
            b.step(ms);
            if !b.armed() {
                disarmed = Some(ms);
                break;
            }
        }
        let ms = disarmed.expect("disarmata");
        assert!((100_000..=130_000).contains(&ms), "disarmo a {ms} ms");
        assert_eq!(b.look(), (RTL, STANDBY));
        // A terra su casa, la batteria resta scarica quanto il volo l'ha
        // lasciata.
        let snap = b.snap(ms);
        assert!(snap.air.is_none());
        assert_eq!(snap.parked_e7, (BENCH_LAT, BENCH_LON));
        assert!(snap.energy.consumed_mah > 0.0 && snap.energy.remaining_pct() < 100);
        // Un `fly(true)` dato durante il ritorno non fa ripartire il drone.
        let mut b = flown(&[], 60_000);
        b.fly(false, 60_000);
        b.fly(true, 61_000);
        b.run(61_100, 200_000);
        assert!(!b.armed() && b.snap(200_000).air.is_none());
    }

    #[test]
    fn a_cold_board_has_no_position_until_aligned() {
        let mut b = Board::cold();
        b.step(0);
        let snap = b.snap(0);
        assert_eq!((snap.gps.fix, snap.gps.flags), (false, 165));
        assert_eq!(snap.gps.frozen, Some((0, 0)));
        assert!(!snap.home_set && !b.c.view().home);
        // Senza posizione il volo non parte.
        b.fly(true, 1000);
        assert!(!b.armed());
        let fix = (flight::COLD_FIX_S * 1000.0) as u64;
        let align = (flight::GPS_ALIGN_S * 1000.0) as u64;
        b.run(1100, fix + align - 100);
        let snap = b.snap(fix + align - 100);
        assert_eq!(
            (snap.gps.fix, snap.gps.flags, snap.home_set),
            (true, 165, false)
        );
        b.step(fix + align);
        let snap = b.snap(fix + align);
        assert_eq!(
            (snap.gps.flags, snap.gps.frozen, snap.home_set),
            (831, None, true)
        );
        assert!(b.c.view().home);
        b.fly(true, fix + align + 100);
        assert!(b.armed());
    }

    #[test]
    fn a_reboot_starts_the_board_again() {
        let mut b = Board::cold();
        let ready = ((flight::COLD_FIX_S + flight::GPS_ALIGN_S) * 1000.0) as u64;
        b.run(0, ready);
        assert!(b.snap(ready).home_set);
        b.fly(true, ready + 100);
        b.c.set_battery_low(true);
        b.run(ready + 200, ready + 20_000);
        assert_eq!(b.look().1, CRIT);
        // Riavvio in volo: disarmata (giro 3, M1: niente disarmo a mano), a
        // terra, a freddo, failsafe spenti, i mAh da 0.
        b.c = b.c.rebooted(b.at(ready + 20_100));
        b.c.set_battery_low(false);
        assert!(!b.armed());
        b.step(ready + 20_100);
        let snap = b.snap(ready + 20_100);
        assert!(!b.armed() && !snap.armed);
        assert!(snap.air.is_none() && !snap.home_set && !snap.battery_failsafe);
        assert_eq!(
            (snap.gps.fix, snap.gps.flags, snap.energy.mah()),
            (false, 165, 0)
        );
        assert_eq!(b.look(), (STABILIZE, STANDBY));
        // Già allineata (`start_aligned`): riparte allineata, sempre disarmata.
        let mut b = flown(&[], 5_000);
        b.c = b.c.rebooted(b.at(5_100));
        b.step(5_100);
        let snap = b.snap(5_100);
        assert!(!b.armed() && snap.home_set && snap.gps.flags == 831);
    }

    #[test]
    fn gps_loss_freezes_the_position_and_realigns_on_the_gps() {
        let mut b = flown(&[], 19_900);
        b.c.set_gps_lost(true);
        b.step(20_000);
        let frozen = b.snap(20_000).gps.frozen.expect("l'ultimo punto");
        assert_ne!(frozen, (0, 0));
        for (ms, flags) in [(20_000, 831), (26_900, 831), (27_100, 37)] {
            let gps = b.snap(ms).gps;
            assert_eq!(
                (gps.fix, gps.frozen, gps.flags),
                (false, Some(frozen), flags)
            );
        }
        // Tornato prima di 15 s: subito.
        b.run(20_100, 29_900);
        b.c.set_gps_lost(false);
        b.step(30_000);
        assert_eq!(b.snap(30_000).gps.flags, 831);
        // Perso di nuovo per oltre 15 s: tornato, l'EKF aspetta in `AID_NONE`
        // con la posizione del GPS, poi lo usa.
        b.run(30_100, 39_900);
        b.c.set_gps_lost(true);
        b.run(40_000, 56_000);
        b.c.set_gps_lost(false);
        b.step(56_100);
        let gps = b.snap(60_000).gps;
        assert_eq!((gps.fix, gps.frozen, gps.flags), (true, None, 165));
        b.run(56_200, 66_100);
        assert_eq!(b.snap(66_100).gps.flags, 831);
    }

    #[test]
    fn the_ekf_failsafe_lands_one_second_after_the_position_goes() {
        let mut b = flown(&[], 29_900);
        b.c.set_gps_lost(true);
        b.run(30_000, 37_900);
        assert_eq!(b.look(), (LOITER, ACTIVE));
        assert!(b.texts().is_empty());
        // La posizione va a 37 s; 1 s dopo il failsafe e il Land.
        b.run(38_000, 38_100);
        assert_eq!(b.look(), (LAND, CRIT));
        assert_eq!(
            b.texts(),
            [
                said(CRITICAL, "EKF variance: position lost"),
                said(CRITICAL, "EKF Failsafe: changed to Land Mode"),
            ]
        );
        // 4 s di pausa, poi giù.
        assert!((b.alt(41_900) - b.alt(38_100)).abs() < 1e-6);
        assert!(b.alt(43_000) < b.alt(41_900));
        // Il GPS torna (dopo oltre 15 s: 10 s per riallinearsi), il failsafe
        // si spegne 1 s dopo la posizione, il modo resta Land.
        b.run(38_200, 47_900);
        b.c.set_gps_lost(false);
        b.run(48_000, 59_000);
        assert_eq!(b.texts(), [said(CRITICAL, "EKF Failsafe Cleared")]);
        assert_eq!(b.look().0, LAND);
        // Atterra e si disarma.
        b.run(59_100, 120_000);
        assert!(!b.armed());
    }

    #[test]
    fn an_ekf_failsafe_born_on_the_ground_clears_silently() {
        let mut b = Board::aligned();
        b.step(0);
        b.c.set_gps_lost(true);
        b.run(100, 9_000);
        assert_eq!(b.look().1, CRIT);
        assert_eq!(b.texts(), [said(CRITICAL, "EKF variance: position lost")]);
        b.c.set_gps_lost(false);
        b.run(9_100, 12_000);
        assert_eq!(b.look().1, STANDBY);
        assert!(b.texts().is_empty());
    }

    #[test]
    fn the_ekf_check_is_off_with_fs_ekf_thresh_not_positive() {
        // Giro 3, M5: con `FS_EKF_THRESH` ≤ 0 nessun failsafe dell'EKF...
        for thresh in [0.0, -1.0] {
            let mut b = flown(&[("FS_EKF_THRESH", thresh)], 29_900);
            b.c.set_gps_lost(true);
            b.run(30_000, 50_000);
            assert_eq!(b.look(), (LOITER, ACTIVE), "FS_EKF_THRESH {thresh}");
            assert!(b.texts().is_empty(), "FS_EKF_THRESH {thresh}");
        }
        // ...e spegnerlo chiude il failsafe acceso (`failsafe_ekf_off_event`).
        let mut b = flown(&[("FS_EKF_ACTION", 0.0)], 29_900);
        b.c.set_gps_lost(true);
        b.run(30_000, 38_100);
        assert_eq!(b.look(), (LOITER, CRIT));
        b.texts();
        b.p.insert("FS_EKF_THRESH".into(), 0.0);
        b.step(38_200);
        assert_eq!(b.look(), (LOITER, ACTIVE));
        assert_eq!(b.texts(), [said(CRITICAL, "EKF Failsafe Cleared")]);
    }

    #[test]
    fn radio_failsafe_in_flight_returns_home() {
        let mut b = flown(&[], 29_900);
        // L'ultimo ingresso della ricevente è a 29,9 s.
        b.c.set_radio_lost(true);
        b.run(30_000, 30_800);
        assert_eq!(b.look(), (LOITER, ACTIVE));
        b.step(30_900);
        assert_eq!(b.look(), (RTL, CRIT));
        assert_eq!(b.texts(), [said(WARN, "Radio Failsafe")]);
        assert_eq!(b.snap(30_900).rc_receiver, Some(false));
        b.c.set_radio_lost(false);
        b.step(31_000);
        assert_eq!(b.look(), (RTL, ACTIVE));
        assert_eq!(b.texts(), [said(WARN, "Radio Failsafe Cleared")]);
        assert_eq!(b.snap(31_000).rc_receiver, Some(true));
    }

    #[test]
    fn radio_failsafe_action_follows_fs_thr_enable_in_flight() {
        // Giro 3, M5 e M6: 2 è RTL, 3 Land, 8 il `default` di master, Land.
        for (value, mode) in [(1.0, RTL), (2.0, RTL), (3.0, LAND), (8.0, LAND)] {
            let mut b = flown(&[("FS_THR_ENABLE", value)], 29_900);
            b.c.set_radio_lost(true);
            b.run(30_000, 31_000);
            assert_eq!(b.look(), (mode, CRIT), "FS_THR_ENABLE {value}");
            assert_eq!(b.texts(), [said(WARN, "Radio Failsafe")], "{value}");
        }
    }

    #[test]
    fn radio_failsafe_in_land_with_a_position_returns_home() {
        // Land dal failsafe dell'EKF, poi il GPS torna e l'EKF lo usa.
        let mut b = flown(&[], 29_900);
        b.c.set_gps_lost(true);
        b.run(30_000, 38_100);
        assert_eq!(b.look().0, LAND);
        b.c.set_gps_lost(false);
        b.run(38_200, 49_000);
        b.c.set_radio_lost(true);
        b.run(49_100, 50_200);
        assert_eq!(b.look(), (RTL, CRIT));
        // Con `FS_OPTIONS` 8 continua ad atterrare.
        let mut b = flown(&[("FS_OPTIONS", 8.0)], 29_900);
        b.c.set_gps_lost(true);
        b.run(30_000, 38_100);
        b.texts();
        b.c.set_radio_lost(true);
        b.run(38_200, 39_300);
        assert_eq!(b.look().0, LAND);
        assert_eq!(
            b.texts(),
            [said(WARN, "Radio Failsafe - Continuing Landing")]
        );
    }

    #[test]
    fn the_ekf_failsafe_still_on_means_no_position() {
        // Giro 3, M3: nel secondo fra il ritorno della posizione e lo
        // spegnimento del failsafe dell'EKF la scheda non ha la posizione
        // (`position_ok`): una radio persa lì porta in Land, non in RTL.
        let mut b = flown(&[("FS_EKF_ACTION", 0.0)], 29_900);
        b.c.set_gps_lost(true);
        b.run(30_000, 38_100);
        assert_eq!(b.look(), (LOITER, CRIT));
        b.texts();
        // La posizione torna a 38,2 s (perso per 8,2 s), il failsafe resta
        // fino a 39,2 s; la radio, persa dopo l'ultimo ingresso a 38,1 s,
        // scatta a 39,1 s.
        b.c.set_gps_lost(false);
        b.c.set_radio_lost(true);
        b.run(38_200, 39_100);
        assert_eq!(b.snap(39_100).gps.flags, 831);
        assert_eq!(b.look(), (LAND, CRIT));
        assert_eq!(
            b.texts(),
            [
                said(WARN, "Radio Failsafe"),
                said(WARN, "Mode change to RTL failed: requires position"),
            ]
        );
    }

    #[test]
    fn radio_failsafe_on_the_ground_follows_master() {
        // Mai vista la radio, disarmata: niente.
        let mut b = Board::aligned();
        b.c.set_radio_lost(true);
        b.run(0, 5_000);
        assert_eq!(b.look(), (STABILIZE, STANDBY));
        assert!(b.texts().is_empty());
        assert_eq!(b.snap(5_000).rc_receiver, None);
        // Armata a terra senza ingressi: «Disarming» e disarmo.
        let mut b = Board::aligned();
        b.c.set_armed(true);
        b.run(0, 1_100);
        assert!(!b.armed());
        assert_eq!(b.look().1, CRIT);
        assert_eq!(b.texts(), [said(WARN, "Radio Failsafe - Disarming")]);
    }

    #[test]
    fn radio_and_battery_failsafe_continue_landing() {
        // Giro 3, M5: atterrando per il failsafe della batteria con l'azione
        // Land, la radio persa dice «Radio + Battery» e continua.
        let mut b = Board::with(&[("BATT_FS_LOW_ACT", 1.0)]);
        b.fly(true, 0);
        b.c.set_battery_low(true);
        b.run(100, 10_200);
        assert_eq!(b.look(), (LAND, CRIT));
        b.texts();
        b.c.set_radio_lost(true);
        b.run(10_300, 11_400);
        assert_eq!(b.look().0, LAND);
        assert_eq!(
            b.texts(),
            [said(WARN, "Radio + Battery Failsafe - Continuing Landing")]
        );
    }

    #[test]
    fn low_battery_fails_safe_after_the_timer_from_the_arm() {
        let mut b = Board::aligned();
        // Da disarmata il conto non parte.
        b.c.set_battery_low(true);
        b.run(0, 12_000);
        assert!(b.texts().is_empty());
        assert_eq!(b.look().1, STANDBY);
        // Armata dopo 12 s sotto la soglia: niente per 10 s, poi il testo.
        b.fly(true, 12_100);
        b.run(12_200, 22_000);
        assert!(b.texts().is_empty());
        assert_eq!(b.look().1, ACTIVE);
        b.step(22_100);
        let texts = b.texts();
        assert_eq!(texts.len(), 2, "{texts:?}");
        assert_eq!(texts[0].0, WARN);
        assert!(
            texts[0].1.starts_with("Battery 1 is low 10.30V used "),
            "{texts:?}"
        );
        assert_eq!(texts[1], said(WARN, "Battery Failsafe"));
        // `BATT_FS_LOW_ACT` 0: nessuna azione, ma CRITICAL e il bit.
        assert_eq!(b.look(), (LOITER, CRIT));
        assert!(b.snap(22_100).battery_failsafe);
        // La tensione risale: il failsafe resta.
        b.c.set_battery_low(false);
        b.run(22_200, 30_000);
        assert_eq!(b.look().1, CRIT);
    }

    #[test]
    fn low_battery_actions_follow_master() {
        for (act, mode) in [(1.0, LAND), (2.0, RTL)] {
            let mut b = Board::with(&[("BATT_FS_LOW_ACT", act)]);
            b.fly(true, 0);
            b.c.set_battery_low(true);
            b.run(100, 10_200);
            assert_eq!(b.look(), (mode, CRIT), "BATT_FS_LOW_ACT {act}");
        }
        // Armata a terra con un'azione: «Disarming» (senza il failsafe della
        // radio, che disarmerebbe prima).
        let mut b = Board::with(&[("BATT_FS_LOW_ACT", 1.0), ("FS_THR_ENABLE", 0.0)]);
        b.c.set_armed(true);
        b.step(0);
        b.c.set_battery_low(true);
        b.run(100, 10_200);
        assert!(!b.armed());
        assert_eq!(
            b.texts().last(),
            Some(&said(WARN, "Battery Failsafe - Disarming"))
        );
        // Atterrando con `FS_OPTIONS` 8 e un'azione: «Continuing Landing»
        // (giro 3, M5).
        let mut b = flown(&[("BATT_FS_LOW_ACT", 2.0), ("FS_OPTIONS", 8.0)], 19_900);
        b.c.set_mode(LAND);
        b.c.set_battery_low(true);
        b.run(20_000, 30_100);
        assert_eq!(b.look(), (LAND, CRIT));
        assert_eq!(
            b.texts().last(),
            Some(&said(WARN, "Battery Failsafe - Continuing Landing"))
        );
    }

    #[test]
    fn the_remaining_charge_is_unknown_up_to_10_mah() {
        // Giro 3, M5: `capacity_remaining_pct` con `BATT_CAPACITY` ≤ 10.
        for (capacity, unknown) in [(10.0, true), (5.0, true), (11.0, false)] {
            let mut b = Board::with(&[("BATT_CAPACITY", capacity)]);
            b.step(0);
            let pct = b.snap(0).energy.remaining_pct();
            assert_eq!(pct == -1, unknown, "BATT_CAPACITY {capacity}: {pct}");
        }
    }

    #[test]
    fn compass_variance_alone_does_not_fail_safe() {
        let mut b = flown(&[], 0);
        b.c.set_compass_variance(Some(0.9));
        b.run(100, 5_000);
        assert_eq!(b.snap(5_000).compass_variance, Some(0.9));
        assert_eq!(b.look(), (LOITER, ACTIVE));
        assert!(b.texts().is_empty());
    }

    // Il volo con le levette (task 26a, `sim::dynamics`): dal modello, con istanti virtuali.

    /// Una scheda con il volo in Stabilize delle levette.
    fn sticks_board() -> Board {
        let mut b = Board::aligned();
        b.c.set_sticks_flight(true);
        b
    }

    /// Un MANUAL_CONTROL ogni 100 ms da `from` a `to` ms (beccheggio, rollio, gas,
    /// imbardata), con il giro del modello dopo ognuno.
    fn pilot(b: &mut Board, from: u64, to: u64, axes: [i16; 4]) {
        for ms in (from..=to).step_by(100) {
            let now = b.at(ms);
            b.c.on_manual(GCS, &mc(axes[0], axes[1], axes[2], axes[3]), &b.p, now);
            b.step(ms);
        }
    }

    /// Armata in Stabilize, a terra, gas a zero fino a 500 ms.
    fn armed_on_the_pad(b: &mut Board) {
        b.c.set_armed(true);
        pilot(b, 0, 500, [0, 0, 0, 0]);
        assert!(!b.c.view().flying);
    }

    /// Il rumore di una levetta vera al centro: ±`amp` per mille, deterministico.
    fn jitter(seed: &mut u32, amp: i16) -> i16 {
        *seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        ((*seed >> 16) % (2 * amp as u32 + 1)) as i16 - amp
    }

    /// Come `pilot`, con le levette al centro e un rumore di ±`amp` per mille su ogni asse
    /// (il gas attorno alla metà corsa).
    fn noisy_centre(b: &mut Board, from: u64, to: u64, amp: i16, seed: &mut u32) {
        for ms in (from..=to).step_by(100) {
            let now = b.at(ms);
            let m = mc(
                jitter(seed, amp),
                jitter(seed, amp),
                500 + jitter(seed, amp),
                jitter(seed, amp),
            );
            b.c.on_manual(GCS, &m, &b.p, now);
            b.step(ms);
        }
    }

    /// Dove sta il drone (nord, est, quota, prua) e la velocità orizzontale, dalla vista
    /// della telemetria: in volo il corpo, a terra il punto dove è posato.
    fn whereabouts(b: &Board, ms: u64) -> ([f64; 3], f64, f64) {
        let snap = b.snap(ms);
        match snap.air {
            Some(a) => ([a.north_m, a.east_m, a.alt_m], a.yaw, a.vn.hypot(a.ve)),
            None => (
                [
                    f64::from(snap.parked_e7.0),
                    f64::from(snap.parked_e7.1),
                    0.0,
                ],
                0.0,
                0.0,
            ),
        }
    }

    /// Il difetto del 08/12: armata in AltHold a terra con le levette al centro e il rumore
    /// di un joypad vero (±2 %), il drone non si sposta e non ruota in 60 s.
    #[test]
    fn armed_on_the_pad_with_noisy_centred_sticks_never_moves() {
        for (mode, amp) in [(ALT_HOLD, 20), (ALT_HOLD, 60), (LOITER, 20)] {
            let mut b = sticks_board();
            b.c.set_mode(mode);
            b.c.set_armed(true);
            let mut seed = 7;
            noisy_centre(&mut b, 0, 1000, amp, &mut seed);
            let start = whereabouts(&b, 1000);
            noisy_centre(&mut b, 1100, 61_000, amp, &mut seed);
            let end = whereabouts(&b, 61_000);
            assert_eq!(start, end, "modo {mode}, rumore ±{amp}: si è mosso");
            assert!(!b.c.view().flying, "modo {mode}, rumore ±{amp}: decolla");
        }
    }

    /// Staccato da terra in AltHold con il rumore di un joypad vero (±2 %, dentro le zone morte
    /// `RCn_DZ` e `THR_DZ`), il drone resta dov'è per 60 s: nessuna velocità, assetto piatto.
    #[test]
    fn hovering_in_althold_with_noisy_centred_sticks_stays_put() {
        let mut b = sticks_board();
        b.c.set_mode(ALT_HOLD);
        b.c.set_armed(true);
        let mut seed = 11;
        noisy_centre(&mut b, 0, 1000, 20, &mut seed);
        pilot(&mut b, 1100, 1500, [0, 0, 800, 0]);
        noisy_centre(&mut b, 1600, 3000, 20, &mut seed);
        let start = b.snap(3000).air.expect("in volo");
        noisy_centre(&mut b, 3100, 63_000, 20, &mut seed);
        let end = b.snap(63_000).air.expect("in volo");
        assert!(b.c.air.sticks() && b.c.view().flying);
        assert_eq!(
            (start.north_m, start.east_m, start.yaw),
            (end.north_m, end.east_m, end.yaw)
        );
        assert!(end.vn.hypot(end.ve) < 1e-9 && end.roll.abs() < 1e-9 && end.pitch.abs() < 1e-9);
    }

    /// In volo in AltHold con le levette esattamente al centro e senza vento: l'assetto torna
    /// piatto, la velocità orizzontale si smorza e non c'è accelerazione spontanea.
    #[test]
    fn althold_with_centred_sticks_settles_without_accelerating_by_itself() {
        let mut b = sticks_board();
        b.c.set_mode(ALT_HOLD);
        b.c.set_armed(true);
        pilot(&mut b, 0, 500, [0, 0, 500, 0]);
        pilot(&mut b, 600, 8000, [0, 0, 800, 0]);
        pilot(&mut b, 8100, 12_000, [600, 400, 500, 0]);
        pilot(&mut b, 12_100, 40_000, [0, 0, 500, 0]);
        let a = b.snap(40_000).air.expect("in volo");
        let later = b.snap(70_000).air.expect("in volo");
        assert!(a.roll.abs() < 0.01 && a.pitch.abs() < 0.01, "piatto");
        let (v1, v2) = (a.vn.hypot(a.ve), later.vn.hypot(later.ve));
        assert!(v2 <= v1 + 1e-9, "accelera da sola: {v1} -> {v2}");
        let (dn, de) = (later.north_m - a.north_m, later.east_m - a.east_m);
        assert!(
            dn.hypot(de) < 30.0 * v1 + 0.5,
            "deriva {dn} {de} con {v1} m/s"
        );
    }

    /// Il difetto del 08/12 (seconda causa): da AltHold a PosHold (che il finto vola a
    /// copione) e di nuovo ad AltHold con le levette esattamente al centro e senza vento, il
    /// drone fermo deve restare fermo: la sosta ondeggia di ±1,5° (`wobble`, dato del
    /// copione, non una spinta vera) e le levette non devono riprenderla come assetto reale,
    /// che darebbe una velocità e uno spostamento che nessuno ha comandato.
    #[test]
    fn althold_after_a_scripted_hover_does_not_drift_by_itself() {
        for hold_ms in [0u64, 400, 800, 1300, 1900, 2700, 3500] {
            let mut b = sticks_board();
            b.c.set_mode(ALT_HOLD);
            b.c.set_armed(true);
            pilot(&mut b, 0, 1000, [0, 0, 500, 0]);
            pilot(&mut b, 1100, 4000, [0, 0, 700, 0]);
            pilot(&mut b, 4100, 8000, [0, 0, 500, 0]);
            let before = b.snap(8000).air.expect("in volo");
            assert!(before.vn.hypot(before.ve) < 1e-9, "fermo prima");
            b.c.set_mode(16);
            pilot(&mut b, 8100, 8100 + 20_000 + hold_ms, [0, 0, 500, 0]);
            let t = 8200 + 20_000 + hold_ms;
            b.c.set_mode(ALT_HOLD);
            pilot(&mut b, t, t + 60_000, [0, 0, 500, 0]);
            let after = b.snap(t + 60_000).air.expect("in volo");
            let moved = (after.north_m - before.north_m).hypot(after.east_m - before.east_m);
            assert!(b.c.air.sticks(), "guidano le levette");
            assert!(moved < 0.02, "sosta {hold_ms}: si è spostato di {moved} m");
            assert!(
                after.vn.hypot(after.ve) < 0.002,
                "sosta {hold_ms}: velocità residua"
            );
        }
    }

    /// La velocità pubblicata (GLOBAL_POSITION_INT e VFR_HUD) è la derivata della posizione
    /// pubblicata: in AltHold con una levetta mossa e poi al centro, in ogni istante la
    /// differenza finita della posizione su 0,1 s sta con la velocità entro 0,02 m/s.
    #[test]
    fn the_published_velocity_matches_the_published_position() {
        let mut b = sticks_board();
        b.c.set_mode(ALT_HOLD);
        b.c.set_armed(true);
        pilot(&mut b, 0, 1000, [0, 0, 500, 0]);
        pilot(&mut b, 1100, 4000, [0, 0, 700, 0]);
        pilot(&mut b, 4100, 8000, [400, 300, 500, 0]);
        let mut worst = 0.0f64;
        for ms in (8100..40_000).step_by(100) {
            pilot(&mut b, ms, ms, [0, 0, 500, 0]);
            let (a, c) = (
                b.snap(ms).air.expect("in volo"),
                b.snap(ms + 100).air.expect("in volo"),
            );
            let derived = [(c.north_m - a.north_m) / 0.1, (c.east_m - a.east_m) / 0.1];
            let mid = b.snap(ms + 50).air.expect("in volo");
            let gps = b.snap(ms + 50).gps;
            let g = match flight::global_position_int(&mid, 0, &gps) {
                mavlink::dialects::ardupilotmega::MavMessage::GLOBAL_POSITION_INT(g) => g,
                other => panic!("non è GLOBAL_POSITION_INT: {other:?}"),
            };
            let published = [f64::from(g.vx) / 100.0, f64::from(g.vy) / 100.0];
            worst = worst
                .max((derived[0] - published[0]).abs())
                .max((derived[1] - published[1]).abs());
            let speed = flight::vfr_hud(&mid);
            if let mavlink::dialects::ardupilotmega::MavMessage::VFR_HUD(h) = speed {
                assert!((f64::from(h.groundspeed) - mid.vn.hypot(mid.ve)).abs() < 1e-3);
            }
        }
        assert!(
            worst < 0.02,
            "velocità e posizione non coerenti: {worst} m/s"
        );
    }

    #[test]
    fn the_telemetry_follows_the_body() {
        let mut b = sticks_board();
        armed_on_the_pad(&mut b);
        pilot(&mut b, 600, 5000, [0, 0, 800, 0]);
        assert!(
            b.c.view().flying && b.c.air.sticks(),
            "il gas oltre l'hover decolla"
        );
        let level = b.snap(5000).air.expect("in volo");
        assert!(level.alt_m > 3.0, "sale: {}", level.alt_m);
        assert!(
            level.roll.abs() < 0.02 && level.pitch.abs() < 0.02,
            "in piano"
        );
        // Rollio a destra a fondo corsa: assetto, velocità e motori vengono dal corpo.
        pilot(&mut b, 5100, 9000, [0, 1000, 500, 0]);
        let air = b.snap(9000).air.expect("in volo");
        assert!(
            (air.roll.to_degrees() - 30.0).abs() < 1.0,
            "{}",
            air.roll.to_degrees()
        );
        assert!(
            air.ve > 1.0 && air.vn.abs() < 0.5,
            "deriva a est: {} {}",
            air.ve,
            air.vn
        );
        let gps = b.snap(9000).gps;
        match flight::global_position_int(&air, 0, &gps) {
            mavlink::dialects::ardupilotmega::MavMessage::GLOBAL_POSITION_INT(g) => {
                assert_eq!(g.relative_alt, (air.alt_m * 1000.0).round() as i32);
                assert!(g.vy > 100, "vy {}", g.vy);
            }
            other => panic!("non è GLOBAL_POSITION_INT: {other:?}"),
        }
        assert!(
            air.motors.iter().all(|&m| m > 1100),
            "motori in spinta: {:?}",
            air.motors
        );
        // Beccheggio in avanti (levetta avanti = x positivo): naso giù, verso nord.
        pilot(&mut b, 9100, 12_000, [1000, 0, 500, 0]);
        let air = b.snap(12_000).air.expect("in volo");
        assert!(air.pitch < -0.4, "naso giù: {}", air.pitch);
        assert!(air.vn > 1.0, "{}", air.vn);
    }

    #[test]
    fn takeoff_with_the_sticks_needs_more_than_hover_and_stays_armed_after_landing() {
        let mut b = sticks_board();
        armed_on_the_pad(&mut b);
        // La metà corsa regge il peso, non lo solleva.
        pilot(&mut b, 600, 3000, [0, 0, 500, 0]);
        assert!(!b.c.view().flying && !b.c.air.sticks());
        assert_eq!(b.alt(3000), 0.0);
        pilot(&mut b, 3100, 6000, [0, 0, 650, 0]);
        assert!(b.c.view().flying && b.c.air.sticks());
        assert!(b.alt(6000) > 0.5, "{}", b.alt(6000));
        // Gas a zero: cade, atterra e il rilevatore posa il drone, ma resta armato.
        pilot(&mut b, 6100, 20_000, [0, 0, 0, 0]);
        assert!(!b.c.view().flying && !b.c.air.airborne(), "a terra");
        assert!(b.armed(), "in Stabilize l'atterraggio non disarma");
        assert_eq!(b.look().1, STANDBY);
        // Il disarmo automatico (`DISARM_DELAY`) lo fa dopo.
        pilot(&mut b, 20_100, 40_000, [0, 0, 0, 0]);
        assert!(!b.armed());
        // Un secondo decollo ricomincia da terra.
        b.c.set_armed(true);
        pilot(&mut b, 40_100, 40_600, [0, 0, 0, 0]);
        pilot(&mut b, 40_700, 44_000, [0, 0, 800, 0]);
        assert!(b.c.air.sticks() && b.alt(44_000) > 1.0);
    }

    /// Task 26a, rilievo m1: il volo con le levette è l'ambiente dell'addestramento e sta
    /// dopo un riavvio della scheda, che riparte disarmata e a terra; spento, resta spento.
    #[test]
    fn the_sticks_flight_survives_a_reboot() {
        let mut b = sticks_board();
        armed_on_the_pad(&mut b);
        pilot(&mut b, 600, 5000, [0, 0, 800, 0]);
        assert!(b.c.air.sticks());
        b.c = b.c.rebooted(b.at(5_100));
        assert!(b.c.sticks_flight() && !b.armed() && !b.c.air.airborne());
        // Dopo il riavvio il gas oltre l'hover decolla ancora con le levette.
        b.c.set_armed(true);
        pilot(&mut b, 5_200, 5_700, [0, 0, 0, 0]);
        pilot(&mut b, 5_800, 10_000, [0, 0, 800, 0]);
        assert!(b.c.air.sticks() && b.alt(10_000) > 1.0, "{}", b.alt(10_000));
        // Spento prima del riavvio, resta spento: ogni decollo è del copione.
        b.c.set_sticks_flight(false);
        b.c = b.c.rebooted(b.at(10_100));
        assert!(!b.c.sticks_flight());
    }

    /// Task 28, rilievo del revisore: spento il volo con le levette a mezz'aria (la vista di
    /// addestramento lasciata con il drone in volo) il corpo non resta alle levette senza
    /// averne il permesso: frena e resta alla quota, come per un modo che le levette non
    /// guidano, e riaccese le levette riprendono dallo stato del copione. Il pannello
    /// «Volo finto» resta quello di prima: «Decolla» è la rotta fissa, «Atterra» il ritorno.
    #[test]
    fn leaving_the_sticks_flight_in_the_air_brakes_and_holds_the_altitude() {
        let mut b = sticks_board();
        armed_on_the_pad(&mut b);
        pilot(&mut b, 600, 8000, [0, 0, 700, 0]);
        pilot(&mut b, 8100, 12_000, [800, 0, 500, 0]);
        let moving = b.snap(12_000).air.expect("in volo");
        assert!(b.c.air.sticks() && moving.vn > 1.0, "{}", moving.vn);
        b.c.set_sticks_flight(false);
        // Le levette spinte a fondo non contano più: il drone frena e resta in quota.
        pilot(&mut b, 12_100, 30_000, [1000, 1000, 1000, 0]);
        assert!(!b.c.air.sticks(), "guida il copione");
        let held = b.snap(30_000).air.expect("ancora in volo");
        assert!(
            held.vn.abs() < 0.3 && held.ve.abs() < 0.3,
            "fermo: {} {}",
            held.vn,
            held.ve
        );
        // In quota: poco più di dove frena (il gas a 700 saliva), e ferma anche in verticale.
        assert!(
            (held.alt_m - moving.alt_m).abs() < 10.0,
            "quota: {} contro {}",
            held.alt_m,
            moving.alt_m
        );
        assert_eq!(b.alt(29_000), held.alt_m, "ferma in verticale");
        // Le levette riaccese riprendono dallo stato del copione, senza salti.
        b.c.set_sticks_flight(true);
        pilot(&mut b, 30_100, 30_300, [0, 0, 500, 0]);
        assert!(b.c.air.sticks(), "le levette riprendono");
        let back = b.snap(30_300).air.expect("in volo");
        assert!((back.alt_m - held.alt_m).abs() < 1.0);
        // A terra spegnerle non cambia niente.
        let mut ground = sticks_board();
        armed_on_the_pad(&mut ground);
        ground.c.set_sticks_flight(false);
        ground.step(700);
        assert!(!ground.c.air.airborne());
    }

    /// I pulsanti «Decolla» e «Atterra» del pannello «Volo finto» (`fly`) con il volo con le
    /// levette e il mondo accesi, come con la vista di addestramento a schermo: il decollo è
    /// la rotta fissa (non delle levette), e «Atterra» dà il ritorno a casa.
    #[test]
    fn the_fake_panel_take_off_and_land_work_with_the_sticks_flight_on() {
        let mut b = sticks_board();
        b.c.set_world(Some(World {
            solids: Vec::new(),
            bound_half: 20.0,
        }));
        b.fly(true, 0);
        b.run(100, 10_000);
        assert!(!b.c.air.sticks() && b.c.view().flying);
        assert!((b.alt(10_000) - 25.0).abs() < 0.1, "{}", b.alt(10_000));
        b.run(10_100, 60_000);
        b.fly(false, 60_000);
        assert_eq!(b.look().0, RTL);
        assert!(!b.c.air.sticks());
    }

    #[test]
    fn the_scripted_flight_and_the_sticks_never_drive_together() {
        // Con le levette abilitate, un decollo di `fly(true)` (Loiter) è del copione e le
        // levette non lo cambiano.
        let run = |roll: i16| {
            let mut b = sticks_board();
            b.fly(true, 0);
            for ms in (100..=20_000).step_by(100) {
                let now = b.at(ms);
                b.c.on_manual(GCS, &mc(0, roll, 500, 0), &b.p, now);
                b.step(ms);
            }
            assert!(!b.c.air.sticks(), "il copione guida");
            b.snap(20_000).air.expect("in volo")
        };
        let (calm, pushed) = (run(0), run(1000));
        assert_eq!(
            (calm.north_m, calm.east_m, calm.alt_m, calm.roll),
            (pushed.north_m, pushed.east_m, pushed.alt_m, pushed.roll)
        );
        // Un volo delle levette che passa a RTL torna al copione, dal punto dove è, e da lì
        // le levette non contano più.
        let run = |roll: i16| {
            let mut b = sticks_board();
            armed_on_the_pad(&mut b);
            pilot(&mut b, 600, 8000, [0, 0, 700, 0]);
            assert!(b.c.air.sticks());
            b.c.set_mode(RTL);
            pilot(&mut b, 8100, 8100, [0, roll, 700, 0]);
            assert!(!b.c.air.sticks(), "dopo RTL guida il copione");
            pilot(&mut b, 8200, 20_000, [0, roll, 700, 0]);
            b.snap(20_000).air.expect("in volo")
        };
        let (calm, pushed) = (run(0), run(1000));
        assert_eq!(
            (calm.north_m, calm.east_m, calm.alt_m, calm.roll),
            (pushed.north_m, pushed.east_m, pushed.alt_m, pushed.roll)
        );
        // Un modo che le levette non conoscono (Acro, Guided, Auto...) ferma il drone sul
        // punto: da lì guida il copione.
        for mode in [ACRO, GUIDED] {
            let mut b = sticks_board();
            armed_on_the_pad(&mut b);
            pilot(&mut b, 600, 6000, [0, 0, 700, 0]);
            b.c.set_mode(mode);
            pilot(&mut b, 6100, 6200, [0, 0, 500, 0]);
            assert!(!b.c.air.sticks(), "modo {mode}");
        }
        // Stabilize, AltHold e Loiter invece si danno il cambio senza il copione (task 26b):
        // il corpo non frena da solo e le levette contano in ognuno.
        let run = |roll: i16| {
            let mut b = sticks_board();
            armed_on_the_pad(&mut b);
            pilot(&mut b, 600, 6000, [0, 0, 700, 0]);
            let mut from = 6100;
            for mode in [ALT_HOLD, LOITER, STABILIZE, LOITER, ALT_HOLD] {
                b.c.set_mode(mode);
                pilot(&mut b, from, from + 1500, [0, roll, 500, 0]);
                assert!(b.c.air.sticks(), "modo {mode}: guidano le levette");
                assert_eq!(b.look().0, mode);
                from += 1600;
            }
            b.snap(from).air.expect("in volo")
        };
        let (calm, pushed) = (run(0), run(1000));
        assert!(
            pushed.east_m > calm.east_m + 5.0 && pushed.ve > calm.ve + 1.0,
            "le levette contano: {} m, {} m/s",
            pushed.east_m - calm.east_m,
            pushed.ve - calm.ve
        );
        // Senza il gancio il decollo con il gas in Stabilize è del copione, come prima.
        let mut b = Board::aligned();
        armed_on_the_pad(&mut b);
        pilot(&mut b, 600, 3000, [0, 0, 900, 0]);
        assert!(b.c.view().flying && !b.c.air.sticks() && b.c.air.outbound());
    }

    /// AltHold da terra e Loiter: armata a terra con il gas nella banda morta, in AltHold.
    fn althold_pad(b: &mut Board) {
        b.c.set_mode(ALT_HOLD);
        b.c.set_armed(true);
        pilot(b, 0, 1500, [0, 0, 500, 0]);
        assert!(!b.c.view().flying && !b.c.air.airborne());
    }

    /// Task 26b: da terra con le levette in AltHold. Nella banda morta non decolla; il gas
    /// oltre la banda, con i motori avviati, decolla e sale; a metà corsa tiene la quota
    /// anche passando a Loiter; con il gas giù atterra, il rilevatore posa il drone (resta
    /// armato) e il decollo successivo ricomincia da terra.
    #[test]
    fn althold_and_loiter_fly_from_the_pad_to_the_pad_with_the_sticks() {
        let mut b = sticks_board();
        althold_pad(&mut b);
        pilot(&mut b, 1600, 3000, [0, 0, 500, 0]);
        assert!(!b.c.view().flying && !b.c.air.sticks());
        assert_eq!(b.alt(3000), 0.0);
        pilot(&mut b, 3100, 8000, [0, 0, 1000, 0]);
        assert!(b.c.view().flying && b.c.air.sticks());
        assert!(b.alt(8000) > 6.0, "sale: {}", b.alt(8000));
        // A metà corsa tiene la quota (in AltHold e in Loiter, con le levette alla guida).
        pilot(&mut b, 8100, 12_000, [0, 0, 500, 0]);
        let held = b.alt(12_000);
        pilot(&mut b, 12_100, 14_000, [0, 0, 500, 0]);
        assert!(
            (b.alt(14_000) - held).abs() < 0.05,
            "{held} {}",
            b.alt(14_000)
        );
        b.c.set_mode(LOITER);
        pilot(&mut b, 14_100, 18_000, [0, 0, 500, 0]);
        assert!(b.c.air.sticks() && b.look().0 == LOITER);
        assert!(
            (b.alt(18_000) - held).abs() < 0.1,
            "{held} {}",
            b.alt(18_000)
        );
        // Con il gas giù atterra; a terra il gas torna a metà.
        b.c.set_mode(ALT_HOLD);
        let mut landed_at = None;
        for ms in (18_100..=40_000).step_by(100) {
            let z = if landed_at.is_some() { 500 } else { 0 };
            pilot(&mut b, ms, ms, [0, 0, z, 0]);
            if landed_at.is_none() && !b.c.view().flying {
                landed_at = Some(ms);
            }
        }
        assert!(landed_at.is_some_and(|ms| ms < 30_000), "{landed_at:?}");
        assert!(!b.c.air.airborne() && b.armed(), "a terra, armata");
        assert_eq!(b.alt(40_000), 0.0);
        // Il decollo successivo ricomincia da terra.
        pilot(&mut b, 40_100, 44_000, [0, 0, 1000, 0]);
        assert!(b.c.air.sticks() && b.alt(44_000) > 1.0, "{}", b.alt(44_000));
    }

    /// Appena armata la scheda avvia i motori (`MOT_SPOOL_TIME`): il decollo con la
    /// salita chiesta subito aspetta THROTTLE_UNLIMITED (`takeoff.triggered_ms`); con la
    /// levetta sotto la banda i motori restano al minimo di terra e l'attesa riparte.
    #[test]
    fn the_althold_takeoff_waits_for_the_motors_to_spool_up() {
        let mut b = sticks_board();
        b.c.set_mode(ALT_HOLD);
        b.c.set_armed(true);
        pilot(&mut b, 0, 500, [0, 0, 1000, 0]);
        assert!(!b.c.view().flying, "i motori si avviano ancora");
        pilot(&mut b, 600, 1000, [0, 0, 1000, 0]);
        assert!(b.c.view().flying && b.c.air.sticks());
        // Con il gas giù l'avvio non parte: dopo un attimo di gas su il decollo aspetta.
        let mut b = sticks_board();
        b.c.set_mode(ALT_HOLD);
        b.c.set_armed(true);
        pilot(&mut b, 0, 3000, [0, 0, 0, 0]);
        pilot(&mut b, 3100, 3500, [0, 0, 1000, 0]);
        assert!(!b.c.view().flying);
        pilot(&mut b, 3600, 4500, [0, 0, 1000, 0]);
        assert!(b.c.view().flying);
    }

    /// I decolli dei ganci e di NAV_TAKEOFF restano la rotta fissa anche in AltHold e
    /// Loiter con le levette (la scheda sale alla quota chiesta, il moto con le levette non
    /// la conosce), e le levette non la cambiano.
    #[test]
    fn the_hook_takeoffs_in_althold_stay_scripted() {
        let mut b = sticks_board();
        b.c.set_mode(ALT_HOLD);
        b.c.set_armed(true);
        pilot(&mut b, 0, 500, [0, 0, 500, 0]);
        b.c.set_flying(true);
        pilot(&mut b, 600, 5000, [0, 1000, 500, 0]);
        assert!(b.c.view().flying && b.c.air.outbound() && !b.c.air.sticks());
    }

    /// Loiter vuole la posizione come la scheda (`requires_position`, mode.cpp): senza
    /// posizione il passaggio a Loiter si rifiuta e AltHold, che non la vuole, resta con le
    /// levette; in Loiter la posizione che se ne va fa scattare il failsafe dell'EKF, che
    /// passa a Land (`FS_EKF_ACTION`), cioè al copione.
    #[test]
    fn loiter_needs_a_position_like_the_board() {
        let fly_up = || {
            let mut b = sticks_board();
            althold_pad(&mut b);
            pilot(&mut b, 1600, 6000, [0, 0, 1000, 0]);
            pilot(&mut b, 6100, 9000, [0, 0, 500, 0]);
            assert!(b.c.air.sticks() && b.alt(9000) > 4.0);
            b
        };
        // Con la posizione, il passaggio a Loiter è accettato e le levette restano.
        let mut b = fly_up();
        let r = b.c.on_command(&set_mode(5), &b.p, b.at(9_100));
        assert_eq!(result(&r), MavResult::MAV_RESULT_ACCEPTED);
        pilot(&mut b, 9_200, 10_000, [0, 0, 500, 0]);
        assert!(b.c.air.sticks() && b.look().0 == LOITER);
        // Il GPS se ne va: il drone resta in Loiter alle levette finché l'EKF non perde la
        // posizione e per un secondo ancora, poi il failsafe lo manda in Land (copione).
        b.c.set_gps_lost(true);
        let mut at = None;
        for ms in (10_100..=40_000).step_by(100) {
            pilot(&mut b, ms, ms, [0, 0, 500, 0]);
            if b.look().0 == LAND {
                at = Some(ms);
                break;
            }
            assert!(b.c.air.sticks() && b.look().0 == LOITER, "a {ms} ms");
        }
        assert!(at.is_some(), "il failsafe porta a Land");
        assert!(
            b.texts()
                .contains(&said(CRITICAL, "EKF Failsafe: changed to Land Mode")),
            "il testo della scheda"
        );
        pilot(
            &mut b,
            at.unwrap_or(0) + 100,
            at.unwrap_or(0) + 200,
            [0, 0, 500, 0],
        );
        assert!(!b.c.air.sticks(), "in Land guida il copione");
        // In AltHold la stessa perdita non cambia il modo (non vuole la posizione) e le
        // levette restano; il passaggio a Loiter senza posizione è rifiutato.
        let mut b = fly_up();
        b.c.set_gps_lost(true);
        pilot(&mut b, 9_100, 25_000, [0, 0, 500, 0]);
        assert_eq!(b.look().0, ALT_HOLD);
        assert!(b.c.air.sticks());
        let r = b.c.on_command(&set_mode(5), &b.p, b.at(25_100));
        assert_eq!(result(&r), MavResult::MAV_RESULT_FAILED);
        assert_eq!(
            texts(&r),
            ["Mode change to Loiter failed: requires position"]
        );
        assert!(b.c.air.sticks() && b.look().0 == ALT_HOLD);
    }

    // Terra, urto, piazzola e ritardo del collegamento (task 26c).

    /// Armata in AltHold a terra con le levette in volo, poi salita: a `ms` 8000 il drone è
    /// in aria con le levette alla guida.
    fn up_in_althold() -> Board {
        let mut b = sticks_board();
        althold_pad(&mut b);
        pilot(&mut b, 1600, 8000, [0, 0, 1000, 0]);
        pilot(&mut b, 8100, 9000, [0, 0, 500, 0]);
        assert!(b.c.air.sticks() && b.alt(9000) > 4.0);
        b
    }

    /// Un RTL o un Land dato per sbaglio e poi AltHold o Loiter: le levette riprendono dalla
    /// posizione, dalla velocità e dall'assetto che il copione ha in quel momento, senza
    /// passare da terra (la scheda fa riprendere i comandi subito); e il drone risponde.
    #[test]
    fn the_sticks_take_over_from_rtl_and_land() {
        // GUIDED è una sosta (`hold`: il Land del copione senza fine), gli altri RTL e Land.
        for (script, back) in [
            (RTL, ALT_HOLD),
            (RTL, LOITER),
            (RTL, STABILIZE),
            (LAND, ALT_HOLD),
            (LAND, LOITER),
            (LAND, STABILIZE),
            (GUIDED, ALT_HOLD),
            (GUIDED, LOITER),
            (GUIDED, STABILIZE),
        ] {
            let mut b = up_in_althold();
            // Un poco di deriva, poi il copione.
            pilot(&mut b, 9100, 11_000, [0, 1000, 500, 0]);
            b.c.set_mode(script);
            pilot(&mut b, 11_100, 13_000, [0, 0, 500, 0]);
            assert!(!b.c.air.sticks(), "{script}: guida il copione");
            let before = b.snap(13_000).air.expect("in volo");
            assert!(before.alt_m > 1.0, "{script}: ancora in aria");
            // Il modo con le levette: riprendono alla guida, senza salti.
            b.c.set_mode(back);
            b.step(13_000);
            assert!(b.c.air.sticks(), "{script} poi {back}: guidano le levette");
            let after = b.snap(13_000).air.expect("in volo");
            assert!(
                (after.north_m - before.north_m).abs() < 0.05
                    && (after.east_m - before.east_m).abs() < 0.05
                    && (after.alt_m - before.alt_m).abs() < 0.05,
                "{script} poi {back}: stessa posizione {before:?} {after:?}"
            );
            let (vb, va) = (
                [before.vn, before.ve, before.vd],
                [after.vn, after.ve, after.vd],
            );
            assert!(
                vb.iter().zip(va).all(|(b, a)| (a - b).abs() < 0.05),
                "{script} poi {back}: stessa velocità {vb:?} {va:?}"
            );
            // Subito dopo il cambio l'assetto è quello del copione (poi le levette a zero lo
            // raddrizzano, com'è giusto).
            assert!(
                (after.roll - before.roll).abs() < 0.02
                    && (after.pitch - before.pitch).abs() < 0.02,
                "{script} poi {back}: assetto {} {} contro {} {}",
                after.roll,
                after.pitch,
                before.roll,
                before.pitch
            );
            // Nei primi 0,5 s niente salti: la quota segue il moto che c'era, a velocità `vd`
            // più l'accelerazione che il copione ha in quel punto, che non supera
            // `PATH_ACCEL_MSS` (2,5 m/s²). Fuori dalla quota di prima di `½·2,5·t²` (0,31 m a
            // 0,5 s) più i 5 cm di tolleranza della ripresa, la spinta sarebbe sbagliata di
            // più dell'accelerazione massima del copione: la finestra cresce con t², non è
            // un 0,4 m fisso.
            for ms in (13_100..=13_500).step_by(100) {
                pilot(&mut b, ms, ms, [0, 0, 500, 0]);
                let now = b.snap(ms).air.expect("in volo");
                let t = (ms - 13_000) as f64 / 1000.0;
                let slack = 0.05 + 0.5 * 2.5 * t * t;
                assert!(
                    (now.alt_m - (before.alt_m - before.vd * t)).abs() < slack,
                    "{script} poi {back}: a {ms} ms la quota {} contro {} (±{slack})",
                    now.alt_m,
                    before.alt_m - before.vd * t
                );
            }
            // E rispondono: rollio a destra dà deriva a est, mai da terra.
            let east = b.snap(13_500).air.expect("in volo").east_m;
            let mut lowest = after.alt_m;
            for ms in (13_600..=19_000).step_by(100) {
                pilot(&mut b, ms, ms, [0, 1000, 500, 0]);
                lowest = lowest.min(b.alt(ms));
                assert!(b.c.view().flying, "{script} poi {back}: a {ms} ms in volo");
            }
            let end = b.snap(19_000).air.expect("in volo");
            assert!(
                end.east_m > east + 3.0 && end.ve > 1.0,
                "{script} poi {back}: le levette contano: {} m, {} m/s",
                end.east_m - east,
                end.ve
            );
            assert!(
                lowest > 0.5,
                "{script} poi {back}: non passa da terra ({lowest})"
            );
            assert_eq!(b.look().0, back);
        }
    }

    /// Il copione resta il copione dove le levette non lo riprendono: senza il volo con le
    /// levette acceso, e dopo un RTL con un modo che le levette non conoscono.
    #[test]
    fn the_script_keeps_the_flight_when_the_sticks_do_not_take_over() {
        // Senza il volo con le levette acceso, RTL e poi AltHold restano del copione.
        let mut b = Board::aligned();
        b.fly(true, 0);
        b.run(100, 20_000);
        b.c.set_mode(RTL);
        b.run(20_100, 21_000);
        b.c.set_mode(ALT_HOLD);
        b.run(21_100, 22_000);
        assert!(!b.c.air.sticks() && b.c.air.airborne());
        // Un modo che le levette non conoscono dopo un RTL non le riprende.
        let mut b = up_in_althold();
        b.c.set_mode(RTL);
        pilot(&mut b, 9100, 11_000, [0, 0, 500, 0]);
        b.c.set_mode(GUIDED);
        pilot(&mut b, 11_100, 12_000, [0, 0, 500, 0]);
        assert!(!b.c.air.sticks());
    }

    /// Il ritardo del collegamento (`CopterModel::set_link_delay`): un MANUAL_CONTROL
    /// agisce non prima del ritardo, nell'ordine in cui è arrivato, in tempo virtuale; con
    /// il ritardo a zero agisce subito.
    #[test]
    fn the_link_delay_holds_back_manual_control() {
        let mut b = Board::aligned();
        b.c.set_link_delay(ms(120));
        b.step(0);
        assert!(!b.c.has_timers(&b.p) || b.c.next_due().is_none());
        let t0 = b.t0;
        let t = |n: u64| t0 + ms(n);
        b.c.on_manual(GCS, &mc(0, 0, 500, 0), &b.p, t(1000));
        b.c.on_manual(GCS, &mc(0, 0, 800, 0), &b.p, t(1050));
        assert_eq!(b.c.view().channels, [0; 4], "ancora niente");
        assert!(!b.c.view().rc_seen);
        assert!(b.c.has_timers(&b.p));
        assert_eq!(b.c.next_due(), Some(t(1120)));
        b.step(1119);
        assert!(!b.c.view().rc_seen, "a 119 ms non è ancora arrivato");
        b.step(1120);
        let first = b.c.view().channels;
        assert!(b.c.view().rc_seen && first[2] > 1400, "{first:?}");
        b.step(1169);
        assert_eq!(b.c.view().channels, first, "il secondo arriva dopo");
        assert_eq!(b.c.next_due(), Some(t(1170)));
        b.step(1170);
        assert!(b.c.view().channels[2] > first[2] + 200);
        assert!(b.c.next_due().is_none());
        // Un passo grande li tratta tutti, ognuno al suo istante: il tempo del primo non
        // si perde.
        let mut b = Board::aligned();
        b.c.set_link_delay(ms(120));
        b.step(0);
        let t0 = b.t0;
        let t = |n: u64| t0 + ms(n);
        b.c.on_manual(GCS, &mc(0, 0, 500, 0), &b.p, t(1000));
        b.step(5000);
        assert!(b.c.view().rc_seen && b.c.next_due().is_none());
        // Senza ritardo agisce subito.
        let mut b = Board::aligned();
        b.step(0);
        b.c.on_manual(GCS, &mc(0, 0, 500, 0), &b.p, b.at(1000));
        assert!(b.c.view().rc_seen && b.c.next_due().is_none());
    }

    /// Il ritardo cambiato a runtime non inverte mai l'ordine: un messaggio nuovo sta dietro
    /// quelli ancora in coda, anche con il ritardo ridotto o portato a zero, e agisce non
    /// prima di loro.
    #[test]
    fn the_link_delay_changed_at_runtime_keeps_the_order() {
        for new_delay in [0, 120] {
            let mut b = Board::aligned();
            b.c.set_link_delay(ms(400));
            b.step(0);
            b.c.on_manual(GCS, &mc(0, 0, 500, 0), &b.p, b.at(1000));
            b.c.set_link_delay(ms(new_delay));
            b.c.on_manual(GCS, &mc(0, 0, 800, 0), &b.p, b.at(1050));
            b.step(1300);
            assert!(
                !b.c.view().rc_seen,
                "{new_delay}: niente prima del più vecchio"
            );
            assert_eq!(b.c.next_due(), Some(b.at(1400)));
            b.step(1500);
            // Il secondo agisce al più presto a 1400, dopo il primo: l'ultimo contatto con la
            // GCS è a 1400 e il tempo non è mai tornato indietro (a 1170 con la coda vecchia).
            assert_eq!(b.c.last_gcs, Some(b.at(1400)), "{new_delay}: ordine");
            assert!(
                b.c.view().channels[2] > 1700,
                "{new_delay}: l'ultimo vince: {:?}",
                b.c.view().channels
            );
            assert!(b.c.next_due().is_none());
        }
    }

    /// Il ritardo del collegamento è del collegamento e non della scheda: resta dopo un
    /// riavvio, e i messaggi in attesa si perdono con la scheda.
    #[test]
    fn the_link_delay_survives_a_reboot_and_its_queue_does_not() {
        let mut b = Board::aligned();
        b.c.set_link_delay(ms(120));
        b.step(0);
        b.c.on_manual(GCS, &mc(0, 0, 500, 0), &b.p, b.at(1000));
        assert!(b.c.next_due().is_some());
        b.c = b.c.rebooted(b.at(1050));
        assert!(b.c.next_due().is_none(), "il messaggio si è perso");
        assert_eq!(b.c.link_delay(), ms(120));
        b.step(1060);
        b.c.on_manual(GCS, &mc(0, 0, 500, 0), &b.p, b.at(1100));
        assert!(!b.c.view().rc_seen, "dopo il riavvio ritarda ancora");
    }

    /// Il ritardo del collegamento ritarda anche il volo: con le levette un rollio a fondo
    /// comincia 120 ms dopo.
    #[test]
    fn the_link_delay_delays_the_flight() {
        let east = |delay: u64| {
            let mut b = sticks_board();
            b.c.set_link_delay(ms(delay));
            althold_pad(&mut b);
            pilot(&mut b, 1600, 6000, [0, 0, 1000, 0]);
            pilot(&mut b, 6100, 8000, [0, 0, 500, 0]);
            for t in (8100..=9300).step_by(20) {
                let now = b.at(t);
                b.c.on_manual(GCS, &mc(0, 1000, 500, 0), &b.p, now);
                b.step(t);
            }
            b.snap(9300).air.expect("in volo").east_m
        };
        let (prompt, late) = (east(0), east(400));
        assert!(prompt > late + 0.3, "{prompt} m contro {late} m");
    }

    /// Un mondo con un paletto alto a 8 m a nord: il drone in AltHold lo urta e si ferma,
    /// cade a terra con i motori al minimo e resta armato. La scheda ha `crash_check`
    /// (`ArduCopter/crash_check.cpp`, riletto su master): disarma dopo 2 s con l'assetto a
    /// più di 15° di inclinazione e l'errore d'assetto a più di 30°, e il corpo rigido del
    /// finto cade in piano, quindi il finto non disarma e non dice niente.
    #[test]
    fn a_pole_stops_the_flight_and_the_board_stays_armed_and_silent() {
        use crate::training::{Solid, World, P3};
        let mut b = up_in_althold();
        b.c.set_world(Some(World {
            solids: vec![Solid::Pole {
                at: P3::new(8.0, 0.0, 0.0),
                radius: 0.15,
                height: 30.0,
            }],
            bound_half: 20.0,
        }));
        let _ = b.texts();
        let mut ms = 9100;
        while b.c.air.airborne() && ms < 60_000 {
            pilot(&mut b, ms, ms, [1000, 0, 500, 0]);
            ms += 100;
        }
        assert!(ms < 60_000, "il drone atterra");
        let snap = b.snap(ms);
        let north_m = f64::from(snap.parked_e7.0 - BENCH_LAT) * 1.112e-2;
        assert!(
            north_m < 8.0 && north_m > 7.0,
            "fermo contro il paletto: {north_m} m"
        );
        assert!(b.armed(), "resta armato");
        assert!(b.texts().is_empty(), "niente testo");
    }

    /// Rimesso sulla piazzola, il finto ha la batteria piena come a un collegamento nuovo:
    /// tensione, mAh usati e percentuale; i mAh e la tensione del volo fatto non restano.
    #[test]
    fn place_on_pad_gives_back_a_full_battery() {
        let fresh = Board::aligned();
        let full = fresh.snap(0).energy;
        let mut b = sticks_board();
        armed_on_the_pad(&mut b);
        pilot(&mut b, 600, 60_000, [0, 0, 800, 0]);
        let used = b.snap(60_000).energy;
        assert!(
            used.consumed_mah > 0.0 && used.volt < full.volt,
            "consumata"
        );
        b.c.set_armed(false);
        assert!(b.c.place_on_pad());
        b.step(60_100);
        let again = b.snap(60_100).energy;
        assert_eq!(again.mv(), full.mv(), "tensione");
        assert_eq!(again.mah(), 0, "mAh usati");
        assert_eq!(again.remaining_pct(), full.remaining_pct(), "percentuale");
        assert_eq!(again.remaining_pct(), 100);
        // Armata a terra non scarica: resta piena.
        b.step(120_000);
        assert_eq!(b.snap(120_000).energy.mv(), full.mv());
    }

    /// `FakeVehicle::place_on_pad`: rimette il drone sulla piazzola (casa) solo da
    /// disarmato; armato si rifiuta e non tocca niente.
    #[test]
    fn place_on_pad_is_refused_while_armed() {
        let mut b = sticks_board();
        armed_on_the_pad(&mut b);
        pilot(&mut b, 600, 8000, [0, 1000, 700, 0]);
        let air = b.snap(8000).air.expect("in volo");
        assert!(air.east_m > 1.0);
        assert!(!b.c.place_on_pad(), "armato: rifiutato");
        let same = b.snap(8000).air.expect("in volo");
        assert_eq!((same.east_m, same.alt_m), (air.east_m, air.alt_m));
        assert!(b.c.air.airborne(), "niente è cambiato");
        // Un MANUAL_CONTROL ancora in ritardo sul collegamento non agisce dopo il ritorno.
        b.c.set_link_delay(ms(120));
        b.c.on_manual(GCS, &mc(0, 0, 500, 0), &b.p, b.at(8000));
        assert!(b.c.next_due().is_some());
        // Disarmato anche in aria: a terra su casa, la prua del banco.
        b.c.set_armed(false);
        // Un comando di volo ancora in attesa non si esegue dopo il ritorno sulla piazzola.
        b.c.fly(true);
        assert!(b.c.place_on_pad());
        assert!(b.c.fly_order.is_none() && b.c.air_orders.is_empty());
        assert!(b.c.next_due().is_none(), "niente più in coda");
        b.step(8100);
        let snap = b.snap(8100);
        assert!(snap.air.is_none() && !b.c.view().flying);
        assert_eq!(snap.parked_e7, (BENCH_LAT, BENCH_LON));
        // Si ricomincia da lì.
        b.c.set_armed(true);
        pilot(&mut b, 8200, 8700, [0, 0, 0, 0]);
        pilot(&mut b, 8800, 12_000, [0, 0, 800, 0]);
        let again = b.snap(12_000).air.expect("in volo");
        assert!(
            again.east_m.abs() < 1.0 && again.north_m.abs() < 1.0,
            "{again:?}"
        );
    }
}
