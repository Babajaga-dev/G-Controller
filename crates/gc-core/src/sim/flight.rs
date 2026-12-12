//! Il volo del veicolo finto (task 9 del piano): un volo semplice e
//! ripetibile, perché la schermata di volo si possa sviluppare e provare
//! senza la scheda. Il finto fa come la scheda, mai più gentile né più
//! veloce: dove un fatto del firmware non è verificato, il valore è una
//! costante con il nome, segnata «non verificato», ed è sulla lista del banco
//! del task 19 (passo 3). I parametri del volo che il finto serve, e che si
//! possono scrivere, li legge (`Settings::read`); un valore che non modella lo
//! dice `not_modelled`, e la parte del simulatore del riquadro «Azioni di volo» lo mostra
//! a parole, dai parametri letti dal finto.
//!
//! Qui stanno due parti:
//! - **il moto** (puro: rotta, ritorno, atterraggio, assetto, motori,
//!   batteria): funzioni dei secondi (`state`, `ReturnPlan`, `LandPlan`,
//!   `energy`), senza orologio di sistema né caso, e senza cicli: la discesa
//!   è in forma chiusa (`Descent`), finita per ogni parametro accettato;
//! - **la cellula** (`Airframe`): dove sta il drone (a terra, in andata, in
//!   un piano di ritorno, d'atterraggio o fermo), il ricevitore GPS e l'EKF
//!   (accensione, perdita, riallineamento, riavvio), con gli istanti che il
//!   modello passa. Non decide niente.
//!
//! Le decisioni (armato, modo, `system_status`, i failsafe della radio, della
//! GCS, dell'EKF e della batteria con i loro testi, il comando di volo) le
//! prende solo `CopterModel` (`sim/copter.rs`), che tiene la cellula e la
//! comanda: decollo, ritorno, Land, fermo sul punto, disarmo; e legge da lei
//! `land_complete`, i `flags` dell'EKF, la casa e la batteria.
//!
//! Il volo: `FakeVehicle::fly(true)` arma e decolla in Loiter (modo 5), e
//! ogni altro decollo del modello (la salita del joypad, NAV_TAKEOFF, il
//! gancio `set_flying`) fa lo stesso moto; sale dritto per 10 s fino a 25 m
//! (2,5 m/s, `PILOT_SPD_UP`), girando la prua verso il tratto; va dritto,
//! accelerando a 2,5 m/s² (sotto `LOIT_ACC_MAX_M`), fino a entrare tangente
//! nel giro attorno a un punto 40 m a nord del decollo (raggio 18 m, 0,28
//! rad/s, verso orario, il centro che deriva verso est di 6 m × sin(0,05 τ)).
//! `fly(false)` è un RTL (modo 6).
//!
//! I fatti del firmware, letti su ArduPilot master (la scheda ha ArduCopter
//! V4.8.0-dev) il 02/12/2026; quelli delle decisioni li applica
//! `CopterModel`:
//! - HEARTBEAT `system_status` (`GCS_MAVLINK_Copter::vehicle_system_status`):
//!   CRITICAL con un failsafe qualunque (`Copter::any_failsafe_triggered`:
//!   radio, batteria, GCS, EKF, terreno, ADSB, dead reckoning), STANDBY con
//!   `land_complete`, ACTIVE altrimenti;
//! - SYS_STATUS (`GCS::update_sensor_status_flags`, `GCS.cpp`): il bit
//!   `RC_RECEIVER` presente e abilitato da quando la scheda ha visto la radio
//!   (`has_ever_seen_rc_input`), sano senza failsafe della radio; il bit del
//!   pre-volo sano da armata; il bit `BATTERY` non sano dopo un failsafe della
//!   batteria (`has_failsafed`);
//! - failsafe della radio (`radio.cpp`, `events.cpp`): da disarmata senza
//!   radio mai vista non scatta (`set_throttle_and_failsafe`); poi, nell'ordine
//!   di `failsafe_radio_on_event`: con `land_complete` «Radio Failsafe -
//!   Disarming» e disarmo (`should_disarm_on_failsafe`); atterrando
//!   (`is_landing`: Land, il sottomodo LAND dell'RTL, `mode.h`,
//!   `mode_rtl.cpp`) con un failsafe della batteria di priorità Land o più
//!   alta «Radio + Battery Failsafe - Continuing Landing», con `FS_OPTIONS` 8
//!   (`CONTINUE_IF_LANDING`, `Copter.h`) «Radio Failsafe - Continuing
//!   Landing», e Land; altrimenti «Radio Failsafe» e l'azione di
//!   `FS_THR_ENABLE` (1 e 2 = RTL, 3 = Land, `Parameters.cpp`, `events.cpp`):
//!   RTL o, senza posizione, Land con la pausa
//!   (`set_mode_RTL_or_land_with_pause`); nello stesso modo niente cambia. Tutti
//!   WARNING; alla fine «Radio Failsafe Cleared», WARNING, e il modo resta
//!   (`failsafe_radio_off_event`). `FS_OPTIONS` 16 è
//!   `GCS_CONTINUE_IF_PILOT_CONTROL`: tocca solo il failsafe della GCS;
//! - failsafe dell'EKF (`ekf_check.cpp`, 10 Hz): spento con `FS_EKF_THRESH`
//!   ≤ 0; parte quando l'EKF ha l'origine e un controllo è già passato; dopo
//!   `EKF_CHECK_ITERATIONS_MAX` = 10 giri senza posizione
//!   (`ekf_has_absolute_position`: da armata `HORIZ_POS_ABS` e non
//!   `CONST_POS_MODE`, da disarmata `HORIZ_POS_ABS` o `PRED_HORIZ_POS_ABS`;
//!   `system.cpp`) «EKF variance: position lost» (CRITICAL, al più ogni 30 s)
//!   e il failsafe (heartbeat CRITICAL); da disarmata finisce lì
//!   (`failsafe_ekf_event` torna prima di accendere l'avviso); da armata, con
//!   `FS_EKF_ACTION` 1 e un modo che vuole la posizione (Loiter, RTL; Land
//!   no, `mode.h`) o 3, Land con la pausa e «EKF Failsafe: changed to Land
//!   Mode», altrimenti «EKF Failsafe»; al ritorno, dopo 10 giri buoni, «EKF
//!   Failsafe Cleared» solo se l'avviso era acceso (cioè il failsafe era nato
//!   da armata), e il modo resta (tutti CRITICAL). La sola varianza della
//!   bussola oltre la soglia non basta (`ekf_over_threshold` vuole due voci):
//!   `set_ekf_variance` non fa scattare niente;
//! - failsafe della batteria (`AP_BattMonitor::check_failsafes`, che gira
//!   solo da armata, e `AP_BattMonitor_Backend::update_failsafes`, chiamata
//!   solo da lì): il conto sotto `BATT_LOW_VOLT` (> 0) parte e si azzera solo
//!   da armata, e da disarmata resta com'era; dopo più di `BATT_LOW_TIMER` s
//!   (0 = spento) «Battery 1 is low N.NNV used N mAh» (WARNING), il failsafe
//!   acceso fino al riavvio, poi `Copter::handle_battery_failsafe` con
//!   l'azione `BATT_FS_LOW_ACT` (`FailsafeAction`, `Copter.h`: 0 nessuna, 1
//!   Land, 2 RTL): con `land_complete` e un'azione «Battery Failsafe -
//!   Disarming» e disarmo; atterrando con `FS_OPTIONS` 8 «Battery Failsafe -
//!   Continuing Landing» e Land; altrimenti «Battery Failsafe» (anche con 0)
//!   e l'azione;
//! - carica rimasta (`capacity_remaining_pct`): 100 × (capacità − usati) /
//!   capacità, scritta in un `uint8_t`: troncata; non nota (−1) con
//!   `BATT_CAPACITY` ≤ 10; i mAh usati partono da 0 a ogni accensione;
//! - RTL (`mode_rtl.cpp`): ferma, sale al ritorno calcolato da
//!   `compute_return_target` (almeno `RTL_ALT_M`, al più `RTL_CONE_SLOPE` ×
//!   distanza se la pendenza è almeno 0,5, mai sotto la quota attuale più
//!   `RTL_CLIMB_MIN_M` né sotto `RTL_ALT_MIN_M` = 0,3 m, `config.h`) a
//!   `WP_SPD_UP`, torna a `RTL_SPEED_MS` (0 → `WP_SPD`), resta
//!   `RTL_LOIT_TIME` ms, poi con `RTL_ALT_FINAL_M` 0 atterra (`build_path`,
//!   `advance_state`);
//! - discesa del Land (`Mode::land_run_vertical_control`, `ModeLand::init`,
//!   la stessa con e senza GPS: `gps_run`, `nogps_run`): al più
//!   `LAND_SPD_HIGH_MS` o, con 0, la discesa di `wp_nav` (`WP_SPD_DN`), mai
//!   meno di `LAND_SPD_MS`, con un `sqrt_controller` (`AP_Math/control.cpp`)
//!   verso `LAND_ALT_LOW_M` (almeno 1 m) con il guadagno `PSC_D_POS_P` e
//!   l'accelerazione verticale `WP_ACC_Z`; senza GPS rollio e beccheggio a
//!   zero (`nogps_run`); Land con la pausa: 4 s fermo (`LAND_WITH_DELAY_MS`,
//!   `config.h`); disarmo con `land_complete`, che il rilevatore dà dopo
//!   almeno `LAND_DETECTOR_TRIGGER_SEC` = 1 s;
//! - EKF all'accensione (`calcGpsGoodToAlign`, `AP_NavEKF3_VehicleStatus.cpp`):
//!   il GPS serve all'EKF dopo 10 s continui di controlli superati; fino ad
//!   allora `AID_NONE`, circa 165, latitudine e longitudine 0 (nessuna
//!   origine); la casa si fissa appena l'EKF dà la posizione
//!   (`update_home_from_EKF`, `commands.cpp`);
//! - GPS perso: `gps_lost_flags` (i bit verificati, i tempi no), con le
//!   fonti nel suo commento; latitudine e longitudine all'ultimo punto
//!   (`NavEKF3_core::getLLH`), con il GPS di nuovo usabile in `AID_NONE`
//!   quella del GPS; il dead reckoning (`FS_DR_ENABLE`) non scatta mai su
//!   questa scheda: `dead_reckoning` vuole `doingWindRelNav`, che senza
//!   tubo di Pitot e con `EK3_DRAG_BCOEF` 0 è falso (`updateFilterStatus`,
//!   `AP_NavEKF3_Control.cpp`).
//!
//! Non verificati (costanti con il nome; lista del banco del task 19):
//! `COLD_FIX_S` (fix dopo l'accensione), `GPS_REALIGN_S` (GPS di nuovo usato
//! dopo una perdita lunga), `GPS_HOLD_S` e `GPS_NONE_S` (i tempi dei
//! `flags` dopo la perdita), che `RC_FS_TIMEOUT` sia il tempo di
//! `rc().get_fs_timeout_ms()`, che `BATT_FS_VOLTSRC` 0 sia la tensione
//! misurata, le varianze di EKF_STATUS_REPORT durante e dopo una perdita
//! del GPS (il finto le tiene ferme), quando dopo l'accensione la casa si
//! fissa (il finto: al 831).
//!
//! Semplificazioni, ognuna con il suo lato rispetto alla scheda e quello che
//! nasconde:
//! - decollo all'istante dell'armo, senza avvio dei motori né
//!   `TKOFF_SLEW_TIME` (2 s): **più veloce** di un paio di secondi;
//!   nasconde l'attesa a terra da armati;
//! - la rotta dell'andata è fissa (2,5 m/s in salita, 5,4 m/s al più, 2,5
//!   m/s², circa 20° di inclinazione al più): con `PILOT_SPD_UP`,
//!   `LOIT_SPEED_MS`, `LOIT_ACC_MAX_M` o `ATC_ANGLE_MAX` più bassi sarebbe
//!   più veloce della scheda, e `not_modelled` lo dice;
//! - si arma con i suoi testi «PreArm» che dicono il contrario: **più
//!   gentile**, la scheda vera rifiuterebbe; da armato i testi non partono e
//!   SYS_STATUS dice il pre-volo sano, come la scheda armata. Senza la
//!   posizione dell'EKF o con un failsafe acceso il finto rifiuta il volo,
//!   ma senza il testo del rifiuto (non verificato quale);
//! - la radio: `fly(true)` accende una ricevente sana (il modello la vede,
//!   il bit `RC_RECEIVER` compare, e ogni giro è un ingresso nuovo finché
//!   `set_failsafe` non la spegne); RC_CHANNELS resta quello degli override
//!   del joypad: incoerente con il bit, ma la schermata non lo legge;
//! - velocità a gradino in qualche punto (inizio e fine della salita, deriva
//!   del centro di 0,3 m/s all'ingresso nel giro, con 3° di prua, inizio
//!   della salita del ritorno): accelerazioni infinite per un istante, né
//!   più severo né più gentile per le regole della schermata;
//! - fuori dal giro rollio e beccheggio vengono dall'accelerazione più una
//!   resistenza dell'aria lineare tarata sui −6° del giro a 5 m/s; il rollio
//!   entra nel giro in 1 s. Le IMU sentono solo la gravità ruotata, come un
//!   drone fermo inclinato: in virata coordinata la scheda vede circa 0
//!   sull'asse laterale, il finto 139 mG a 8°; nasconde le letture vere della
//!   pagina dei sensori in volo;
//! - i motori seguono l'assetto (± 6 µs per grado di rollio, ± 5 per grado
//!   di beccheggio) anche in una virata ferma, dove la scheda non tiene una
//!   differenza di spinta: né più severo né più gentile, per la schermata
//!   solo numeri diversi;
//! - le frenate del ritorno e del Land con la posizione usano `WP_ACC`; nel
//!   Land senza posizione il drone scivola con la resistenza dell'aria e
//!   l'assetto in piano; il vento non c'è;
//! - un decollo dopo un atterraggio fuori casa gira attorno a un punto 40 m
//!   a nord del decollo, non di casa;
//! - un disarmo in volo che non viene da `land_complete` (il gancio
//!   `set_armed(false)`, la levetta in Stabilize, il disarmo forzato) fa
//!   cadere il drone a terra sul punto, senza caduta;
//! - un riavvio (`pause_heartbeat`, `reboot_board`, il comando di riavvio):
//!   il drone si ferma a terra dove era quando la scheda si è spenta (la
//!   pausa non conta come volo), il modello è nuovo (disarmato, in
//!   Stabilize, failsafe spenti, radio non vista), i mAh usati ripartono da
//!   0 e la cellula si riaccende alla ripresa (a freddo, o già allineata con
//!   `start_aligned`) con il GPS dell'ambiente: come la scheda, che dopo un
//!   riavvio è disarmata;
//! - di fabbrica ogni decollo fa la rotta fissa, qualunque siano il modo e le
//!   levette: la schermata vede un volo, non quello che il pilota chiede; un
//!   modo diverso da RTL e Land dato dopo un ritorno o un Land ferma il drone
//!   sul punto (frena e resta lì, `hold`), e la rotta riparte solo da terra (con il volo con
//!   le levette acceso Stabilize, AltHold e Loiter fanno eccezione, vedi sotto).
//!   Lato: più gentile della scheda, che dopo un ritorno in Stabilize o Acro con
//!   il gas basso scende, mentre il finto resta in quota, e ogni decollo del
//!   joypad sale a 25 m qualunque sia il gas. Con
//!   `FakeVehicle::set_sticks_flight(true)` un decollo in Stabilize (il gas
//!   oltre l'hover, o un decollo dei ganci) o in AltHold e Loiter (la salita
//!   chiesta oltre la banda morta, con i motori avviati) è invece delle levette:
//!   `Phase::Sticks` e `sim::dynamics`, con i suoi fatti, i suoi non verificati e le
//!   sue semplificazioni; i decolli dei ganci e di NAV_TAKEOFF in AltHold e Loiter
//!   restano la rotta fissa (la scheda sale alla quota chiesta, il moto con le
//!   levette non la conosce). La rotta fissa e le levette non guidano mai insieme:
//!   Stabilize, AltHold e Loiter si danno il cambio senza il copione, mentre un
//!   altro modo, un RTL o un Land riportano il volo al copione dal punto dove il
//!   corpo è arrivato; e da un RTL, un Land o una sosta del copione che volano ancora
//!   le levette riprendono dallo stato che il copione ha in quel momento
//!   (`Airframe::resume_with_sticks`, task 26c: i comandi tornano subito come alla
//!   scheda; un Land già finito e la rotta fissa dei ganci non si riprendono, e il
//!   lato è dichiarato in `sim::dynamics`); il volo con le levette spento con il drone in
//!   aria (la vista di addestramento lasciata) lo ferma come un modo che le levette non
//!   guidano: frena e resta alla quota, e riacceso le levette riprendono da lì;
//! - il fix del GPS dell'ambiente (`set_gps_fix`) passa dalla cellula: sotto
//!   il 3D il ricevitore non serve all'EKF (una perdita, con i `flags` di
//!   `gps_lost_flags`), il 3D che torna è il GPS che torna; la posizione, la
//!   casa e il fix di GPS_RAW_INT vengono solo da lì;
//! - i valori dei parametri che il finto non modella (`not_modelled`) fanno
//!   come il valore scritto lì, e il pannello lo dice;
//! - NAV_CONTROLLER_OUTPUT non parte: l'obiettivo di quota e il suo segno
//!   sono del task 20;
//! - i barometri seguono la quota con 0,12 hPa/m, il valore vicino al mare.

use std::f64::consts::PI;
use std::sync::Arc;
use std::time::{Duration, Instant};

use mavlink::dialects::ardupilotmega::{
    EkfStatusFlags, GpsFixType, MavMessage, GLOBAL_POSITION_INT_DATA, GPS_RAW_INT_DATA,
    SERVO_OUTPUT_RAW_DATA, VFR_HUD_DATA,
};

use super::dynamics::{Body, Cfg, PilotInput, STABILIZE};
use super::telemetry::{
    Pose, BATTERY_CA, BATTERY_MV, BENCH_ALT_MM, BENCH_EKF_FLAGS, BENCH_LAT, BENCH_LON,
};
use crate::checks::ParamLookup;
use crate::training::World;

/// L'intervallo con cui si ricavano accelerazione verticale e velocità angolari dal volo a
/// copione quando le levette lo riprendono (differenza all'indietro), s.
const SCRIPT_DIFF_S: f64 = 0.02;

/// L'accelerazione di gravità, m/s².
pub(super) const G: f64 = 9.806_65;
/// La salita: secondi e quota (m sopra il decollo). 2,5 m/s, `PILOT_SPD_UP`.
const CLIMB_S: f64 = 10.0;
const CRUISE_ALT_M: f64 = 25.0;
/// Il giro: centro a nord del decollo (m), raggio (m), velocità angolare
/// (rad/s).
const CENTRE_N_M: f64 = 40.0;
const RADIUS_M: f64 = 18.0;
const TURN_RAD_S: f64 = 0.28;
/// La deriva del centro verso est: ampiezza (m) e pulsazione (rad/s).
const DRIFT_M: f64 = 6.0;
const DRIFT_RAD_S: f64 = 0.05;
/// La velocità al suolo del viaggio: quella del giro, m/s.
const CRUISE_MS: f64 = RADIUS_M * TURN_RAD_S;
/// L'accelerazione orizzontale dell'andata, m/s².
const PATH_ACCEL_MSS: f64 = 2.5;
/// I limiti della rotta fissa dell'andata: salita (m/s), velocità al suolo
/// (m/s, giro più deriva), accelerazione (m/s²), inclinazione (gradi).
const PATH_CLIMB_MS: f64 = CRUISE_ALT_M / CLIMB_S;
const PATH_SPEED_MS: f64 = 5.4;
const PATH_TILT_DEG: f64 = 20.0;
/// `RTL_ALT_MIN_M` e `RTL_MIN_CONE_SLOPE` di master (`config.h`).
const RTL_ALT_MIN_M: f64 = 0.3;
const RTL_MIN_CONE_SLOPE: f64 = 0.5;
/// Rollio e beccheggio del giro (gradi), il tempo per entrare in virata (s).
const TURN_ROLL_DEG: f64 = 8.0;
const CRUISE_PITCH_DEG: f64 = -6.0;
const ROLL_IN_S: f64 = 1.0;
/// Metri di un grado di latitudine.
const M_PER_DEG_LAT: f64 = 111_195.0;
/// Il passo delle derivate numeriche delle velocità angolari, s.
const RATE_STEP_S: f64 = 0.01;
/// `LAND_WITH_DELAY_MS` di master: la pausa del Land di un failsafe.
pub(super) const LAND_PAUSE_S: f64 = 4.0;
/// `LAND_DETECTOR_TRIGGER_SEC`: da terra a `land_complete`, s.
const LAND_DETECT_S: f64 = 1.0;
/// I motori: base (µs), oscillazione (µs), µs per grado di rollio e di
/// beccheggio.
const MOTOR_BASE_US: f64 = 1525.0;
const MOTOR_SWING_US: f64 = 25.0;
const MOTOR_ROLL_US: f64 = 6.0;
const MOTOR_PITCH_US: f64 = 5.0;
/// La batteria in volo (formule del piano): tensione sotto carico (V), il
/// suo calo (V/s), corrente media (A); a riposo la tensione di `BATTERY_MV`.
const LOAD_VOLT: f64 = 11.46;
const SAG_V_PER_S: f64 = 0.0015;
const LOAD_CURRENT_A: f64 = 16.1;
/// La tensione di `set_battery_low`, V.
const LOW_VOLT: f64 = 10.30;
/// `capacity_remaining_pct`: con una capacità fino a tanto la carica non è
/// nota.
const MIN_CAPACITY_MAH: f64 = 10.0;
/// I barometri: hPa in meno per metro di quota, vicino al mare.
pub(super) const HPA_PER_M: f64 = 0.12;
/// GPS perso (vedi `gps_lost_flags`): fino a qui i flags restano 831
/// (`posRetryTimeNoVel_ms`; non misurato, lista del banco)...
const GPS_HOLD_S: f64 = 7.0;
/// ...poi 37 fino a qui, poi 165 (`tiltDriftTimeMax_ms`; non misurato, lista
/// del banco).
const GPS_NONE_S: f64 = 15.0;
/// I secondi di controlli superati perché l'EKF usi il GPS
/// (`calcGpsGoodToAlign`).
pub(super) const GPS_ALIGN_S: f64 = 10.0;
/// Dopo una perdita di oltre `GPS_NONE_S`, il GPS che torna serve all'EKF
/// dopo tanto: non verificato (se `calcGpsGoodToAlign` gira durante la
/// perdita, può essere subito); lista del banco.
const GPS_REALIGN_S: f64 = 10.0;
/// Dall'accensione al primo fix del ricevitore: non verificato (dipende dal
/// ricevitore e dal cielo); lista del banco.
pub(super) const COLD_FIX_S: f64 = 30.0;
/// La varianza più alta del finto (posizione verticale 0,05-0,09): con una
/// soglia fino a qui `ekf_over_threshold` potrebbe scattare, e il finto non
/// lo modella.
const MAX_FAKE_VARIANCE: f64 = 0.1;
/// I bit di `FS_OPTIONS` noti a master (`FailsafeOption`, fino a 32).
const KNOWN_FS_OPTIONS: u32 = 1 | 2 | 4 | 8 | 16 | 32;
/// `FailsafeAction` (`Copter.h`): nessuna, Land, RTL.
pub(super) const ACTION_NONE: u8 = 0;
pub(super) const ACTION_LAND: u8 = 1;
pub(super) const ACTION_RTL: u8 = 2;

/// I flags dell'EKF dopo `posTimeout`: assetto, velocità verticale, quota.
const FLAGS_NO_POSITION: u16 = EkfStatusFlags::EKF_ATTITUDE.bits()
    | EkfStatusFlags::EKF_VELOCITY_VERT.bits()
    | EkfStatusFlags::EKF_POS_VERT_ABS.bits();
/// I flags in `AID_NONE`: i tre di sopra e `const_pos_mode` (128).
const FLAGS_CONST_POSITION: u16 = FLAGS_NO_POSITION | EkfStatusFlags::EKF_CONST_POS_MODE.bits();

// ---------------------------------------------------------------------------
// I parametri.
// ---------------------------------------------------------------------------

/// Il valore di `name` fra i parametri del finto.
fn param(params: &dyn ParamLookup, name: &str) -> Option<f64> {
    params.value(name).map(f64::from)
}

/// I parametri del moto che il finto legge.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Tuning {
    /// `WP_SPD`, `WP_SPD_UP`, `WP_SPD_DN` (m/s), `WP_ACC`, `WP_ACC_Z` (m/s²).
    wp_spd: f64,
    wp_spd_up: f64,
    wp_spd_dn: f64,
    wp_acc: f64,
    wp_acc_z: f64,
    /// `RTL_ALT_M`, `RTL_CLIMB_MIN_M` (m), `RTL_CONE_SLOPE`, `RTL_SPEED_MS`
    /// (m/s, 0 = `WP_SPD`), `RTL_LOIT_TIME` (s).
    rtl_alt: f64,
    rtl_climb_min: f64,
    rtl_cone_slope: f64,
    rtl_speed: f64,
    rtl_loiter_s: f64,
    /// `LAND_SPD_MS`, `LAND_SPD_HIGH_MS` (m/s, 0 = `WP_SPD_DN`),
    /// `LAND_ALT_LOW_M` (m), `PSC_D_POS_P`.
    land_spd: f64,
    land_spd_high: f64,
    land_alt_low: f64,
    psc_d_pos_p: f64,
    /// `MOT_PWM_MIN`, `MOT_PWM_MAX` (µs), `MOT_SPIN_MIN` (0-1).
    mot_pwm_min: f64,
    mot_pwm_max: f64,
    mot_spin_min: f64,
    /// I parametri del moto con le levette (`sim::dynamics`).
    dynamics: Cfg,
}

impl Tuning {
    /// I valori della baseline del 18/11 (`data/params_2026-11-18.txt`).
    pub(super) const BASELINE: Tuning = Tuning {
        wp_spd: 10.0,
        wp_spd_up: 2.5,
        wp_spd_dn: 1.5,
        wp_acc: 2.5,
        wp_acc_z: 1.0,
        rtl_alt: 15.0,
        rtl_climb_min: 0.0,
        rtl_cone_slope: 3.0,
        rtl_speed: 0.0,
        rtl_loiter_s: 5.0,
        land_spd: 0.5,
        land_spd_high: 0.0,
        land_alt_low: 10.0,
        psc_d_pos_p: 1.0,
        mot_pwm_min: 1000.0,
        mot_pwm_max: 2000.0,
        // I parametri sono `f32`: il valore come la scheda lo tiene.
        mot_spin_min: 0.15_f32 as f64,
        dynamics: Cfg::BASELINE,
    };

    /// Il tempo che i motori ci mettono ad avviarsi dal gas non più a zero fino a
    /// THROTTLE_UNLIMITED (`sim::dynamics`).
    pub(super) fn takeoff_spool_s(&self) -> f64 {
        self.dynamics.spool_total_s()
    }

    /// La velocità del ritorno.
    fn return_speed(&self) -> f64 {
        if self.rtl_speed > 0.0 {
            self.rtl_speed
        } else {
            self.wp_spd
        }
    }

    /// L'uscita dei motori a terra prima del disarmo: il minimo in volo,
    /// `MOT_PWM_MIN` + `MOT_SPIN_MIN` × (`MOT_PWM_MAX` − `MOT_PWM_MIN`).
    fn spin_min_us(&self) -> u16 {
        (self.mot_pwm_min + self.mot_spin_min * (self.mot_pwm_max - self.mot_pwm_min)).round()
            as u16
    }
}

/// I parametri della scheda che il volo legge (quelli della radio,
/// `FS_THR_ENABLE`, `FS_OPTIONS` e `RC_FS_TIMEOUT`, li legge solo
/// `CopterModel`). Dal finto, se li serve;
/// altrimenti, o con un valore che non vale, quelli della baseline del 18/11
/// (`BASELINE`): `not_modelled` lo dice.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Settings {
    /// `BATT_CAPACITY`, mAh.
    batt_capacity_mah: f64,
    /// `BATT_LOW_VOLT`, V (0 = spento).
    pub(super) batt_low_volt: f64,
    /// `BATT_LOW_TIMER`, s (0 = spento).
    pub(super) batt_low_timer_s: f64,
    /// `BATT_FS_LOW_ACT`, come lo modella il finto (0, 1, 2).
    pub(super) batt_fs_low_act: u8,
    /// `FS_EKF_ACTION`, come lo modella il finto (0, 1, 3).
    pub(super) fs_ekf_action: u8,
    /// `FS_EKF_THRESH` (≤ 0 = controllo spento).
    pub(super) fs_ekf_thresh: f64,
    pub(super) tuning: Tuning,
}

/// Un intero da un parametro, o `None` se non è un intero non negativo
/// fino a `max`.
fn small_int(v: f64, max: u32) -> Option<u32> {
    (v.is_finite() && v >= 0.0 && v.fract() == 0.0 && v <= f64::from(max)).then_some(v as u32)
}

/// L'azione del failsafe della radio per `FS_THR_ENABLE` (`Parameters.cpp`,
/// `failsafe_radio_on_event` in `events.cpp`), letto come lo legge la scheda:
/// un intero (il cast satura, NaN dà 0). Se il finto modella il valore, e
/// l'azione con cui si comporta (`ACTION_RTL`, `ACTION_LAND`; `ACTION_NONE`
/// con 0, failsafe spento). L'unica lettura del parametro: la usano
/// `CopterModel` e `not_modelled`.
pub(super) fn thr_action(v: f64) -> (bool, u8) {
    match v as i64 {
        0 => (true, ACTION_NONE),
        // 2: «Continue with Mission in Auto Mode», tolto dalla 4.0
        // (`ALWAYS_RTL` e `CONTINUE_MISSION` vanno in RTL).
        1 | 2 => (true, ACTION_RTL),
        3 => (true, ACTION_LAND),
        // SmartRTL o RTL, SmartRTL o Land, DO_RETURN_PATH_START/DO_LAND_START
        // o RTL: come RTL.
        4..=6 => (false, ACTION_RTL),
        // Brake o Land: come Land.
        7 => (false, ACTION_LAND),
        // Ogni altro valore è il `default` di master: Land (giro 3, M6).
        _ => (true, ACTION_LAND),
    }
}

/// Come il finto tratta `FS_EKF_ACTION`.
fn ekf_action(v: u32) -> (bool, u8) {
    match v {
        0 | 1 | 3 => (true, v as u8),
        // AltHold: come Land.
        _ => (false, 1),
    }
}

/// Come il finto tratta `BATT_FS_LOW_ACT`.
fn battery_action(v: u32) -> (bool, u8) {
    match v {
        0..=2 => (true, v as u8),
        // SmartRTL o RTL, SmartRTL o Land, Auto DO_LAND_START o RTL: come
        // RTL.
        3 | 4 | 6 => (false, ACTION_RTL),
        // Terminate, Brake o Land: come Land.
        _ => (false, ACTION_LAND),
    }
}

/// Un parametro che deve essere un numero finito e positivo.
const POSITIVE: [(&str, f64); 7] = [
    ("WP_SPD", Tuning::BASELINE.wp_spd),
    ("WP_SPD_UP", Tuning::BASELINE.wp_spd_up),
    ("WP_SPD_DN", Tuning::BASELINE.wp_spd_dn),
    ("WP_ACC", Tuning::BASELINE.wp_acc),
    ("WP_ACC_Z", Tuning::BASELINE.wp_acc_z),
    ("PSC_D_POS_P", Tuning::BASELINE.psc_d_pos_p),
    ("BATT_CAPACITY", Settings::BASELINE.batt_capacity_mah),
];

/// Un parametro che deve essere un numero finito e non negativo.
const NON_NEGATIVE: [(&str, f64); 9] = [
    ("RTL_ALT_M", Tuning::BASELINE.rtl_alt),
    ("RTL_CLIMB_MIN_M", Tuning::BASELINE.rtl_climb_min),
    ("RTL_CONE_SLOPE", Tuning::BASELINE.rtl_cone_slope),
    ("RTL_SPEED_MS", Tuning::BASELINE.rtl_speed),
    ("RTL_LOIT_TIME", Tuning::BASELINE.rtl_loiter_s * 1000.0),
    ("LAND_SPD_HIGH_MS", Tuning::BASELINE.land_spd_high),
    ("LAND_ALT_LOW_M", Tuning::BASELINE.land_alt_low),
    ("BATT_LOW_VOLT", Settings::BASELINE.batt_low_volt),
    ("BATT_LOW_TIMER", Settings::BASELINE.batt_low_timer_s),
];

impl Settings {
    /// I valori della baseline del 18/11 (`data/params_2026-11-18.txt`).
    pub(super) const BASELINE: Settings = Settings {
        batt_capacity_mah: 3300.0,
        batt_low_volt: 10.5,
        batt_low_timer_s: 10.0,
        batt_fs_low_act: 0,
        fs_ekf_action: 1,
        fs_ekf_thresh: 0.8_f32 as f64,
        tuning: Tuning::BASELINE,
    };

    /// Da `params`; un parametro che manca, o con un valore che non vale,
    /// vale quello della baseline; un valore che il finto non modella vale
    /// come quello con cui si comporta (vedi `not_modelled`).
    pub(super) fn read(params: &dyn ParamLookup) -> Settings {
        let get = |name: &str, base: f64, valid: fn(f64) -> bool| {
            param(params, name).filter(|v| valid(*v)).unwrap_or(base)
        };
        let positive = |name: &str, base: f64| get(name, base, |v| v.is_finite() && v > 0.0);
        let non_negative = |name: &str, base: f64| get(name, base, |v| v.is_finite() && v >= 0.0);
        let b = Settings::BASELINE;
        let t = Tuning::BASELINE;
        let int = |name: &str, base: u8, max: u32| {
            param(params, name)
                .and_then(|v| small_int(v, max))
                .unwrap_or(u32::from(base))
        };
        let (pwm_min, pwm_max) = match (param(params, "MOT_PWM_MIN"), param(params, "MOT_PWM_MAX"))
        {
            (Some(lo), Some(hi)) if lo.is_finite() && hi.is_finite() && lo >= 0.0 && hi > lo => {
                (lo, hi)
            }
            _ => (t.mot_pwm_min, t.mot_pwm_max),
        };
        Settings {
            batt_capacity_mah: positive("BATT_CAPACITY", b.batt_capacity_mah),
            batt_low_volt: non_negative("BATT_LOW_VOLT", b.batt_low_volt),
            batt_low_timer_s: non_negative("BATT_LOW_TIMER", b.batt_low_timer_s),
            batt_fs_low_act: battery_action(int("BATT_FS_LOW_ACT", b.batt_fs_low_act, 255)).1,
            fs_ekf_action: ekf_action(int("FS_EKF_ACTION", b.fs_ekf_action, 255)).1,
            fs_ekf_thresh: get("FS_EKF_THRESH", b.fs_ekf_thresh, f64::is_finite),
            tuning: Tuning {
                wp_spd: positive("WP_SPD", t.wp_spd),
                wp_spd_up: positive("WP_SPD_UP", t.wp_spd_up),
                wp_spd_dn: positive("WP_SPD_DN", t.wp_spd_dn),
                wp_acc: positive("WP_ACC", t.wp_acc),
                wp_acc_z: positive("WP_ACC_Z", t.wp_acc_z),
                rtl_alt: non_negative("RTL_ALT_M", t.rtl_alt),
                rtl_climb_min: non_negative("RTL_CLIMB_MIN_M", t.rtl_climb_min),
                rtl_cone_slope: non_negative("RTL_CONE_SLOPE", t.rtl_cone_slope),
                rtl_speed: non_negative("RTL_SPEED_MS", t.rtl_speed),
                rtl_loiter_s: non_negative("RTL_LOIT_TIME", t.rtl_loiter_s * 1000.0) / 1000.0,
                // Master usa `fabsf(LAND_SPD_MS)`: -0,3 scende a 0,3 m/s, 0 non
                // tocca mai terra.
                land_spd: get("LAND_SPD_MS", t.land_spd, f64::is_finite).abs(),
                land_spd_high: non_negative("LAND_SPD_HIGH_MS", t.land_spd_high),
                land_alt_low: non_negative("LAND_ALT_LOW_M", t.land_alt_low),
                psc_d_pos_p: positive("PSC_D_POS_P", t.psc_d_pos_p),
                mot_pwm_min: pwm_min,
                mot_pwm_max: pwm_max,
                mot_spin_min: get("MOT_SPIN_MIN", t.mot_spin_min, |v| (0.0..=1.0).contains(&v)),
                dynamics: Cfg::read(params),
            },
        }
    }
}

/// Un valore di un parametro che il finto serve ma non modella, e il
/// valore con cui si comporta, da dire come «il finto non modella `name` =
/// `value`: si comporta come con `acts_as`».
#[derive(Clone, Debug, PartialEq)]
pub struct NotModelled {
    pub name: &'static str,
    pub value: f32,
    /// Il valore, o il comportamento, con cui il finto si comporta invece.
    pub acts_as: String,
}

/// Come il finto tratta il valore intero di un parametro d'azione: se lo
/// modella, e il valore con cui si comporta.
type Treat = fn(u32) -> (bool, u8);

/// Un valore che il finto non modella.
type Differs = fn(f64) -> bool;

/// I valori di `params` che il finto non modella (vedi `NotModelled`), in
/// un ordine fisso. Con i parametri della baseline l'elenco è vuoto; un
/// parametro senza valore noto non c'è. `params` è quello che il finto ha (le
/// prove) o quello che G-Controller ne ha letto (la parte del simulatore del
/// riquadro «Azioni di volo»).
pub fn not_modelled(params: &dyn ParamLookup) -> Vec<NotModelled> {
    let mut out = Vec::new();
    let mut push = |name: &'static str, value: f64, acts_as: String| {
        out.push(NotModelled {
            name,
            value: value as f32,
            acts_as,
        });
    };
    let fixed = |v: f64| format!("{v}").replace('.', ",");
    for (name, base) in POSITIVE {
        if let Some(v) = param(params, name).filter(|v| !(v.is_finite() && *v > 0.0)) {
            push(name, v, format!("{name} = {}", fixed(base)));
        }
    }
    for (name, base) in NON_NEGATIVE {
        if let Some(v) = param(params, name).filter(|v| !(v.is_finite() && *v >= 0.0)) {
            push(name, v, format!("{name} = {}", fixed(base)));
        }
    }
    if let Some(v) = param(params, "LAND_SPD_MS").filter(|v| !v.is_finite()) {
        let base = Tuning::BASELINE.land_spd;
        push("LAND_SPD_MS", v, format!("LAND_SPD_MS = {}", fixed(base)));
    }
    if let Some(v) = param(params, "FS_THR_ENABLE") {
        if let (false, like) = thr_action(v) {
            let acts_as = if like == ACTION_LAND { "Land" } else { "RTL" };
            push("FS_THR_ENABLE", v, format!("FS_THR_ENABLE: {acts_as}"));
        }
    }
    let actions: [(&'static str, Treat); 2] = [
        ("FS_EKF_ACTION", ekf_action),
        ("BATT_FS_LOW_ACT", battery_action),
    ];
    for (name, treat) in actions {
        if let Some(v) = param(params, name) {
            match small_int(v, 255).map(treat) {
                Some((true, _)) => {}
                Some((false, like)) => push(name, v, format!("{name} = {like}")),
                None => push(name, v, "il valore della baseline".to_string()),
            }
        }
    }
    if let Some(v) = param(params, "FS_OPTIONS") {
        let unknown = small_int(v, u32::MAX).is_none_or(|bits| bits & !KNOWN_FS_OPTIONS != 0);
        if unknown {
            push("FS_OPTIONS", v, "i soli bit noti (1-32)".to_string());
        }
    }
    let rules: [(&'static str, Differs, &str); 18] = [
        // Il recinto: il finto non ne ha (giro 3, M4).
        (
            "FENCE_ENABLE",
            |v| v != 0.0,
            "FENCE_ENABLE = 0 (nessun recinto)",
        ),
        (
            "FENCE_AUTOENABLE",
            |v| v != 0.0,
            "FENCE_AUTOENABLE = 0 (nessun recinto)",
        ),
        // Il monitor della batteria della scheda (4, il valore del dump: il
        // finto modella tensione e corrente); con un altro i failsafe della
        // batteria cambiano.
        ("BATT_MONITOR", |v| v != 4.0, "BATT_MONITOR = 4"),
        // La resistenza dell'aria dell'EKF: con un coefficiente il dead
        // reckoning diventa possibile, e il finto non lo modella.
        (
            "EK3_DRAG_BCOEF_X",
            |v| v != 0.0,
            "EK3_DRAG_BCOEF_X = 0 (niente dead reckoning)",
        ),
        (
            "EK3_DRAG_BCOEF_Y",
            |v| v != 0.0,
            "EK3_DRAG_BCOEF_Y = 0 (niente dead reckoning)",
        ),
        // Il GPS come fonte della posizione dell'EKF.
        ("GPS1_TYPE", |v| v == 0.0, "un GPS presente"),
        (
            "EK3_SRC1_POSXY",
            |v| v != 3.0,
            "EK3_SRC1_POSXY = 3 (il GPS)",
        ),
        (
            "BATT_CRT_VOLT",
            |v| v > 0.0,
            "BATT_CRT_VOLT = 0 (nessun failsafe critico)",
        ),
        ("BATT_CRT_MAH", |v| v > 0.0, "BATT_CRT_MAH = 0"),
        ("BATT_LOW_MAH", |v| v > 0.0, "BATT_LOW_MAH = 0"),
        ("BATT_FS_VOLTSRC", |v| v != 0.0, "BATT_FS_VOLTSRC = 0"),
        (
            "RTL_ALT_FINAL_M",
            |v| v != 0.0,
            "RTL_ALT_FINAL_M = 0 (atterra)",
        ),
        ("RTL_ALT_TYPE", |v| v != 0.0, "RTL_ALT_TYPE = 0"),
        // Il failsafe della GCS si modella con 0 (spento), 1 (RTL) e 5 (Land)
        // (`copter::gcs_action`); ogni altro valore scatta lo stesso e atterra.
        (
            "FS_GCS_ENABLE",
            |v| !matches!(v as i64, 0 | 1 | 5),
            "FS_GCS_ENABLE = 5 (Land)",
        ),
        (
            "PILOT_SPD_UP",
            |v| v < PATH_CLIMB_MS,
            "la salita fissa del finto, 2,5 m/s",
        ),
        (
            "LOIT_SPEED_MS",
            |v| v < PATH_SPEED_MS,
            "la rotta fissa del finto, fino a 5,4 m/s",
        ),
        (
            "LOIT_ACC_MAX_M",
            |v| v < PATH_ACCEL_MSS,
            "la rotta fissa del finto, 2,5 m/s²",
        ),
        (
            "ATC_ANGLE_MAX",
            |v| v < PATH_TILT_DEG,
            "la rotta fissa del finto, fino a 20°",
        ),
    ];
    for (name, differs, acts_as) in rules {
        if let Some(v) = param(params, name).filter(|v| differs(*v)) {
            push(name, v, acts_as.to_string());
        }
    }
    if let Some(v) = param(params, "FS_EKF_THRESH").filter(|v| *v > 0.0 && *v <= MAX_FAKE_VARIANCE)
    {
        push(
            "FS_EKF_THRESH",
            v,
            "varianze sempre sotto la soglia".to_string(),
        );
    }
    let pwm = (param(params, "MOT_PWM_MIN"), param(params, "MOT_PWM_MAX"));
    if let (Some(lo), Some(hi)) = pwm {
        if !(lo.is_finite() && hi.is_finite() && lo >= 0.0 && hi > lo) {
            push(
                "MOT_PWM_MAX",
                hi,
                "MOT_PWM_MIN = 1000, MOT_PWM_MAX = 2000".to_string(),
            );
        }
    }
    if let Some(v) = param(params, "MOT_SPIN_MIN").filter(|v| !(0.0..=1.0).contains(v)) {
        push("MOT_SPIN_MIN", v, "MOT_SPIN_MIN = 0,15".to_string());
    }
    out
}

// ---------------------------------------------------------------------------
// Il moto (puro).
// ---------------------------------------------------------------------------

/// Lo stato del volo a un istante, nel riferimento locale di casa.
#[derive(Clone, Copy, Debug)]
pub(super) struct FlightState {
    /// Metri a nord e a est di casa, metri sopra casa.
    pub(super) north_m: f64,
    pub(super) east_m: f64,
    pub(super) alt_m: f64,
    /// Velocità verso nord, est e il basso, m/s.
    pub(super) vn: f64,
    pub(super) ve: f64,
    pub(super) vd: f64,
    /// Radianti; `yaw` in (−π, π].
    pub(super) roll: f64,
    pub(super) pitch: f64,
    pub(super) yaw: f64,
    /// Le derivate di rollio, beccheggio e imbardata, rad/s.
    pub(super) rates: [f64; 3],
    /// Le uscite dei motori M1-M4 del Quad X, µs.
    pub(super) motors: [u16; 4],
    /// La manetta, la media dei motori fra `MOT_PWM_MIN` e `MOT_PWM_MAX`, %.
    throttle_pct: f64,
}

impl FlightState {
    /// L'assetto per ATTITUDE e le IMU.
    pub(super) fn pose(&self) -> Pose {
        Pose {
            roll: self.roll,
            pitch: self.pitch,
            yaw: self.yaw,
            rates: self.rates,
        }
    }

    fn ground_speed(&self) -> f64 {
        self.vn.hypot(self.ve)
    }
}

/// Posizione, velocità (verso l'alto in `vu`) e accelerazione orizzontale.
#[derive(Clone, Copy, Debug, Default)]
struct Kin {
    north: f64,
    east: f64,
    alt: f64,
    vn: f64,
    ve: f64,
    vu: f64,
    an: f64,
    ae: f64,
}

/// Un istante del moto: la cinematica, l'assetto, se è a terra e i secondi
/// dal decollo (`clock`, per le oscillazioni e i motori).
#[derive(Clone, Copy)]
struct Motion {
    kin: Kin,
    roll: f64,
    pitch: f64,
    yaw: f64,
    grounded: bool,
    clock: f64,
}

/// Il tratto dritto dal decollo all'ingresso nel giro, tangente al giro.
struct Transit {
    /// Direzione (nord, est), unitaria.
    dir: [f64; 2],
    heading: f64,
    accel_s: f64,
    accel_m: f64,
    duration_s: f64,
    /// L'angolo (da nord, verso orario) del punto d'ingresso visto dal centro.
    entry_bearing: f64,
}

fn transit() -> Transit {
    let entry_bearing = PI + (RADIUS_M / CENTRE_N_M).acos();
    let north = CENTRE_N_M + RADIUS_M * entry_bearing.cos();
    let east = RADIUS_M * entry_bearing.sin();
    let length = north.hypot(east);
    let accel_s = CRUISE_MS / PATH_ACCEL_MSS;
    let accel_m = CRUISE_MS * accel_s / 2.0;
    Transit {
        dir: [north / length, east / length],
        heading: east.atan2(north),
        accel_s,
        accel_m,
        duration_s: accel_s + (length - accel_m) / CRUISE_MS,
        entry_bearing,
    }
}

/// I secondi dal decollo in cui comincia il giro. Consumatore: le prove.
#[cfg(test)]
fn circle_start_s() -> f64 {
    CLIMB_S + transit().duration_s
}

/// Le oscillazioni di rollio e beccheggio, radianti: 1,5° sin(1,7 t) e
/// 1,2° sin(1,1 t).
fn wobble(t: f64) -> (f64, f64) {
    (
        1.5f64.to_radians() * (1.7 * t).sin(),
        1.2f64.to_radians() * (1.1 * t).sin(),
    )
}

/// Quota e velocità verso l'alto dopo la salita, `tau` secondi dalla fine:
/// 25 + 1,25 sin(0,2 τ) + 0,25 sin(1,3 τ) m.
fn cruise_alt(tau: f64) -> (f64, f64) {
    (
        CRUISE_ALT_M + 1.25 * (0.2 * tau).sin() + 0.25 * (1.3 * tau).sin(),
        1.25 * 0.2 * (0.2 * tau).cos() + 0.25 * 1.3 * (1.3 * tau).cos(),
    )
}

/// Il coefficiente della resistenza dell'aria (1/s) che dà −6° di
/// beccheggio alla velocità del giro.
pub(super) fn drag_per_s() -> f64 {
    G * (-CRUISE_PITCH_DEG).to_radians().tan() / CRUISE_MS
}

/// Rollio e beccheggio che reggono l'accelerazione e la resistenza
/// dell'aria di `k`, con la prua `yaw`.
fn tilt(k: &Kin, yaw: f64) -> (f64, f64) {
    let drag = drag_per_s();
    let force_n = k.an + drag * k.vn;
    let force_e = k.ae + drag * k.ve;
    let (sy, cy) = yaw.sin_cos();
    let forward = force_n * cy + force_e * sy;
    let right = -force_n * sy + force_e * cy;
    (right.atan2(G), -forward.atan2(G))
}

/// Da −π a π.
fn wrap(angle: f64) -> f64 {
    (angle + PI).rem_euclid(2.0 * PI) - PI
}

/// Il moto dell'andata, `t` secondi dal decollo, dal decollo e con la prua
/// `start_yaw` del drone a terra all'armo.
fn outbound(t: f64, start_yaw: f64) -> Motion {
    let tr = transit();
    let (wr, wp) = wobble(t);
    let flying = |kin: Kin, roll: f64, pitch: f64, yaw: f64| Motion {
        kin,
        roll,
        pitch,
        yaw,
        grounded: false,
        clock: t,
    };
    if t < CLIMB_S {
        let kin = Kin {
            alt: CRUISE_ALT_M * t.max(0.0) / CLIMB_S,
            vu: if t > 0.0 { PATH_CLIMB_MS } else { 0.0 },
            ..Kin::default()
        };
        // La prua gira con dolcezza verso il tratto durante la salita: al
        // più circa 28 °/s per mezzo giro, ben sotto `PILOT_Y_RATE` (202,5).
        let turned = (1.0 - (PI * t.max(0.0) / CLIMB_S).cos()) / 2.0;
        let yaw = start_yaw + wrap(tr.heading - start_yaw) * turned;
        return flying(kin, wr, wp, yaw);
    }
    let (alt, vu) = cruise_alt(t - CLIMB_S);
    let tau = t - CLIMB_S;
    if tau < tr.duration_s {
        let (s, v, a) = if tau < tr.accel_s {
            (
                PATH_ACCEL_MSS * tau * tau / 2.0,
                PATH_ACCEL_MSS * tau,
                PATH_ACCEL_MSS,
            )
        } else {
            (tr.accel_m + CRUISE_MS * (tau - tr.accel_s), CRUISE_MS, 0.0)
        };
        let [dn, de] = tr.dir;
        let kin = Kin {
            north: dn * s,
            east: de * s,
            alt,
            vn: dn * v,
            ve: de * v,
            vu,
            an: dn * a,
            ae: de * a,
        };
        let (roll, pitch) = tilt(&kin, tr.heading);
        return flying(kin, roll + wr, pitch + wp, tr.heading);
    }
    let tau = tau - tr.duration_s;
    let bearing = tr.entry_bearing + TURN_RAD_S * tau;
    let (sb, cb) = bearing.sin_cos();
    let w2 = TURN_RAD_S * TURN_RAD_S;
    let drift = DRIFT_RAD_S * tau;
    let kin = Kin {
        north: CENTRE_N_M + RADIUS_M * cb,
        east: RADIUS_M * sb + DRIFT_M * drift.sin(),
        alt,
        vn: -RADIUS_M * TURN_RAD_S * sb,
        ve: RADIUS_M * TURN_RAD_S * cb + DRIFT_M * DRIFT_RAD_S * drift.cos(),
        vu,
        an: -RADIUS_M * w2 * cb,
        ae: -RADIUS_M * w2 * sb - DRIFT_M * DRIFT_RAD_S * DRIFT_RAD_S * drift.sin(),
    };
    let roll = TURN_ROLL_DEG.to_radians() * (tau / ROLL_IN_S).min(1.0);
    let yaw = kin.ve.atan2(kin.vn);
    flying(kin, roll + wr, CRUISE_PITCH_DEG.to_radians() + wp, yaw)
}

/// `m` con il punto di decollo `origin` (m a nord e a est di casa).
fn shifted(mut m: Motion, origin: [f64; 2]) -> Motion {
    m.kin.north += origin[0];
    m.kin.east += origin[1];
    m
}

/// I quattro motori, nell'ordine M1-M4 del Quad X (M1 avanti a destra, M2
/// dietro a sinistra, M3 avanti a sinistra, M4 dietro a destra): un rollio a
/// destra alza quelli a sinistra, un beccheggio a cabrare quelli davanti; a
/// terra il minimo in volo. Dentro `MOT_PWM_MIN` e `MOT_PWM_MAX`.
fn motors(m: &Motion, tuning: &Tuning) -> [u16; 4] {
    if m.grounded {
        return [tuning.spin_min_us(); 4];
    }
    let base = MOTOR_BASE_US + MOTOR_SWING_US * (0.2 * m.clock).sin();
    let roll = MOTOR_ROLL_US * m.roll.to_degrees();
    let pitch = MOTOR_PITCH_US * m.pitch.to_degrees();
    [
        base - roll + pitch,
        base + roll - pitch,
        base + roll + pitch,
        base - roll - pitch,
    ]
    .map(|us| us.clamp(tuning.mot_pwm_min, tuning.mot_pwm_max).round() as u16)
}

/// Lo stato a `x` del moto `motion`, con le velocità angolari dalle
/// derivate.
fn sample(x: f64, motion: impl Fn(f64) -> Motion, tuning: &Tuning) -> FlightState {
    let m = motion(x);
    let before = motion(x - RATE_STEP_S);
    let after = motion(x + RATE_STEP_S);
    let rate = |d: f64| d / (2.0 * RATE_STEP_S);
    let motors = motors(&m, tuning);
    let mean = motors.iter().map(|&us| f64::from(us)).sum::<f64>() / 4.0;
    let range = tuning.mot_pwm_max - tuning.mot_pwm_min;
    FlightState {
        north_m: m.kin.north,
        east_m: m.kin.east,
        alt_m: m.kin.alt,
        vn: m.kin.vn,
        ve: m.kin.ve,
        vd: -m.kin.vu,
        roll: m.roll,
        pitch: m.pitch,
        yaw: wrap(m.yaw),
        rates: [
            rate(after.roll - before.roll),
            rate(after.pitch - before.pitch),
            rate(wrap(after.yaw - before.yaw)),
        ],
        motors,
        throttle_pct: (mean - tuning.mot_pwm_min) / range * 100.0,
    }
}

/// Lo stato dell'andata, `t` secondi dal decollo da casa, con la prua
/// `start_yaw` all'armo e i motori di `tuning`.
pub(super) fn state(t: f64, start_yaw: f64, tuning: &Tuning) -> FlightState {
    sample(t, |x| outbound(x, start_yaw), tuning)
}

/// Lo spazio, la velocità e l'accelerazione di un tratto di `dist` metri da
/// fermo a fermo, con la velocità massima `peak` e l'accelerazione `accel`,
/// a `tau` secondi dall'inizio.
fn leg(dist: f64, peak: f64, accel: f64, tau: f64) -> (f64, f64, f64) {
    if peak <= 0.0 {
        return (dist, 0.0, 0.0);
    }
    let ramp_s = peak / accel;
    let cruise_s = (dist - peak * ramp_s) / peak;
    if tau < ramp_s {
        (accel * tau * tau / 2.0, accel * tau, accel)
    } else if tau < ramp_s + cruise_s {
        (peak * ramp_s / 2.0 + peak * (tau - ramp_s), peak, 0.0)
    } else {
        let left = (2.0 * ramp_s + cruise_s - tau).max(0.0);
        (dist - accel * left * left / 2.0, accel * left, -accel)
    }
}

/// `sqrt_controller` di master (`AP_Math/control.cpp`), senza il limite sul
/// passo.
fn sqrt_controller(error: f64, p: f64, limit: f64) -> f64 {
    let linear = limit / (p * p);
    if error > linear {
        (2.0 * limit * (error - linear / 2.0)).sqrt()
    } else if error < -linear {
        -(2.0 * limit * (-error - linear / 2.0)).sqrt()
    } else {
        error * p
    }
}

/// La velocità di discesa a `alt` metri (vedi il commento del modulo): mai
/// sotto `|LAND_SPD_MS|`. Consumatore: le prove.
#[cfg(test)]
fn descent_rate(alt: f64, t: &Tuning) -> f64 {
    Descent::new(t).rate(alt)
}

/// La discesa del Land (`land_run_vertical_control`) in forma chiusa, senza
/// passi né cicli (giro 3, I1): la velocità è
/// `clamp(r(e), LAND_SPD_MS, massima)`, con `r` il `sqrt_controller` a `e`
/// metri sopra `LAND_ALT_LOW_M`. Sopra la quota in cui `r` vale la massima
/// si scende alla massima, sotto quella in cui vale `LAND_SPD_MS` a
/// `LAND_SPD_MS`; in mezzo `de/dt = −r(e)`: nel tratto della radice
/// √(e − L/2) cala lineare nel tempo, nel tratto lineare `e` cala
/// esponenziale (L = `WP_ACC_Z` / `PSC_D_POS_P`², il tratto lineare di
/// `sqrt_controller`). Per ogni parametro accettato da `Settings::read`
/// (finito e positivo) tempi e quote sono numeri finiti, o infiniti per una
/// discesa che non finisce mai: mai un calcolo che non finisce.
#[derive(Clone, Copy)]
struct Descent {
    /// `LAND_ALT_LOW_M`, almeno 1 m (`ModeLand::init`).
    low: f64,
    p: f64,
    accel: f64,
    /// `LAND_SPD_MS` e la discesa massima (mai sotto `LAND_SPD_MS`).
    slow: f64,
    max: f64,
}

impl Descent {
    fn new(t: &Tuning) -> Descent {
        let high = if t.land_spd_high > 0.0 {
            t.land_spd_high
        } else {
            t.wp_spd_dn
        };
        Descent {
            low: t.land_alt_low.max(1.0),
            p: t.psc_d_pos_p,
            accel: t.wp_acc_z,
            slow: t.land_spd,
            max: high.max(t.land_spd),
        }
    }

    /// Il tratto lineare di `sqrt_controller`, metri.
    fn linear(&self) -> f64 {
        self.accel / (self.p * self.p)
    }

    /// La velocità di discesa a `alt` metri.
    fn rate(&self, alt: f64) -> f64 {
        let asked = -sqrt_controller(self.low - alt, self.p, self.accel);
        asked.clamp(self.slow, self.max)
    }

    /// I metri sopra `low` in cui il controllore chiede la discesa `rate`
    /// (> 0): l'inverso di `r`.
    fn height_for(&self, rate: f64) -> f64 {
        if rate > self.accel / self.p {
            rate * rate / (2.0 * self.accel) + self.linear() / 2.0
        } else {
            rate / self.p
        }
    }

    /// Le quote dei due cambi: sopra `top` la discesa massima, sotto
    /// `bottom` `LAND_SPD_MS`.
    fn bends(&self) -> (f64, f64) {
        (
            self.low + self.height_for(self.max),
            self.low + self.height_for(self.slow),
        )
    }

    /// I secondi del controllore da `from` a `to` metri sopra `low`
    /// (`from` ≥ `to` > 0).
    fn controller_s(&self, from: f64, to: f64) -> f64 {
        let l = self.linear();
        let mut e = from;
        let mut s = 0.0;
        if e > l {
            let stop = to.max(l);
            s += ((e - l / 2.0).sqrt() - (stop - l / 2.0).sqrt()) / (self.accel / 2.0).sqrt();
            e = stop;
        }
        if e > to {
            s += (e / to).ln() / self.p;
        }
        s
    }

    /// I metri sopra `low` `tau` secondi dopo `from`, con il solo
    /// controllore.
    fn controller_after(&self, from: f64, tau: f64) -> f64 {
        let l = self.linear();
        let (mut e, mut tau) = (from, tau);
        if e > l {
            let k = (self.accel / 2.0).sqrt();
            let floor = (l / 2.0).sqrt();
            let root = (e - l / 2.0).sqrt() - tau * k;
            if root > floor {
                return root * root + l / 2.0;
            }
            tau -= ((e - l / 2.0).sqrt() - floor) / k;
            e = l;
        }
        e * (-self.p * tau).exp()
    }
}

/// Quota e velocità di discesa `tau` secondi dopo l'inizio della discesa da
/// `from` metri; a terra (0, 0).
fn descend(from: f64, tau: f64, t: &Tuning) -> (f64, f64) {
    let d = Descent::new(t);
    let (top, bottom) = d.bends();
    let mut alt = from.max(0.0);
    let mut tau = tau.max(0.0);
    if alt > top {
        let s = (alt - top) / d.max;
        if tau < s {
            return (alt - d.max * tau, d.max);
        }
        tau -= s;
        alt = top;
    }
    if alt > bottom {
        let s = d.controller_s(alt - d.low, bottom - d.low);
        if tau < s {
            let now = d.low + d.controller_after(alt - d.low, tau);
            return (now, d.rate(now));
        }
        tau -= s;
        alt = bottom;
    }
    let now = alt - d.slow * tau;
    if now > 0.0 {
        (now, d.slow)
    } else {
        (0.0, 0.0)
    }
}

/// I secondi della discesa da `from` metri fino a terra.
fn descent_s(from: f64, t: &Tuning) -> f64 {
    let d = Descent::new(t);
    let (top, bottom) = d.bends();
    let mut alt = from.max(0.0);
    let mut s = 0.0;
    if alt > top {
        s += (alt - top) / d.max;
        alt = top;
    }
    if alt > bottom {
        s += d.controller_s(alt - d.low, bottom - d.low);
        alt = bottom;
    }
    // Con `LAND_SPD_MS` 0 la discesa non tocca mai terra, come la scheda.
    if alt > 0.0 {
        s + alt / d.slow
    } else {
        s
    }
}

/// La frenata da un moto con l'accelerazione `accel`: direzione, velocità
/// iniziale, durata e punto d'arrivo.
#[derive(Clone, Copy, Debug)]
struct Brake {
    from: Kin,
    accel: f64,
    dir: [f64; 2],
    speed: f64,
    duration_s: f64,
    stop: [f64; 2],
}

impl Brake {
    fn new(from: Kin, accel: f64) -> Brake {
        let speed = from.vn.hypot(from.ve);
        let dir = if speed > 0.0 {
            [from.vn / speed, from.ve / speed]
        } else {
            [0.0, 0.0]
        };
        let duration_s = speed / accel;
        let length = speed * duration_s / 2.0;
        Brake {
            from,
            accel,
            dir,
            speed,
            duration_s,
            stop: [from.north + dir[0] * length, from.east + dir[1] * length],
        }
    }

    /// Posizione e velocità orizzontali a `tau` secondi, nella cinematica con
    /// la quota `alt` e la velocità verticale `vu`.
    fn at(&self, tau: f64, alt: f64, vu: f64) -> Kin {
        let tau = tau.clamp(0.0, self.duration_s);
        let [dn, de] = self.dir;
        let s = self.speed * tau - self.accel * tau * tau / 2.0;
        let v = self.speed - self.accel * tau;
        let a = if tau < self.duration_s {
            -self.accel
        } else {
            0.0
        };
        Kin {
            north: self.from.north + dn * s,
            east: self.from.east + de * s,
            alt,
            vn: dn * v,
            ve: de * v,
            vu,
            an: dn * a,
            ae: de * a,
        }
    }
}

/// Il ritorno (RTL) di master da un moto: frenata, salita al ritorno
/// (`compute_return_target`), tratto dritto fino a casa, sosta, discesa, il
/// rilevamento a terra.
#[derive(Clone, Copy, Debug)]
pub(super) struct ReturnPlan {
    clock: f64,
    yaw: f64,
    tuning: Tuning,
    brake: Brake,
    /// La quota del ritorno.
    target_alt: f64,
    leg_m: f64,
    leg_peak: f64,
    /// Le fine della frenata, della salita, del tratto, della sosta, della
    /// discesa e del rilevamento a terra, in secondi dal comando.
    ends: [f64; 6],
}

impl ReturnPlan {
    fn new(from: Motion, t: &Tuning) -> ReturnPlan {
        let k = from.kin;
        let brake = Brake::new(k, t.wp_acc);
        let [sn, se] = brake.stop;
        let leg_m = sn.hypot(se);
        let floor = RTL_ALT_MIN_M.max(k.alt + t.rtl_climb_min);
        let mut target_alt = t.rtl_alt.max(floor);
        if t.rtl_cone_slope >= RTL_MIN_CONE_SLOPE {
            target_alt = target_alt.min((leg_m * t.rtl_cone_slope).max(floor));
        }
        let target_alt = target_alt.max(k.alt);
        let climb_end = brake.duration_s + (target_alt - k.alt) / t.wp_spd_up;
        let leg_peak = t.return_speed().min((t.wp_acc * leg_m).sqrt());
        let leg_s = if leg_peak > 0.0 {
            leg_m / leg_peak + leg_peak / t.wp_acc
        } else {
            0.0
        };
        let leg_end = climb_end + leg_s;
        let hold_end = leg_end + t.rtl_loiter_s;
        let touchdown = hold_end + descent_s(target_alt, t);
        ReturnPlan {
            clock: from.clock,
            yaw: from.yaw,
            tuning: *t,
            brake,
            target_alt,
            leg_m,
            leg_peak,
            ends: [
                brake.duration_s,
                climb_end,
                leg_end,
                hold_end,
                touchdown,
                touchdown + LAND_DETECT_S,
            ],
        }
    }

    /// Il moto `tau` secondi dopo il comando.
    fn motion(&self, tau: f64) -> Motion {
        let [brake_end, climb_end, leg_end, hold_end, touchdown, _] = self.ends;
        let t = &self.tuning;
        let clock = self.clock + tau;
        let tau = tau.max(0.0);
        let still = |alt: f64, vu: f64| Kin {
            alt,
            vu,
            ..Kin::default()
        };
        let from_alt = self.brake.from.alt;
        let kin = if tau < brake_end {
            self.brake.at(tau, from_alt, 0.0)
        } else if tau < climb_end {
            let alt = from_alt + t.wp_spd_up * (tau - brake_end);
            self.brake.at(tau, alt, t.wp_spd_up)
        } else if tau < leg_end {
            let (s, v, a) = leg(self.leg_m, self.leg_peak, t.wp_acc, tau - climb_end);
            let [fnorth, feast] = self.brake.stop;
            // Verso casa.
            let (dn, de) = (-fnorth / self.leg_m, -feast / self.leg_m);
            Kin {
                north: fnorth + dn * s,
                east: feast + de * s,
                alt: self.target_alt,
                vn: dn * v,
                ve: de * v,
                vu: 0.0,
                an: dn * a,
                ae: de * a,
            }
        } else if tau < hold_end {
            still(self.target_alt, 0.0)
        } else if tau < touchdown {
            let (alt, rate) = descend(self.target_alt, tau - hold_end, t);
            still(alt, -rate)
        } else {
            still(0.0, 0.0)
        };
        let grounded = tau >= touchdown;
        let (roll, pitch) = if grounded {
            (0.0, 0.0)
        } else {
            let (wr, wp) = wobble(clock);
            let (roll, pitch) = tilt(&kin, self.yaw);
            (roll + wr, pitch + wp)
        };
        Motion {
            kin,
            roll,
            pitch,
            yaw: self.yaw,
            grounded,
            clock,
        }
    }

    /// Nel sottomodo LAND dell'RTL (dopo la sosta): `ModeRTL::is_landing`.
    fn landing(&self, tau: f64) -> bool {
        tau >= self.ends[3]
    }
}

/// Un Land sul punto da un moto: senza posizione (`with_position` falso) il
/// drone scivola con la resistenza dell'aria in assetto piano (`nogps_run`),
/// con la posizione frena; la discesa comincia dopo `pause_s`.
#[derive(Clone, Copy, Debug)]
pub(super) struct LandPlan {
    clock: f64,
    yaw: f64,
    tuning: Tuning,
    from: Kin,
    brake: Option<Brake>,
    pause_s: f64,
    /// Il contatto e `land_complete`, in secondi dal comando.
    touchdown: f64,
    complete: f64,
}

impl LandPlan {
    fn new(from: Motion, pause_s: f64, with_position: bool, t: &Tuning) -> LandPlan {
        let touchdown = pause_s + descent_s(from.kin.alt, t);
        LandPlan {
            clock: from.clock,
            yaw: from.yaw,
            tuning: *t,
            from: from.kin,
            brake: with_position.then(|| Brake::new(from.kin, t.wp_acc)),
            pause_s,
            touchdown,
            complete: touchdown + LAND_DETECT_S,
        }
    }

    fn motion(&self, tau: f64) -> Motion {
        let clock = self.clock + tau;
        let tau = tau.max(0.0);
        let (alt, vu) = if tau < self.pause_s {
            (self.from.alt, 0.0)
        } else {
            let (alt, rate) = descend(self.from.alt, tau - self.pause_s, &self.tuning);
            (alt, -rate)
        };
        let grounded = tau >= self.touchdown;
        let kin = match self.brake {
            Some(b) => b.at(tau, alt, vu),
            None => {
                // v = v₀ e^(−k τ): la sola resistenza dell'aria.
                let k = drag_per_s();
                let decay = (-k * tau).exp();
                let gone = (1.0 - decay) / k;
                Kin {
                    north: self.from.north + self.from.vn * gone,
                    east: self.from.east + self.from.ve * gone,
                    alt,
                    vn: self.from.vn * decay,
                    ve: self.from.ve * decay,
                    vu,
                    an: -k * self.from.vn * decay,
                    ae: -k * self.from.ve * decay,
                }
            }
        };
        let kin = if grounded {
            Kin {
                north: kin.north,
                east: kin.east,
                ..Kin::default()
            }
        } else {
            kin
        };
        let (roll, pitch) = if grounded {
            (0.0, 0.0)
        } else {
            let (wr, wp) = wobble(clock);
            let (roll, pitch) = tilt(&kin, self.yaw);
            (roll + wr, pitch + wp)
        };
        Motion {
            kin,
            roll,
            pitch,
            yaw: self.yaw,
            grounded,
            clock,
        }
    }
}

/// Un piano dopo l'andata: ritorno o atterraggio.
#[derive(Clone, Copy, Debug)]
enum Plan {
    Return(ReturnPlan),
    Land(LandPlan),
    Climb(ClimbPlan),
}

impl Plan {
    fn motion(&self, tau: f64) -> Motion {
        match self {
            Plan::Return(p) => p.motion(tau),
            Plan::Land(p) => p.motion(tau),
            Plan::Climb(p) => p.motion(tau),
        }
    }

    /// I secondi dal comando a `land_complete`: mai, per la salita del decollo.
    fn complete_s(&self) -> f64 {
        match self {
            Plan::Return(p) => p.ends[5],
            Plan::Land(p) => p.complete,
            Plan::Climb(_) => f64::INFINITY,
        }
    }

    fn tuning(&self) -> &Tuning {
        match self {
            Plan::Return(p) => &p.tuning,
            Plan::Land(p) => &p.tuning,
            Plan::Climb(p) => &p.tuning,
        }
    }
}

/// Il decollo dell'utente in Guided (NAV_TAKEOFF, `ModeGuided::do_user_takeoff_start_m`,
/// `ArduCopter/mode_guided.cpp`, master): dal punto dove sta, dritto in su fino a `target`
/// metri sopra casa, poi fermo lì sul punto. La salita segue i limiti verticali di
/// `wp_nav` che `do_user_takeoff_start_m` imposta (`wp_and_spline_init_m`): accelera a
/// `WP_ACC_Z` fino a `WP_SPD_UP` e frena allo stesso modo, arrivando ferma alla quota.
/// Semplificazioni, non verificate (lista del banco): il tempo di avvio dei motori prima
/// del distacco e lo strappo del controllore non ci sono (il finto stacca subito); la prua
/// resta quella di terra (`AutoYaw::Mode::HOLD`).
#[derive(Clone, Copy, Debug)]
pub(super) struct ClimbPlan {
    clock: f64,
    yaw: f64,
    tuning: Tuning,
    from: Kin,
    target: f64,
    /// L'accelerazione, la velocità più alta raggiunta e la fine dell'accelerazione,
    /// del tratto a velocità costante e della frenata, in secondi dal comando.
    accel: f64,
    peak: f64,
    ends: [f64; 3],
}

impl ClimbPlan {
    fn new(from: Motion, target: f64, t: &Tuning) -> ClimbPlan {
        let rise = (target - from.kin.alt).max(0.0);
        let accel = t.wp_acc_z.max(f64::MIN_POSITIVE);
        // Il profilo a trapezio, o a triangolo se la quota è troppo vicina per arrivare
        // a `WP_SPD_UP`.
        let peak = t.wp_spd_up.min((accel * rise).sqrt()).max(0.0);
        let ramp_s = peak / accel;
        let ramp_m = peak * ramp_s / 2.0;
        let cruise_s = if peak > 0.0 {
            (rise - 2.0 * ramp_m).max(0.0) / peak
        } else {
            0.0
        };
        ClimbPlan {
            clock: from.clock,
            yaw: from.yaw,
            tuning: *t,
            from: from.kin,
            target,
            accel,
            peak,
            ends: [ramp_s, ramp_s + cruise_s, 2.0 * ramp_s + cruise_s],
        }
    }

    fn motion(&self, tau: f64) -> Motion {
        let clock = self.clock + tau;
        let tau = tau.max(0.0);
        let [up_end, cruise_end, stop] = self.ends;
        let base = self.from.alt;
        let ramp_m = self.peak * up_end / 2.0;
        let (alt, vu) = if tau < up_end {
            (base + self.accel * tau * tau / 2.0, self.accel * tau)
        } else if tau < cruise_end {
            (base + ramp_m + self.peak * (tau - up_end), self.peak)
        } else if tau < stop {
            let left = stop - tau;
            (
                self.target - self.accel * left * left / 2.0,
                self.accel * left,
            )
        } else {
            (self.target, 0.0)
        };
        let kin = Kin {
            north: self.from.north,
            east: self.from.east,
            alt: alt.min(self.target),
            vu,
            ..Kin::default()
        };
        let (wr, wp) = wobble(clock);
        Motion {
            kin,
            roll: wr,
            pitch: wp,
            yaw: self.yaw,
            grounded: false,
            clock,
        }
    }
}

/// La batteria: tensione (V), corrente (A), carica usata da questa
/// accensione (mAh) e la capacità (`BATT_CAPACITY`, mAh).
#[derive(Clone, Copy, Debug)]
pub(super) struct Energy {
    pub(super) volt: f64,
    pub(super) current_a: f64,
    pub(super) consumed_mah: f64,
    capacity_mah: f64,
}

impl Energy {
    /// Per BATTERY_STATUS e SYS_STATUS, mV.
    pub(super) fn mv(&self) -> u16 {
        (self.volt * 1000.0)
            .round()
            .clamp(0.0, f64::from(u16::MAX - 1)) as u16
    }

    /// cA.
    pub(super) fn ca(&self) -> i16 {
        (self.current_a * 100.0)
            .round()
            .clamp(0.0, f64::from(i16::MAX)) as i16
    }

    /// mAh interi.
    pub(super) fn mah(&self) -> i32 {
        self.consumed_mah.round() as i32
    }

    /// La carica rimasta come la scheda (spec §6.6,
    /// `capacity_remaining_pct`): da `BATT_CAPACITY` e dai mAh usati,
    /// troncata; −1 (non nota) con una capacità fino a 10 mAh.
    pub(super) fn remaining_pct(&self) -> i8 {
        if self.capacity_mah <= MIN_CAPACITY_MAH {
            return -1;
        }
        (100.0 * (1.0 - self.consumed_mah / self.capacity_mah))
            .clamp(0.0, 100.0)
            .floor() as i8
    }
}

/// I mAh usati in `s` secondi di volo: l'integrale di 16,1 + 1,4 sin(0,7 s)
/// A.
fn consumed_mah(s: f64) -> f64 {
    let s = s.max(0.0);
    (LOAD_CURRENT_A * s + 1.4 / 0.7 * (1.0 - (0.7 * s).cos())) / 3.6
}

/// La batteria dopo `battery_s` secondi di volo in tutto, in volo
/// (`airborne`) o a riposo, con la capacità `capacity_mah`; i mAh dall'inizio.
pub(super) fn energy(battery_s: f64, airborne: bool, capacity_mah: f64) -> Energy {
    let s = battery_s.max(0.0);
    let (volt, current_a) = if airborne {
        (
            LOAD_VOLT - SAG_V_PER_S * s + 0.03 * (2.1 * s).sin(),
            LOAD_CURRENT_A + 1.4 * (0.7 * s).sin(),
        )
    } else {
        (
            f64::from(BATTERY_MV) / 1000.0 - SAG_V_PER_S * s,
            f64::from(BATTERY_CA) / 100.0,
        )
    };
    Energy {
        volt,
        current_a,
        consumed_mah: consumed_mah(s),
        capacity_mah,
    }
}

/// I `flags` di EKF_STATUS_REPORT `since_s` secondi dopo la perdita del GPS,
/// come master (EKF3 di un elicottero senza flusso ottico né velocità
/// d'aria, `EK3_DRAG_BCOEF` 0). I bit sono verificati in
/// `NavEKF3_core::updateFilterStatus` (`AP_NavEKF3_Control.cpp`): con
/// `AID_ABSOLUTE` e senza `posTimeout` tutti gli 831; dopo `posTimeout`
/// (`doingNormalGpsNav` falso, nessun riferimento orizzontale senza Pitot né
/// resistenza) restano assetto, velocità verticale e quota dal barometro,
/// 37 = 1 + 4 + 32; in `AID_NONE` anche `const_pos_mode`, 165 = 37 + 128. I
/// tempi no: `posRetryTimeNoVel_ms` = 7000 (`AP_NavEKF3.h`) e
/// `tiltDriftTimeMax_ms` = 15000 sono letti, non misurati (`GPS_HOLD_S`,
/// `GPS_NONE_S`, lista del banco).
pub(super) fn gps_lost_flags(since_s: f64) -> u16 {
    if since_s < GPS_HOLD_S {
        BENCH_EKF_FLAGS.bits()
    } else if since_s < GPS_NONE_S {
        FLAGS_NO_POSITION
    } else {
        FLAGS_CONST_POSITION
    }
}

// ---------------------------------------------------------------------------
// La cellula: dove sta il drone, il GPS e l'EKF.
// ---------------------------------------------------------------------------

/// `to - from` in secondi, 0 se `to` è prima.
fn secs_between(from: Instant, to: Instant) -> f64 {
    to.saturating_duration_since(from).as_secs_f64()
}

/// `at` più `s` secondi; `None` se non si può dire.
fn after(at: Instant, s: f64) -> Option<Instant> {
    Duration::try_from_secs_f64(s)
        .ok()
        .and_then(|d| at.checked_add(d))
}

/// Metri a nord e a est di casa in gradi × 10⁷.
fn to_e7(north: f64, east: f64) -> (i32, i32) {
    let lat_deg = f64::from(BENCH_LAT) / 1e7;
    let lat = (north / M_PER_DEG_LAT * 1e7).round() as i32;
    let lon = (east / (M_PER_DEG_LAT * lat_deg.to_radians().cos()) * 1e7).round() as i32;
    (BENCH_LAT.saturating_add(lat), BENCH_LON.saturating_add(lon))
}

/// Quello dell'ambiente che i messaggi leggono: il fix del ricevitore
/// (`fix_type` di GPS_RAW_INT quando c'è), la batteria bassa e la varianza
/// della bussola date dai ganci del finto.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) struct GpsEnv {
    pub(super) fix_type: u8,
    pub(super) gps_lost: bool,
    pub(super) battery_low: bool,
    pub(super) compass_variance: Option<f32>,
}

/// L'EKF rispetto al GPS.
#[derive(Clone, Copy, Debug)]
enum Ekf {
    /// Appena acceso: nessuna origine, `AID_NONE`.
    NoOrigin,
    /// Il GPS in uso.
    Aiding,
    /// GPS perso a `since`; `at` è l'ultimo punto (gradi × 10⁷).
    Lost { since: Instant, at: (i32, i32) },
    /// GPS tornato dopo una perdita di oltre `GPS_NONE_S` cominciata a
    /// `lost`: in `AID_NONE` finché non lo usa di nuovo.
    Realigning { lost: Instant, at: (i32, i32) },
}

/// Quello che il GPS e l'EKF cambiano nei messaggi.
#[derive(Clone, Copy)]
pub(super) struct GpsView {
    /// Il ricevitore ha il fix.
    pub(super) fix: bool,
    /// Latitudine e longitudine dell'EKF quando non sono quelle vere
    /// (gradi × 10⁷): 0 senza origine, l'ultimo punto dopo una perdita.
    pub(super) frozen: Option<(i32, i32)>,
    /// I `flags` di EKF_STATUS_REPORT.
    pub(super) flags: u16,
}

/// Dove è il drone.
#[derive(Clone, Debug)]
enum Phase {
    Ground,
    /// L'andata, dal decollo a `takeoff` sul punto `origin` con la prua
    /// `yaw`.
    Out {
        takeoff: Instant,
        origin: [f64; 2],
        yaw: f64,
    },
    /// Un ritorno o un atterraggio comandato a `ordered`.
    Planned {
        takeoff: Instant,
        ordered: Instant,
        plan: Box<Plan>,
    },
    /// Le levette guidano (Stabilize, AltHold o Loiter, `sim::dynamics`): il corpo
    /// integrato fino a `at` con le levette `input`, il modo `mode` e i parametri `cfg` di
    /// allora, tenuti fino al prossimo `Airframe::drive`.
    Sticks {
        takeoff: Instant,
        body: Box<Body>,
        at: Instant,
        input: PilotInput,
        mode: u32,
        cfg: Box<Cfg>,
    },
}

impl Phase {
    /// Il decollo, in volo.
    fn takeoff(&self) -> Option<Instant> {
        match self {
            Phase::Ground => None,
            Phase::Out { takeoff, .. }
            | Phase::Planned { takeoff, .. }
            | Phase::Sticks { takeoff, .. } => Some(*takeoff),
        }
    }
}

/// La cellula: il moto nel tempo, la batteria, il ricevitore GPS e l'EKF.
/// Non decide niente: decollo, ritorno, atterraggio, sosta e disarmo li
/// chiede `CopterModel`, che la tiene.
#[derive(Clone, Debug)]
pub(super) struct Airframe {
    phase: Phase,
    /// Dove sta a terra (m a nord e a est di casa) e la prua a terra meno
    /// quella del banco (`Pose::at`), dopo un volo.
    parked: [f64; 2],
    yaw_offset: f64,
    /// I secondi dei voli finiti: la tensione non risale.
    flown_s: f64,
    /// I secondi di volo all'ultima accensione: i mAh usati contano da lì.
    boot_flown_s: f64,
    /// Da quando il ricevitore ha il fix senza interruzioni (anche nel
    /// futuro, all'accensione); `None` senza fix.
    fix_since: Option<Instant>,
    /// Da quando il ricevitore acceso dà un fix, se il cielo lo permette
    /// (`COLD_FIX_S` dopo un'accensione a freddo); `None` da spento.
    warm_at: Option<Instant>,
    ekf: Ekf,
    /// La casa è fissata (`update_home_from_EKF`).
    home_set: bool,
    /// Il mondo dell'addestramento (`FakeVehicle::set_world`): lo vede il corpo delle levette.
    world: Option<Arc<World>>,
}

impl Airframe {
    /// La cellula prima della prima accensione: a terra su casa, senza fix né
    /// origine dell'EKF, con la batteria piena.
    pub(super) fn new() -> Airframe {
        Airframe {
            phase: Phase::Ground,
            parked: [0.0, 0.0],
            yaw_offset: 0.0,
            flown_s: 0.0,
            boot_flown_s: 0.0,
            fix_since: None,
            warm_at: None,
            ekf: Ekf::NoOrigin,
            home_set: false,
            world: None,
        }
    }

    /// La scheda si accende a `now`, con il ricevitore GPS che riceve
    /// (`receiving`, un fix 3D dell'ambiente) o no: a freddo (`cold`) il fix
    /// dopo `COLD_FIX_S`, l'EKF senza origine e senza casa finché il GPS non
    /// è buono da `GPS_ALIGN_S`; altrimenti, con il GPS, già allineata (fix,
    /// EKF con il GPS, casa). Senza GPS nessun fix, nessuna origine, nessuna
    /// casa. Il drone resta dove è, e i mAh usati ripartono da 0.
    pub(super) fn power_on(&mut self, now: Instant, cold: bool, receiving: bool) {
        self.boot_flown_s = self.flown_s;
        self.fix_since = None;
        self.ekf = Ekf::NoOrigin;
        self.home_set = false;
        self.warm_at = if cold {
            after(now, COLD_FIX_S)
        } else {
            Some(now)
        };
        if !receiving {
            return;
        }
        self.fix_since = self.warm_at;
        if !cold {
            self.ekf = Ekf::Aiding;
            self.home_set = true;
        }
    }

    /// Il ricevitore acceso a `now` dà già un fix, se l'ambiente lo dà.
    fn warm(&self, now: Instant) -> bool {
        self.warm_at.is_some_and(|w| now >= w)
    }

    pub(super) fn airborne(&self) -> bool {
        !matches!(self.phase, Phase::Ground)
    }

    /// Il moto a `now`, in volo.
    fn motion(&self, now: Instant) -> Option<Motion> {
        match &self.phase {
            Phase::Ground => None,
            Phase::Out {
                takeoff,
                origin,
                yaw,
            } => Some(shifted(
                outbound(secs_between(*takeoff, now), *yaw),
                *origin,
            )),
            Phase::Planned { ordered, plan, .. } => Some(plan.motion(secs_between(*ordered, now))),
            Phase::Sticks { takeoff, .. } => self.body_at(now).map(|b| Motion {
                kin: Kin {
                    north: b.pos[0],
                    east: b.pos[1],
                    alt: b.pos[2],
                    vn: b.vel[0],
                    ve: b.vel[1],
                    vu: b.vel[2],
                    an: b.accel[0],
                    ae: b.accel[1],
                },
                roll: b.att[0],
                pitch: b.att[1],
                yaw: b.att[2],
                grounded: false,
                clock: secs_between(*takeoff, now),
            }),
        }
    }

    /// Il corpo a `now` quando guidano le levette: quello di `at` con il passo fino a
    /// `now` con le levette tenute; mai prima di `at`.
    fn body_at(&self, now: Instant) -> Option<Body> {
        let Phase::Sticks {
            body,
            at,
            input,
            mode,
            cfg,
            ..
        } = &self.phase
        else {
            return None;
        };
        let mut body = (**body).clone();
        body.advance(input, *mode, cfg, secs_between(*at, now));
        Some(body)
    }

    /// Lo stato a `now`, in volo.
    pub(super) fn state(&self, now: Instant, tuning: &Tuning) -> Option<FlightState> {
        match &self.phase {
            Phase::Ground => None,
            Phase::Out {
                takeoff,
                origin,
                yaw,
            } => {
                let mut s = state(secs_between(*takeoff, now), *yaw, tuning);
                s.north_m += origin[0];
                s.east_m += origin[1];
                Some(s)
            }
            Phase::Planned { ordered, plan, .. } => Some(sample(
                secs_between(*ordered, now),
                |x| plan.motion(x),
                plan.tuning(),
            )),
            Phase::Sticks { cfg, .. } => self.body_at(now).map(|b| {
                let motors = b.motors_us(cfg);
                FlightState {
                    north_m: b.pos[0],
                    east_m: b.pos[1],
                    alt_m: b.pos[2],
                    vn: b.vel[0],
                    ve: b.vel[1],
                    vd: -b.vel[2],
                    roll: b.att[0],
                    pitch: b.att[1],
                    yaw: wrap(b.att[2]),
                    rates: b.rates,
                    motors,
                    throttle_pct: cfg.throttle_pct(motors),
                }
            }),
        }
    }

    /// Decolla a `now` dal punto dove sta, con la prua di terra
    /// `ground_yaw` (quella del banco).
    pub(super) fn take_off(&mut self, now: Instant, ground_yaw: f64) {
        if !self.airborne() {
            self.phase = Phase::Out {
                takeoff: now,
                origin: self.parked,
                yaw: wrap(ground_yaw + self.yaw_offset),
            };
        }
    }

    /// Decolla a `now` con le levette (`take_off` è la rotta fissa): il drone parte dal
    /// punto dove sta, con la prua di terra `ground_yaw`, le levette `input` nel modo
    /// `mode` e i motori avviati da `spool_s` secondi. In AltHold e Loiter è il decollo
    /// della scheda (il gas sale con `TKOFF_SLEW_TIME` finché si stacca), in Stabilize
    /// il gas del pilota. Mai se vola già.
    pub(super) fn take_off_with_sticks(
        &mut self,
        now: Instant,
        ground_yaw: f64,
        (input, mode): (PilotInput, u32),
        spool_s: f64,
        t: &Tuning,
    ) {
        if !self.airborne() {
            let yaw = wrap(ground_yaw + self.yaw_offset);
            let [north, east] = self.parked;
            let mut body = if mode == STABILIZE {
                Body::on_ground(north, east, yaw, spool_s)
            } else {
                Body::taking_off(north, east, yaw, spool_s)
            };
            body.set_world(self.world.clone());
            self.phase = Phase::Sticks {
                takeoff: now,
                body: Box::new(body),
                at: now,
                input,
                mode,
                cfg: Box::new(t.dynamics),
            };
        }
    }

    /// Il mondo dell'addestramento (o nessuno): lo vede il corpo delle levette, anche quello
    /// già in volo, dall'ultimo istante che il modello ha visto.
    pub(super) fn set_world(&mut self, world: Option<Arc<World>>) {
        if let Phase::Sticks { body, .. } = &mut self.phase {
            body.set_world(world.clone());
        }
        self.world = world;
    }

    /// C'è un mondo dell'addestramento.
    pub(super) fn has_world(&self) -> bool {
        self.world.is_some()
    }

    /// La piazzola: il drone a terra su casa (l'origine del mondo) con la prua del banco, un
    /// eventuale volo chiuso a `now` (se il modello ha già visto un istante). Chi la chiama
    /// ha già controllato che la scheda sia disarmata.
    pub(super) fn place_on_pad(&mut self, now: Option<Instant>, ground_yaw: f64) {
        if let Some(now) = now {
            self.park(now, ground_yaw);
        }
        self.phase = Phase::Ground;
        self.parked = [0.0, 0.0];
        self.yaw_offset = 0.0;
        // La batteria piena, come a un collegamento nuovo: nessun volo fatto da contare.
        self.flown_s = 0.0;
        self.boot_flown_s = 0.0;
    }

    /// Le levette riprendono il volo dal copione (un ritorno, un Land o una sosta che volano
    /// ancora): il corpo parte dallo stato che il copione ha a `now` (posizione, velocità,
    /// assetto; l'accelerazione verticale e le velocità angolari con una differenza
    /// all'indietro di `SCRIPT_DIFF_S`), come `D_init_controller` e `init_target` alla scheda
    /// quando il modo cambia in volo. Un Land già finito (`land_complete`) o la rotta fissa
    /// dell'andata non si riprendono.
    pub(super) fn resume_with_sticks(
        &mut self,
        now: Instant,
        (input, mode): (PilotInput, u32),
        t: &Tuning,
    ) {
        let Phase::Planned {
            takeoff,
            ordered,
            plan,
        } = &self.phase
        else {
            return;
        };
        let tau = secs_between(*ordered, now);
        if tau >= plan.complete_s() {
            return;
        }
        let (m, back) = (plan.motion(tau), (tau - SCRIPT_DIFF_S).max(0.0));
        let before = plan.motion(back);
        let span = tau - back;
        let slope = |change: f64| if span > 0.0 { change / span } else { 0.0 };
        let k = m.kin;
        // L'assetto è quello che regge l'accelerazione e la resistenza del copione (`tilt`),
        // non il suo `wobble`: l'ondeggiamento è una decorazione del copione, senza
        // l'accelerazione che un assetto vero darebbe; ripreso come assetto reale farebbe
        // partire il drone con una velocità che nessuno ha comandato. La scheda riprende da
        // dove il drone sta, fermo se è fermo.
        let (roll, pitch) = tilt(&k, m.yaw);
        let (roll_before, pitch_before) = tilt(&before.kin, before.yaw);
        let mut body = Body::from_script(
            (
                [k.north, k.east, k.alt],
                [k.vn, k.ve, k.vu],
                [k.an, k.ae, slope(k.vu - before.kin.vu)],
            ),
            (
                [roll, pitch, m.yaw],
                [
                    slope(roll - roll_before),
                    slope(pitch - pitch_before),
                    slope(wrap(m.yaw - before.yaw)),
                ],
            ),
            &t.dynamics,
        );
        body.set_world(self.world.clone());
        self.phase = Phase::Sticks {
            takeoff: *takeoff,
            body: Box::new(body),
            at: now,
            input,
            mode,
            cfg: Box::new(t.dynamics),
        };
    }

    /// Le levette guidano il drone.
    pub(super) fn sticks(&self) -> bool {
        matches!(self.phase, Phase::Sticks { .. })
    }

    /// Il tempo e le levette: il corpo avanza fino a `now` con le levette e il modo di
    /// prima, poi tiene `input`, `mode` e i parametri di `t`. Senza le levette alla guida
    /// non fa niente.
    pub(super) fn drive(&mut self, now: Instant, (input, mode): (PilotInput, u32), t: &Tuning) {
        let Some(body) = self.body_at(now) else {
            return;
        };
        if let Phase::Sticks {
            body: held,
            at,
            input: held_input,
            mode: held_mode,
            cfg,
            ..
        } = &mut self.phase
        {
            **held = body;
            *at = now.max(*at);
            *held_input = input;
            *held_mode = mode;
            **cfg = t.dynamics;
        }
    }

    /// Le levette hanno portato il drone a terra e il rilevatore ha confermato
    /// (`land_complete`): il modello lo posa senza disarmare (in Stabilize la scheda non
    /// disarma da sola, lo fa `auto_disarm_check`).
    pub(super) fn sticks_landed(&self, now: Instant) -> bool {
        self.body_at(now).is_some_and(|b| b.landed())
    }

    /// Comincia `plan`, fatto dal moto a `now`.
    fn start(&mut self, now: Instant, plan: impl FnOnce(Motion) -> Plan) {
        let Some(takeoff) = self.phase.takeoff() else {
            return;
        };
        if let Some(m) = self.motion(now) {
            self.phase = Phase::Planned {
                takeoff,
                ordered: now,
                plan: Box::new(plan(m)),
            };
        }
    }

    /// Il decollo dell'utente in Guided a `now` (`ClimbPlan`): dal punto dove sta, con la
    /// prua di terra `ground_yaw`, fino a `target` metri sopra casa. Mai se vola già.
    pub(super) fn climb_to(&mut self, now: Instant, ground_yaw: f64, target: f64, t: &Tuning) {
        if self.airborne() {
            return;
        }
        let [north, east] = self.parked;
        let ground = Motion {
            kin: Kin {
                north,
                east,
                ..Kin::default()
            },
            roll: 0.0,
            pitch: 0.0,
            yaw: wrap(ground_yaw + self.yaw_offset),
            grounded: true,
            clock: 0.0,
        };
        self.phase = Phase::Planned {
            takeoff: now,
            ordered: now,
            plan: Box::new(Plan::Climb(ClimbPlan::new(ground, target, t))),
        };
    }

    /// Il ritorno a casa (RTL).
    pub(super) fn return_home(&mut self, now: Instant, t: &Tuning) {
        self.start(now, |m| Plan::Return(ReturnPlan::new(m, t)));
    }

    /// Un Land sul punto, dopo `pause_s`, con o senza la posizione.
    pub(super) fn land_here(
        &mut self,
        now: Instant,
        pause_s: f64,
        with_position: bool,
        t: &Tuning,
    ) {
        self.start(now, |m| {
            Plan::Land(LandPlan::new(m, pause_s, with_position, t))
        });
    }

    /// Fermo sul punto dopo un ritorno o un Land, o con le levette alla guida (un modo
    /// dato in volo che non è Stabilize, AltHold o Loiter, i soli che il moto con le
    /// levette conosce): frena come il Land e resta alla quota, senza scendere. In andata
    /// non cambia niente: la rotta fissa continua.
    pub(super) fn hold(&mut self, now: Instant, with_position: bool, t: &Tuning) {
        if matches!(self.phase, Phase::Planned { .. } | Phase::Sticks { .. }) {
            self.land_here(now, f64::INFINITY, with_position, t);
        }
    }

    /// In andata, sulla rotta fissa.
    pub(super) fn outbound(&self) -> bool {
        matches!(self.phase, Phase::Out { .. })
    }

    /// `land_complete`: a terra, o il rilevatore ha confermato il contatto.
    pub(super) fn land_complete(&self, now: Instant) -> bool {
        match &self.phase {
            Phase::Ground => true,
            Phase::Out { .. } => false,
            Phase::Planned { ordered, plan, .. } => {
                secs_between(*ordered, now) >= plan.complete_s()
            }
            Phase::Sticks { .. } => self.body_at(now).is_none_or(|b| b.landed()),
        }
    }

    /// Il ritorno è nel sottomodo LAND (`ModeRTL::is_landing`).
    pub(super) fn rtl_landing(&self, now: Instant) -> bool {
        matches!(&self.phase, Phase::Planned { ordered, plan, .. }
            if matches!(**plan, Plan::Return(p) if p.landing(secs_between(*ordered, now))))
    }

    /// Ferma il volo a `now`: il drone resta dove è, a terra, con la prua
    /// che aveva.
    pub(super) fn park(&mut self, now: Instant, ground_yaw: f64) {
        let Some(takeoff) = self.phase.takeoff() else {
            return;
        };
        if let Some(m) = self.motion(now) {
            self.parked = [m.kin.north, m.kin.east];
            self.yaw_offset = wrap(m.yaw - ground_yaw);
        }
        self.flown_s += secs_between(takeoff, now);
        self.phase = Phase::Ground;
    }

    /// La posizione vera a `now`, gradi × 10⁷.
    fn position_e7(&self, now: Instant) -> (i32, i32) {
        self.motion(now).map_or_else(
            || to_e7(self.parked[0], self.parked[1]),
            |m| to_e7(m.kin.north, m.kin.east),
        )
    }

    fn has_fix(&self, now: Instant) -> bool {
        self.fix_since.is_some_and(|s| now >= s)
    }

    /// Il ricevitore riceve (`!lost`) a `now`; l'EKF segue.
    pub(super) fn track_gps(&mut self, lost: bool, now: Instant) {
        if lost {
            self.fix_since = None;
        } else if self.fix_since.is_none() {
            // Il fix che arriva: non prima che il ricevitore sia pronto.
            self.fix_since = Some(self.warm_at.map_or(now, |w| w.max(now)));
        }
        let fix = self.has_fix(now);
        let good_for = |s: f64| {
            self.fix_since
                .is_some_and(|since| fix && secs_between(since, now) >= s)
        };
        self.ekf = match self.ekf {
            Ekf::NoOrigin if good_for(GPS_ALIGN_S) => {
                self.home_set = true;
                Ekf::Aiding
            }
            Ekf::Aiding if !fix => Ekf::Lost {
                since: now,
                at: self.position_e7(now),
            },
            Ekf::Lost { since, at } if fix => {
                if secs_between(since, now) < GPS_NONE_S {
                    Ekf::Aiding
                } else {
                    Ekf::Realigning { lost: since, at }
                }
            }
            Ekf::Realigning { lost, at } if !fix => Ekf::Lost { since: lost, at },
            Ekf::Realigning { .. } if good_for(GPS_REALIGN_S) => Ekf::Aiding,
            ekf => ekf,
        };
    }

    pub(super) fn has_origin(&self) -> bool {
        !matches!(self.ekf, Ekf::NoOrigin)
    }

    pub(super) fn gps_view(&self, now: Instant) -> GpsView {
        let fix = self.has_fix(now);
        let (frozen, flags) = match self.ekf {
            Ekf::NoOrigin => (Some((0, 0)), FLAGS_CONST_POSITION),
            Ekf::Aiding => (None, BENCH_EKF_FLAGS.bits()),
            Ekf::Lost { since, at } => (Some(at), gps_lost_flags(secs_between(since, now))),
            // In `AID_NONE` con il GPS di nuovo usabile `getLLH` dà il GPS.
            Ekf::Realigning { .. } => (None, FLAGS_CONST_POSITION),
        };
        GpsView { fix, frozen, flags }
    }

    /// La batteria a `now`, con i mAh di questa accensione.
    pub(super) fn energy(&self, now: Instant, settings: &Settings, low: bool) -> Energy {
        let flying_s = self
            .phase
            .takeoff()
            .map_or(0.0, |takeoff| secs_between(takeoff, now));
        let mut e = energy(
            self.flown_s + flying_s,
            self.airborne(),
            settings.batt_capacity_mah,
        );
        e.consumed_mah -= consumed_mah(self.boot_flown_s);
        if low {
            e.volt = LOW_VOLT;
        }
        e
    }

    /// La casa è fissata.
    pub(super) fn home_set(&self) -> bool {
        self.home_set
    }

    /// Quello che i messaggi leggono a `now`, senza le decisioni (armato,
    /// radio, batteria), che aggiunge `CopterModel`.
    pub(super) fn snapshot(&self, now: Instant, settings: &Settings, env: &GpsEnv) -> Snapshot {
        Snapshot {
            air: self.state(now, &settings.tuning),
            energy: self.energy(now, settings, env.battery_low),
            gps: self.gps_view(now),
            fix_type: env.fix_type,
            reporting: env.fix_type >= 2 && !env.gps_lost && self.warm(now),
            compass_variance: env.compass_variance,
            home_set: self.home_set,
            parked_e7: to_e7(self.parked[0], self.parked[1]),
            yaw_offset: self.yaw_offset,
            armed: false,
            rc_receiver: None,
            battery_failsafe: false,
        }
    }

    /// La cellula cambia da sé in futuro (un atterraggio, un allineamento,
    /// i `flags` dopo una perdita del GPS): il modello deve fare i suoi giri.
    pub(super) fn has_changes(&self, now: Instant) -> bool {
        self.next_changes().any(|at| at > now)
    }

    /// I prossimi istanti in cui la cellula cambia da sé.
    fn next_changes(&self) -> impl Iterator<Item = Instant> {
        let landing = match &self.phase {
            Phase::Planned { ordered, plan, .. } => after(*ordered, plan.complete_s()),
            _ => None,
        };
        let aligned = match self.ekf {
            Ekf::NoOrigin => self.fix_since.and_then(|s| after(s, GPS_ALIGN_S)),
            Ekf::Realigning { .. } => self.fix_since.and_then(|s| after(s, GPS_REALIGN_S)),
            _ => None,
        };
        let (hold, none) = match self.ekf {
            Ekf::Lost { since, .. } => (after(since, GPS_HOLD_S), after(since, GPS_NONE_S)),
            _ => (None, None),
        };
        [landing, aligned, hold, none].into_iter().flatten()
    }
}

// ---------------------------------------------------------------------------
// Quello che i messaggi leggono.
// ---------------------------------------------------------------------------

/// Quello che i messaggi del finto leggono a un istante.
#[derive(Clone, Copy)]
pub(super) struct Snapshot {
    /// In volo (dal decollo al disarmo); `None` a terra, dove valgono i rami
    /// del banco in `telemetry`.
    pub(super) air: Option<FlightState>,
    pub(super) energy: Energy,
    pub(super) gps: GpsView,
    /// Il fix dell'ambiente (`FakeVehicle::set_gps_fix`): il `fix_type` di
    /// GPS_RAW_INT quando il ricevitore lo dà.
    pub(super) fix_type: u8,
    /// Il ricevitore dà una lettura con il fix dell'ambiente (2D o più, non
    /// perso, pronto dopo l'accensione), anche quando l'EKF non la usa.
    pub(super) reporting: bool,
    pub(super) compass_variance: Option<f32>,
    /// HOME_POSITION parte solo con la casa fissata.
    pub(super) home_set: bool,
    /// Dove sta a terra, gradi × 10⁷.
    pub(super) parked_e7: (i32, i32),
    /// La prua a terra meno quella del banco, radianti.
    pub(super) yaw_offset: f64,
    pub(super) armed: bool,
    /// Il bit `RC_RECEIVER`: `None` senza radio mai vista, altrimenti se è
    /// sano.
    pub(super) rc_receiver: Option<bool>,
    /// Il failsafe della batteria toglie il bit `BATTERY` dai sani.
    pub(super) battery_failsafe: bool,
}

impl Snapshot {
    /// L'assetto a terra: quello del banco con la prua dell'ultimo
    /// atterraggio.
    pub(super) fn ground_pose(&self, mut pose: Pose) -> Pose {
        pose.yaw = wrap(pose.yaw + self.yaw_offset);
        pose
    }
}

// ---------------------------------------------------------------------------
// I messaggi.
// ---------------------------------------------------------------------------

/// cm/s per GLOBAL_POSITION_INT e GPS_RAW_INT.
fn cms(v: f64) -> i16 {
    (v * 100.0)
        .round()
        .clamp(f64::from(i16::MIN), f64::from(i16::MAX)) as i16
}

/// La prua in centesimi di grado, 0-35999.
fn centidegrees(yaw: f64) -> u16 {
    (yaw.to_degrees().rem_euclid(360.0) * 100.0).round() as u16 % 36_000
}

/// GLOBAL_POSITION_INT in volo: latitudine e longitudine dell'EKF (il punto
/// fermo quando non usa il GPS), e senza il bit della velocità orizzontale
/// `vx` e `vy` valgono 0.
pub(super) fn global_position_int(s: &FlightState, time_boot_ms: u32, gps: &GpsView) -> MavMessage {
    let (lat, lon) = gps.frozen.unwrap_or_else(|| to_e7(s.north_m, s.east_m));
    let relative_alt = (s.alt_m * 1000.0).round() as i32;
    let horizontal = gps.flags & EkfStatusFlags::EKF_VELOCITY_HORIZ.bits() != 0;
    let (vx, vy) = if horizontal {
        (cms(s.vn), cms(s.ve))
    } else {
        (0, 0)
    };
    MavMessage::GLOBAL_POSITION_INT(GLOBAL_POSITION_INT_DATA {
        time_boot_ms,
        lat,
        lon,
        alt: BENCH_ALT_MM.saturating_add(relative_alt),
        relative_alt,
        vx,
        vy,
        vz: cms(s.vd),
        hdg: centidegrees(s.yaw),
    })
}

/// GPS_RAW_INT, a terra (fermo dove sta) e in volo, con il fix
/// dell'ambiente quando il ricevitore lo dà (dal 2D); senza: NO_GPS senza
/// ricevitore, altrimenti NO_FIX (perso, o non ancora dopo l'accensione), 0
/// satelliti, precisioni non note e la posizione di prima (tutto 0 senza
/// origine, come una scheda che non ha mai avuto un fix).
pub(super) fn gps_raw_int(snap: &Snapshot, time_usec: u64) -> MavMessage {
    let (lat, lon, alt, speed, course) = match snap.air.as_ref() {
        Some(s) => {
            let speed = s.ground_speed();
            let course = (speed > 0.0).then(|| centidegrees(s.ve.atan2(s.vn)));
            let (lat, lon) = to_e7(s.north_m, s.east_m);
            (lat, lon, s.alt_m, speed, course)
        }
        None => (snap.parked_e7.0, snap.parked_e7.1, 0.0, 0.0, None),
    };
    let alt = BENCH_ALT_MM.saturating_add((alt * 1000.0).round() as i32);
    let data = if snap.gps.fix || snap.reporting {
        GPS_RAW_INT_DATA {
            time_usec,
            lat,
            lon,
            alt,
            eph: 90,
            epv: 140,
            vel: (speed * 100.0).round() as u16,
            cog: course.unwrap_or(u16::MAX),
            fix_type: gps_fix_type(snap.fix_type),
            satellites_visible: 12,
            ..GPS_RAW_INT_DATA::DEFAULT
        }
    } else {
        let (lat, lon, alt) = match snap.gps.frozen {
            Some((0, 0)) => (0, 0, 0),
            Some((lat, lon)) => (lat, lon, alt),
            None => (lat, lon, alt),
        };
        let fix = snap.fix_type.min(1);
        GPS_RAW_INT_DATA {
            time_usec,
            lat,
            lon,
            alt,
            eph: u16::MAX,
            epv: u16::MAX,
            vel: 0,
            cog: u16::MAX,
            fix_type: gps_fix_type(fix),
            satellites_visible: 0,
            ..GPS_RAW_INT_DATA::DEFAULT
        }
    };
    MavMessage::GPS_RAW_INT(data)
}

/// `fix_type` di GPS_RAW_INT per il fix dell'ambiente (0..=8, vedi
/// `FakeVehicle::set_gps_fix`).
fn gps_fix_type(fix: u8) -> GpsFixType {
    match fix {
        0 => GpsFixType::GPS_FIX_TYPE_NO_GPS,
        1 => GpsFixType::GPS_FIX_TYPE_NO_FIX,
        2 => GpsFixType::GPS_FIX_TYPE_2D_FIX,
        3 => GpsFixType::GPS_FIX_TYPE_3D_FIX,
        4 => GpsFixType::GPS_FIX_TYPE_DGPS,
        5 => GpsFixType::GPS_FIX_TYPE_RTK_FLOAT,
        6 => GpsFixType::GPS_FIX_TYPE_RTK_FIXED,
        7 => GpsFixType::GPS_FIX_TYPE_STATIC,
        _ => GpsFixType::GPS_FIX_TYPE_PPP,
    }
}

/// VFR_HUD in volo: velocità al suolo anche come velocità all'aria (nessun
/// tubo di Pitot), quota sul mare, salita, manetta dalla media dei motori.
pub(super) fn vfr_hud(s: &FlightState) -> MavMessage {
    MavMessage::VFR_HUD(VFR_HUD_DATA {
        airspeed: s.ground_speed() as f32,
        groundspeed: s.ground_speed() as f32,
        alt: (f64::from(BENCH_ALT_MM) / 1000.0 + s.alt_m) as f32,
        climb: -s.vd as f32,
        heading: (centidegrees(s.yaw) / 100) as i16,
        throttle: s.throttle_pct.round().clamp(0.0, 100.0) as u16,
    })
}

/// SERVO_OUTPUT_RAW in volo: i quattro motori, le altre uscite a 0.
pub(super) fn servo_output_raw(s: &FlightState, time_usec: u32) -> MavMessage {
    let [servo1_raw, servo2_raw, servo3_raw, servo4_raw] = s.motors;
    MavMessage::SERVO_OUTPUT_RAW(SERVO_OUTPUT_RAW_DATA {
        time_usec,
        servo1_raw,
        servo2_raw,
        servo3_raw,
        servo4_raw,
        ..SERVO_OUTPUT_RAW_DATA::DEFAULT
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// La prua del banco all'armo, nelle prove.
    const YAW0: f64 = 2.0;
    const T: Tuning = Tuning::BASELINE;

    /// I secondi di volo provati, ogni 0,01 s.
    fn times(from: f64, to: f64) -> impl Iterator<Item = f64> {
        let n = ((to - from) / 0.01).round() as usize;
        (0..=n).map(move |i| from + i as f64 * 0.01)
    }

    fn out(t: f64) -> FlightState {
        state(t, YAW0, &T)
    }

    /// Un elenco di parametri «NOME VALORE», tutto letto: un nome che manca è assente.
    fn lookup(p: &[(String, f32)]) -> std::collections::HashMap<String, f32> {
        p.iter().cloned().collect()
    }

    /// I parametri `pairs` come li serve il finto.
    fn params(pairs: &[(&str, f32)]) -> Vec<(String, f32)> {
        pairs.iter().map(|(n, v)| ((*n).to_string(), *v)).collect()
    }

    /// I parametri del volo letti da un elenco.
    fn read(p: &[(String, f32)]) -> Settings {
        Settings::read(&lookup(p))
    }

    /// La velocità di `at(x)` contro la derivata numerica della sua
    /// posizione.
    fn assert_velocity_matches(x: f64, at: impl Fn(f64) -> FlightState) {
        const H: f64 = 1e-4;
        let (a, s, b) = (at(x - H), at(x), at(x + H));
        let vn = (b.north_m - a.north_m) / (2.0 * H);
        let ve = (b.east_m - a.east_m) / (2.0 * H);
        let vu = (b.alt_m - a.alt_m) / (2.0 * H);
        assert!((vn - s.vn).abs() < 0.01, "a {x} s: {vn} contro {}", s.vn);
        assert!((ve - s.ve).abs() < 0.01, "a {x} s: {ve} contro {}", s.ve);
        assert!((vu + s.vd).abs() < 0.01, "a {x} s: {vu} contro {}", -s.vd);
    }

    #[test]
    fn the_path_starts_at_home_and_climbs() {
        let s = out(0.0);
        assert!(s.north_m.abs() < 1e-9 && s.east_m.abs() < 1e-9);
        assert!(s.alt_m.abs() < 1e-9);
        let s = out(10.0);
        assert!(s.north_m.abs() < 1e-9 && s.east_m.abs() < 1e-9);
        assert!((s.alt_m - 25.0).abs() <= 0.1, "{}", s.alt_m);
        // Sale dritto, mai più veloce di `PILOT_SPD_UP` (2,5 m/s).
        for t in times(0.0, 10.0) {
            assert!(out(t).vd >= -2.5 - 1e-9, "a {t} s");
        }
        assert!(out(5.0).alt_m > 10.0);
    }

    #[test]
    fn the_yaw_turns_slowly_at_takeoff() {
        // Al decollo la prua è quella di terra: nessun salto.
        assert!(wrap(out(0.0).yaw - YAW0).abs() < 1e-9);
        // Fuori dall'ingresso nel giro, dove la deriva del centro fa un
        // gradino di 3° (fra le semplificazioni).
        let entry = circle_start_s();
        for t in times(0.0, 300.0).filter(|t| (t - entry).abs() > 2.0 * RATE_STEP_S) {
            let s = out(t);
            assert!(s.rates[2].abs() < 30f64.to_radians(), "a {t} s");
        }
    }

    #[test]
    fn the_circle_stays_within_70_m_of_home() {
        for t in times(10.0, 300.0) {
            let s = out(t);
            let d = s.north_m.hypot(s.east_m);
            assert!(d < 70.0, "a {t} s: {d} m da casa");
            assert!(s.alt_m > 20.0, "a {t} s: {} m", s.alt_m);
        }
    }

    #[test]
    fn speed_matches_the_path() {
        for t in times(0.005, 300.0).step_by(37) {
            assert_velocity_matches(t, out);
        }
        for t in times(circle_start_s(), 300.0) {
            let s = out(t);
            let speed = s.ground_speed();
            assert!((4.0..=6.0).contains(&speed), "a {t} s: {speed} m/s");
            // Prua lungo la velocità, rollio a destra: gira a destra.
            let off = wrap(s.ve.atan2(s.vn) - s.yaw);
            assert!(off.abs() < 1e-6, "a {t} s: prua fuori rotta di {off}");
            // Dopo l'entrata in virata.
            if t >= circle_start_s() + ROLL_IN_S {
                assert!(s.roll > 0.0, "a {t} s");
            }
        }
        // I limiti della rotta fissa (vedi `not_modelled`).
        for t in times(0.0, 300.0) {
            let s = out(t);
            assert!(s.ground_speed() <= PATH_SPEED_MS, "a {t} s");
            let tilt = PATH_TILT_DEG.to_radians();
            assert!(s.roll.abs() < tilt && s.pitch.abs() < tilt, "a {t} s");
        }
    }

    #[test]
    fn the_battery_sags() {
        let rest = energy(0.0, false, 3300.0);
        assert_eq!(rest.remaining_pct(), 100);
        assert_eq!(
            (rest.mv(), rest.ca(), rest.mah()),
            (BATTERY_MV, BATTERY_CA, 0)
        );
        let early = energy(10.0, true, 3300.0);
        let late = energy(300.0, true, 3300.0);
        assert!(early.volt < rest.volt && late.volt < early.volt);
        assert!(late.consumed_mah > early.consumed_mah && early.consumed_mah > 0.0);
        assert!(late.remaining_pct() < early.remaining_pct());
        assert!((15.0..=18.0).contains(&early.current_a));
        // Dopo il volo, a riposo, la tensione risale ma resta sotto quella di
        // partenza, e i mAh usati restano.
        let rested = energy(300.0, false, 3300.0);
        assert!(rested.volt > late.volt && rested.volt < rest.volt);
        assert_eq!(rested.remaining_pct(), late.remaining_pct());
        // Con una capacità fino a 10 mAh la carica non è nota.
        assert_eq!(energy(0.0, false, 10.0).remaining_pct(), -1);
    }

    #[test]
    fn the_remaining_charge_is_truncated() {
        // 99,6 %: la scheda scrive 99 in un `uint8_t`.
        let e = Energy {
            volt: 11.8,
            current_a: 0.3,
            consumed_mah: 0.004 * 3300.0,
            capacity_mah: 3300.0,
        };
        assert_eq!(e.remaining_pct(), 99);
    }

    #[test]
    fn motors_follow_the_attitude() {
        for t in times(circle_start_s() + ROLL_IN_S, 300.0).step_by(13) {
            let s = out(t);
            assert!(s.roll > 0.0);
            let [m1, m2, m3, m4] = s.motors;
            assert!(
                m2 > m1 && m2 > m4 && m3 > m1 && m3 > m4,
                "a {t} s: {:?}",
                s.motors
            );
            assert!(s.motors.iter().all(|m| (1000..=2000).contains(m)));
        }
    }

    #[test]
    fn gps_loss_flags_follow_master() {
        for (since, flags) in [
            (0.0, 831),
            (6.9, 831),
            (7.1, 37),
            (14.9, 37),
            (15.1, 165),
            (60.0, 165),
        ] {
            assert_eq!(gps_lost_flags(since), flags, "a {since} s");
        }
    }

    /// Un moto fermo `north` m a nord di casa e `alt` m sopra, con prua 0.
    fn hovering(north: f64, alt: f64) -> Motion {
        Motion {
            kin: Kin {
                north,
                alt,
                ..Kin::default()
            },
            roll: 0.0,
            pitch: 0.0,
            yaw: 0.0,
            grounded: false,
            clock: 50.0,
        }
    }

    #[test]
    fn the_return_lands_at_home_never_faster_than_the_board() {
        for start in [3.0, 13.0, 100.0, 237.5] {
            let plan = ReturnPlan::new(outbound(start, YAW0), &T);
            let at = |x: f64| sample(x, |y| plan.motion(y), &T);
            let end = plan.ends[5];
            let landed = at(end);
            assert!(landed.north_m.hypot(landed.east_m) < 1e-6, "da {start} s");
            assert_eq!((landed.alt_m, landed.motors), (0.0, [T.spin_min_us(); 4]));
            // Continuo con l'andata al comando.
            let (before, back) = (out(start), at(0.0));
            assert!((before.north_m - back.north_m).abs() < 1e-9);
            assert!((before.alt_m - back.alt_m).abs() < 1e-9);
            for tau in times(0.005, end).step_by(29) {
                assert_velocity_matches(tau, at);
                let s = at(tau);
                assert!(s.ground_speed() <= T.wp_spd + 1e-9, "a {tau} s");
                // Sotto `LAND_ALT_LOW_M` mai più veloce di `LAND_SPD_MS`.
                if s.alt_m < T.land_alt_low {
                    assert!(s.vd <= T.land_spd + 1e-9, "a {tau} s: {} m/s", s.vd);
                }
                assert!(s.vd <= T.wp_spd_dn + 1e-9);
            }
        }
        // Da 25 m: 15 m al più a 1,5 m/s e 10 m a 0,5 m/s, almeno 30 s.
        assert!(descent_s(25.0, &T) >= 30.0);
    }

    #[test]
    fn the_return_climbs_to_the_return_altitude() {
        // 50 m da casa a 5 m: il cono (3 × 50) non limita, si sale a 15 m.
        let plan = ReturnPlan::new(hovering(50.0, 5.0), &T);
        assert!((plan.target_alt - T.rtl_alt).abs() < 1e-9);
        let leg_start = plan.motion(plan.ends[1] + 0.01);
        assert!((leg_start.kin.alt - T.rtl_alt).abs() < 1e-9);
        // Sopra casa a 5 m: il cono tiene la quota.
        let plan = ReturnPlan::new(hovering(0.0, 5.0), &T);
        assert!((plan.target_alt - 5.0).abs() < 1e-9);
        // Più in alto di `RTL_ALT_M`: non scende.
        let plan = ReturnPlan::new(hovering(50.0, 25.0), &T);
        assert!((plan.target_alt - 25.0).abs() < 1e-9);
    }

    #[test]
    fn the_motion_follows_the_parameters_the_fake_serves() {
        let s = read(&params(&[
            ("RTL_ALT_M", 30.0),
            ("RTL_LOIT_TIME", 2000.0),
            ("RTL_SPEED_MS", 4.0),
            ("LAND_SPD_MS", 1.0),
            ("MOT_SPIN_MIN", 0.1),
        ]));
        let t = s.tuning;
        let plan = ReturnPlan::new(hovering(50.0, 5.0), &t);
        assert!((plan.target_alt - 30.0).abs() < 1e-9);
        assert!((plan.ends[3] - plan.ends[2] - 2.0).abs() < 1e-9);
        assert!((plan.leg_peak - 4.0).abs() < 1e-9);
        assert_eq!(t.spin_min_us(), 1100);
        // Sotto `LAND_ALT_LOW_M` scende a 1 m/s.
        assert!((descent_rate(5.0, &t) - 1.0).abs() < 1e-9);
        // `RTL_CONE_SLOPE` sotto 0,5: nessun cono, sopra casa si sale a 30 m.
        let flat = read(&params(&[("RTL_ALT_M", 30.0), ("RTL_CONE_SLOPE", 0.0)]));
        let plan = ReturnPlan::new(hovering(0.0, 5.0), &flat.tuning);
        assert!((plan.target_alt - 30.0).abs() < 1e-9);
    }

    #[test]
    fn a_land_without_position_drifts_level_and_pauses() {
        let from = outbound(100.0, YAW0);
        let plan = LandPlan::new(from, LAND_PAUSE_S, false, &T);
        let at = |x: f64| sample(x, |y| plan.motion(y), &T);
        // Nella pausa la quota resta.
        assert!((at(3.9).alt_m - from.kin.alt).abs() < 1e-9);
        assert!(at(4.5).alt_m < from.kin.alt);
        // Scivola rallentando, in piano a meno delle oscillazioni.
        assert!(at(5.0).ground_speed() < at(1.0).ground_speed());
        for tau in times(0.005, plan.touchdown).step_by(31) {
            assert_velocity_matches(tau, at);
            let s = at(tau);
            assert!(s.roll.abs() < 0.03 && s.pitch.abs() < 0.03, "a {tau} s");
        }
        assert_eq!(at(plan.complete).alt_m, 0.0);
    }

    #[test]
    fn messages_have_the_right_signs() {
        let gps = GpsView {
            fix: true,
            frozen: None,
            flags: 831,
        };
        // In salita: `vz` negativa (verso il basso), `climb` positiva.
        let climbing = out(5.0);
        let MavMessage::GLOBAL_POSITION_INT(p) = global_position_int(&climbing, 0, &gps) else {
            panic!("GLOBAL_POSITION_INT");
        };
        assert!(p.vz < 0 && p.relative_alt > 0 && p.alt > BENCH_ALT_MM);
        let MavMessage::VFR_HUD(h) = vfr_hud(&climbing) else {
            panic!("VFR_HUD");
        };
        assert!(h.climb > 0.0 && (40..=60).contains(&h.throttle));
        // Accelerando muso giù, frenando muso su con M1 e M3 più alti.
        let accelerating = out(CLIMB_S + 1.0);
        assert!(accelerating.pitch < 0.0);
        let plan = ReturnPlan::new(outbound(100.0, YAW0), &T);
        let braking = sample(0.5, |y| plan.motion(y), &T);
        assert!(braking.pitch > 0.0, "{}", braking.pitch);
        let [m1, m2, m3, m4] = braking.motors;
        assert!(m1 + m3 > m2 + m4, "{:?}", braking.motors);
        // La prua vicino a 360°: sotto 36 000.
        let north = FlightState {
            yaw: -1e-7,
            ..climbing
        };
        let MavMessage::GLOBAL_POSITION_INT(p) = global_position_int(&north, 0, &gps) else {
            panic!("GLOBAL_POSITION_INT");
        };
        assert!(p.hdg < 36_000);
        // Senza il bit della velocità orizzontale: 0.
        let cruising = out(100.0);
        let lost = GpsView { flags: 37, ..gps };
        let MavMessage::GLOBAL_POSITION_INT(p) = global_position_int(&cruising, 0, &lost) else {
            panic!("GLOBAL_POSITION_INT");
        };
        assert_eq!((p.vx, p.vy), (0, 0));
    }

    #[test]
    fn baseline_settings_match_the_parameter_file() {
        let params = crate::sim::baseline_params();
        assert_eq!(read(&params), Settings::BASELINE);
        assert_eq!(read(&[]), Settings::BASELINE);
        // Con i parametri della scheda il finto modella tutto.
        assert_eq!(not_modelled(&lookup(&params)), []);
    }

    #[test]
    fn values_the_fake_does_not_model_are_listed() {
        let listed = not_modelled(&lookup(&params(&[
            ("FS_THR_ENABLE", 5.0),
            ("FS_EKF_ACTION", 2.0),
            ("BATT_FS_LOW_ACT", 7.0),
            ("WP_SPD", 0.0),
            ("RTL_ALT_FINAL_M", 5.0),
            ("BATT_CRT_VOLT", 10.0),
            ("PILOT_SPD_UP", 1.0),
            ("FS_OPTIONS", 64.0),
        ])));
        let found = |name: &str| listed.iter().find(|n| n.name == name).cloned();
        let thr = found("FS_THR_ENABLE").expect("FS_THR_ENABLE");
        assert_eq!(
            (thr.value, thr.acts_as.as_str()),
            (5.0, "FS_THR_ENABLE: RTL")
        );
        assert_eq!(
            found("FS_EKF_ACTION").map(|n| n.acts_as),
            Some("FS_EKF_ACTION = 1".to_string())
        );
        assert_eq!(
            found("BATT_FS_LOW_ACT").map(|n| n.acts_as),
            Some("BATT_FS_LOW_ACT = 1".to_string())
        );
        assert_eq!(
            found("WP_SPD").map(|n| n.acts_as),
            Some("WP_SPD = 10".to_string())
        );
        for name in [
            "RTL_ALT_FINAL_M",
            "BATT_CRT_VOLT",
            "PILOT_SPD_UP",
            "FS_OPTIONS",
        ] {
            assert!(found(name).is_some(), "{name}: {listed:?}");
        }
        assert_eq!(listed.len(), 8, "{listed:?}");
        // I valori modellati non ci sono: 2 per `FS_THR_ENABLE` è RTL.
        let modelled = not_modelled(&lookup(&params(&[
            ("FS_THR_ENABLE", 2.0),
            ("FS_EKF_ACTION", 3.0),
            ("BATT_FS_LOW_ACT", 2.0),
            ("FS_OPTIONS", 8.0),
            ("RTL_ALT_M", 30.0),
        ])));
        assert_eq!(modelled, []);
        // E il finto si comporta come dice l'elenco.
        let s = read(&params(&[("WP_SPD", 0.0)]));
        assert_eq!(
            (thr_action(5.0), s.tuning.wp_spd),
            ((false, ACTION_RTL), 10.0)
        );
    }

    #[test]
    fn fs_thr_enable_follows_master() {
        // 1 e 2 RTL, 3 Land, 0 spento; 4-6 come RTL e 7 come Land, non
        // modellati; ogni altro valore è il `default` di master, Land,
        // modellato (giro 3, M6), anche negativo o non intero come lo legge la
        // scheda.
        let cases = [
            (0.0, (true, ACTION_NONE)),
            (1.0, (true, ACTION_RTL)),
            (2.0, (true, ACTION_RTL)),
            (3.0, (true, ACTION_LAND)),
            (4.0, (false, ACTION_RTL)),
            (6.0, (false, ACTION_RTL)),
            (7.0, (false, ACTION_LAND)),
            (8.0, (true, ACTION_LAND)),
            (255.0, (true, ACTION_LAND)),
            (-1.0, (true, ACTION_LAND)),
            (2.5, (true, ACTION_RTL)),
        ];
        for (v, expected) in cases {
            assert_eq!(thr_action(v), expected, "FS_THR_ENABLE {v}");
            let listed = not_modelled(&lookup(&params(&[("FS_THR_ENABLE", v as f32)])));
            assert_eq!(
                listed.is_empty(),
                expected.0,
                "FS_THR_ENABLE {v}: {listed:?}"
            );
        }
    }

    #[test]
    fn fence_battery_monitor_drag_and_gps_source_are_listed() {
        // Giro 3, M4: i valori della scheda non ci sono, gli altri sì.
        for (name, board, other) in [
            ("FENCE_ENABLE", 0.0, 1.0),
            ("FENCE_AUTOENABLE", 0.0, 1.0),
            ("BATT_MONITOR", 4.0, 0.0),
            ("EK3_DRAG_BCOEF_X", 0.0, 0.5),
            ("EK3_DRAG_BCOEF_Y", 0.0, 0.5),
            ("GPS1_TYPE", 2.0, 0.0),
            ("EK3_SRC1_POSXY", 3.0, 0.0),
        ] {
            assert_eq!(
                not_modelled(&lookup(&params(&[(name, board)]))),
                [],
                "{name}"
            );
            let listed = not_modelled(&lookup(&params(&[(name, other)])));
            assert_eq!(listed.len(), 1, "{name}: {listed:?}");
            assert_eq!((listed[0].name, listed[0].value), (name, other));
        }
    }

    /// I parametri che il volo legge (giro 3, I1).
    const READ: [&str; 23] = [
        "WP_SPD",
        "WP_SPD_UP",
        "WP_SPD_DN",
        "WP_ACC",
        "WP_ACC_Z",
        "RTL_ALT_M",
        "RTL_CLIMB_MIN_M",
        "RTL_CONE_SLOPE",
        "RTL_SPEED_MS",
        "RTL_LOIT_TIME",
        "LAND_SPD_MS",
        "LAND_SPD_HIGH_MS",
        "LAND_ALT_LOW_M",
        "PSC_D_POS_P",
        "MOT_PWM_MIN",
        "MOT_PWM_MAX",
        "MOT_SPIN_MIN",
        "BATT_CAPACITY",
        "BATT_LOW_VOLT",
        "BATT_LOW_TIMER",
        "BATT_FS_LOW_ACT",
        "FS_EKF_ACTION",
        "FS_EKF_THRESH",
    ];

    #[test]
    fn every_parameter_value_ends_in_finite_time() {
        // Giro 3, I1: un valore minuscolo, nullo, negativo, enorme o non
        // finito di ogni parametro letto non fa girare il finto senza fine:
        // i piani si fanno e si campionano, i messaggi escono. Prima del giro 3
        // `LAND_SPD_MS` 1e-30, `RTL_ALT_M` 1e9 con il cono spento o
        // `RTL_CLIMB_MIN_M` 1e9 non finivano.
        let values = [
            f32::from_bits(1),
            1e-30,
            0.0,
            -1.0,
            1e9,
            f32::MAX,
            f32::NAN,
            f32::INFINITY,
            f32::NEG_INFINITY,
        ];
        let gps = GpsView {
            fix: true,
            frozen: None,
            flags: 831,
        };
        for name in READ {
            for v in values {
                let mut pairs = vec![(name, v)];
                if name == "RTL_ALT_M" {
                    pairs.push(("RTL_CONE_SLOPE", 0.0));
                }
                let s = read(&params(&pairs));
                let t = s.tuning;
                for from in [
                    outbound(3.0, YAW0),
                    outbound(100.0, YAW0),
                    hovering(0.0, 0.5),
                ] {
                    let ret = ReturnPlan::new(from, &t);
                    let land = LandPlan::new(from, LAND_PAUSE_S, true, &t);
                    let drift = LandPlan::new(from, 0.0, false, &t);
                    for tau in [0.0, 0.5, 30.0, 1e4, 1e12] {
                        for st in [
                            sample(tau, |y| ret.motion(y), &t),
                            sample(tau, |y| land.motion(y), &t),
                            sample(tau, |y| drift.motion(y), &t),
                        ] {
                            let fields = [
                                st.north_m,
                                st.east_m,
                                st.alt_m,
                                st.vn,
                                st.ve,
                                st.vd,
                                st.roll,
                                st.pitch,
                                st.yaw,
                                st.rates[0],
                                st.rates[1],
                                st.rates[2],
                                st.throttle_pct,
                            ];
                            assert!(
                                fields.iter().all(|f| f.is_finite()),
                                "{name} = {v} a {tau} s: {st:?}"
                            );
                            let (lo, hi) = (t.mot_pwm_min as u16, t.mot_pwm_max as u16);
                            assert!(
                                st.motors.iter().all(|m| (lo..=hi).contains(m)),
                                "{name} = {v} a {tau} s: {:?} fuori da {lo}-{hi}",
                                st.motors
                            );
                            global_position_int(&st, 0, &gps);
                            vfr_hud(&st);
                            servo_output_raw(&st, 0);
                        }
                    }
                }
                let e = energy(1e6, true, s.batt_capacity_mah);
                let _ = (e.mv(), e.ca(), e.mah(), e.remaining_pct());
            }
        }
        // I casi della revisione finiscono, con i tempi lunghi della scheda.
        let slow = read(&params(&[("LAND_SPD_MS", 1e-30)]));
        assert!(descent_s(25.0, &slow.tuning) > 1e29);
        let (alt, rate) = descend(25.0, 3600.0, &slow.tuning);
        assert!(alt > 0.0 && rate > 0.0);
        let high = read(&params(&[("RTL_ALT_M", 1e9), ("RTL_CONE_SLOPE", 0.0)]));
        let plan = ReturnPlan::new(hovering(0.0, 5.0), &high.tuning);
        assert!((plan.target_alt - 1e9).abs() < 1.0);
        assert!(plan.ends.iter().all(|e| e.is_finite()));
        let climb = read(&params(&[("RTL_CLIMB_MIN_M", 1e9)]));
        let plan = ReturnPlan::new(hovering(50.0, 5.0), &climb.tuning);
        assert!(plan.target_alt > 1e8 && plan.ends[5].is_finite());
    }

    #[test]
    fn the_land_speed_is_its_absolute_value_and_zero_never_lands() {
        // `land_run_vertical_control`: `-fabsf(LAND_SPD_MS)`; -0,3 scende
        // a 0,3 m/s, 0 si avvicina a `LAND_ALT_LOW_M` e non tocca mai.
        let negative = read(&params(&[("LAND_SPD_MS", -0.3)])).tuning;
        assert!((descent_rate(5.0, &negative) - 0.3_f32 as f64).abs() < 1e-9);
        assert!(descent_s(25.0, &negative).is_finite());
        let zero = read(&params(&[("LAND_SPD_MS", 0.0)])).tuning;
        assert_eq!(descent_rate(5.0, &zero), 0.0);
        assert!(descent_s(25.0, &zero).is_infinite());
        let (alt, rate) = descend(25.0, 1e6, &zero);
        assert!(alt >= zero.land_alt_low && rate >= 0.0, "{alt} m");
        let (alt, _) = descend(5.0, 1e6, &zero);
        assert!((alt - 5.0).abs() < 1e-9);
        // Entrambi sono modellati; un valore non finito no.
        for v in [0.0, -0.3] {
            assert_eq!(
                not_modelled(&lookup(&params(&[("LAND_SPD_MS", v)]))),
                [],
                "{v}"
            );
        }
        let listed = not_modelled(&lookup(&params(&[("LAND_SPD_MS", f32::NAN)])));
        assert_eq!(listed.len(), 1);
        let nan = read(&params(&[("LAND_SPD_MS", f32::NAN)])).tuning;
        assert_eq!(nan.land_spd, T.land_spd);
    }

    #[test]
    fn the_closed_form_descent_matches_the_controller() {
        // La forma chiusa contro l'integrazione a passi piccoli di
        // `dz/dt = −rate(z)`, con la baseline e con parametri che toccano i
        // tre tratti (massima, controllore, `LAND_SPD_MS`).
        for t in [
            T,
            read(&params(&[("LAND_SPD_HIGH_MS", 3.0), ("PSC_D_POS_P", 0.5)])).tuning,
            read(&params(&[("LAND_ALT_LOW_M", 0.0), ("WP_ACC_Z", 4.0)])).tuning,
        ] {
            let (mut alt, mut elapsed) = (40.0_f64, 0.0);
            let dt = 1e-4;
            while alt > 0.0 {
                alt -= descent_rate(alt, &t) * dt;
                elapsed += dt;
                if ((elapsed / dt).round() as u64).is_multiple_of(50_000) {
                    let (closed, _) = descend(40.0, elapsed, &t);
                    assert!(
                        (closed - alt.max(0.0)).abs() < 0.01,
                        "{elapsed} s: {closed} contro {alt}"
                    );
                }
            }
            assert!(
                (descent_s(40.0, &t) - elapsed).abs() < 0.01,
                "{}",
                descent_s(40.0, &t)
            );
        }
    }
}
