//! Il moto del veicolo finto guidato dalle levette (task 26a, 26b e 26c del piano di Volo): in
//! Stabilize, AltHold e Loiter il drone risponde a rollio, beccheggio, imbardata e gas come
//! ArduCopter, mai più gentile né più pronto. Il volo a copione di `sim::flight` (rotta
//! fissa, RTL, Land, la salita di Guided) resta per i decolli a comando e per i modi che le levette non
//! guidano: chi muove il drone lo decide `Airframe` (`Phase::Sticks` contro `Phase::Out` e
//! `Phase::Planned`), mai tutti e due insieme. Con il mondo dell'addestramento
//! (`FakeVehicle::set_world`, task 26c) il drone urta i solidi e la terra a velocità di
//! schianto; il volo a copione (rotta fissa, RTL, Land, sosta) non lo ha e non urta niente,
//! lato più gentile (un RTL che passa per un paletto lo attraversa: lo vede l'esercizio dai
//! campioni, il finto no).
//!
//! I fatti del firmware, letti su ArduPilot master (la scheda ha ArduCopter V4.8.0-dev) il
//! 04/12/2026:
//! - `ModeStabilize::run` (`ArduCopter/mode_stabilize.cpp`): angoli dalle levette con
//!   `get_pilot_desired_lean_angles_rad` (limite `lean_angle_max_rad`), velocità
//!   d'imbardata dal pilota, `ap.throttle_zero` manda i motori al minimo a terra
//!   (GROUND_IDLE, gas 0 e imbardata azzerata), altrimenti THROTTLE_UNLIMITED, e il gas
//!   con `set_throttle_out(pilot_desired_throttle, true, ...)`, cioè con l'aumento per
//!   l'inclinazione;
//! - `Mode::get_pilot_desired_lean_angles_rad` e `rc_input_to_roll_pitch_rad`
//!   (`ArduCopter/mode.cpp`, `libraries/AP_Math/control.cpp`): il vettore di spinta
//!   orizzontale `tan(angle_max × levetta)` limitato a `tan(angle_limit)`, poi
//!   `pitch = −atan(x)` e `roll = atan(cos(pitch) × y)`; `angle_max` è
//!   `AC_AttitudeControl::lean_angle_max_rad` (`ATC_ANGLE_MAX` fra 10° e 80°, di fabbrica
//!   30°, `AC_AttitudeControl.cpp`);
//! - `Mode::get_pilot_desired_yaw_rate_rads` (`mode.cpp`): `PILOT_Y_RATE` (di fabbrica
//!   202,5°/s, `config.h`) per `input_expo(levetta, PILOT_Y_EXPO)` (`control.cpp`), con la
//!   scuola di `command_model_pilot_y`;
//! - `Mode::get_pilot_desired_throttle` (`mode.cpp`): la corsa del gas con la metà
//!   all'hover (`get_throttle_mid`) e l'expo `−(hover − 0,5) / 0,375`; `hover` è
//!   `MOT_THST_HOVER` (`AP_MotorsMulticopter`, di fabbrica 0,35, limiti
//!   `AP_MOTORS_THST_HOVER_MIN` e `MAX`);
//! - `AC_AttitudeControl::input_euler_angle_roll_pitch_euler_rate_yaw_rad`
//!   (`AC_AttitudeControl.cpp`) con `attitude_command_model` e, in `AP_Math/control.cpp`,
//!   `shape_angle_vel_accel`, `shape_pos_vel_accel`, `sqrt_controller`,
//!   `sqrt_controller_accel` e `shape_accel`: l'obiettivo d'assetto non salta alla
//!   levetta, ma si muove con un'accelerazione massima (`ATC_ACC_R_MAX`, `ATC_ACC_P_MAX`,
//!   `ATC_ACC_Y_MAX`) e un jerk di accelerazione ÷ `ATC_INPUT_TC` (`ATC_INPUT_TC` 0,10 s
//!   di fabbrica per Copter; l'imbardata usa `PILOT_Y_RATE_TC`, 0: dieci passi del
//!   ciclo di 2,5 ms a 400 Hz, `SCHED_LOOP_RATE`); le formule sono portate tali e quali
//!   (un asse alla volta);
//! - `AC_AttitudeControl_Multi::get_throttle_boosted` (`AC_AttitudeControl_Multi.cpp`):
//!   gas × (10 × cos dell'inclinazione, fra 0 e 1) ÷ cos dell'inclinazione obiettivo
//!   (fra 0,1 e 1), con `ATC_ANGLE_BOOST`;
//! - `Thrust_Linearization::apply_thrust_curve_and_volt_scaling`
//!   (`AP_Motors_Thrust_Linearization.cpp`) e `thrust_to_actuator`: la spinta (lineare
//!   col gas) diventa l'uscita del motore con `MOT_THST_EXPO` (di fabbrica 0,65),
//!   `MOT_SPIN_MIN` e `MOT_SPIN_MAX`; la spinta di `MOT_THST_HOVER` regge il peso;
//! - `AP_MotorsMulticopter::output_logic` (`AP_MotorsMulticopter.cpp`): a terra con gas 0
//!   i motori stanno a `MOT_SPIN_ARM` (GROUND_IDLE), poi salgono al minimo e il tetto
//!   della spinta cresce da 0 in `MOT_SPOOL_TIME` (SPOOLING_UP): la spinta non è
//!   istantanea;
//! - `Copter::update_land_detector` (`ArduCopter/land_detector.cpp`, costanti in
//!   `config.h`): atterrato dopo `LAND_DETECTOR_TRIGGER_SEC` = 1 s con i motori al minimo,
//!   obiettivo d'inclinazione sotto 15° (`LAND_CHECK_LARGE_ANGLE_RAD`), errore d'assetto
//!   sotto 30° (`LAND_CHECK_ANGLE_ERROR_DEG` = 30, «maximum angle error to be considered
//!   landing»: la condizione `angle_error > 30` con `get_att_error_angle_deg`, l'angolo fra
//!   il vettore di spinta obiettivo e quello vero; `Body::thrust_error_deg`),
//!   accelerazione filtrata a 1 Hz sotto `LAND_DETECTOR_ACCEL_MAX` = 1 m/s² e velocità
//!   verticale sotto `LAND_DETECTOR_VEL_Z_MAX` = 1 m/s;
//! - `ModeAltHold::run` (`mode_althold.cpp`) e `Mode::get_alt_hold_state_D_ms` (`mode.cpp`):
//!   angoli dalle levette (`get_pilot_desired_lean_angles_rad`), imbardata come
//!   Stabilize, salita dal gas (`D_set_pos_target_from_climb_rate_ms`), poi
//!   `input_euler_angle_roll_pitch_euler_rate_yaw_rad` e `D_update_controller`. Gli stati:
//!   a terra con il gas nella banda o sopra i motori vanno a THROTTLE_UNLIMITED (sotto la
//!   banda restano a GROUND_IDLE), e `takeoff.triggered_ms` fa decollare con `land_complete`
//!   vero, la salita chiesta positiva e i motori in THROTTLE_UNLIMITED;
//! - `Copter::get_pilot_desired_climb_rate_ms` (`Attitude.cpp`): `THR_DZ` fra 0 e 400, banda
//!   `metà corsa ± THR_DZ`, sopra `PILOT_SPD_UP` × (gas − cima) ÷ (1000 − cima), sotto la
//!   velocità di discesa × (gas − fondo) ÷ fondo; `get_pilot_speed_dn_ms` dà `PILOT_SPD_DN`
//!   o, se 0, `PILOT_SPD_UP`; senza un ingresso valido 0 (le velocità «adjusted» per
//!   l'inseguimento del suolo non servono senza telemetro);
//! - `AC_PosControl::D_set_pos_target_from_climb_rate_ms`, `input_vel_accel_D_m`,
//!   `D_set_max_speed_accel_m` (`AC_PosControl.cpp`) con `update_pos_vel_accel`,
//!   `shape_vel_accel` e `shape_accel` (`control.cpp`): la salita chiesta diventa una
//!   traiettoria con l'accelerazione `PILOT_ACC_Z` (di fabbrica 2,5 m/s², `g2.pilot_accel_d_mss`)
//!   e il jerk `PSC_D_JERK` (5 m/s³), e `D_update_controller`: P sulla quota (`PSC_D_POS_P`),
//!   P sulla velocità (`PSC_D_VEL_P`), l'accelerazione desiderata che si somma, e il gas
//!   ne esce con `set_throttle_out(.., true, POSCONTROL_THROTTLE_CUTOFF_FREQ_HZ)`, un
//!   filtro a 2 Hz (`AC_PosControl.h`);
//! - `Mode::_TakeOff::start_m` e `do_pilot_takeoff_ms` (`takeoff.cpp`): a terra il gas
//!   dell'attitude controller sale di `G_Dt ÷ TKOFF_SLEW_TIME` (2 s di fabbrica) senza
//!   filtro, e `land_complete` passa a falso quando il gas arriva a `min(TKOFF_THR_MAX,
//!   0,9)` (0,9), l'accelerazione stimata a metà dell'accelerazione massima verticale, o
//!   la velocità stimata a quella chiesta (fra il 10 e il 50 % della salita massima);
//! - `ModeLoiter::run` (`mode_loiter.cpp`) e `AC_Loiter` (`AC_Loiter.cpp`): gli angoli del
//!   pilota con `get_angle_max_rad` (`LOIT_ANG_MAX`, o a 0 due terzi di `ATC_ANGLE_MAX`),
//!   `set_pilot_desired_acceleration_rad` (l'accelerazione chiesta e quella prevista con
//!   `command_model_rate_predictor`, lo stesso formatore dell'assetto), e
//!   `calc_desired_velocity`: la velocità desiderata integra l'accelerazione prevista,
//!   la resistenza è `accelerazione massima del pilota × velocità ÷ LOIT_SPEED_MS`, il
//!   freno parte dopo `max(LOIT_BRK_DELAY, dt)` dall'ultima levetta mossa e vale
//!   `sqrt_controller(velocità, PSC_NE_VEL_P × 0,5, LOIT_BRK_JRK_M)` al più `LOIT_BRK_ACC_M`,
//!   con il jerk `LOIT_BRK_JRK_M`; `AC_PosControl::NE_update_controller` (P sulla posizione
//!   con la correzione al più `LOITER_VEL_CORRECTION_MAX_MS` = 2 m/s, PI sulla velocità
//!   `PSC_NE_VEL_P` e `PSC_NE_VEL_I`, accelerazione desiderata sommata, limite di
//!   inclinazione, `accel_NE_mss_to_lean_angles_rad`); la correzione di posizione ha per
//!   accelerazione il minimo fra `LOIT_ACC_MAX_M` e `g × tan(ATC_ANGLE_MAX)`
//!   (`sanity_check_params`);
//! - l'errore massimo di posizione, riletto su master (`AC_Loiter.cpp`,
//!   `libraries/AC_PID/AC_P_2D.cpp` e `AC_P_1D.cpp`): `init_target` dà a `AC_P_2D`
//!   `LOITER_POS_CORRECTION_MAX_M` = 2 m (`NE_set_pos_error_max_m`), che si aggiunge come
//!   secondo limite a quello di `set_limits` (`inv_sqrt_controller` della velocità di
//!   correzione, di `PSC_NE_POS_P` e dell'accelerazione di correzione): vale il minore;
//!   `update_all` limita la lunghezza
//!   dell'errore e **riscrive il bersaglio** a `misura + errore`, così il bersaglio non
//!   scappa dal drone (`Cfg::pos_error_max_ne`). In verticale `AC_P_1D::update_all` fa lo
//!   stesso fra l'errore minimo e massimo che `D_set_correction_speed_accel_m` ricava con
//!   `inv_sqrt_controller` dalle velocità del pilota, `PSC_D_POS_P` e `PILOT_ACC_Z`
//!   (2,5 m con i valori di fabbrica, `Cfg::climb_error_limits`);
//! - `Copter::set_mode` (`mode.cpp`): un modo con `requires_position()` si rifiuta con
//!   «requires position» se la posizione non c'è; `ModeLoiter::requires_position` vale vero
//!   e quello di `ModeAltHold` falso (`mode.h`);
//! - `Copter::crash_check` (`ArduCopter/crash_check.cpp`, riletto su master il 04/12/2026):
//!   disarma con «Crash: Disarming» (EMERGENCY) dopo 2 s (`CRASH_CHECK_TRIGGER_SEC`) con la
//!   scheda armata, in volo (non `land_complete`), `FS_CRASH_CHECK` acceso (di fabbrica 1:
//!   `GSCALAR(fs_crash_check, "FS_CRASH_CHECK", 1)` in `ArduCopter/Parameters.cpp`),
//!   inclinazione oltre 15° (`CRASH_CHECK_ANGLE_MIN_DEG`), errore d'assetto oltre 30°
//!   (`CRASH_CHECK_ANGLE_DEVIATION_DEG`, `get_att_error_angle_deg`), accelerazione filtrata a
//!   1 Hz sotto 3 m/s² (`CRASH_CHECK_ACCEL_MAX`) e velocità sotto 10 m/s
//!   (`CRASH_CHECK_SPEED_MAX`): sono le condizioni di un drone che si è rovesciato, che il
//!   corpo rigido del finto (cade in piano, con l'obiettivo in piano) non raggiunge mai;
//! - il cambio di modo dal copione alle levette (`ModeAltHold::init` in `mode_althold.cpp`,
//!   `ModeLoiter::init` in `mode_loiter.cpp`, `AC_Loiter::init_target` in `AC_Loiter.cpp`,
//!   `AC_PosControl::D_init_controller`, `NE_init_controller` e
//!   `NE_relax_velocity_controller` in `AC_PosControl.cpp`, `Copter::exit_mode` in
//!   `mode.cpp`, riletti su master il 04/12/2026): i comandi tornano subito. Loiter parte da
//!   posizione e velocità del drone (`NE_init_controller`, con l'accelerazione obiettivo che
//!   decade verso zero, `POSCONTROL_RELAX_TC`) e dall'assetto obiettivo che ha. Il controllore
//!   verticale si inizializza dallo stato (`D_init_controller`: quota, velocità e
//!   accelerazione stimate, l'accelerazione entro il massimo) solo se non ha girato nel ciclo
//!   prima (`D_is_active`): RTL e Land lo fanno girare a ogni ciclo, quindi dopo di loro la
//!   scheda continua con il bersaglio del loro controllore. `exit_mode` ferma un decollo in
//!   corso (`takeoff_stop`) e, da un modo con il gas manuale a uno automatico in volo, regola
//!   l'integrale d'accelerazione sul gas del pilota (non modellato: il PID d'accelerazione
//!   non c'è).
//!
//! Non verificati (costanti con il nome; lista del banco del task 30):
//! `ATT_FOLLOW_S` (il ritardo con cui l'assetto vero segue l'obiettivo: sulla scheda lo
//! decidono i guadagni del rate controller e il F450; è un'ipotesi, e se è più corto del
//! vero il finto è più pronto), che la spinta che regge il peso sia davvero
//! `MOT_THST_HOVER` (sul F450 va misurata), e la resistenza dell'aria
//! (`flight::drag_per_s`, tarata sui −6° del giro a 5 m/s). Con AltHold e Loiter si
//! aggiunge da misurare sul F450 la risposta verticale (il ciclo d'accelerazione della
//! scheda non è modellato, vedi sotto), la frenata di Loiter (spazio e tempo di arresto
//! da 12,5 m/s), il tempo di distacco in AltHold (con `TKOFF_SLEW_TIME` 2 s il finto stacca
//! a circa 0,8 s) e l'inclinazione vera in Loiter a 12,5 m/s (nel finto circa 15-22°). Con il
//! mondo dell'addestramento: `CRASH_VZ_MPS` e `DRONE_RADIUS_M` (di `training`) e
//! `CONTACT_SINK_M` (quanto il drone resta dentro il solido che urta, scelta del programma).
//!
//! Semplificazioni, ognuna con il suo lato:
//! - rollio e beccheggio si modellano come due assi indipendenti (le accelerazioni
//!   massime non passano da Euler ai corpi): nessuna differenza per angoli piccoli; vicino
//!   al limite d'inclinazione l'errore sul dinamismo non ha un lato noto (non
//!   verificato), qualche grado al più;
//! - lo stato del drone è un corpo rigido: gli assi del rate controller e i motori non
//!   si modellano, le quattro uscite sono uguali fra loro (niente miscela di rollio,
//!   beccheggio e imbardata): i sensori vedono la stessa spinta su ogni motore, lato
//!   **più gentile** (nessuna differenza fra i motori in una virata o in un'imbardata);
//! - la resistenza dell'aria è solo orizzontale e lineare, tarata a 5 m/s: sopra quella
//!   velocità sottostima la vera (a 30° d'inclinazione la velocità limite del finto è di
//!   circa 27 m/s), quindi il drone è **più pronto** a prendere velocità e più lungo a
//!   fermarsi; la verticale non c'è (un drone in caduta non ha velocità terminale); niente
//!   vento, terra piana alla quota 0: **più gentile**, e la vista lo dice («Senza vento»);
//! - un salto d'orologio oltre `MAX_ADVANCE_S` (60 s) in una chiamata non si integra: il
//!   corpo resta fermo nel tempo scartato, **più gentile** (niente deriva né caduta in
//!   quel tempo), e il passo fisico resta sempre sotto `SUBSTEP_S`;
//! - il contatto con la terra è un arresto (niente rimbalzo né strisciamento): **più
//!   gentile** di una scheda vera. Con il mondo dell'addestramento (`training::contact_timed`
//!   con il passo vero, mai `contact`) un solido ferma il drone sul posto, dentro il solido
//!   ingrossato di `CONTACT_SINK_M`, e lo lascia cadere fermo in orizzontale (anche
//!   se lo ha toccato di lato, anche radente contro un cono o a meno di 10 cm sotto la cima di
//!   un paletto; se il passo che lo ha colpito scendeva più di quanto andava di lato, sta
//!   fermo lì sopra come sulla terra, anche su un cono, dove un drone vero scivolerebbe giù
//!   lungo il fianco: lato non noto, come il rimbalzo che non c'è), e la terra con una
//!   velocità verticale oltre `CRASH_VZ_MPS` lo segna schiantato; senza mondo nessuno
//!   schianto e nessun solido. Il drone schiantato ha i motori al minimo (spinta zero,
//!   subito) e cade in piano senza più ascoltare le levette finché il rilevatore non lo
//!   posa: la scheda non spegne i motori di
//!   un drone che ha urtato e il pilota ne conserva il controllo, lato **più severo**. Il
//!   finto non disarma e non manda il testo di `crash_check` (le sue condizioni, sopra, non si
//!   verificano per un corpo che cade in piano, e quanto un drone vero urtando un paletto si
//!   rovesci non è verificato): resta armato a terra, come chiede il piano, lato **più
//!   severo** del disarmo. Il corpo schiantato sta fermo dentro il solido ingrossato (o
//!   sulla sua cima) finché non si disarma: un decollo nuovo prima di «Ricomincia» è già
//!   dentro, si schianta subito e non si stacca mai, quindi si ricomincia solo da disarmato
//!   (`FakeVehicle::place_on_pad`). Il finto non ha un recinto: uscire dall'area non fa
//!   niente;
//! - a terra con il gas sotto l'hover il corpo resta in piano; la scheda risulterebbe
//!   «in volo» appena il gas esce da zero, il finto lo dice dal decollo;
//! - il gas con il filtro `PILOT_THR_FILT` (di fabbrica 0) non è modellato: nessuna
//!   differenza finché è 0, e con un valore maggiore il finto è **più pronto** sul gas;
//! - il rilascio graduale dei motori (SPOOLING_DOWN di `output_logic`) non è modellato:
//!   a gas zero la spinta del finto va a zero subito e, al ritorno del gas, riparte dalla
//!   salita completa dei motori, mentre la scheda scende dolcemente (circa
//!   `MOT_SPOOL_TIME`) e, se il gas risale durante la discesa, riprende subito (letto sul
//!   master da chi ha rivisto il task, 04/12/2026): il finto è **più severo** della
//!   scheda su un «gas a zero e riprendi», e in AltHold e Loiter l'attesa dei motori per
//!   un decollo riparte da zero ogni volta che la levetta scende sotto la banda;
//! - il rilevatore d'atterraggio non ha `throttle_mix_at_min` né `contact`: oltre a queste
//!   due condizioni non è verificato che manchi altro;
//! - AltHold e Loiter, ciclo verticale: il PID d'accelerazione della scheda (`PSC_D_ACC_*`)
//!   non c'è, il corpo ha l'accelerazione che l'obiettivo chiede, senza ritardo né errore
//!   (la spinta è l'hover scalato, con il filtro a 2 Hz e il ritardo dei motori che sono
//!   veri): **più pronto** del vero, di quanto va misurato sul F450; del suo integrale resta
//!   solo l'effetto a terra: fermo con l'obiettivo di quota sotto la terra (un appoggio,
//!   anche con la levetta tornata al centro) il gas va al minimo subito, dove la scheda ci
//!   arriva integrando, e il rilevatore d'atterraggio conta (**più pronto**); I e D della
//!   velocità (0 di fabbrica), i filtri dei PID e i limiti di saturazione dei motori
//!   (`motors.limit`) non si modellano; il limite d'inclinazione di
//!   `get_althold_lean_angle_max_rad` (`acos(gas ÷ (0,8 × spinta massima))` con costante di
//!   tempo di 1 s) non c'è: sopra circa 0,69 di gas il finto si inclinerebbe più del
//!   vero, lato **più pronto**; `PILOT_TKO_ALT_M` (0 di fabbrica) è ignorato;
//! - Loiter: l'assetto segue l'accelerazione obiettivo con lo stesso formatore a un asse
//!   per volta di Stabilize e non con la conversione del vettore di spinta di
//!   `input_thrust_vector_rate_heading_rads` (lato non noto, non verificato), il PID
//!   d'accelerazione limita con `limit_accel_xy` e il finto con la sola lunghezza del
//!   vettore, il D della velocità (`PSC_NE_VEL_D`), i filtri a 5 Hz, l'anti-saturazione
//!   dell'integrale non si modellano (lato non noto), come `soften_for_landing` (a terra non
//!   cambia niente: il corpo sta in piano) e l'inseguimento del suolo; la posizione che
//!   il controllore vede è quella vera (sensori perfetti): senza il GPS il finto non
//!   cambia da solo, lo fa il modello della scheda (`sim::copter`: «requires position»
//!   al cambio di modo, il failsafe dell'EKF dopo la perdita);
//! - il flag «in volo» del modello (`land_complete` falso) sale al via del decollo e non
//!   quando la scheda vede il distacco (fino a circa 1 s dopo, `TKOFF_SLEW_TIME` permettendo),
//!   e il lato è doppio: per quel tempo il finto rifiuta e fa meno cose a terra, lato
//!   **più severo**, e ciò che la stazione legge (il battito attivo, lo stato esteso «in
//!   volo», i secondi in aria di un esercizio) dice «in volo» in anticipo, lato **più
//!   pronto**; gli stati a terra di AltHold (Landed_Pre_Takeoff, Landed_Ground_Idle) non
//!   sono nel corpo, che a terra e atterrato non esiste: li fa il modello della scheda;
//! - il cambio di modo a metà della rampa di decollo (da AltHold a Loiter e ritorno): la
//!   scheda ferma il decollo (`Copter::exit_mode` chiama `takeoff_stop`, `takeoff.cpp`
//!   `_TakeOff::stop`) e dà `land_complete` falso se il gas ha già superato
//!   `get_non_takeoff_throttle` (circa metà hover), altrimenti il nuovo modo riavvia il
//!   decollo dallo stesso gas; il finto tiene la stessa rampa in tutti e due i
//!   casi: la differenza sta nei primi 0,35 s circa della rampa (da metà hover all'hover a
//!   0,5 al secondo), quando la scheda passa al controllo di quota e il finto resta sulla
//!   rampa fino ai tre criteri del distacco; quanto la spinta cambi in quel tratto non è
//!   verificato, e per il resto il moto è lo stesso: lato non noto;
//! - il passaggio dal copione (RTL, Land, sosta) alle levette: il corpo parte dallo stato che
//!   il copione ha in quel momento (`Airframe::resume_with_sticks`, `Body::from_script`:
//!   posizione, velocità e assetto del copione, accelerazione verticale e velocità angolari
//!   con una differenza all'indietro di 20 ms, spinta che regge quel moto, obiettivo d'assetto
//!   uguale all'assetto) e il controllore verticale riparte da lì come `D_init_controller`,
//!   mentre la scheda, dove il controllore di quota ha girato nel ciclo prima (`D_is_active`),
//!   continua con il bersaglio di RTL o Land: la differenza è l'errore d'inseguimento del
//!   copione, di segno non noto e piccolo (lato non noto). Un Land o un ritorno già finito
//!   (`land_complete`) e la rotta fissa dell'andata (i decolli dei ganci) non si
//!   riprendono.

use std::sync::Arc;

use crate::checks::ParamLookup;
use crate::pilot::board::{BoardModel, Ch};
use crate::training::{contact_timed, is_crash, Contact, World, P3};

use super::flight::{drag_per_s, G};

/// I numeri di modo di Stabilize, AltHold e Loiter (`custom_mode` di ArduCopter): i tre
/// modi con le levette del finto.
pub(super) const STABILIZE: u32 = 0;
pub(super) const ALT_HOLD: u32 = 2;
pub(super) const LOITER: u32 = 5;

/// Il modo è uno di quelli che il finto vola con le levette.
pub(super) fn is_sticks_mode(mode: u32) -> bool {
    matches!(mode, STABILIZE | ALT_HOLD | LOITER)
}

/// `ROLL_PITCH_YAW_INPUT_MAX` (`config.h`): la corsa di `control_in` su rollio,
/// beccheggio e imbardata.
const ANGLE_IN_MAX: f64 = 4500.0;
/// Il ritardo con cui l'assetto segue l'obiettivo, s. Non verificato (vedi il commento
/// del modulo, lista del banco).
const ATT_FOLLOW_S: f64 = 0.06;
/// `AC_ATTITUDE_CONTROL_ANGLE_LIMIT_MIN` e `MAX` di Copter, gradi.
const ANGLE_LIMIT_MIN_DEG: f64 = 10.0;
const ANGLE_LIMIT_MAX_DEG: f64 = 80.0;
/// `rc_input_to_roll_pitch_rad` limita `angle_max` a 85°.
const ANGLE_MAX_CAP_DEG: f64 = 85.0;
/// `AP_MOTORS_THST_HOVER_MIN` e `AP_MOTORS_THST_HOVER_MAX`.
const THST_HOVER_MIN: f64 = 0.125;
const THST_HOVER_MAX: f64 = 0.6875;
/// `minimum_spool_time` di `output_logic`, s.
const MIN_SPOOL_S: f64 = 0.05;
/// `LAND_DETECTOR_TRIGGER_SEC`, `LAND_DETECTOR_ACCEL_MAX`, `LAND_DETECTOR_VEL_Z_MAX` e
/// `LAND_DETECTOR_ACCEL_LPF_CUTOFF` di `config.h`; `LAND_CHECK_LARGE_ANGLE_RAD` (15°) e,
/// sotto, `LAND_CHECK_ANGLE_ERROR_DEG` di `land_detector.cpp`.
const LAND_TRIGGER_S: f64 = 1.0;
const LAND_ACCEL_MAX: f64 = 1.0;
const LAND_VEL_Z_MAX: f64 = 1.0;
const LAND_ACCEL_LPF_HZ: f64 = 1.0;
const LAND_LARGE_ANGLE_DEG: f64 = 15.0;
/// `LAND_CHECK_ANGLE_ERROR_DEG` (`land_detector.cpp`): l'errore d'assetto massimo per dare
/// atterrato, gradi.
const LAND_CHECK_ANGLE_ERROR_DEG: f64 = 30.0;
/// Il passo massimo dell'integrazione, s; `Body::advance` lo divide in passi uguali.
const SUBSTEP_S: f64 = 0.005;
/// Il tempo integrato al più in una chiamata di `Body::advance`, s: il resto di un salto
/// lungo dell'orologio si scarta, così il passo fisico non cresce mai (un passo grande
/// rende instabili la resistenza e il formatore) e il costo di una chiamata ha un tetto
/// (12 000 passi).
const MAX_ADVANCE_S: f64 = 60.0;
/// Di quanto il drone che urta un solido resta dentro il solido ingrossato, m: così il
/// contatto si legge anche dalla telemetria, che arrotonda la posizione a circa 1 cm
/// (latitudine e longitudine in gradi per 10⁷), e il giudizio di un esercizio, che si fa sui
/// campioni, vede l'urto. Il solido è già ingrossato del raggio d'urto del drone
/// (`DRONE_RADIUS_M`): sono 5 cm di elica in più contro il solido, lato **più severo**. I 5 cm
/// sono lungo il passo, non verso l'asse del solido: in un contatto radente il drone può
/// restare fuori dal solido ingrossato di pochi millimetri e la telemetria arrotondata non
/// vede l'urto, lato più gentile (da misurare al banco, Task 30).
const CONTACT_SINK_M: f64 = 0.05;
/// I secondi di avvio dei motori di un corpo che prende il posto del volo a copione: i
/// motori girano già (il copione vola), il tetto della spinta è al massimo.
const SPOOLED_S: f64 = 10.0;
/// Il periodo del ciclo principale di Copter, s: `SCHED_LOOP_RATE` 400 Hz (baseline del
/// 18/11). Il formatore lo usa per `PILOT_Y_RATE_TC` = 0 («dieci passi del ciclo»), così
/// il tempo di rampa dell'imbardata non dipende dal passo dell'integrazione.
const SCHED_LOOP_DT: f64 = 1.0 / 400.0;
/// `LOITER_SPEED_MIN_MS` (`AC_Loiter.cpp`): la velocità minima di Loiter, m/s.
const LOITER_SPEED_MIN: f64 = 0.2;
/// `LOITER_VEL_CORRECTION_MAX_MS` (`AC_Loiter.cpp`): la velocità massima con cui Loiter
/// corregge un errore di posizione, m/s.
const LOITER_VEL_CORRECTION_MAX: f64 = 2.0;
/// `LOITER_POS_CORRECTION_MAX_M` (`AC_Loiter.cpp`): l'errore massimo di posizione di Loiter
/// prima che il controllore riscriva il bersaglio, m.
const LOITER_POS_CORRECTION_MAX: f64 = 2.0;
/// `POSCONTROL_THROTTLE_CUTOFF_FREQ_HZ` (`AC_PosControl.h`): il filtro del gas dei modi con
/// il controllo di quota (`set_throttle_out(.., POSCONTROL_THROTTLE_CUTOFF_FREQ_HZ)`), Hz.
const POS_THROTTLE_CUTOFF_HZ: f64 = 2.0;
/// Il massimo dell'accelerazione verticale che `input_vel_accel_D_m` ammette in salita
/// (`constrain_float(accel_max_d_mss, 0.0, 7.5)`), m/s².
const POS_ACCEL_UP_CAP: f64 = 7.5;

// ---------------------------------------------------------------------------
// I parametri.
// ---------------------------------------------------------------------------

/// I parametri che il moto con le levette legge (valori della baseline del 18/11, che
/// sono quelli di fabbrica della scheda, per quelli che mancano o non valgono).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Cfg {
    /// `ATC_ANGLE_MAX` (gradi), `ATC_INPUT_TC` (s).
    angle_max_deg: f64,
    input_tc: f64,
    /// `ATC_ACC_R_MAX`, `ATC_ACC_P_MAX`, `ATC_ACC_Y_MAX` (gradi/s²).
    acc_roll_deg: f64,
    acc_pitch_deg: f64,
    acc_yaw_deg: f64,
    /// `PILOT_Y_RATE` (gradi/s), `PILOT_Y_EXPO`, `PILOT_Y_RATE_TC` (s).
    yaw_rate_deg: f64,
    yaw_expo: f64,
    yaw_tc: f64,
    /// `MOT_THST_HOVER`, `ATC_ANGLE_BOOST`.
    hover: f64,
    angle_boost: bool,
    /// `MOT_THST_EXPO`, `MOT_SPIN_MIN`, `MOT_SPIN_MAX`, `MOT_SPIN_ARM` (0-1),
    /// `MOT_SPOOL_TIME` (s), `MOT_PWM_MIN`, `MOT_PWM_MAX` (µs).
    thst_expo: f64,
    spin_min: f64,
    spin_max: f64,
    spin_arm: f64,
    spool_s: f64,
    pwm_min: f64,
    pwm_max: f64,
    /// `PILOT_SPD_UP`, `PILOT_SPD_DN` (m/s; 0 = quella della salita), `PILOT_ACC_Z` (m/s²).
    pilot_spd_up: f64,
    pilot_spd_dn: f64,
    pilot_acc_z: f64,
    /// `PSC_D_POS_P`, `PSC_D_VEL_P`, `PSC_D_JERK` (m/s³).
    psc_d_pos_p: f64,
    psc_d_vel_p: f64,
    psc_d_jerk: f64,
    /// `PSC_NE_POS_P`, `PSC_NE_VEL_P`, `PSC_NE_VEL_I`, `PSC_NE_VEL_IMAX` (m/s²) e
    /// `PSC_ANGLE_MAX` (gradi, 0 = `ATC_ANGLE_MAX`).
    psc_ne_pos_p: f64,
    psc_ne_vel_p: f64,
    psc_ne_vel_i: f64,
    psc_ne_vel_imax: f64,
    psc_angle_max_deg: f64,
    /// `LOIT_SPEED_MS` (m/s), `LOIT_ACC_MAX_M`, `LOIT_BRK_ACC_M` (m/s²), `LOIT_BRK_JRK_M`
    /// (m/s³), `LOIT_BRK_DELAY` (s), `LOIT_ANG_MAX` (gradi, 0 = due terzi dell'angolo
    /// massimo).
    loit_speed: f64,
    loit_acc_max: f64,
    loit_brk_acc: f64,
    loit_brk_jrk: f64,
    loit_brk_delay: f64,
    loit_ang_max_deg: f64,
    /// `TKOFF_SLEW_TIME` (s) e `TKOFF_THR_MAX` (0-1).
    tkoff_slew_s: f64,
    tkoff_thr_max: f64,
}

impl Cfg {
    /// La baseline del 18/11 (`data/params_2026-11-18.txt`).
    pub(super) const BASELINE: Cfg = Cfg {
        angle_max_deg: 30.0,
        input_tc: 0.1_f32 as f64,
        acc_roll_deg: 1100.0,
        acc_pitch_deg: 1100.0,
        acc_yaw_deg: 270.0,
        yaw_rate_deg: 202.5,
        yaw_expo: 0.0,
        yaw_tc: 0.0,
        hover: 0.35_f32 as f64,
        angle_boost: true,
        thst_expo: 0.65_f32 as f64,
        spin_min: 0.15_f32 as f64,
        spin_max: 0.95_f32 as f64,
        spin_arm: 0.1_f32 as f64,
        spool_s: 0.5,
        pwm_min: 1000.0,
        pwm_max: 2000.0,
        pilot_spd_up: 2.5,
        pilot_spd_dn: 0.0,
        pilot_acc_z: 2.5,
        psc_d_pos_p: 1.0,
        psc_d_vel_p: 5.0,
        psc_d_jerk: 5.0,
        psc_ne_pos_p: 1.0,
        psc_ne_vel_p: 2.0,
        psc_ne_vel_i: 1.0,
        psc_ne_vel_imax: 10.0,
        psc_angle_max_deg: 0.0,
        loit_speed: 12.5,
        loit_acc_max: 5.0,
        loit_brk_acc: 2.5,
        loit_brk_jrk: 5.0,
        loit_brk_delay: 1.0,
        loit_ang_max_deg: 0.0,
        tkoff_slew_s: 2.0,
        tkoff_thr_max: 0.9_f32 as f64,
    };

    /// Da `p`; un parametro che manca o che non vale è quello della baseline.
    pub(super) fn read(p: &dyn ParamLookup) -> Cfg {
        let b = Cfg::BASELINE;
        let get = |name: &str, base: f64, ok: fn(f64) -> bool| {
            p.value(name)
                .map(f64::from)
                .filter(|v| v.is_finite() && ok(*v))
                .unwrap_or(base)
        };
        let any = |_: f64| true;
        let non_negative = |v: f64| v >= 0.0;
        let positive = |v: f64| v > 0.0;
        let unit = |v: f64| (0.0..=1.0).contains(&v);
        // Un minimo o un massimo che mancano (−1) o che non stanno in ordine: la baseline.
        let (pwm_min, pwm_max) = match (
            get("MOT_PWM_MIN", -1.0, non_negative),
            get("MOT_PWM_MAX", -1.0, non_negative),
        ) {
            (lo, hi) if lo >= 0.0 && hi > lo => (lo, hi),
            _ => (b.pwm_min, b.pwm_max),
        };
        Cfg {
            // `lean_angle_max_rad`: `constrain_float(_angle_max_deg, 10, 80)`.
            angle_max_deg: get("ATC_ANGLE_MAX", b.angle_max_deg, any)
                .clamp(ANGLE_LIMIT_MIN_DEG, ANGLE_LIMIT_MAX_DEG),
            input_tc: get("ATC_INPUT_TC", b.input_tc, unit),
            acc_roll_deg: get("ATC_ACC_R_MAX", b.acc_roll_deg, non_negative),
            acc_pitch_deg: get("ATC_ACC_P_MAX", b.acc_pitch_deg, non_negative),
            acc_yaw_deg: get("ATC_ACC_Y_MAX", b.acc_yaw_deg, non_negative),
            yaw_rate_deg: get("PILOT_Y_RATE", b.yaw_rate_deg, non_negative),
            yaw_expo: get("PILOT_Y_EXPO", b.yaw_expo, |v| (-0.5..=1.0).contains(&v)),
            yaw_tc: get("PILOT_Y_RATE_TC", b.yaw_tc, unit),
            hover: get("MOT_THST_HOVER", b.hover, any).clamp(THST_HOVER_MIN, THST_HOVER_MAX),
            angle_boost: get("ATC_ANGLE_BOOST", 1.0, any) != 0.0,
            thst_expo: get("MOT_THST_EXPO", b.thst_expo, any).clamp(-1.0, 1.0),
            spin_min: get("MOT_SPIN_MIN", b.spin_min, unit),
            spin_max: get("MOT_SPIN_MAX", b.spin_max, unit),
            spin_arm: get("MOT_SPIN_ARM", b.spin_arm, unit),
            spool_s: get("MOT_SPOOL_TIME", b.spool_s, non_negative).max(MIN_SPOOL_S),
            pwm_min,
            pwm_max,
            pilot_spd_up: get("PILOT_SPD_UP", b.pilot_spd_up, non_negative),
            pilot_spd_dn: get("PILOT_SPD_DN", b.pilot_spd_dn, non_negative),
            pilot_acc_z: get("PILOT_ACC_Z", b.pilot_acc_z, positive),
            psc_d_pos_p: get("PSC_D_POS_P", b.psc_d_pos_p, positive),
            psc_d_vel_p: get("PSC_D_VEL_P", b.psc_d_vel_p, positive),
            psc_d_jerk: get("PSC_D_JERK", b.psc_d_jerk, positive),
            psc_ne_pos_p: get("PSC_NE_POS_P", b.psc_ne_pos_p, positive),
            psc_ne_vel_p: get("PSC_NE_VEL_P", b.psc_ne_vel_p, positive),
            psc_ne_vel_i: get("PSC_NE_VEL_I", b.psc_ne_vel_i, non_negative),
            psc_ne_vel_imax: get("PSC_NE_VEL_IMAX", b.psc_ne_vel_imax, non_negative),
            psc_angle_max_deg: get("PSC_ANGLE_MAX", b.psc_angle_max_deg, non_negative),
            loit_speed: get("LOIT_SPEED_MS", b.loit_speed, positive).max(LOITER_SPEED_MIN),
            loit_acc_max: get("LOIT_ACC_MAX_M", b.loit_acc_max, positive),
            loit_brk_acc: get("LOIT_BRK_ACC_M", b.loit_brk_acc, non_negative),
            loit_brk_jrk: get("LOIT_BRK_JRK_M", b.loit_brk_jrk, positive),
            loit_brk_delay: get("LOIT_BRK_DELAY", b.loit_brk_delay, non_negative),
            loit_ang_max_deg: get("LOIT_ANG_MAX", b.loit_ang_max_deg, non_negative),
            tkoff_slew_s: get("TKOFF_SLEW_TIME", b.tkoff_slew_s, positive),
            tkoff_thr_max: get("TKOFF_THR_MAX", b.tkoff_thr_max, unit),
        }
    }

    /// Il tempo dal gas non più a zero a THROTTLE_UNLIMITED: l'avvio dei motori
    /// (`spin_up_s`) e il tetto della spinta da 0 a 1 in `MOT_SPOOL_TIME`.
    pub(super) fn spool_total_s(&self) -> f64 {
        self.spin_up_s() + self.spool_s
    }

    /// L'angolo massimo del controllore di posizione (`AC_PosControl::get_lean_angle_max_rad`),
    /// gradi: `PSC_ANGLE_MAX` o, a 0, `ATC_ANGLE_MAX`.
    fn pos_lean_max_deg(&self) -> f64 {
        if self.psc_angle_max_deg > 0.0 {
            self.psc_angle_max_deg
        } else {
            self.angle_max_deg
        }
    }

    /// La velocità di discesa che il gas chiede a fondo corsa, m/s
    /// (`get_pilot_speed_dn_ms`): `PILOT_SPD_DN` o, a 0, `PILOT_SPD_UP`.
    fn speed_dn(&self) -> f64 {
        if self.pilot_spd_dn == 0.0 {
            self.pilot_spd_up.abs()
        } else {
            self.pilot_spd_dn.abs()
        }
    }

    /// L'accelerazione con cui Loiter corregge un errore di posizione, m/s²: il minimo fra
    /// `LOIT_ACC_MAX_M` e `g × tan(ATC_ANGLE_MAX)` (`AC_Loiter::sanity_check_params`).
    fn loiter_correction_accel(&self) -> f64 {
        self.loit_acc_max
            .min(G * self.angle_max_deg.to_radians().tan())
    }

    /// L'errore massimo di posizione di Loiter, m: `AC_P_2D::set_limits` lo ricava dalla
    /// velocità di correzione (`LOITER_VEL_CORRECTION_MAX_MS`), da `PSC_NE_POS_P` e
    /// dall'accelerazione di correzione con `inv_sqrt_controller`, e `init_target` lo
    /// riduce a `LOITER_POS_CORRECTION_MAX_M` (`NE_set_pos_error_max_m`, `set_error_max`).
    fn pos_error_max_ne(&self) -> f64 {
        inv_sqrt_controller(
            LOITER_VEL_CORRECTION_MAX,
            self.psc_ne_pos_p,
            self.loiter_correction_accel(),
        )
        .min(LOITER_POS_CORRECTION_MAX)
    }

    /// L'errore minimo e massimo di quota, m (il minimo negativo): `AC_P_1D::set_limits`
    /// con le velocità del pilota (`D_set_correction_speed_accel_m`), `PSC_D_POS_P` e
    /// `PILOT_ACC_Z`. Una velocità a 0 non limita (infinito).
    fn climb_error_limits(&self) -> (f64, f64) {
        let (up, down) = (self.pilot_spd_up.abs(), self.speed_dn());
        let limit = |speed: f64, sign: f64| {
            if speed > 0.0 {
                inv_sqrt_controller(sign * speed, self.psc_d_pos_p, self.pilot_acc_z)
            } else {
                sign * f64::INFINITY
            }
        };
        (limit(down, -1.0), limit(up, 1.0))
    }

    /// La manetta in percentuale: la media delle uscite fra `MOT_PWM_MIN` e
    /// `MOT_PWM_MAX`.
    pub(super) fn throttle_pct(&self, motors: [u16; 4]) -> f64 {
        let mean = motors.iter().map(|&us| f64::from(us)).sum::<f64>() / 4.0;
        (mean - self.pwm_min) / (self.pwm_max - self.pwm_min) * 100.0
    }

    /// La durata dell'avvio dei motori dal gas non più a zero: la salita dal minimo a
    /// terra al minimo di volo (`spin_up_ratio` da `spin_arm / spin_min` a 1 in
    /// `MOT_SPOOL_TIME`) e poi il tetto della spinta da 0 a 1.
    fn spin_up_s(&self) -> f64 {
        let idle = if self.spin_min > 0.0 {
            (self.spin_arm / self.spin_min).clamp(0.0, 1.0)
        } else {
            0.0
        };
        (1.0 - idle) * self.spool_s
    }
}

// ---------------------------------------------------------------------------
// Gli ingressi del pilota.
// ---------------------------------------------------------------------------

/// Le levette come le vedono i controllori: `control_in` normalizzato (`norm_input_dz`
/// per rollio, beccheggio e imbardata, `throttle_in` di `get_pilot_desired_throttle` per
/// il gas, prima dell'expo).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct PilotInput {
    /// Da −1 a 1: rollio a destra, beccheggio a cabrare, imbardata a destra.
    pub(super) roll: f64,
    pub(super) pitch: f64,
    pub(super) yaw: f64,
    /// Da 0 a 1, la metà alla metà corsa.
    pub(super) throttle: f64,
    /// La salita che il gas chiede in AltHold e Loiter (`get_pilot_desired_climb_rate_ms`
    /// senza le velocità): da −1 (a fondo giù) a 1 (a fondo su), 0 nella banda morta
    /// `THR_DZ` attorno alla metà corsa.
    pub(super) climb: f64,
    /// `ap.throttle_zero`: i motori restano al minimo a terra.
    pub(super) throttle_zero: bool,
    /// `rc().has_valid_input()`: falso nel failsafe della radio (angoli e imbardata a 0).
    pub(super) valid: bool,
}

impl PilotInput {
    /// Levette al centro e gas a zero.
    pub(super) const NEUTRAL: PilotInput = PilotInput {
        roll: 0.0,
        pitch: 0.0,
        yaw: 0.0,
        throttle: 0.0,
        climb: 0.0,
        throttle_zero: true,
        valid: true,
    };

    /// Dai canali RC (µs, 0 se mai arrivati) con la catena della scheda.
    pub(super) fn from_board(
        board: &BoardModel,
        channels: [u16; 4],
        throttle_zero: bool,
        valid: bool,
    ) -> PilotInput {
        // `radio_in` è un `int16_t`; un canale mai arrivato (0) è neutro.
        let pwm = |i: usize| i32::from(channels[i] as i16);
        let angle = |ch: Ch, i: usize| {
            if channels[i] == 0 {
                0.0
            } else {
                f64::from(board.angle_in(ch, pwm(i))) / ANGLE_IN_MAX
            }
        };
        let throttle = if channels[2] == 0 {
            0.0
        } else {
            f64::from(stick_throttle(
                board.throttle_in(pwm(2)),
                board.throttle_mid(),
            ))
        };
        // Un gas mai arrivato non chiede né salita né discesa.
        let climb = if channels[2] == 0 {
            0.0
        } else {
            climb_in(
                board.throttle_in(pwm(2)),
                board.throttle_mid(),
                board.thr_dz,
            )
        };
        PilotInput {
            roll: angle(Ch::Roll, 0),
            pitch: angle(Ch::Pitch, 1),
            yaw: angle(Ch::Yaw, 3),
            throttle,
            climb,
            throttle_zero,
            valid,
        }
    }

    /// Senza valori che non valgono (NaN, fuori corsa).
    fn sanitized(&self) -> PilotInput {
        let axis = |v: f64| {
            if v.is_finite() {
                v.clamp(-1.0, 1.0)
            } else {
                0.0
            }
        };
        PilotInput {
            roll: axis(self.roll),
            pitch: axis(self.pitch),
            yaw: axis(self.yaw),
            throttle: if self.throttle.is_finite() {
                self.throttle.clamp(0.0, 1.0)
            } else {
                0.0
            },
            climb: axis(self.climb),
            ..*self
        }
    }
}

/// La salita che il gas chiede (`Copter::get_pilot_desired_climb_rate_ms`, `Attitude.cpp`)
/// come frazione della velocità massima: `control` (0..1000) sotto il fondo della banda
/// morta `mid − THR_DZ` dà da 0 a −1, sopra la cima `mid + THR_DZ` da 0 a 1, dentro 0.
/// `THR_DZ` sta fra 0 e 400 come in `constrain_int16(g.throttle_deadzone, 0, 400)`.
pub(super) fn climb_in(control: i32, mid: i32, thr_dz: i32) -> f64 {
    let control = f64::from(control.clamp(0, 1000));
    let dz = f64::from(thr_dz.clamp(0, 400));
    let mid = f64::from(mid);
    let (bottom, top) = (mid - dz, mid + dz);
    if control < bottom {
        (control - bottom) / bottom
    } else if control > top {
        (control - top) / (1000.0 - top)
    } else {
        0.0
    }
}

/// `throttle_in` di `Mode::get_pilot_desired_throttle`: il gas del canale (0..1000) in
/// 0..1 con la metà corsa (`mid`) a 0,5.
pub(super) fn stick_throttle(control: i32, mid: i32) -> f32 {
    // «protect against unlikely divide by zero».
    let mid = if mid <= 0 { 500 } else { mid };
    let control = control.clamp(0, 1000) as f32;
    let mid = mid as f32;
    if control < mid {
        control * 0.5 / mid
    } else {
        0.5 + (control - mid) * 0.5 / (1000.0 - mid)
    }
}

/// Il gas in uscita di `Mode::get_pilot_desired_throttle`: l'expo che porta la metà corsa
/// alla spinta di hover.
pub(super) fn expo_throttle(throttle_in: f32, hover: f32) -> f32 {
    let expo = (-(hover - 0.5) / 0.375).clamp(-0.5, 1.0);
    throttle_in * (1.0 - expo) + expo * throttle_in * throttle_in * throttle_in
}

/// `input_expo` di `AP_Math/control.cpp`.
fn input_expo(input: f64, expo: f64) -> f64 {
    let input = input.clamp(-1.0, 1.0);
    if expo < 0.95 {
        (1.0 - expo) * input / (1.0 - expo * input.abs())
    } else {
        input
    }
}

/// `rc_input_to_roll_pitch_rad` (`AP_Math/control.cpp`): rollio e beccheggio obiettivo
/// (radianti) dalle levette normalizzate, con `angle_limit` uguale a `angle_max`, come
/// `ModeStabilize::run` e `ModeAltHold::run` (che hanno il limite di
/// `get_althold_lean_angle_max_rad`, non modellato) e `ModeLoiter::run` con l'angolo del
/// pilota di Loiter.
fn lean_angles(roll_in: f64, pitch_in: f64, angle_max_deg: f64) -> (f64, f64) {
    // `angle_limit` vale `angle_max`: sotto il limite d'inclinazione di
    // `get_althold_lean_angle_max_rad` (vedi il commento del modulo) è così.
    let angle_max = angle_max_deg.min(ANGLE_MAX_CAP_DEG).to_radians();
    let thrust_limit = angle_max.tan();
    let (mut x, mut y) = (-(angle_max * pitch_in).tan(), (angle_max * roll_in).tan());
    let length = x.hypot(y);
    if length > thrust_limit {
        x *= thrust_limit / length;
        y *= thrust_limit / length;
    }
    let pitch = -x.atan();
    let roll = (pitch.cos() * y).atan();
    (roll, pitch)
}

// ---------------------------------------------------------------------------
// Il formatore dell'obiettivo d'assetto.
// ---------------------------------------------------------------------------

/// `sqrt_controller` di `AP_Math/control.cpp`, con il limite sul passo.
fn sqrt_controller(error: f64, p: f64, second_ord_lim: f64, dt: f64) -> f64 {
    let rate = if second_ord_lim <= 0.0 {
        error * p
    } else if p == 0.0 {
        if error == 0.0 {
            0.0
        } else {
            error.signum() * (2.0 * second_ord_lim * error.abs()).sqrt()
        }
    } else {
        let linear_dist = second_ord_lim / (p * p);
        if error > linear_dist {
            (2.0 * second_ord_lim * (error - linear_dist / 2.0)).sqrt()
        } else if error < -linear_dist {
            -(2.0 * second_ord_lim * (-error - linear_dist / 2.0)).sqrt()
        } else {
            error * p
        }
    };
    if dt > 0.0 {
        rate.clamp(-error.abs() / dt, error.abs() / dt)
    } else {
        rate
    }
}

/// `sqrt_controller_accel` di `AP_Math/control.cpp`.
fn sqrt_controller_accel(error: f64, rate_cmd: f64, rate_state: f64, p: f64, lim: f64) -> f64 {
    if rate_cmd * rate_state <= 0.0 {
        return 0.0;
    }
    if lim <= 0.0 {
        return -p * rate_state;
    }
    if p <= 0.0 {
        return -(lim / rate_cmd.abs()) * rate_state;
    }
    if error.abs() <= lim / (p * p) {
        return -p * rate_state;
    }
    -(lim / rate_cmd.abs()) * rate_state
}

/// `inv_sqrt_controller` di `AP_Math/control.cpp`: l'errore che `sqrt_controller` con
/// guadagno `p` e limite `d_max` trasforma nell'uscita `output`.
fn inv_sqrt_controller(output: f64, p: f64, d_max: f64) -> f64 {
    if d_max > 0.0 && p == 0.0 {
        return output * output / (2.0 * d_max);
    }
    if d_max <= 0.0 {
        return if p == 0.0 { 0.0 } else { output / p };
    }
    let linear_velocity = d_max / p;
    if output.abs() < linear_velocity {
        return output / p;
    }
    let linear_dist = d_max / (p * p);
    let stopping_dist = linear_dist * 0.5 + output * output / (2.0 * d_max);
    if output > 0.0 {
        stopping_dist
    } else {
        -stopping_dist
    }
}

/// L'obiettivo di un asse: angolo, velocità e accelerazione angolari.
#[derive(Clone, Copy, Debug, Default)]
struct Shaper {
    angle: f64,
    vel: f64,
    accel: f64,
}

impl Shaper {
    /// `attitude_command_model`: porta l'obiettivo verso `error` (angolo da fare) con la
    /// velocità `vel_desired`, entro l'accelerazione `accel_max` e il jerk
    /// `accel_max / input_tc` (`shape_pos_vel_accel` con il limite totale).
    fn command(&mut self, error: f64, vel_desired: f64, accel_max: f64, input_tc: f64, dt: f64) {
        // Senza accelerazione data: 1800°/s²; senza costante di tempo: dieci passi del
        // ciclo della scheda (non del passo dell'integrazione).
        let accel_max = if accel_max > 0.0 {
            accel_max
        } else {
            1800.0_f64.to_radians()
        };
        let tc = if input_tc > 0.0 {
            input_tc
        } else {
            SCHED_LOOP_DT * 10.0
        };
        let jerk = accel_max / tc;
        let k_v = jerk / accel_max;
        let vel_corr = self.vel - vel_desired;
        let mut vel_cmd = sqrt_controller(error, k_v, accel_max, dt);
        let accel_corr = sqrt_controller_accel(error, vel_cmd, vel_corr, k_v, accel_max);
        vel_cmd += accel_corr / k_v;
        let vel_target = vel_desired + vel_cmd;
        let accel_target = ((vel_target - self.vel) * k_v).clamp(-accel_max, accel_max);
        // `shape_accel`: il jerk limita il cambio dell'accelerazione.
        self.accel += (accel_target - self.accel).clamp(-jerk * dt, jerk * dt);
        self.vel += self.accel * dt;
    }

    fn reset(&mut self) {
        *self = Shaper::default();
    }
}

// ---------------------------------------------------------------------------
// Il corpo.
// ---------------------------------------------------------------------------

/// Il drone: posizione (nord, est, su; m), velocità (m/s), assetto (rollio, beccheggio,
/// prua; rad) e velocità angolari (rad/s), con l'obiettivo d'assetto, l'avvio dei motori
/// e il rilevatore d'atterraggio.
#[derive(Clone, Debug)]
pub(super) struct Body {
    pub(super) pos: [f64; 3],
    pub(super) vel: [f64; 3],
    pub(super) att: [f64; 3],
    pub(super) rates: [f64; 3],
    /// L'accelerazione cinematica dell'ultimo passo, m/s² (nord, est, su).
    pub(super) accel: [f64; 3],
    /// Rollio e beccheggio obiettivo, e l'obiettivo della velocità d'imbardata.
    target: [Shaper; 2],
    yaw_rate: Shaper,
    /// Secondi dal gas non più a zero (l'avvio dei motori).
    spool_s: f64,
    /// La spinta lineare dell'ultimo passo (0-1) e se i motori sono al minimo a terra.
    thrust: f64,
    idle: bool,
    /// Il rilevatore d'atterraggio: l'accelerazione filtrata, i secondi di condizioni
    /// vere e il verdetto (`land_complete`).
    accel_lp: [f64; 3],
    land_s: f64,
    landed: bool,
    /// Il decollo di AltHold e Loiter (`takeoff.running()` a terra): il gas sale di
    /// `1 ÷ TKOFF_SLEW_TIME` al secondo finché la scheda vede il distacco.
    ramp: bool,
    /// Il gas che l'attitude controller ha in ingresso (`get_throttle_in`, prima
    /// dell'aumento per l'inclinazione), 0-1: sale nel decollo e decade a terra.
    throttle_in: f64,
    /// Il gas dopo l'aumento, filtrato a `POS_THROTTLE_CUTOFF_HZ` nei modi con il
    /// controllo di quota (senza filtro nel decollo e in Stabilize).
    thr_filt: Option<f64>,
    vert: Vert,
    loit: Loit,
    /// Il mondo dell'addestramento (`FakeVehicle::set_world`), se c'è: solidi che il
    /// drone urta e terra con la soglia dello schianto. Senza, la terra è solo un arresto.
    world: Option<Arc<World>>,
    /// Il drone ha urtato un solido o toccato terra a velocità di schianto: i motori
    /// restano al minimo e le levette non contano più, finché il rilevatore non lo posa.
    crashed: bool,
    /// Il solido è stato urtato dall'alto (passo che scendeva più di quanto andava di lato):
    /// il corpo sta fermo sulla cima anche in verticale. Un urto di lato non lo alza mai.
    on_top: bool,
}

/// Il controllore verticale di AltHold e Loiter (`AC_PosControl`, asse D): quota,
/// velocità e accelerazione desiderate (su positivo) di `D_set_pos_target_from_climb_rate_ms`.
#[derive(Clone, Copy, Debug, Default)]
struct Vert {
    active: bool,
    pos: f64,
    vel: f64,
    accel: f64,
}

/// Il controllore orizzontale di Loiter (`AC_Loiter` e `AC_PosControl`, assi NE): posizione,
/// velocità e accelerazione desiderate, l'integrale del PID di velocità, l'angolo atteso
/// dal pilota (`_predicted_euler_angle_rad`) e il freno.
#[derive(Clone, Copy, Debug, Default)]
struct Loit {
    active: bool,
    pos: [f64; 2],
    vel: [f64; 2],
    accel: [f64; 2],
    vel_i: [f64; 2],
    pred: [Shaper; 2],
    /// L'accelerazione di frenata corrente (`_brake_accel_mss`), m/s².
    brake_accel: f64,
    /// Da quanto le levette sono a zero (`_brake_timer_ms`), s.
    still_s: f64,
}

impl Body {
    /// Sul punto (`north`, `east`) a terra, con la prua `yaw`, i motori avviati da
    /// `spool_s` secondi.
    pub(super) fn on_ground(north: f64, east: f64, yaw: f64, spool_s: f64) -> Body {
        Body {
            pos: [north, east, 0.0],
            vel: [0.0; 3],
            att: [0.0, 0.0, yaw],
            rates: [0.0; 3],
            accel: [0.0; 3],
            target: [Shaper::default(); 2],
            yaw_rate: Shaper::default(),
            spool_s: spool_s.max(0.0),
            thrust: 0.0,
            idle: false,
            accel_lp: [0.0; 3],
            land_s: 0.0,
            landed: false,
            ramp: false,
            throttle_in: 0.0,
            thr_filt: None,
            vert: Vert::default(),
            loit: Loit::default(),
            world: None,
            crashed: false,
            on_top: false,
        }
    }

    /// Un corpo che prende il posto del volo a copione (RTL, Land, sosta) mentre vola: lo
    /// stato è quello del copione in quel momento (posizione nord, est e su, velocità,
    /// accelerazione, assetto, velocità angolari), i motori girano, l'obiettivo d'assetto è
    /// l'assetto che il drone ha e la spinta quella che regge l'accelerazione data (come
    /// `D_init_controller` e `init_target` alla scheda, che partono dallo stato del volo).
    pub(super) fn from_script(
        (pos, vel, accel): ([f64; 3], [f64; 3], [f64; 3]),
        (att, rates): ([f64; 3], [f64; 3]),
        c: &Cfg,
    ) -> Body {
        let tilt = (att[0].cos() * att[1].cos()).max(0.1);
        let thrust = (c.hover * (accel[2] + G) / (G * tilt)).clamp(0.0, 1.0);
        let shaper = |i: usize| Shaper {
            angle: att[i],
            vel: rates[i],
            accel: 0.0,
        };
        Body {
            pos,
            vel,
            att,
            rates,
            accel,
            target: [shaper(0), shaper(1)],
            yaw_rate: Shaper {
                vel: rates[2],
                ..Shaper::default()
            },
            spool_s: SPOOLED_S,
            thrust,
            accel_lp: accel,
            ..Body::on_ground(pos[0], pos[1], att[2], SPOOLED_S)
        }
    }

    /// Mette o toglie il mondo dell'addestramento.
    ///
    /// Il finto non ha un recinto (la scheda vera non ne ha uno acceso): il confine
    /// dell'area lo giudica l'esercizio, e qui si toglie perché un passo fuori dall'area non
    /// nasconda l'appoggio a terra.
    pub(super) fn set_world(&mut self, world: Option<Arc<World>>) {
        self.world = world.map(|w| {
            if w.bound_half.is_finite() && w.bound_half > 0.0 {
                Arc::new(World {
                    solids: w.solids.clone(),
                    bound_half: 0.0,
                })
            } else {
                w
            }
        });
    }

    /// Il drone ha urtato (vedi `crashed`). Consumatore: le prove.
    #[cfg(test)]
    pub(super) fn crashed(&self) -> bool {
        self.crashed
    }

    /// Come `on_ground`, ma con il decollo di AltHold o Loiter in corso: il drone è fermo
    /// a terra e il gas sale da zero finché la scheda vede il distacco.
    pub(super) fn taking_off(north: f64, east: f64, yaw: f64, spool_s: f64) -> Body {
        Body {
            ramp: true,
            ..Body::on_ground(north, east, yaw, spool_s)
        }
    }

    /// L'angolo fra il vettore di spinta obiettivo e quello vero, gradi
    /// (`AC_AttitudeControl::get_att_error_angle_deg`): l'errore d'assetto che il rilevatore
    /// d'atterraggio confronta con `LAND_CHECK_ANGLE_ERROR_DEG`. Il finto ha la prua vera
    /// per obiettivo, quindi conta solo la spinta di rollio e beccheggio.
    fn thrust_error_deg(&self) -> f64 {
        let thrust = |roll: f64, pitch: f64| {
            [
                roll.cos() * pitch.sin(),
                -roll.sin(),
                roll.cos() * pitch.cos(),
            ]
        };
        let actual = thrust(self.att[0], self.att[1]);
        let target = thrust(self.target[0].angle, self.target[1].angle);
        let dot: f64 = actual.iter().zip(&target).map(|(a, t)| a * t).sum();
        let cross = [
            actual[1] * target[2] - actual[2] * target[1],
            actual[2] * target[0] - actual[0] * target[2],
            actual[0] * target[1] - actual[1] * target[0],
        ];
        cross
            .iter()
            .map(|c| c * c)
            .sum::<f64>()
            .sqrt()
            .atan2(dot)
            .to_degrees()
    }

    /// `land_complete` del rilevatore.
    pub(super) fn landed(&self) -> bool {
        self.landed
    }

    /// Le uscite dei motori M1-M4, µs: i motori al minimo a terra, l'avvio, poi la spinta
    /// con la curva di `MOT_THST_EXPO`.
    pub(super) fn motors_us(&self, c: &Cfg) -> [u16; 4] {
        let actuator = if self.idle {
            c.spin_arm
        } else if self.spool_s < c.spin_up_s() {
            // Il minimo sale da `spin_arm` al minimo di volo.
            let idle = if c.spin_min > 0.0 {
                (c.spin_arm / c.spin_min).clamp(0.0, 1.0)
            } else {
                0.0
            };
            (idle + self.spool_s / c.spool_s) * c.spin_min
        } else {
            let e = c.thst_expo;
            let ratio = if e == 0.0 {
                self.thrust
            } else {
                ((e - 1.0)
                    + ((1.0 - e) * (1.0 - e) + 4.0 * e * self.thrust)
                        .max(0.0)
                        .sqrt())
                    / (2.0 * e)
            };
            c.spin_min + (c.spin_max - c.spin_min) * ratio.clamp(0.0, 1.0)
        };
        let us = c.pwm_min + (c.pwm_max - c.pwm_min) * actuator.clamp(0.0, 1.0);
        [us.round().clamp(c.pwm_min, c.pwm_max) as u16; 4]
    }

    /// Il tetto della spinta durante l'avvio (SPOOLING_UP): 0 fino alla fine della
    /// salita del minimo, poi cresce in `MOT_SPOOL_TIME`.
    fn thrust_ceiling(&self, c: &Cfg) -> f64 {
        ((self.spool_s - c.spin_up_s()) / c.spool_s).clamp(0.0, 1.0)
    }

    /// Avanza di `dt` secondi (al più `MAX_ADVANCE_S`: il resto si scarta) con le levette
    /// `input`, in passi di `SUBSTEP_S` al più. Consumatore: `Airframe`, che tiene le
    /// levette fra una chiamata e l'altra.
    pub(super) fn advance(&mut self, input: &PilotInput, mode: u32, c: &Cfg, dt: f64) {
        if !(dt.is_finite() && dt > 0.0) {
            return;
        }
        let dt = dt.min(MAX_ADVANCE_S);
        let steps = (dt / SUBSTEP_S).ceil().max(1.0) as usize;
        let h = dt / steps as f64;
        for _ in 0..steps {
            step_cfg(self, input, mode, c, h);
        }
    }
}

/// Un passo del moto di `body` in `mode` con le levette `input`, `dt` secondi, i parametri
/// di `p`. Un modo senza le levette (non Stabilize, AltHold o Loiter) non muove niente, e un
/// `dt` che non è un numero positivo nemmeno. Consumatore: le prove (il volo usa
/// `Body::advance`, con i parametri già letti).
#[cfg(test)]
pub(super) fn step(body: &mut Body, input: &PilotInput, mode: u32, p: &dyn ParamLookup, dt: f64) {
    step_cfg(body, input, mode, &Cfg::read(p), dt);
}

/// `step` con i parametri già letti.
pub(super) fn step_cfg(body: &mut Body, input: &PilotInput, mode: u32, c: &Cfg, dt: f64) {
    if !is_sticks_mode(mode) || !(dt.is_finite() && dt > 0.0) {
        return;
    }
    let input = input.sanitized();
    let manual = mode == STABILIZE;

    // Gli obiettivi dalle levette, nel modo di `ModeStabilize::run`, `ModeAltHold::run` o
    // `ModeLoiter::run`.
    let (roll_des, pitch_des) = match mode {
        LOITER => {
            body.vert_ready(c);
            loiter_lean(body, &input, c, dt)
        }
        ALT_HOLD => {
            body.loit.active = false;
            body.vert_ready(c);
            pilot_lean(&input, c.angle_max_deg)
        }
        _ => {
            body.loit.active = false;
            body.vert.active = false;
            pilot_lean(&input, c.angle_max_deg)
        }
    };
    // Dopo un urto le levette non contano: il drone cade in piano.
    let (roll_des, pitch_des) = if body.crashed {
        (0.0, 0.0)
    } else {
        (roll_des, pitch_des)
    };
    let yaw_rate_des = if input.valid && !body.crashed {
        c.yaw_rate_deg.to_radians() * input_expo(input.yaw, c.yaw_expo)
    } else {
        0.0
    };
    // Stabilize non ha il decollo di AltHold: il gas lo comanda il pilota.
    if manual || body.crashed {
        body.ramp = false;
    }
    body.idle = manual && input.throttle_zero;
    if body.idle {
        // GROUND_IDLE: gas 0 e l'imbardata obiettivo azzerata.
        body.spool_s = 0.0;
        body.yaw_rate.reset();
    } else {
        body.spool_s += dt;
    }

    // `input_euler_angle_roll_pitch_euler_rate_yaw_rad` (e, in Loiter,
    // `input_thrust_vector_rate_heading_rads`): l'obiettivo segue con il formatore. L'ordine
    // è prima integrare e poi comandare (come il 26a); il previsore di Loiter, sotto, fa
    // l'opposto, come `AC_Loiter` (`command_model_rate_predictor` e poi
    // `_predicted_euler_angle_rad += velocità × dt`).
    for (axis, (des, acc)) in [(roll_des, c.acc_roll_deg), (pitch_des, c.acc_pitch_deg)]
        .into_iter()
        .enumerate()
    {
        let t = &mut body.target[axis];
        t.angle += t.vel * dt;
        t.command(des - t.angle, 0.0, acc.to_radians(), c.input_tc, dt);
    }
    if !body.idle {
        body.yaw_rate
            .command(0.0, yaw_rate_des, c.acc_yaw_deg.to_radians(), c.yaw_tc, dt);
    }

    // Il gas: in Stabilize quello del pilota, negli altri il controllore verticale o la
    // salita del decollo; poi l'aumento per l'inclinazione e il tetto dell'avvio dei motori.
    let throttle_cmd = if body.crashed {
        0.0
    } else if manual {
        if input.throttle_zero {
            0.0
        } else {
            f64::from(expo_throttle(input.throttle as f32, c.hover as f32))
        }
    } else if body.ramp {
        body.takeoff_throttle(&input, c, dt)
    } else {
        body.vertical_throttle(&input, c, dt)
    };
    // Fermo a terra con l'obiettivo di quota sotto la terra (un appoggio, anche con la
    // levetta tornata al centro): l'integrale del PID d'accelerazione della scheda
    // (`_pid_accel_d_m`), che il finto non ha, porta il gas al minimo
    // (`limit.throttle_lower`) e il rilevatore può dare atterrato.
    let held_down = !manual
        && !body.ramp
        && body.pos[2] <= 0.0
        && body.vel[2] <= 0.0
        && body.vert.pos < body.pos[2];
    let boosted = if c.angle_boost && throttle_cmd > 0.0 {
        let cos_tilt = body.att[0].cos() * body.att[1].cos();
        let inverted = (10.0 * cos_tilt).clamp(0.0, 1.0);
        let cos_target = (body.target[0].angle.cos() * body.target[1].angle.cos()).clamp(0.1, 1.0);
        throttle_cmd * inverted / cos_target
    } else {
        throttle_cmd
    };
    // Il filtro a 2 Hz del gas dei modi con il controllo di quota (`set_throttle_out` con
    // `POSCONTROL_THROTTLE_CUTOFF_FREQ_HZ`); in Stabilize e nel decollo il filtro è spento
    // (cutoff 0) e il campione passa com'è.
    let filtered = if body.crashed || held_down {
        // I motori al minimo subito, senza il filtro.
        0.0
    } else if manual || body.ramp {
        boosted
    } else {
        let prev = body.thr_filt.unwrap_or(boosted);
        let alpha = dt / (dt + 1.0 / (std::f64::consts::TAU * POS_THROTTLE_CUTOFF_HZ));
        prev + (boosted - prev) * alpha
    };
    body.thr_filt = Some(filtered);
    let thrust = filtered.clamp(0.0, 1.0).min(body.thrust_ceiling(c));
    body.thrust = thrust;

    // La spinta lungo l'asse del drone (NED, prua `yaw`): su, nord ed est.
    let [roll, pitch, yaw] = body.att;
    let (sr, cr) = roll.sin_cos();
    let (sp, cp) = pitch.sin_cos();
    let (sy, cy) = yaw.sin_cos();
    let force = G * thrust / c.hover;
    let drag = drag_per_s();
    let mut accel = [
        force * -(cr * sp * cy + sr * sy) - drag * body.vel[0],
        force * -(cr * sp * sy - sr * cy) - drag * body.vel[1],
        force * cr * cp - G,
    ];

    // A terra con la spinta sotto il peso il corpo sta fermo e in piano.
    let resting = body.pos[2] <= 0.0 && body.vel[2] <= 0.0 && accel[2] <= 0.0;
    let before = body.pos;
    let follow = 1.0 - (-dt / ATT_FOLLOW_S).exp();
    for axis in 0..2 {
        let next = if resting {
            0.0
        } else {
            body.att[axis] + (body.target[axis].angle - body.att[axis]) * follow
        };
        body.rates[axis] = (next - body.att[axis]) / dt;
        body.att[axis] = next;
    }
    body.rates[2] += (body.yaw_rate.vel - body.rates[2]) * follow;
    body.att[2] = wrap_pi(body.att[2] + body.rates[2] * dt);

    if resting {
        body.pos[2] = 0.0;
        body.vel = [0.0; 3];
        accel = [0.0; 3];
    } else {
        for (axis, a) in accel.into_iter().enumerate() {
            body.vel[axis] += a * dt;
            body.pos[axis] += body.vel[axis] * dt;
        }
        touch(body, before, dt);
    }
    body.accel = accel;
    detect_landing(body, manual && input.throttle_zero, dt);
}

/// Che cosa tocca il drone in un passo, dal mondo (`contact_timed`).
enum Hit {
    None,
    /// Un solido: dove il drone si ferma, se era già dentro al principio del passo e se il
    /// passo lo colpisce dall'alto (scende di più di quanto va di lato).
    Solid {
        stop: [f64; 3],
        inside: bool,
        from_above: bool,
    },
    /// La terra, con la velocità verticale all'appoggio, m/s (positiva verso il basso).
    Ground(f64),
}

/// Il contatto del passo da `from` a `to` (nord, est, su; m) percorso in `dt` secondi:
/// sempre `contact_timed` con il passo vero, mai `contact`, che legge ogni passo come di 1 s e
/// dà una velocità verticale d'appoggio troppo bassa (uno schianto sembrerebbe un
/// atterraggio). Dove si ferma il drone contro un solido lo cerca per bisezione.
fn hit_of(world: &World, from: [f64; 3], to: [f64; 3], dt: f64) -> Hit {
    let dt = dt as f32;
    let p3 = |p: [f64; 3]| P3::new(p[0] as f32, p[1] as f32, -p[2] as f32);
    match contact_timed(world, p3(from), p3(to), dt) {
        Contact::Solid(_) => {
            let inside = matches!(
                contact_timed(world, p3(from), p3(from), dt),
                Contact::Solid(_)
            );
            let drop = from[2] - to[2];
            let from_above = drop > 0.0 && drop >= (to[0] - from[0]).hypot(to[1] - from[1]);
            let at = |f: f64| [0, 1, 2].map(|i| from[i] + (to[i] - from[i]) * f);
            let (mut lo, mut hi) = (0.0_f64, 1.0_f64);
            for _ in 0..30 {
                let mid = (lo + hi) / 2.0;
                if matches!(
                    contact_timed(world, p3(from), p3(at(mid)), dt),
                    Contact::Solid(_)
                ) {
                    hi = mid;
                } else {
                    lo = mid;
                }
            }
            let mut stop = at(hi);
            // Un poco dentro il solido ingrossato, lungo il passo.
            let delta = [0, 1, 2].map(|i| to[i] - from[i]);
            let len = delta.iter().map(|d| d * d).sum::<f64>().sqrt();
            if len > 1e-12 {
                for (s, d) in stop.iter_mut().zip(delta) {
                    *s += d / len * CONTACT_SINK_M;
                }
            }
            Hit::Solid {
                stop,
                inside,
                from_above,
            }
        }
        Contact::Ground { vz } => Hit::Ground(f64::from(vz)),
        Contact::None | Contact::OutOfBounds => Hit::None,
    }
}

/// Il contatto del passo che ha portato `body` da `before` alla posizione di adesso. Con il
/// mondo: un solido ferma il drone sul posto (arresto, non rimbalzo) e lo lascia cadere, e
/// la terra a velocità di schianto (`is_crash`) lo segna come schiantato; dentro un solido
/// già toccato il drone resta fermo in orizzontale e cade, tranne se il primo urto è venuto
/// dall'alto (`Body::on_top`), dove sta fermo anche in verticale. In ogni caso la terra è un
/// arresto.
fn touch(body: &mut Body, before: [f64; 3], dt: f64) {
    let hit = body
        .world
        .as_deref()
        .map_or(Hit::None, |world| hit_of(world, before, body.pos, dt));
    match hit {
        Hit::Solid {
            stop,
            inside,
            from_above,
        } => {
            body.crashed = true;
            body.vel[0] = 0.0;
            body.vel[1] = 0.0;
            if inside {
                body.pos[0] = before[0];
                body.pos[1] = before[1];
                if body.on_top {
                    // Sulla cima del solido, come sulla terra: niente caduta attraverso.
                    body.pos[2] = before[2];
                    body.vel[2] = 0.0;
                }
            } else {
                body.pos = stop;
                body.vel[2] = 0.0;
                body.on_top = from_above;
            }
        }
        Hit::Ground(vz) => body.crashed |= is_crash(vz as f32),
        Hit::None => {}
    }
    if body.pos[2] < 0.0 {
        // Il contatto con la terra è un arresto.
        body.pos[2] = 0.0;
        body.vel = [0.0; 3];
    }
}

/// `get_pilot_desired_lean_angles_rad`: rollio e beccheggio dalle levette con l'angolo
/// massimo `angle_max_deg` (`ATC_ANGLE_MAX` in Stabilize e AltHold, quello del pilota in
/// Loiter), 0 senza un ingresso valido (failsafe della radio).
fn pilot_lean(input: &PilotInput, angle_max_deg: f64) -> (f64, f64) {
    if input.valid {
        lean_angles(input.roll, input.pitch, angle_max_deg)
    } else {
        (0.0, 0.0)
    }
}

/// `shape_vel_accel` di `AP_Math/control.cpp` su un asse: porta `accel` verso quello che
/// serve a raggiungere `vel_desired` da `vel`, entro `accel_min..accel_max` e il jerk
/// `jerk_max` (`limit_total_accel` falso, come `input_vel_accel_D_m`).
fn shape_vel_accel(
    vel_desired: f64,
    accel_desired: f64,
    vel: f64,
    accel: &mut f64,
    (accel_min, accel_max): (f64, f64),
    jerk_max: f64,
    dt: f64,
) {
    let vel_error = vel_desired - vel;
    let kp_a = if vel_error > 0.0 {
        jerk_max / accel_max
    } else {
        jerk_max / -accel_min
    };
    let correction = sqrt_controller(vel_error, kp_a, jerk_max, dt).clamp(accel_min, accel_max);
    // `shape_accel`: il jerk limita il cambio dell'accelerazione.
    let target = correction + accel_desired;
    *accel += (target - *accel).clamp(-jerk_max * dt, jerk_max * dt);
}

/// L'accelerazione NE da rollio e beccheggio obiettivo e prua
/// (`AC_PosControl::lean_angles_rad_to_accel_NED_mss`).
fn lean_to_accel(roll: f64, pitch: f64, yaw: f64) -> [f64; 2] {
    let (sr, cr) = roll.sin_cos();
    let (sp, cp) = pitch.sin_cos();
    let (sy, cy) = yaw.sin_cos();
    let k = G / (cr * cp).max(0.1);
    [k * (-cy * sp * cr - sy * sr), k * (-sy * sp * cr + cy * sr)]
}

/// Rollio e beccheggio obiettivo da un'accelerazione NE e dalla prua
/// (`AC_PosControl::accel_NE_mss_to_lean_angles_rad`).
fn accel_to_lean(accel: [f64; 2], yaw: f64) -> (f64, f64) {
    let (sy, cy) = yaw.sin_cos();
    let forward = accel[0] * cy + accel[1] * sy;
    let right = -accel[0] * sy + accel[1] * cy;
    let pitch = (-forward / G).atan();
    let roll = (right * pitch.cos() / G).atan();
    (roll, pitch)
}

/// Il vettore ridotto a lunghezza `max` se la supera, con la sua direzione.
fn limit_length(v: [f64; 2], max: f64) -> [f64; 2] {
    let len = v[0].hypot(v[1]);
    if len > max && len > 0.0 {
        [v[0] * max / len, v[1] * max / len]
    } else {
        v
    }
}

/// L'angolo che il pilota può chiedere in Loiter (`AC_Loiter::get_angle_max_rad`), gradi:
/// `LOIT_ANG_MAX` o, a 0, due terzi del minimo fra `ATC_ANGLE_MAX` e `PSC_ANGLE_MAX`, mai
/// oltre quest'ultimo.
fn loiter_angle_max_deg(c: &Cfg) -> f64 {
    let pos_max = c.pos_lean_max_deg();
    if c.loit_ang_max_deg > 0.0 {
        c.loit_ang_max_deg.min(pos_max)
    } else {
        c.angle_max_deg.min(pos_max) * (2.0 / 3.0)
    }
}

/// Un passo di Loiter (`ModeLoiter::run` nello stato Flying, con `AC_Loiter::update`):
/// dà rollio e beccheggio obiettivo. Il pilota chiede un'accelerazione; la velocità
/// desiderata la integra e la frenano la resistenza e, dopo `LOIT_BRK_DELAY`, il freno
/// (`calc_desired_velocity`); il controllore di posizione (P sulla posizione, PI sulla
/// velocità, più l'accelerazione desiderata) la fa seguire al drone.
fn loiter_lean(body: &mut Body, input: &PilotInput, c: &Cfg, dt: f64) -> (f64, f64) {
    let yaw = body.att[2];
    let angle_max_deg = loiter_angle_max_deg(c);
    let accel_max = G * c.pos_lean_max_deg().to_radians().tan();
    // `loiter_nav->init_target` (e `NE_init_controller`): posizione e velocità del drone,
    // l'integrale del PID di velocità tale che l'accelerazione obiettivo sia quella che
    // il drone ha adesso, l'angolo atteso dal pilota quello obiettivo.
    if !body.loit.active {
        let [t0, t1] = [body.target[0].angle, body.target[1].angle];
        body.loit = Loit {
            active: true,
            pos: [body.pos[0], body.pos[1]],
            vel: [body.vel[0], body.vel[1]],
            accel: [0.0; 2],
            vel_i: limit_length(lean_to_accel(t0, t1, yaw), accel_max),
            pred: [
                Shaper {
                    angle: t0,
                    ..Shaper::default()
                },
                Shaper {
                    angle: t1,
                    ..Shaper::default()
                },
            ],
            brake_accel: 0.0,
            // Le levette erano ferme da prima: la scheda non azzera `_brake_timer_ms`.
            still_s: f64::INFINITY,
        };
    }
    let l = &mut body.loit;

    // `set_pilot_desired_acceleration_rad`: l'accelerazione chiesta dalle levette e quella
    // prevista con la risposta dell'assetto (lo stesso formatore dell'obiettivo).
    let (roll_des, pitch_des) = pilot_lean(input, angle_max_deg);
    let mut desired = lean_to_accel(roll_des, pitch_des, yaw);
    if desired != [0.0; 2] {
        l.still_s = 0.0;
    } else {
        l.still_s += dt;
    }
    // Il previsore comanda e poi integra (l'opposto dell'obiettivo d'assetto di `step_cfg`).
    for (axis, (des, acc)) in [(roll_des, c.acc_roll_deg), (pitch_des, c.acc_pitch_deg)]
        .into_iter()
        .enumerate()
    {
        let pr = &mut l.pred[axis];
        pr.command(des - pr.angle, 0.0, acc.to_radians(), c.input_tc, dt);
        pr.angle += pr.vel * dt;
    }
    let predicted = lean_to_accel(l.pred[0].angle, l.pred[1].angle, yaw);

    // `calc_desired_velocity`.
    let speed_limit = c.loit_speed;
    let pilot_accel_max = G * angle_max_deg.to_radians().tan();
    let mut vel = [l.vel[0] + predicted[0] * dt, l.vel[1] + predicted[1] * dt];
    let speed = vel[0].hypot(vel[1]);
    let mut brake = [0.0; 2];
    if speed != 0.0 {
        let norm = [vel[0] / speed, vel[1] / speed];
        let drag = pilot_accel_max * speed / speed_limit;
        let mut brake_wanted = 0.0;
        if l.still_s > c.loit_brk_delay.max(dt) {
            let gain = c.psc_ne_vel_p * 0.5;
            brake_wanted =
                sqrt_controller(speed, gain, c.loit_brk_jrk, dt).clamp(0.0, c.loit_brk_acc);
        }
        l.brake_accel +=
            (brake_wanted - l.brake_accel).clamp(-c.loit_brk_jrk * dt, c.loit_brk_jrk * dt);
        brake = [norm[0] * l.brake_accel, norm[1] * l.brake_accel];
        let slowed = (speed - (drag + l.brake_accel) * dt).max(0.0);
        vel = [norm[0] * slowed, norm[1] * slowed];
    }
    desired = [desired[0] - brake[0], desired[1] - brake[1]];
    vel = limit_length(vel, speed_limit);
    l.pos = [l.pos[0] + vel[0] * dt, l.pos[1] + vel[1] * dt];
    l.vel = vel;
    l.accel = desired;

    // `NE_update_controller`: la posizione dà una velocità di correzione (al più
    // `LOITER_VEL_CORRECTION_MAX`), la velocità obiettivo è quella desiderata più la
    // correzione, il PI di velocità dà l'accelerazione, e l'accelerazione desiderata si
    // somma.
    let correction_accel = c.loiter_correction_accel();
    let mut error = [l.pos[0] - body.pos[0], l.pos[1] - body.pos[1]];
    // `AC_P_2D::update_all`: l'errore sta entro `pos_error_max_ne` e il bersaglio si riscrive
    // a quella distanza dal drone.
    let error_max = c.pos_error_max_ne();
    let far = error[0].hypot(error[1]);
    if far > error_max {
        error = [error[0] * error_max / far, error[1] * error_max / far];
        l.pos = [body.pos[0] + error[0], body.pos[1] + error[1]];
    }
    let error_len = error[0].hypot(error[1]);
    let correction = if error_len > 0.0 {
        let rate = sqrt_controller(error_len, c.psc_ne_pos_p, correction_accel, dt)
            .min(LOITER_VEL_CORRECTION_MAX);
        [error[0] / error_len * rate, error[1] / error_len * rate]
    } else {
        [0.0; 2]
    };
    let vel_error = [
        correction[0] + l.vel[0] - body.vel[0],
        correction[1] + l.vel[1] - body.vel[1],
    ];
    l.vel_i = limit_length(
        [
            l.vel_i[0] + vel_error[0] * c.psc_ne_vel_i * dt,
            l.vel_i[1] + vel_error[1] * c.psc_ne_vel_i * dt,
        ],
        c.psc_ne_vel_imax,
    );
    let target = limit_length(
        [
            c.psc_ne_vel_p * vel_error[0] + l.vel_i[0] + l.accel[0],
            c.psc_ne_vel_p * vel_error[1] + l.vel_i[1] + l.accel[1],
        ],
        accel_max,
    );
    accel_to_lean(target, yaw)
}

impl Body {
    /// Il controllore verticale è attivo: se non lo era (si arriva da Stabilize) parte da
    /// quota, velocità e accelerazione del drone (`D_init_controller`).
    fn vert_ready(&mut self, c: &Cfg) {
        if !self.vert.active {
            self.vert = Vert {
                active: true,
                pos: self.pos[2],
                vel: self.vel[2],
                accel: self.accel[2].clamp(-c.pilot_acc_z, c.pilot_acc_z),
            };
        }
    }

    /// La salita che il gas chiede in m/s (`get_pilot_desired_climb_rate_ms`).
    fn climb_rate(input: &PilotInput, c: &Cfg) -> f64 {
        if !input.valid {
            return 0.0;
        }
        if input.climb < 0.0 {
            c.speed_dn() * input.climb
        } else {
            c.pilot_spd_up.abs() * input.climb
        }
    }

    /// Il gas del decollo di AltHold e Loiter (`_TakeOff::do_pilot_takeoff_ms` con
    /// `land_complete` vero): sale di `1 ÷ TKOFF_SLEW_TIME` al secondo, e quando la scheda
    /// vede il distacco (il gas oltre `TKOFF_THR_MAX`, l'accelerazione oltre metà di
    /// `PILOT_ACC_Z`, o la velocità oltre quella chiesta, fra il 10 e il 50 % di
    /// `PILOT_SPD_UP`) il controllore di quota riprende da lì.
    fn takeoff_throttle(&mut self, input: &PilotInput, c: &Cfg, dt: f64) -> f64 {
        self.throttle_in = (self.throttle_in + dt / c.tkoff_slew_s).clamp(0.0, 1.0);
        let up = c.pilot_spd_up.abs();
        let wanted = Body::climb_rate(input, c);
        let lifted = self.throttle_in >= c.tkoff_thr_max.min(0.9)
            || self.accel[2] >= 0.5 * c.pilot_acc_z
            || self.vel[2] >= wanted.clamp(0.1 * up, 0.5 * up);
        if lifted {
            self.ramp = false;
            self.vert.active = false;
            self.vert_ready(c);
        }
        self.throttle_in
    }

    /// Il gas del controllore verticale di AltHold e Loiter (`ModeAltHold::run` e
    /// `AC_PosControl::D_update_controller`): la salita chiesta dal gas dà la traiettoria
    /// desiderata (`input_vel_accel_D_m`: accelerazione `PILOT_ACC_Z` e jerk `PSC_D_JERK`);
    /// la quota dà una velocità di correzione, la velocità un'accelerazione (P di
    /// `PSC_D_VEL_P`, più quella desiderata); il gas che la dà è l'hover scalato.
    fn vertical_throttle(&mut self, input: &PilotInput, c: &Cfg, dt: f64) -> f64 {
        let climb = Body::climb_rate(input, c);
        let accel_max = c.pilot_acc_z;
        let down = c.speed_dn();
        let v = &mut self.vert;
        // `update_pos_vel_accel` e `shape_vel_accel` della traiettoria desiderata.
        v.pos += v.vel * dt + 0.5 * v.accel * dt * dt;
        v.vel += v.accel * dt;
        shape_vel_accel(
            climb,
            0.0,
            v.vel,
            &mut v.accel,
            (-accel_max, accel_max.min(POS_ACCEL_UP_CAP)),
            c.psc_d_jerk,
            dt,
        );
        // Il P della quota (`AC_P_1D::update_all`, con le velocità del pilota per limiti):
        // l'errore sta entro i suoi limiti e il bersaglio si riscrive a quella distanza dal
        // drone; poi il P della velocità.
        let (error_min, error_max) = c.climb_error_limits();
        v.pos = self.pos[2] + (v.pos - self.pos[2]).clamp(error_min, error_max);
        let correction = sqrt_controller(v.pos - self.pos[2], c.psc_d_pos_p, accel_max, dt)
            .clamp(-down, c.pilot_spd_up.abs());
        let vel_target = correction + v.vel;
        let accel_target = c.psc_d_vel_p * (vel_target - self.vel[2]) + v.accel;
        c.hover * (1.0 + accel_target / G)
    }
}

/// `Copter::update_land_detector`: `throttle_zero` è il gas a zero del pilota (solo
/// Stabilize); gli altri modi hanno il gas al minimo quando la spinta chiesta è nulla.
fn detect_landing(body: &mut Body, throttle_zero: bool, dt: f64) {
    if body.ramp {
        // Il decollo di AltHold e Loiter: `land_complete` è vero e il rilevatore non conta.
        body.land_s = 0.0;
        return;
    }
    let alpha = dt / (dt + 1.0 / (std::f64::consts::TAU * LAND_ACCEL_LPF_HZ));
    for axis in 0..3 {
        body.accel_lp[axis] += (body.accel[axis] - body.accel_lp[axis]) * alpha;
    }
    let motor_at_lower_limit = throttle_zero || body.thrust <= 0.0;
    let large_angle_request =
        body.target[0].angle.hypot(body.target[1].angle) > LAND_LARGE_ANGLE_DEG.to_radians();
    let large_angle_error = body.thrust_error_deg() > LAND_CHECK_ANGLE_ERROR_DEG;
    let accel_stationary =
        body.accel_lp.iter().map(|a| a * a).sum::<f64>().sqrt() <= LAND_ACCEL_MAX;
    let descent_rate_low = body.vel[2].abs() < LAND_VEL_Z_MAX;
    if body.pos[2] <= 0.0
        && motor_at_lower_limit
        && !large_angle_request
        && !large_angle_error
        && accel_stationary
        && descent_rate_low
    {
        body.land_s += dt;
        if body.land_s >= LAND_TRIGGER_S {
            body.landed = true;
        }
    } else {
        body.land_s = 0.0;
    }
}

/// Da −π a π.
fn wrap_pi(angle: f64) -> f64 {
    (angle + std::f64::consts::PI).rem_euclid(2.0 * std::f64::consts::PI) - std::f64::consts::PI
}

#[cfg(test)]
mod tests {
    use std::collections::HashMap;

    use super::*;
    use crate::params::file::parse_param_file;
    use crate::training::Solid;

    /// I parametri del 18/11.
    fn params() -> HashMap<String, f32> {
        parse_param_file(super::super::BASELINE_PARAMS)
            .expect("file dei parametri leggibile")
            .into_iter()
            .collect()
    }

    /// Le levette: rollio, beccheggio, imbardata e gas (0-1, 0,5 all'hover).
    fn sticks(roll: f64, pitch: f64, yaw: f64, throttle: f64) -> PilotInput {
        PilotInput {
            roll,
            pitch,
            yaw,
            throttle,
            climb: 0.0,
            throttle_zero: throttle <= 0.0,
            valid: true,
        }
    }

    /// Le levette di AltHold e Loiter: rollio, beccheggio, imbardata e la salita del gas
    /// (da −1 a 1, 0 nella banda morta).
    fn pilot(roll: f64, pitch: f64, yaw: f64, climb: f64) -> PilotInput {
        PilotInput {
            roll,
            pitch,
            yaw,
            throttle: 0.5,
            climb,
            throttle_zero: false,
            valid: true,
        }
    }

    /// Come `run`, in un modo a scelta.
    fn run_in(body: &mut Body, input: &PilotInput, mode: u32, secs: f64, p: &dyn ParamLookup) {
        for _ in 0..(secs / 0.005).round() as usize {
            step(body, input, mode, p, 0.005);
        }
    }

    /// Un drone in aria a `alt` metri, con i motori già avviati, fermo.
    fn airborne(alt: f64) -> Body {
        let mut b = Body::on_ground(0.0, 0.0, 0.0, 10.0);
        b.pos[2] = alt;
        b
    }

    /// Fa avanzare `body` di `secs` con `input`, passi di 5 ms; dà il massimo e il minimo
    /// del rollio, del beccheggio e della velocità verticale visti.
    fn run(body: &mut Body, input: &PilotInput, secs: f64, p: &dyn ParamLookup) {
        let steps = (secs / 0.005).round() as usize;
        for _ in 0..steps {
            step(body, input, STABILIZE, p, 0.005);
        }
    }

    fn deg(rad: f64) -> f64 {
        rad.to_degrees()
    }

    fn speed(b: &Body) -> f64 {
        b.vel[0].hypot(b.vel[1])
    }

    #[test]
    fn full_roll_stick_leans_to_angle_max_and_no_further() {
        let p = params();
        let mut b = airborne(50.0);
        let mut peak = 0.0_f64;
        for _ in 0..800 {
            step(&mut b, &sticks(1.0, 0.0, 0.0, 0.5), STABILIZE, &p, 0.005);
            peak = peak.max(deg(b.att[0]));
        }
        assert!(peak <= 30.0 + 0.05, "mai oltre ATC_ANGLE_MAX: {peak}");
        assert!(deg(b.att[0]) > 29.5, "ci arriva: {}", deg(b.att[0]));
        // Rollio e beccheggio a fondo insieme: l'inclinazione totale resta sotto il limite.
        let mut b = airborne(50.0);
        run(&mut b, &sticks(1.0, -1.0, 0.0, 0.5), 3.0, &p);
        let tilt = (b.att[0].cos() * b.att[1].cos()).acos();
        assert!(deg(tilt) <= 30.0 + 0.1, "inclinazione {}", deg(tilt));
        // Un limite più alto lo si segue.
        let mut wide = p.clone();
        wide.insert("ATC_ANGLE_MAX".into(), 45.0);
        let mut b = airborne(50.0);
        run(&mut b, &sticks(1.0, 0.0, 0.0, 0.5), 3.0, &wide);
        assert!((deg(b.att[0]) - 45.0).abs() < 0.5, "{}", deg(b.att[0]));
        // Mezza levetta, mezzo angolo del tangente: sotto il limite e sopra lo zero.
        let mut b = airborne(50.0);
        run(&mut b, &sticks(0.5, 0.0, 0.0, 0.5), 3.0, &p);
        assert!(deg(b.att[0]) > 10.0 && deg(b.att[0]) < 20.0);
    }

    #[test]
    fn released_sticks_level_the_drone_but_keep_the_drift() {
        let p = params();
        let mut b = airborne(50.0);
        // Beccheggio in avanti (levetta negativa sul canale: naso giù), poi rilascio.
        run(&mut b, &sticks(0.0, -1.0, 0.0, 0.5), 2.0, &p);
        let at_release = speed(&b);
        assert!(at_release > 3.0, "il drone ha preso velocità: {at_release}");
        run(&mut b, &sticks(0.0, 0.0, 0.0, 0.5), 2.0, &p);
        assert!(
            deg(b.att[0]).abs() < 1.0 && deg(b.att[1]).abs() < 1.0,
            "in piano"
        );
        assert!(b.vel[0] > 0.0, "ancora verso nord");
        assert!(
            speed(&b) > 0.6 * at_release,
            "in Stabilize non frena da solo: {} su {at_release}",
            speed(&b)
        );
        // Resta in quota (hover) mentre deriva.
        assert!((b.pos[2] - 50.0).abs() < 3.0, "quota {}", b.pos[2]);
    }

    #[test]
    fn yaw_stick_is_a_rate_and_release_holds_heading() {
        let p = params();
        let mut b = airborne(50.0);
        run(&mut b, &sticks(0.0, 0.0, 1.0, 0.5), 2.5, &p);
        // PILOT_Y_RATE 202,5°/s: una velocità, e la prua continua a girare.
        assert!((deg(b.rates[2]) - 202.5).abs() < 8.0, "{}", deg(b.rates[2]));
        let heading = b.att[2];
        run(&mut b, &sticks(0.0, 0.0, 1.0, 0.5), 0.5, &p);
        assert!(wrap_pi(b.att[2] - heading).abs() > 1.0, "gira ancora");
        // Rilascio: la velocità va a zero e la prua si ferma.
        run(&mut b, &sticks(0.0, 0.0, 0.0, 0.5), 2.0, &p);
        assert!(deg(b.rates[2]).abs() < 1.0, "{}", deg(b.rates[2]));
        let held = b.att[2];
        run(&mut b, &sticks(0.0, 0.0, 0.0, 0.5), 1.0, &p);
        assert!(deg(wrap_pi(b.att[2] - held)).abs() < 0.5, "la prua tiene");
        // Con imbardata a sinistra gira dall'altra parte.
        let mut left = airborne(50.0);
        run(&mut left, &sticks(0.0, 0.0, -1.0, 0.5), 2.0, &p);
        assert!(left.rates[2] < 0.0);
    }

    #[test]
    fn throttle_below_hover_sinks_above_climbs() {
        let p = params();
        let vz = |throttle: f64| {
            let mut b = airborne(50.0);
            run(&mut b, &sticks(0.0, 0.0, 0.0, throttle), 2.0, &p);
            b.vel[2]
        };
        assert!(vz(0.3) < -0.5, "sotto l'hover scende: {}", vz(0.3));
        assert!(vz(0.7) > 0.5, "sopra l'hover sale: {}", vz(0.7));
        // La metà corsa regge il peso (MOT_THST_HOVER).
        assert!(vz(0.5).abs() < 0.05, "a metà corsa tiene: {}", vz(0.5));
        // L'hover viene dal parametro: con 0,25 la metà corsa regge ancora il peso, ma il
        // gas pieno dà più spinta (1 ÷ 0,25 del peso invece di 1 ÷ 0,35).
        let mut light = p.clone();
        light.insert("MOT_THST_HOVER".into(), 0.25);
        let climb = |p: &dyn ParamLookup, throttle: f64| {
            let mut b = airborne(50.0);
            run(&mut b, &sticks(0.0, 0.0, 0.0, throttle), 1.0, p);
            b.vel[2]
        };
        assert!(climb(&light, 0.5).abs() < 0.05, "{}", climb(&light, 0.5));
        assert!(climb(&light, 1.0) > climb(&p, 1.0) + 3.0);
    }

    #[test]
    fn the_attitude_lags_the_stick_like_atc_input_tc() {
        let p = params();
        let roll_at = |p: &dyn ParamLookup, secs: f64| {
            let mut b = airborne(50.0);
            run(&mut b, &sticks(1.0, 0.0, 0.0, 0.5), secs, p);
            deg(b.att[0])
        };
        // Mai istantaneo: a 50 ms quasi niente, a 100 ms ancora poco.
        assert!(roll_at(&p, 0.05) < 1.0, "{}", roll_at(&p, 0.05));
        assert!(roll_at(&p, 0.1) < 3.0, "{}", roll_at(&p, 0.1));
        // Né troppo lento: i valori della forma del formatore, a mano. Con
        // ATC_ACC_R_MAX 1100°/s² e ATC_INPUT_TC 0,1 s il jerk è 11 000°/s³: l'accelerazione
        // dell'obiettivo sale fino a 1100°/s² in 0,1 s e l'obiettivo fa 1833·t³ °, cioè
        // 1,83° a 0,1 s; poi accelera a 1100°/s² (1,83 + 55·s + 550·s² con s = t − 0,1).
        // L'assetto lo segue con la costante `ATT_FOLLOW_S` (0,06 s): a 0,1 s sta a 0,57° e
        // a 0,2 s a circa 6,5°.
        let (at_100, at_200) = (roll_at(&p, 0.1), roll_at(&p, 0.2));
        assert!((at_100 - 0.57).abs() < 0.2, "a 100 ms {at_100}");
        assert!((at_200 - 6.5).abs() < 0.8, "a 200 ms {at_200}");
        // E sale in modo continuo.
        let (a, b, c) = (roll_at(&p, 0.1), roll_at(&p, 0.2), roll_at(&p, 0.3));
        assert!(a < b && b < c, "{a} {b} {c}");
        // Con ATC_INPUT_TC più lungo la risposta è più lenta.
        let mut slow = p.clone();
        slow.insert("ATC_INPUT_TC".into(), 0.3);
        assert!(roll_at(&slow, 0.3) < roll_at(&p, 0.3) - 1.0);
        // Con ATC_ACC_R_MAX più basso pure.
        let mut weak = p.clone();
        weak.insert("ATC_ACC_R_MAX".into(), 300.0);
        assert!(roll_at(&weak, 0.3) < roll_at(&p, 0.3) - 1.0);
    }

    /// Un salto d'orologio enorme ma finito (una pausa della sessione del finto, un orologio
    /// virtuale che salta) non rompe il corpo: niente NaN, l'assetto e l'obiettivo restano
    /// entro `ATC_ANGLE_MAX` e la velocità orizzontale entro la terminale dell'inclinazione
    /// (task 26a, rilievo I1: oltre circa un'ora la resistenza esplicita andava a NaN, e
    /// già da circa un minuto l'obiettivo usciva dai limiti).
    #[test]
    fn a_huge_clock_jump_keeps_the_body_finite_and_inside_the_limits() {
        let p = params();
        let c = Cfg::read(&p);
        // Il comando a fondo in ogni modo con le levette (in AltHold e Loiter anche la
        // salita del gas) e il limite di velocità orizzontale di ciascuno: la terminale a
        // 30° (G · tan(30°) ÷ la resistenza, circa 27 m/s) o, in Loiter, `LOIT_SPEED_MS`.
        let terminal = G * 30.0_f64.to_radians().tan() / drag_per_s();
        let cases = [
            (STABILIZE, sticks(1.0, -1.0, 1.0, 0.5), terminal),
            (ALT_HOLD, pilot(1.0, -1.0, 1.0, 1.0), terminal),
            (LOITER, pilot(1.0, -1.0, 1.0, 1.0), c.loit_speed),
        ];
        for (mode, input, limit) in cases {
            for secs in [1e3, 1e6, 1e12] {
                let mut b = airborne(50.0);
                b.advance(&input, mode, &c, secs);
                let all = b.pos.iter().chain(&b.vel).chain(&b.att).chain(&b.rates);
                assert!(
                    all.into_iter().all(|v| v.is_finite()),
                    "modo {mode}, dt {secs}: {b:?}"
                );
                assert!(
                    deg(b.att[0]).abs() <= 30.05 && deg(b.att[1]).abs() <= 30.05,
                    "modo {mode}, dt {secs}: assetto {} {}",
                    deg(b.att[0]),
                    deg(b.att[1])
                );
                for t in &b.target {
                    assert!(
                        deg(t.angle).abs() <= 30.05,
                        "modo {mode}, dt {secs}: obiettivo {}",
                        deg(t.angle)
                    );
                }
                assert!(
                    speed(&b) <= limit * 1.05,
                    "modo {mode}, dt {secs}: {} su {limit}",
                    speed(&b)
                );
                if mode != STABILIZE {
                    // La salita è quella del gas, non di più.
                    assert!(
                        b.vel[2] <= c.pilot_spd_up * 1.1,
                        "modo {mode}: {}",
                        b.vel[2]
                    );
                }
            }
            // Un salto di un'ora dà lo stesso di uno di `MAX_ADVANCE_S`: il resto si scarta.
            let (mut long, mut capped) = (airborne(50.0), airborne(50.0));
            long.advance(&input, mode, &c, 3600.0);
            capped.advance(&input, mode, &c, MAX_ADVANCE_S);
            assert_eq!(long.pos, capped.pos, "modo {mode}");
            assert_eq!(long.vel, capped.vel, "modo {mode}");
        }
    }

    /// `PILOT_Y_RATE_TC` = 0 («dieci passi del ciclo») vale il ciclo della scheda, non il
    /// passo dell'integrazione: la rampa dell'imbardata è la stessa con passi di 5 e di
    /// 2,5 ms (task 26a, rilievo m4).
    #[test]
    fn the_yaw_ramp_does_not_depend_on_the_step() {
        let p = params();
        let yaw_rate_at = |h: f64, secs: f64| {
            let mut b = airborne(50.0);
            for _ in 0..(secs / h).round() as usize {
                step(&mut b, &sticks(0.0, 0.0, 1.0, 0.5), STABILIZE, &p, h);
            }
            b.rates[2]
        };
        for secs in [0.1, 0.2, 0.3] {
            let (coarse, fine) = (yaw_rate_at(0.005, secs), yaw_rate_at(0.0025, secs));
            assert!(
                (coarse - fine).abs() <= 0.1 * fine.abs(),
                "a {secs} s: {coarse} con 5 ms, {fine} con 2,5 ms"
            );
        }
    }

    #[test]
    fn a_dead_stick_pilot_input_never_panics_or_goes_non_finite() {
        let p = params();
        let mut b = airborne(10.0);
        let nan = PilotInput {
            roll: f64::NAN,
            pitch: f64::INFINITY,
            yaw: f64::NEG_INFINITY,
            throttle: f64::NAN,
            climb: f64::NAN,
            throttle_zero: false,
            valid: true,
        };
        run(&mut b, &nan, 1.0, &p);
        for mode in [ALT_HOLD, LOITER] {
            run_in(&mut b, &nan, mode, 1.0, &p);
        }
        for mode in [STABILIZE, ALT_HOLD, LOITER] {
            let before = (b.pos, b.vel, b.att);
            for step in [0.0, -1.0, f64::NAN, f64::INFINITY] {
                super::step(&mut b, &sticks(1.0, 1.0, 1.0, 1.0), mode, &p, step);
                b.advance(&sticks(1.0, 1.0, 1.0, 1.0), mode, &Cfg::read(&p), step);
            }
            assert_eq!(
                before,
                (b.pos, b.vel, b.att),
                "modo {mode}: un passo senza tempo"
            );
        }
        let all = b.pos.iter().chain(&b.vel).chain(&b.att).chain(&b.rates);
        assert!(all.into_iter().all(|v| v.is_finite()));
        // Parametri assurdi non fanno panico.
        let mut bad = p.clone();
        for name in [
            "ATC_ANGLE_MAX",
            "ATC_INPUT_TC",
            "MOT_THST_HOVER",
            "MOT_THST_EXPO",
        ] {
            bad.insert(name.into(), f32::NAN);
        }
        bad.insert("MOT_SPOOL_TIME".into(), -5.0);
        run(&mut b, &sticks(1.0, 1.0, 1.0, 1.0), 1.0, &bad);
        assert!(b.pos.iter().chain(&b.att).all(|v| v.is_finite()));
        let _ = b.motors_us(&Cfg::read(&bad));
    }

    #[test]
    fn a_mode_without_sticks_does_not_move_the_body() {
        let p = params();
        let mut b = airborne(20.0);
        for mode in [1, 3, 4, 6, 9, 16] {
            step(&mut b, &sticks(1.0, 0.0, 0.0, 1.0), mode, &p, 0.005);
        }
        assert_eq!(b.pos, [0.0, 0.0, 20.0]);
        assert_eq!(b.vel, [0.0; 3]);
    }

    #[test]
    fn the_motors_spool_up_and_take_off_needs_more_than_hover() {
        let p = params();
        // A terra, gas sopra l'hover subito: i primi decimi di secondo non sollevano.
        let mut b = Body::on_ground(0.0, 0.0, 0.0, 0.0);
        run(&mut b, &sticks(0.0, 0.0, 0.0, 0.8), 0.3, &p);
        assert_eq!(b.pos[2], 0.0, "l'avvio dei motori non è istantaneo");
        run(&mut b, &sticks(0.0, 0.0, 0.0, 0.8), 2.0, &p);
        assert!(b.pos[2] > 0.5, "poi decolla: {}", b.pos[2]);
        // Sotto l'hover resta a terra, in piano, senza atterrare.
        let mut g = Body::on_ground(0.0, 0.0, 0.0, 10.0);
        run(&mut g, &sticks(1.0, 0.0, 0.0, 0.4), 3.0, &p);
        assert_eq!(g.pos[2], 0.0);
        assert_eq!(g.att[0], 0.0, "il corpo a terra resta in piano");
        assert!(!g.landed(), "gas non a zero: non atterra");
    }

    #[test]
    fn a_fall_ends_on_the_ground_and_the_detector_waits_one_second() {
        let p = params();
        let mut b = airborne(3.0);
        let mut hit = None;
        for i in 0..2000 {
            step(&mut b, &PilotInput::NEUTRAL, STABILIZE, &p, 0.005);
            if hit.is_none() && b.pos[2] == 0.0 {
                hit = Some(i);
            }
        }
        let hit = hit.expect("tocca terra");
        assert!(
            hit > 100 && hit < 200,
            "3 m in caduta libera: circa 0,8 s ({hit})"
        );
        assert_eq!(b.vel, [0.0; 3], "il contatto è un arresto");
        assert!(b.landed(), "dopo 1 s fermo, gas 0: atterrato");
        // Il verdetto non arriva prima di 1 s dal contatto.
        let mut b = airborne(0.0);
        run(&mut b, &PilotInput::NEUTRAL, 0.9, &p);
        assert!(!b.landed());
        run(&mut b, &PilotInput::NEUTRAL, 0.2, &p);
        assert!(b.landed());
        // Con un obiettivo d'inclinazione oltre 15° non è atterrato.
        let mut tilted = airborne(0.0);
        tilted.spool_s = 10.0;
        run(&mut tilted, &sticks(1.0, 0.0, 0.0, 0.01), 3.0, &p);
        assert!(!tilted.landed());
    }

    #[test]
    fn the_motor_outputs_follow_the_thrust_curve() {
        let p = params();
        let c = Cfg::read(&p);
        // Gas a zero a terra: MOT_SPIN_ARM (1100 µs).
        let mut b = Body::on_ground(0.0, 0.0, 0.0, 0.0);
        run(&mut b, &PilotInput::NEUTRAL, 0.1, &p);
        assert_eq!(b.motors_us(&c), [1100; 4]);
        // All'hover: la spinta di MOT_THST_HOVER dà circa 1560 µs.
        let mut h = airborne(50.0);
        run(&mut h, &sticks(0.0, 0.0, 0.0, 0.5), 1.0, &p);
        let us = h.motors_us(&c)[0];
        assert!((1555..=1565).contains(&us), "{us}");
        // Più gas, più uscita; mai fuori da MOT_PWM_MIN e MOT_PWM_MAX.
        let mut f = airborne(50.0);
        run(&mut f, &sticks(0.0, 0.0, 0.0, 1.0), 1.0, &p);
        assert!(f.motors_us(&c)[0] > us && f.motors_us(&c)[0] <= 2000);
    }

    #[test]
    fn the_pilot_throttle_helpers_match_the_board() {
        // La metà corsa vale 0,5, e con `expo_throttle` dà l'hover.
        assert_eq!(stick_throttle(500, 500), 0.5);
        assert_eq!(stick_throttle(0, 500), 0.0);
        assert_eq!(stick_throttle(1000, 500), 1.0);
        assert!((expo_throttle(0.5, 0.35) - 0.35).abs() < 1e-6);
        assert_eq!(expo_throttle(0.0, 0.35), 0.0);
        assert!((expo_throttle(1.0, 0.35) - 1.0).abs() < 1e-6);
        // Un mid a zero non divide per zero.
        assert_eq!(stick_throttle(250, 0), 0.25);
    }

    // -----------------------------------------------------------------------
    // AltHold e Loiter (task 26b).
    // -----------------------------------------------------------------------

    /// Nella banda morta `THR_DZ` attorno alla metà corsa il gas non chiede salita (e la
    /// scheda tiene la quota); fuori la chiede, nel verso giusto.
    #[test]
    fn althold_mid_stick_holds_height_inside_thr_dz() {
        let p = params();
        let board = BoardModel::from_params(&p).expect("parametri dei canali validi");
        let (mid, dz) = (board.throttle_mid(), board.thr_dz);
        assert!(dz > 0, "la baseline ha una banda morta");
        let (mut zero, mut up, mut down) = (0, 0, 0);
        for pwm in 1000..=2000_u16 {
            let climb = PilotInput::from_board(&board, [1500, 1500, pwm, 1500], false, true).climb;
            let level = board.throttle_in(i32::from(pwm));
            if (level - mid).abs() <= dz {
                assert_eq!(climb, 0.0, "pwm {pwm} (gas {level}) sta nella banda");
                zero += 1;
            } else if level > mid {
                assert!(climb > 0.0 && climb <= 1.0, "pwm {pwm}: {climb}");
                up += 1;
            } else {
                assert!((-1.0..0.0).contains(&climb), "pwm {pwm}: {climb}");
                down += 1;
            }
        }
        assert!(zero > 10 && up > 10 && down > 10, "{zero} {up} {down}");
        // Un gas mai arrivato non chiede niente.
        let never = PilotInput::from_board(&board, [1500, 1500, 0, 1500], false, true);
        assert_eq!(never.climb, 0.0);
        // Il corpo con il gas nella banda tiene la quota e non ha velocità verticale, anche
        // con il drone inclinato dal beccheggio e dal rollio.
        let mut b = airborne(50.0);
        run_in(&mut b, &pilot(0.0, 0.0, 0.0, 0.0), ALT_HOLD, 20.0, &p);
        assert!((b.pos[2] - 50.0).abs() < 0.02, "quota {}", b.pos[2]);
        assert!(b.vel[2].abs() < 0.01, "{}", b.vel[2]);
        let mut tilted = airborne(50.0);
        run_in(&mut tilted, &pilot(1.0, -1.0, 0.0, 0.0), ALT_HOLD, 10.0, &p);
        assert!(deg(tilted.att[0]).abs() > 10.0, "è inclinato");
        assert!(
            (tilted.pos[2] - 50.0).abs() < 0.6,
            "quota {}",
            tilted.pos[2]
        );
    }

    #[test]
    fn althold_full_stick_climbs_at_pilot_spd_up() {
        let p = params();
        let mut b = airborne(50.0);
        // L'accelerazione è limitata (`PILOT_ACC_Z` con il jerk `PSC_D_JERK`): mai a
        // scatto.
        run_in(&mut b, &pilot(0.0, 0.0, 0.0, 1.0), ALT_HOLD, 0.2, &p);
        // Il profilo a jerk limitato: a 0,2 s l'accelerazione è `PSC_D_JERK × t` = 1 m/s² e
        // la velocità `PSC_D_JERK × t² ÷ 2` = 0,1 m/s (±20 %); il corpo la segue dietro, con
        // il filtro a 2 Hz del gas.
        assert!(
            (b.vert.accel - 1.0).abs() < 0.2 && (b.vert.vel - 0.1).abs() < 0.02,
            "profilo a 0,2 s: {} m/s², {} m/s",
            b.vert.accel,
            b.vert.vel
        );
        assert!(b.vel[2] > 0.0 && b.vel[2] <= b.vert.vel, "{}", b.vel[2]);
        run_in(&mut b, &pilot(0.0, 0.0, 0.0, 1.0), ALT_HOLD, 6.0, &p);
        assert!(
            (b.vel[2] - 2.5).abs() < 0.05,
            "PILOT_SPD_UP 2,5: {}",
            b.vel[2]
        );
        // Mezza corsa sopra la banda, mezza velocità.
        let mut half = airborne(50.0);
        run_in(&mut half, &pilot(0.0, 0.0, 0.0, 0.5), ALT_HOLD, 8.0, &p);
        assert!((half.vel[2] - 1.25).abs() < 0.05, "{}", half.vel[2]);
        // Il parametro comanda.
        let mut fast = p.clone();
        fast.insert("PILOT_SPD_UP".into(), 5.0);
        let mut b = airborne(50.0);
        run_in(&mut b, &pilot(0.0, 0.0, 0.0, 1.0), ALT_HOLD, 12.0, &fast);
        assert!((b.vel[2] - 5.0).abs() < 0.1, "PILOT_SPD_UP 5: {}", b.vel[2]);
        // Rilasciato, il drone si ferma e tiene la quota.
        let mut b = airborne(50.0);
        run_in(&mut b, &pilot(0.0, 0.0, 0.0, 1.0), ALT_HOLD, 6.0, &p);
        run_in(&mut b, &pilot(0.0, 0.0, 0.0, 0.0), ALT_HOLD, 4.0, &p);
        assert!(b.vel[2].abs() < 0.02, "{}", b.vel[2]);
        let held = b.pos[2];
        run_in(&mut b, &pilot(0.0, 0.0, 0.0, 0.0), ALT_HOLD, 5.0, &p);
        assert!((b.pos[2] - held).abs() < 0.02, "tiene {held}: {}", b.pos[2]);
    }

    #[test]
    fn althold_full_stick_sinks_at_pilot_spd_dn() {
        let p = params();
        // `PILOT_SPD_DN` 0: la discesa usa `PILOT_SPD_UP`.
        let mut b = airborne(100.0);
        run_in(&mut b, &pilot(0.0, 0.0, 0.0, -1.0), ALT_HOLD, 6.0, &p);
        assert!((b.vel[2] + 2.5).abs() < 0.05, "{}", b.vel[2]);
        let mut slow = p.clone();
        slow.insert("PILOT_SPD_DN".into(), 1.5);
        let mut b = airborne(100.0);
        run_in(&mut b, &pilot(0.0, 0.0, 0.0, -1.0), ALT_HOLD, 6.0, &slow);
        assert!(
            (b.vel[2] + 1.5).abs() < 0.05,
            "PILOT_SPD_DN 1,5: {}",
            b.vel[2]
        );
        // Mezza corsa sotto la banda, mezza velocità di discesa.
        let mut b = airborne(100.0);
        run_in(&mut b, &pilot(0.0, 0.0, 0.0, -0.5), ALT_HOLD, 8.0, &slow);
        assert!((b.vel[2] + 0.75).abs() < 0.05, "{}", b.vel[2]);
    }

    /// Il decollo di AltHold: il gas sale con `TKOFF_SLEW_TIME` a partire da zero, il drone
    /// si stacca poco dopo l'hover e la scheda vede il distacco quando l'accelerazione
    /// stimata supera metà di `PILOT_ACC_Z`; poi la salita è quella del gas.
    #[test]
    fn althold_takeoff_ramps_the_throttle_with_tkoff_slew_time() {
        let p = params();
        let lift_off = |p: &dyn ParamLookup| {
            let mut b = Body::taking_off(0.0, 0.0, 0.0, 10.0);
            let mut t = 0.0;
            while b.pos[2] <= 0.0 && t < 10.0 {
                step(&mut b, &pilot(0.0, 0.0, 0.0, 1.0), ALT_HOLD, p, 0.005);
                t += 0.005;
            }
            (t, b)
        };
        let (t, b) = lift_off(&p);
        // Il gas supera l'hover (0,35) a 0,7 s con la salita di 0,5 al secondo.
        assert!(t > 0.7 && t < 1.0, "stacco a {t} s");
        assert!(!b.ramp || b.vel[2] > 0.0);
        let mut b = b;
        run_in(&mut b, &pilot(0.0, 0.0, 0.0, 1.0), ALT_HOLD, 7.0, &p);
        assert!(!b.ramp, "il decollo è finito");
        assert!((b.vel[2] - 2.5).abs() < 0.1, "{}", b.vel[2]);
        // Con una salita del gas più lenta il distacco è più tardi.
        let mut slow = p.clone();
        slow.insert("TKOFF_SLEW_TIME".into(), 4.0);
        let (t_slow, _) = lift_off(&slow);
        assert!(t_slow > 1.35 && t_slow < 2.0, "{t_slow}");
        // A terra la spinta non c'è prima del distacco: il corpo resta fermo e in piano.
        let mut g = Body::taking_off(0.0, 0.0, 0.0, 10.0);
        run_in(&mut g, &pilot(1.0, 0.0, 0.0, 1.0), ALT_HOLD, 0.5, &p);
        assert_eq!((g.pos[2], g.att[0]), (0.0, 0.0));
        assert!(!g.landed());
    }

    /// Loiter: la levetta è una velocità, non un angolo: a fondo corsa il drone si ferma
    /// a `LOIT_SPEED_MS`, a mezza corsa a circa metà (la resistenza `a_max × v ÷ v_max`
    /// di `calc_desired_velocity` fa da equilibrio con l'accelerazione chiesta).
    #[test]
    fn loiter_stick_is_a_speed_up_to_loit_speed_ms() {
        let p = params();
        let mut b = airborne(50.0);
        let mut peak = 0.0_f64;
        let mut lean = 0.0_f64;
        for _ in 0..(45.0 / 0.005) as usize {
            step(&mut b, &pilot(0.0, -1.0, 0.0, 0.0), LOITER, &p, 0.005);
            peak = peak.max(speed(&b));
            lean = lean.max(deg(b.att[1]).abs());
        }
        assert!((speed(&b) - 12.5).abs() < 0.2, "{}", speed(&b));
        assert!(peak < 12.5 * 1.03, "mai oltre LOIT_SPEED_MS: {peak}");
        assert!(
            b.vel[0] > 12.0 && b.vel[1].abs() < 0.3,
            "verso nord {:?}",
            b.vel
        );
        // Il pilota chiede al più due terzi di `ATC_ANGLE_MAX` (20°); il PI di velocità
        // aggiunge la resistenza dell'aria del finto, qualche grado al più.
        assert!(lean > 15.0 && lean < 25.0, "inclinazione {lean}");
        assert!((b.pos[2] - 50.0).abs() < 1.5, "quota {}", b.pos[2]);
        // Mezza corsa: l'angolo è la tangente a metà (10°), cioè 1,73 m/s² su 3,57.
        let mut half = airborne(50.0);
        run_in(&mut half, &pilot(0.0, -0.5, 0.0, 0.0), LOITER, 45.0, &p);
        let want = 12.5 * (G * 10.0_f64.to_radians().tan()) / (G * 20.0_f64.to_radians().tan());
        assert!(
            (speed(&half) - want).abs() < 0.25,
            "{} su {want}",
            speed(&half)
        );
        // `LOIT_SPEED_MS` comanda il fondo corsa.
        let mut slow = p.clone();
        slow.insert("LOIT_SPEED_MS".into(), 5.0);
        let mut b = airborne(50.0);
        run_in(&mut b, &pilot(0.0, -1.0, 0.0, 0.0), LOITER, 30.0, &slow);
        assert!((speed(&b) - 5.0).abs() < 0.15, "{}", speed(&b));
        // `LOIT_ANG_MAX` dà l'accelerazione, non la velocità: con 10° ci mette di più.
        let mut soft = p.clone();
        soft.insert("LOIT_ANG_MAX".into(), 10.0);
        let (mut a, mut c) = (airborne(50.0), airborne(50.0));
        run_in(&mut a, &pilot(0.0, -1.0, 0.0, 0.0), LOITER, 3.0, &p);
        run_in(&mut c, &pilot(0.0, -1.0, 0.0, 0.0), LOITER, 3.0, &soft);
        assert!(
            speed(&c) < speed(&a) - 1.0,
            "{} contro {}",
            speed(&c),
            speed(&a)
        );
        // Verso est con il rollio a destra, e con la prua girata la levetta segue il muso.
        let mut east = airborne(50.0);
        run_in(&mut east, &pilot(1.0, 0.0, 0.0, 0.0), LOITER, 20.0, &p);
        assert!(
            east.vel[1] > 8.0 && east.vel[0].abs() < 0.5,
            "{:?}",
            east.vel
        );
        let mut turned = airborne(50.0);
        turned.att[2] = std::f64::consts::FRAC_PI_2;
        run_in(&mut turned, &pilot(0.0, -1.0, 0.0, 0.0), LOITER, 20.0, &p);
        assert!(
            turned.vel[1] > 8.0 && turned.vel[0].abs() < 0.5,
            "{:?}",
            turned.vel
        );
    }

    /// Le levette a zero: Loiter frena solo dopo `LOIT_BRK_DELAY`, con l'accelerazione al
    /// più `LOIT_BRK_ACC_M` e il jerk al più `LOIT_BRK_JRK_M`; fino ad allora lo rallenta
    /// la sola resistenza.
    #[test]
    fn loiter_brakes_after_loit_brk_delay_with_loit_brk_acc_m() {
        let p = params();
        // Prima a velocità piena, poi levette a zero.
        let released = |p: &dyn ParamLookup| {
            let mut b = airborne(50.0);
            run_in(&mut b, &pilot(0.0, -1.0, 0.0, 0.0), LOITER, 25.0, p);
            b
        };
        let mut b = released(&p);
        assert!(speed(&b) > 12.0);
        let mut before = None;
        let (mut peak_brake, mut peak_jerk, mut last) = (0.0_f64, 0.0_f64, 0.0_f64);
        let mut brake_start = None;
        for i in 0..(30.0 / 0.005) as usize {
            step(&mut b, &pilot(0.0, 0.0, 0.0, 0.0), LOITER, &p, 0.005);
            let t = (i + 1) as f64 * 0.005;
            if brake_start.is_none() && b.loit.brake_accel > 0.0 {
                brake_start = Some(t);
            }
            if t < 0.9 {
                // Prima del ritardo non c'è freno.
                assert_eq!(b.loit.brake_accel, 0.0, "freno a {t} s");
                before = Some(speed(&b));
            }
            peak_brake = peak_brake.max(b.loit.brake_accel);
            peak_jerk = peak_jerk.max((b.loit.brake_accel - last).abs() / 0.005);
            last = b.loit.brake_accel;
        }
        let start = brake_start.expect("a un certo punto frena");
        // Il freno comincia dopo 1 s dall'ultima levetta (la levetta a zero è già al primo
        // passo: l'accelerazione chiesta dal pilota è zero subito).
        assert!(start > 0.99 && start < 1.05, "freno da {start} s");
        assert!(
            before.is_some_and(|v| v > 8.0),
            "prima del freno ancora veloce"
        );
        assert!(
            peak_brake <= 2.5 + 1e-9 && peak_brake > 2.4,
            "freno massimo {peak_brake}"
        );
        assert!(peak_jerk <= 5.0 + 1e-6, "jerk {peak_jerk}");
        // Si ferma, e resta fermo.
        assert!(speed(&b) < 0.1, "{}", speed(&b));
        let at = (b.pos[0], b.pos[1]);
        run_in(&mut b, &pilot(0.0, 0.0, 0.0, 0.0), LOITER, 10.0, &p);
        assert!(
            (b.pos[0] - at.0).hypot(b.pos[1] - at.1) < 0.2,
            "tiene la posizione"
        );
        // I parametri comandano: con un freno più debole e un ritardo più lungo ci mette di
        // più a fermarsi.
        let mut weak = p.clone();
        weak.insert("LOIT_BRK_ACC_M".into(), 1.0);
        weak.insert("LOIT_BRK_DELAY".into(), 2.0);
        let mut w = released(&weak);
        let mut s = released(&p);
        let (mut w_peak, mut w_start) = (0.0_f64, None);
        for i in 0..(3.0 / 0.005) as usize {
            step(&mut w, &pilot(0.0, 0.0, 0.0, 0.0), LOITER, &weak, 0.005);
            step(&mut s, &pilot(0.0, 0.0, 0.0, 0.0), LOITER, &p, 0.005);
            if w_start.is_none() && w.loit.brake_accel > 0.0 {
                w_start = Some((i + 1) as f64 * 0.005);
            }
            w_peak = w_peak.max(w.loit.brake_accel);
        }
        assert!(w_start.is_some_and(|t| t > 1.99), "{w_start:?}");
        assert!(w_peak <= 1.0 + 1e-9, "{w_peak}");
        assert!(
            speed(&w) > speed(&s) + 0.5,
            "{} contro {}",
            speed(&w),
            speed(&s)
        );
        // Una levetta mossa riazzera l'attesa.
        let mut b = released(&p);
        run_in(&mut b, &pilot(0.0, 0.0, 0.0, 0.0), LOITER, 0.8, &p);
        step(&mut b, &pilot(0.0, -0.3, 0.0, 0.0), LOITER, &p, 0.005);
        assert!(b.loit.still_s < 0.01, "{}", b.loit.still_s);
        assert_eq!(b.loit.brake_accel, 0.0);
    }

    /// Da fermo e con le levette al centro Loiter non si muove; entrando con una velocità
    /// (da Stabilize) frena dopo l'attesa e si ferma.
    #[test]
    fn loiter_holds_still_and_stops_a_drift_from_stabilize() {
        let p = params();
        let mut b = airborne(50.0);
        run_in(&mut b, &pilot(0.0, 0.0, 0.0, 0.0), LOITER, 20.0, &p);
        assert!(
            speed(&b) < 0.01 && b.pos[0].hypot(b.pos[1]) < 0.02,
            "{:?}",
            b.pos
        );
        // La deriva presa in Stabilize.
        let mut d = airborne(50.0);
        run(&mut d, &sticks(0.0, -1.0, 0.0, 0.5), 2.0, &p);
        let v0 = speed(&d);
        assert!(v0 > 3.0, "{v0}");
        run_in(&mut d, &pilot(0.0, 0.0, 0.0, 0.0), LOITER, 1.5, &p);
        assert!(
            speed(&d) > 0.4 * v0,
            "frena con calma: {} su {v0}",
            speed(&d)
        );
        run_in(&mut d, &pilot(0.0, 0.0, 0.0, 0.0), LOITER, 12.0, &p);
        assert!(speed(&d) < 0.1, "{}", speed(&d));
        assert!((d.pos[2] - 50.0).abs() < 1.0, "quota {}", d.pos[2]);
    }

    /// Passando da un modo con le levette a un altro il corpo continua: Stabilize ad
    /// AltHold tiene la quota senza salti, Loiter a Stabilize non frena (la deriva
    /// resta), AltHold a Loiter e ritorno tengono la quota e la velocità verticale.
    #[test]
    fn switching_between_the_sticks_modes_keeps_the_body_going() {
        let p = params();
        let mut b = airborne(50.0);
        run(&mut b, &sticks(0.0, 0.0, 0.0, 0.5), 2.0, &p);
        run_in(&mut b, &pilot(0.0, 0.0, 0.0, 0.0), ALT_HOLD, 6.0, &p);
        assert!(
            (b.pos[2] - 50.0).abs() < 0.1,
            "da Stabilize ad AltHold {}",
            b.pos[2]
        );
        run_in(&mut b, &pilot(0.0, 0.0, 0.0, 1.0), ALT_HOLD, 4.0, &p);
        let climbing = b.vel[2];
        assert!(climbing > 2.0);
        run_in(&mut b, &pilot(0.0, 0.0, 0.0, 1.0), LOITER, 0.5, &p);
        assert!(
            (b.vel[2] - climbing).abs() < 0.3,
            "salita continua: {}",
            b.vel[2]
        );
        // Da Loiter a Stabilize con velocità: nessun freno.
        let mut d = airborne(50.0);
        run_in(&mut d, &pilot(0.0, -1.0, 0.0, 0.0), LOITER, 20.0, &p);
        let v = speed(&d);
        run(&mut d, &sticks(0.0, 0.0, 0.0, 0.5), 2.0, &p);
        assert!(
            speed(&d) > 0.6 * v,
            "in Stabilize non frena: {} su {v}",
            speed(&d)
        );
        assert!(
            !d.vert.active && !d.loit.active,
            "i controllori si spengono"
        );
    }

    #[test]
    fn althold_and_loiter_yaw_like_stabilize() {
        let p = params();
        for mode in [ALT_HOLD, LOITER] {
            let mut b = airborne(50.0);
            run_in(&mut b, &pilot(0.0, 0.0, 1.0, 0.0), mode, 2.5, &p);
            assert!(
                (deg(b.rates[2]) - 202.5).abs() < 8.0,
                "{mode}: {}",
                deg(b.rates[2])
            );
            run_in(&mut b, &pilot(0.0, 0.0, 0.0, 0.0), mode, 2.0, &p);
            assert!(deg(b.rates[2]).abs() < 1.0, "{mode}");
            assert!((b.pos[2] - 50.0).abs() < 0.5, "{mode}: quota {}", b.pos[2]);
        }
    }

    /// AltHold atterra con la levetta giù: il drone scende a `PILOT_SPD_DN`, tocca terra e
    /// dopo 1 s fermo con la spinta al minimo il rilevatore dà atterrato.
    #[test]
    fn althold_with_the_stick_down_lands_and_the_detector_says_so() {
        let p = params();
        let mut b = airborne(5.0);
        run_in(&mut b, &pilot(0.0, 0.0, 0.0, -1.0), ALT_HOLD, 2.0, &p);
        assert!(b.pos[2] > 0.0 && !b.landed());
        run_in(&mut b, &pilot(0.0, 0.0, 0.0, -1.0), ALT_HOLD, 3.0, &p);
        assert_eq!(b.pos[2], 0.0, "a terra");
        assert!(b.landed(), "atterrato");
        // Con la levetta al centro a terra, invece, la spinta resta e non atterra.
        let mut h = airborne(0.0);
        run_in(&mut h, &pilot(0.0, 0.0, 0.0, 0.0), ALT_HOLD, 3.0, &p);
        assert!(!h.landed());
    }

    /// Un appoggio morbido con la levetta riportata al centro al contatto (l'atterraggio di
    /// precisione): l'obiettivo di quota resta sotto la terra e la scheda abbassa il gas
    /// fino al minimo, quindi atterra (`land_complete`) e il disarmo da GCS passa. Vista
    /// fallire il 09/12/2026 (registro del simulatore): posato e armato, il disarmo era
    /// rifiutato per sempre e mancava anche il disarmo automatico.
    #[test]
    fn althold_soft_touchdown_then_mid_stick_lands() {
        let p = params();
        for mode in [ALT_HOLD, LOITER] {
            let mut b = airborne(1.0);
            let mut t = 0.0;
            while b.pos[2] > 0.0 && t < 30.0 {
                step(&mut b, &pilot(0.0, 0.0, 0.0, -0.2), mode, &p, 0.005);
                t += 0.005;
            }
            assert_eq!(b.pos[2], 0.0, "{mode}: tocca");
            assert!(!b.landed(), "{mode}: non ancora");
            run_in(&mut b, &pilot(0.0, 0.0, 0.0, 0.0), mode, 3.0, &p);
            assert!(b.landed(), "{mode}: atterrato con la levetta al centro");
            assert_eq!(b.pos[2], 0.0, "{mode}: resta a terra");
            // La levetta su: l'obiettivo torna sopra e il drone si stacca di nuovo.
            let mut up = b.clone();
            up.landed = false;
            run_in(&mut up, &pilot(0.0, 0.0, 0.0, 1.0), mode, 3.0, &p);
            assert!(up.pos[2] > 0.5, "{mode}: si stacca, {}", up.pos[2]);
        }
    }

    /// Il rilevatore d'atterraggio rifiuta un errore d'assetto oltre
    /// `LAND_CHECK_ANGLE_ERROR_DEG` (30°), misurato come l'angolo fra il vettore di spinta
    /// obiettivo e quello vero (`get_att_error_angle_deg`), non per asse.
    #[test]
    fn the_land_detector_refuses_an_attitude_error_over_30_degrees() {
        let lands = |att: [f64; 2], target: [f64; 2]| {
            let mut b = airborne(0.0);
            b.att[0] = att[0].to_radians();
            b.att[1] = att[1].to_radians();
            b.target[0].angle = target[0].to_radians();
            b.target[1].angle = target[1].to_radians();
            for _ in 0..(2.0 / 0.005) as usize {
                detect_landing(&mut b, true, 0.005);
            }
            b.landed()
        };
        // Un solo asse: l'angolo è la differenza.
        assert!(lands([29.9, 0.0], [0.0, 0.0]), "29,9° è sotto il limite");
        assert!(!lands([30.1, 0.0], [0.0, 0.0]), "30,1° è oltre");
        // Due assi: 25° di rollio e 25° di beccheggio sono acos(cos 25° × cos 25°) = 34,8°.
        assert!(!lands([25.0, 25.0], [0.0, 0.0]), "34,8° è oltre");
        assert!(
            lands([20.0, 20.0], [0.0, 0.0]),
            "acos(cos² 20°) = 27,4° è sotto"
        );
        // L'errore è dall'obiettivo: obiettivo a 14° (sotto i 15° di `LARGE_ANGLE`) e
        // assetto a −20° danno 34°; con l'assetto a −10° ne danno 24°.
        assert!(!lands([-20.0, 0.0], [14.0, 0.0]), "34° è oltre");
        assert!(lands([-10.0, 0.0], [14.0, 0.0]), "24° è sotto");
    }

    /// L'errore massimo di posizione di Loiter (`LOITER_POS_CORRECTION_MAX_M`, 2 m, e
    /// quello che `AC_P_2D::set_limits` ricava con `inv_sqrt_controller` dalla velocità di
    /// correzione, la `PSC_NE_POS_P` e l'accelerazione di correzione: vale il minore).
    #[test]
    fn the_horizontal_error_max_is_the_smaller_of_two_metres_and_the_p_limit() {
        let p = params();
        assert_eq!(Cfg::read(&p).pos_error_max_ne(), 2.0);
        // `PSC_NE_POS_P` 4 e accelerazione 5 (LOIT_ACC_MAX_M): zona lineare fino a 1,25 m/s,
        // distanza lineare 5 ÷ 16 = 0,3125, e per 2 m/s: 0,15625 + 4 ÷ 10 = 0,55625 m.
        let mut stiff = p.clone();
        stiff.insert("PSC_NE_POS_P".into(), 4.0);
        let got = Cfg::read(&stiff).pos_error_max_ne();
        assert!((got - 0.55625).abs() < 1e-6, "{got}");
        // `PSC_NE_POS_P` 0,5: 2 ÷ 0,5 = 4 m, e vale il tetto di 2 m.
        let mut soft = p.clone();
        soft.insert("PSC_NE_POS_P".into(), 0.5);
        assert_eq!(Cfg::read(&soft).pos_error_max_ne(), 2.0);
    }

    /// L'errore di quota che `AC_P_1D::set_limits` ammette (`D_set_correction_speed_accel_m`
    /// con le velocità del pilota e `PILOT_ACC_Z`): `inv_sqrt_controller` della velocità.
    #[test]
    fn the_vertical_error_limits_follow_the_pilot_speeds() {
        let p = params();
        // 2,5 m/s con `PSC_D_POS_P` 1 e 2,5 m/s²: 1,25 + 6,25 ÷ 5 = 2,5 m.
        assert_eq!(Cfg::read(&p).climb_error_limits(), (-2.5, 2.5));
        let mut fast = p.clone();
        fast.insert("PILOT_SPD_UP".into(), 5.0);
        fast.insert("PILOT_SPD_DN".into(), 1.0);
        // Salita a 5 m/s: 1,25 + 25 ÷ 5 = 6,25 m; discesa a 1 m/s, nella zona lineare: 1 m.
        assert_eq!(Cfg::read(&fast).climb_error_limits(), (-1.0, 6.25));
    }

    /// Il bersaglio di Loiter non scappa dal drone: la scheda lo riscrive a non più di 2 m
    /// (`AC_P_2D::update_all`). Con `LOIT_SPEED_MS` 35 il drone non tiene la velocità
    /// chiesta (la terminale a 30° è circa 27 m/s) e senza il limite il bersaglio
    /// correrebbe via di decine di metri.
    #[test]
    fn the_loiter_target_never_runs_further_than_the_position_error_max() {
        let p = params();
        let run_to_rest = |p: &HashMap<String, f32>| {
            let mut b = airborne(50.0);
            let mut worst = 0.0_f64;
            let gap = |b: &Body| (b.loit.pos[0] - b.pos[0]).hypot(b.loit.pos[1] - b.pos[1]);
            for _ in 0..(40.0 / 0.005) as usize {
                step(&mut b, &pilot(0.0, -1.0, 0.0, 0.0), LOITER, p, 0.005);
                worst = worst.max(gap(&b));
            }
            for _ in 0..(60.0 / 0.005) as usize {
                step(&mut b, &pilot(0.0, 0.0, 0.0, 0.0), LOITER, p, 0.005);
                worst = worst.max(gap(&b));
            }
            (worst, b)
        };
        let mut fast = p.clone();
        fast.insert("LOIT_SPEED_MS".into(), 35.0);
        let (worst, b) = run_to_rest(&fast);
        // La scheda limita l'errore prima del passo; il drone si muove dopo, e il corpo che
        // si allontana dal bersaglio (frenando, con il bersaglio dietro) aggiunge al più
        // un passo di 5 ms a 30 m/s.
        let slack = 30.0 * 0.005;
        assert!(worst <= 2.0 + slack, "il bersaglio scappa: {worst} m");
        assert!(
            worst > 1.9,
            "il drone resta indietro fino al limite: {worst}"
        );
        // Fermo, il drone sta dove sta il bersaglio.
        assert!(speed(&b) < 0.05, "{}", speed(&b));
        assert!(
            (b.loit.pos[0] - b.pos[0]).hypot(b.loit.pos[1] - b.pos[1]) < 0.1,
            "drone e bersaglio {:?} {:?}",
            b.pos,
            b.loit.pos
        );
        // Con `PSC_NE_POS_P` 4 il limite è 0,55625 m.
        fast.insert("PSC_NE_POS_P".into(), 4.0);
        let (worst, _) = run_to_rest(&fast);
        assert!(worst <= 0.55625 + slack, "il bersaglio scappa: {worst} m");
        assert!(worst > 0.5, "{worst}");
    }

    /// Il bersaglio verticale non scende sotto terra senza limite: a terra con la levetta
    /// giù resta all'errore minimo (2,5 m con i valori di fabbrica), e con la levetta su il
    /// drone si stacca quando il gas supera il peso, cioè quando
    /// `PSC_D_VEL_P × (v.vel − |errore|) + v.accel` diventa positivo: con il drone fermo, la
    /// correzione al limite (−2,5 m/s) e `v.accel` di 2,5 m/s² serve una velocità desiderata
    /// `v.vel` di circa 2,0 m/s (2,5 − 2,5 ÷ 5), che a quel punto il formatore ha già
    /// cominciato a ridurre (`v.accel` circa 2,2). La traiettoria desiderata, che a terra era a
    /// −2,5 m/s, ci arriva con l'accelerazione di 2,5 m/s² dopo il tratto del jerk di 5 m/s³
    /// (0,5 s, 0,625 m/s): (4,5 − 0,625) ÷ 2,5 + 0,5 circa 2,05 s, più il filtro del gas a 2 Hz
    /// e i ritardi dei motori, cioè circa 2,1-2,3 s, non i 4 s e più che servirebbero per
    /// risalire da un bersaglio fuggito a −10 m. Dieci secondi a terra con la levetta giù
    /// sono il caso peggiore: sulla scheda `land_complete` arriva dopo 1 s e il decollo parte
    /// da un bersaglio meno sceso.
    #[test]
    fn the_vertical_target_stays_within_the_error_min_and_the_takeoff_is_not_late() {
        let p = params();
        let mut b = airborne(0.0);
        let mut lowest = 0.0_f64;
        for _ in 0..(10.0 / 0.005) as usize {
            step(&mut b, &pilot(0.0, 0.0, 0.0, -1.0), ALT_HOLD, &p, 0.005);
            lowest = lowest.min(b.vert.pos - b.pos[2]);
        }
        assert!((lowest + 2.5).abs() < 1e-9, "errore minimo {lowest}");
        let mut t = 0.0;
        while b.pos[2] <= 0.0 && t < 10.0 {
            step(&mut b, &pilot(0.0, 0.0, 0.0, 1.0), ALT_HOLD, &p, 0.005);
            t += 0.005;
        }
        assert!(t > 1.8 && t < 3.0, "stacco dopo {t} s");
        // `PILOT_SPD_DN` 1 dà un limite di 1 m.
        let mut slow = p.clone();
        slow.insert("PILOT_SPD_DN".into(), 1.0);
        let mut b = airborne(0.0);
        let mut lowest = 0.0_f64;
        for _ in 0..(10.0 / 0.005) as usize {
            step(&mut b, &pilot(0.0, 0.0, 0.0, -1.0), ALT_HOLD, &slow, 0.005);
            lowest = lowest.min(b.vert.pos - b.pos[2]);
        }
        assert!((lowest + 1.0).abs() < 1e-9, "errore minimo {lowest}");
    }

    /// `climb_in` fra i bordi, con la banda `mid ± THR_DZ` (`get_pilot_desired_climb_rate_ms`):
    /// metà fra la cima della banda e 1000 dà 0,5, il fondo 1, metà fra 0 e il fondo della
    /// banda −0,5, e i due bordi stanno nella banda (0).
    #[test]
    fn climb_in_is_linear_outside_the_dead_band_and_zero_on_its_edges() {
        // mid 500, THR_DZ 100: banda 400..600.
        let at = |control| climb_in(control, 500, 100);
        assert_eq!(at(400), 0.0, "il fondo della banda è dentro");
        assert_eq!(at(600), 0.0, "la cima della banda è dentro");
        assert_eq!(at(500), 0.0);
        assert_eq!(at(800), 0.5, "(800 − 600) ÷ (1000 − 600)");
        assert_eq!(at(1000), 1.0);
        assert_eq!(at(200), -0.5, "(200 − 400) ÷ 400");
        assert_eq!(at(0), -1.0);
        assert!((at(601) - 1.0 / 400.0).abs() < 1e-12 && (at(399) + 1.0 / 400.0).abs() < 1e-12);
        // Fuori corsa si porta in 0..1000; THR_DZ oltre 400 vale 400 (banda 100..900).
        assert_eq!(at(5000), 1.0);
        assert_eq!(at(-5), -1.0);
        assert_eq!(climb_in(950, 500, 900), 0.5, "(950 − 900) ÷ 100");
        // Una metà corsa diversa da 500: mid 450, THR_DZ 50, cima 500: 750 dà 250 ÷ 500.
        assert_eq!(climb_in(750, 450, 50), 0.5);
    }

    /// Da 12,5 m/s con le levette a zero la velocità desiderata di Loiter scende con la
    /// resistenza del pilota (`g × tan 20° × v ÷ 12,5` = 0,2855 × v) per 1 s, poi con il
    /// freno che sale a 5 m/s³ fino a 2,5 m/s² (0,5 s), e il freno resta a 2,5 finché la
    /// velocità è sopra 2,5 m/s (sotto, `sqrt_controller` dà `PSC_NE_VEL_P × 0,5` × v):
    /// 12,5 → 9,40 m/s a 1 s, a 1,5 s circa 7,5 m/s, a 2,5 m/s a 2,80 s; poi decade con
    /// (0,2855 + 1) × v: 0,5 m/s a 4,03 s. La strada fatta dal bersaglio: 10,9 + 4,2 +
    /// 6,3 m fino a 2,80 s e 2,5 ÷ 1,2855 = 1,9 m dopo, circa 23,3 m. In più il previsore
    /// dell'assetto, che porta i 20° del pilota a zero in circa 0,27 s (accelerazione
    /// 1100°/s²: 2 × √(0,349 ÷ 19,2)), fa spingere ancora la velocità desiderata per
    /// circa 0,5 m/s (metà di 3,57 m/s² per 0,27 s): sono circa 0,14 s e 1,7 m (12,5 m/s ×
    /// 0,14 s) in più. Il conto chiuso dà 2,80 s e 4,03 s senza il previsore; con il suo
    /// contributo, che è una stima a mano e non un calcolo chiuso, 2,94 s, 4,17 s e circa 25,0 m
    /// (23,3 + 1,7; il modello dà 24,95 m): la prova attende 2,92 s (il valore del modello è
    /// 2,90 s), 4,17 s e 24,95 m con le tolleranze di 0,1 s e di 1 m che assorbono la stima.
    #[test]
    fn loiter_stops_from_full_speed_in_the_calculated_time_and_distance() {
        let p = params();
        let mut b = airborne(50.0);
        run_in(&mut b, &pilot(0.0, -1.0, 0.0, 0.0), LOITER, 30.0, &p);
        assert!((b.loit.vel[0].hypot(b.loit.vel[1]) - 12.5).abs() < 0.05);
        let start = (b.loit.pos[0], b.loit.pos[1]);
        let (mut at_25, mut at_05) = (None, None);
        for i in 0..(10.0 / 0.005) as usize {
            step(&mut b, &pilot(0.0, 0.0, 0.0, 0.0), LOITER, &p, 0.005);
            let t = (i + 1) as f64 * 0.005;
            let v = b.loit.vel[0].hypot(b.loit.vel[1]);
            if at_25.is_none() && v < 2.5 {
                at_25 = Some(t);
            }
            if at_05.is_none() && v < 0.5 {
                at_05 = Some(t);
            }
        }
        let (at_25, at_05) = (at_25.expect("scende sotto 2,5"), at_05.expect("sotto 0,5"));
        assert!((at_25 - 2.92).abs() < 0.1, "2,5 m/s a {at_25} s");
        assert!((at_05 - 4.17).abs() < 0.1, "0,5 m/s a {at_05} s");
        let travelled = (b.loit.pos[0] - start.0).hypot(b.loit.pos[1] - start.1);
        assert!(
            (travelled - 24.95).abs() < 1.0,
            "strada del bersaglio {travelled}"
        );
    }

    // Il mondo dell'addestramento (task 26c): terra, urti e soglia dello schianto.

    /// Un mondo con la piazzola e i solidi dati, il confine a 20 m.
    fn world_of(solids: &[Solid]) -> Arc<World> {
        let mut all = vec![Solid::Pad {
            at: P3::new(0.0, 0.0, 0.0),
            radius: 1.0,
        }];
        all.extend_from_slice(solids);
        Arc::new(World {
            solids: all,
            bound_half: 20.0,
        })
    }

    /// Un paletto di raggio 0,15 m a (`n`, `e`).
    fn pole(n: f32, e: f32, height: f32) -> Solid {
        Solid::Pole {
            at: P3::new(n, e, 0.0),
            radius: 0.15,
            height,
        }
    }

    /// I motori al minimo: `MOT_PWM_MIN` più `MOT_SPIN_MIN` della corsa (1150 µs).
    const MOTORS_AT_MIN_US: u16 = 1150;

    /// A terra con un mondo il drone sta fermo e in piano finché la spinta non regge il peso
    /// (gas sotto l'hover), e con il gas oltre l'hover si stacca e sale.
    #[test]
    fn the_drone_rests_on_the_ground_and_takes_off_from_it() {
        let p = params();
        let mut b = Body::on_ground(0.0, 0.0, 0.0, 10.0);
        b.set_world(Some(world_of(&[])));
        run(&mut b, &sticks(0.0, 0.0, 0.0, 0.45), 3.0, &p);
        assert_eq!(b.pos, [0.0; 3], "fermo sulla piazzola");
        assert_eq!(b.vel, [0.0; 3]);
        assert_eq!(b.att[..2], [0.0, 0.0], "in piano");
        assert!(!b.crashed() && !b.landed());
        run(&mut b, &sticks(0.0, 0.0, 0.0, 0.8), 2.0, &p);
        assert!(b.pos[2] > 0.5 && b.vel[2] > 0.0, "sale: {:?}", b.pos);
        assert!(!b.crashed());
    }

    /// Senza un mondo (o con un mondo che il drone non tocca) niente cambia: lo stesso
    /// volo, dal decollo a un giro oltre il confine dell'area (il finto non ha un recinto) e
    /// a una discesa morbida, dà lo stesso corpo; e senza mondo la terra è un arresto a
    /// qualunque velocità, senza schianto.
    #[test]
    fn without_a_world_nothing_changes() {
        let p = params();
        let fly = |world: Option<Arc<World>>| {
            let mut b = Body::on_ground(0.0, 0.0, 0.0, 10.0);
            b.set_world(world);
            run(&mut b, &sticks(0.0, 0.0, 0.0, 0.8), 1.0, &p);
            run_in(&mut b, &pilot(0.0, -1.0, 0.0, 0.0), ALT_HOLD, 12.0, &p);
            for _ in 0..(120.0 / 0.005) as usize {
                step(&mut b, &pilot(0.0, 0.0, 0.0, -0.3), ALT_HOLD, &p, 0.005);
                if b.landed() {
                    break;
                }
            }
            b
        };
        let bare = fly(None);
        let far = fly(Some(world_of(&[pole(500.0, 500.0, 3.0)])));
        assert!(bare.pos[0] > 20.0, "oltre il confine: {}", bare.pos[0]);
        assert!(bare.landed(), "atterrato");
        for (a, b) in [
            (bare.pos, far.pos),
            (bare.vel, far.vel),
            (bare.att, far.att),
            (bare.rates, far.rates),
        ] {
            assert_eq!(a, b);
        }
        assert!(
            !far.crashed() && far.landed(),
            "nessun urto, nessun recinto"
        );
        // Senza mondo una caduta a 24 m/s ferma il drone e basta.
        let mut b = airborne(30.0);
        run(&mut b, &PilotInput::NEUTRAL, 4.0, &p);
        assert_eq!(b.pos[2], 0.0);
        assert!(!b.crashed(), "senza mondo non c'è schianto");
    }

    /// L'appoggio si legge con il passo vero (`contact_timed`): a 5 ms uno schianto a 3,5 m/s
    /// è uno schianto e un appoggio a 2,5 m/s no (`contact` leggerebbe il passo come di 1 s
    /// e darebbe 0,013 m/s: ogni schianto sembrerebbe un atterraggio).
    #[test]
    fn the_touchdown_speed_is_read_with_the_step_duration() {
        let p = params();
        let touch = |vz: f64| {
            let mut b = airborne(0.02);
            b.set_world(Some(world_of(&[])));
            b.vel[2] = -vz;
            run(&mut b, &PilotInput::NEUTRAL, 0.1, &p);
            assert_eq!(b.pos[2], 0.0, "a terra");
            b
        };
        assert!(touch(3.5).crashed(), "3,5 m/s è oltre CRASH_VZ_MPS");
        assert!(
            !touch(2.5).crashed(),
            "2,5 m/s (PILOT_SPD_DN) è un atterraggio"
        );
        assert!(!touch(2.5).landed(), "il rilevatore ha ancora da contare");
    }

    /// Il rilevatore d'atterraggio con il mondo: un appoggio morbido in AltHold (1,25 m/s)
    /// dà atterrato dopo 1 s di condizioni vere (`LAND_DETECTOR_TRIGGER_SEC`, con
    /// l'accelerazione filtrata a 1 Hz che prima deve scendere sotto 1 m/s²), mai prima; la
    /// discesa a fondo corsa (`PILOT_SPD_DN` di fabbrica, 2,5 m/s) è un atterraggio e non uno
    /// schianto (la soglia è 3 m/s); oltre la soglia (`PILOT_SPD_DN` portato a 4 m/s) è uno
    /// schianto, con i motori al minimo, e il rilevatore posa il drone lo stesso.
    #[test]
    fn landing_is_detected_like_the_board() {
        let mut p = params();
        let descend = |climb: f64, p: &HashMap<String, f32>| {
            let mut b = airborne(6.0);
            b.set_world(Some(world_of(&[])));
            let (mut touch, mut landed_at) = (None, None);
            for i in 0..(30.0 / 0.005) as usize {
                step(&mut b, &pilot(0.0, 0.0, 0.0, climb), ALT_HOLD, p, 0.005);
                let t = (i + 1) as f64 * 0.005;
                if touch.is_none() && b.pos[2] == 0.0 {
                    touch = Some(t);
                }
                if landed_at.is_none() && b.landed() {
                    landed_at = Some(t);
                }
            }
            let (touch, landed_at) = (touch.expect("tocca"), landed_at.expect("atterra"));
            (b, landed_at - touch)
        };
        let (soft, wait) = descend(-0.5, &p);
        assert!(!soft.crashed(), "1,25 m/s è un atterraggio");
        assert!(
            (0.999..2.0).contains(&wait),
            "atterrato {wait} s dopo il contatto"
        );
        // A fondo corsa con `PILOT_SPD_DN` di fabbrica: un atterraggio, non uno schianto.
        let (full, wait) = descend(-1.0, &p);
        assert!(!full.crashed(), "2,5 m/s è sotto CRASH_VZ_MPS");
        assert!(full.landed() && (0.999..2.0).contains(&wait), "{wait}");
        p.insert("PILOT_SPD_DN".into(), 4.0);
        let (hard, wait) = descend(-1.0, &p);
        assert!(hard.crashed(), "4 m/s è oltre CRASH_VZ_MPS");
        assert!(
            (0.999..2.0).contains(&wait),
            "posato {wait} s dopo lo schianto"
        );
        assert_eq!(hard.motors_us(&Cfg::BASELINE), [MOTORS_AT_MIN_US; 4]);
    }

    /// Un paletto ferma il drone, che cade a terra con i motori al minimo e le levette non
    /// lo riprendono; sopra la cima il paletto non c'è.
    #[test]
    fn a_pole_stops_the_drone_and_it_falls() {
        let p = params();
        let world = world_of(&[pole(10.0, 0.0, 3.0)]);
        let c = Cfg::BASELINE;
        // Avanti in AltHold a 1,5 m, più basso della cima.
        let mut b = airborne(1.5);
        b.set_world(Some(world.clone()));
        let mut hit = None;
        for i in 0..(10.0 / 0.005) as usize {
            step(&mut b, &pilot(0.0, -1.0, 0.0, 0.0), ALT_HOLD, &p, 0.005);
            if b.crashed() {
                hit = Some(i);
                break;
            }
        }
        assert!(hit.is_some(), "urta il paletto");
        // Si ferma sul solido ingrossato (0,15 + 0,35 m) e ci resta dentro di 5 cm.
        let at = b.pos;
        assert!(at[0] > 9.5 && at[0] < 9.56, "ferma a {} m", at[0]);
        assert_eq!(b.vel[..2], [0.0, 0.0], "arresto");
        // Con le levette a fondo cade lo stesso: ferma sul punto, motori al minimo.
        for _ in 0..(10.0 / 0.005) as usize {
            step(&mut b, &pilot(0.0, -1.0, 0.0, 1.0), ALT_HOLD, &p, 0.005);
            assert_eq!(b.pos[..2], at[..2], "resta contro il paletto");
        }
        assert_eq!(b.pos[2], 0.0, "caduto a terra");
        assert_eq!(b.motors_us(&c), [MOTORS_AT_MIN_US; 4]);
        assert!(b.crashed() && b.landed(), "il rilevatore lo posa");
        assert_eq!(b.att[..2], [0.0, 0.0], "in piano");
        // Più alto della cima passa sopra.
        let mut b = airborne(8.0);
        b.set_world(Some(world));
        run_in(&mut b, &pilot(0.0, -1.0, 0.0, 0.0), ALT_HOLD, 6.0, &p);
        assert!(b.pos[0] > 12.0 && !b.crashed(), "{:?}", b.pos);
    }

    /// Un urto dall'alto ferma il drone sulla cima del solido, come la terra: resta fermo lì
    /// (motori al minimo, armato) e non cade attraverso il paletto. Un urto di lato cade
    /// ancora fino a terra (`a_pole_stops_the_drone_and_it_falls`).
    #[test]
    fn a_hit_from_above_rests_on_top_of_the_solid() {
        let p = params();
        let mut b = airborne(6.0);
        b.pos[0] = 10.0;
        b.set_world(Some(world_of(&[pole(10.0, 0.0, 3.0)])));
        let mut stopped = None;
        for _ in 0..(10.0 / 0.005) as usize {
            step(&mut b, &pilot(0.0, 0.0, 0.0, -1.0), ALT_HOLD, &p, 0.005);
            if b.crashed() {
                stopped = Some(b.pos);
                break;
            }
        }
        let top = stopped.expect("urta la cima");
        // Cima 3 m più il raggio d'urto 0,35 m, meno i 5 cm dentro il solido.
        assert!(top[2] > 3.2 && top[2] < 3.4, "fermo a {} m", top[2]);
        run_in(&mut b, &pilot(0.0, 0.0, 0.0, 0.0), ALT_HOLD, 5.0, &p);
        assert_eq!(b.pos, top, "resta sulla cima");
        assert_eq!(b.vel, [0.0; 3]);
        assert_eq!(b.motors_us(&Cfg::BASELINE), [MOTORS_AT_MIN_US; 4]);
    }

    /// Un urto di lato, anche radente, non lascia il drone sospeso: contro il fianco di un
    /// cono (che si stringe verso l'alto) o contro un paletto a meno di 10 cm sotto la cima
    /// ingrossata, l'urto non viene «dall'alto» e il corpo cade fino a terra. Si prova a più
    /// distanze dall'asse, perché il caso radente dipende dall'angolo.
    #[test]
    fn a_grazing_side_hit_does_not_leave_the_drone_hanging() {
        let p = params();
        let cone = Solid::Cone {
            at: P3::new(10.0, 0.0, 0.0),
            radius: 0.15,
            height: 0.5,
        };
        // Cima ingrossata del paletto: 3 m più `DRONE_RADIUS_M` (0,35 m); a 3,28 m il centro
        // sta 7 cm sotto, entro i 10 cm in cui il vecchio criterio vedeva «la cima».
        for (solid, alt) in [(cone, 0.3), (pole(10.0, 0.0, 3.0), 3.28)] {
            let world = world_of(&[solid]);
            let mut crashes = 0;
            for k in 0..=12 {
                let mut b = airborne(alt);
                b.pos[1] = f64::from(k) * 0.05;
                b.set_world(Some(world.clone()));
                for _ in 0..(10.0 / 0.005) as usize {
                    step(&mut b, &pilot(0.0, -1.0, 0.0, 0.0), ALT_HOLD, &p, 0.005);
                    if b.crashed() {
                        break;
                    }
                }
                if !b.crashed() {
                    continue;
                }
                crashes += 1;
                run_in(&mut b, &pilot(0.0, 0.0, 0.0, 0.0), ALT_HOLD, 8.0, &p);
                assert_eq!(b.pos[2], 0.0, "{solid:?} a {} m: sospeso", b.pos[1]);
            }
            assert!(crashes > 3, "{solid:?}: urtato solo {crashes} volte");
        }
    }

    /// Un corpo che prende il posto del volo a copione parte dallo stato del copione: in
    /// AltHold e in Loiter il primo passo non lo sposta né lo accelera (niente salto), e
    /// spinta e obiettivo d'assetto sono quelli che reggono il moto che ha.
    #[test]
    fn a_body_resumed_from_the_script_starts_where_the_script_was() {
        let p = params();
        let c = Cfg::BASELINE;
        let start = (
            ([5.0, 2.0, 12.0], [3.0, 0.0, -1.0], [0.5, 0.0, 0.3]),
            ([0.02, -0.05, 1.0], [0.0, 0.0, 0.1]),
        );
        for mode in [STABILIZE, ALT_HOLD, LOITER] {
            let mut b = Body::from_script(start.0, start.1, &c);
            assert!(!b.landed() && !b.crashed());
            // La spinta che regge l'accelerazione del copione: `hover × (a + g) ÷ (g × cos)`.
            let tilt = (0.02_f64.cos() * 0.05_f64.cos()).max(0.1);
            let want = c.hover * (0.3 + G) / (G * tilt);
            assert!(
                (b.thrust - want).abs() < 1e-9,
                "{mode}: spinta {}",
                b.thrust
            );
            assert_eq!(b.target[0].angle, 0.02);
            assert_eq!(b.target[1].angle, -0.05);
            step(&mut b, &pilot(0.0, 0.0, 0.0, 0.0), mode, &p, 0.005);
            for axis in 0..3 {
                // Un passo da 5 ms: 0,05 m/s sono 10 m/s², più di ogni accelerazione del volo.
                assert!(
                    (b.pos[axis] - start.0 .0[axis]).abs() < 0.05,
                    "{mode} {axis}"
                );
                assert!(
                    (b.vel[axis] - start.0 .1[axis]).abs() < 0.05,
                    "{mode} {axis}"
                );
            }
            assert!(
                (b.att[0] - 0.02).abs() < 0.002 && (b.att[1] + 0.05).abs() < 0.002,
                "{mode}: assetto {:?}",
                b.att
            );
            assert!(b.thrust > 0.0, "{mode}: la spinta tiene il moto");
        }
    }
}
