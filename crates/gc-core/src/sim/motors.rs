//! La prova motori e la calibrazione degli ESC della scheda finta
//! (`MotorSim`), come ArduCopter `master` (4.8.0-dev, la versione della
//! scheda), letto il 03/12/2026: `ArduCopter/motor_test.cpp`
//! (`mavlink_motor_test_start`, `mavlink_motor_control_check`,
//! `motor_test_output`, `motor_test_stop`), `ArduCopter/esc_calibration.cpp`
//! (`esc_calibration_startup_check`, `esc_calibration_setup`,
//! `esc_calibration_passthrough`, `esc_calibration_auto`),
//! `ArduCopter/GCS_MAVLink_Copter.cpp` (`handle_MAV_CMD_DO_MOTOR_TEST`,
//! `base_mode`), `libraries/AP_Motors/AP_Motors_Class.cpp`
//! (`output_test_seq`, `motor_test_checks`, `arming_checks`),
//! `libraries/AP_Motors/AP_MotorsMatrix.cpp` (`_output_test_seq`),
//! `libraries/AP_Motors/AP_MotorsMulticopter.cpp` (`output_to_pwm`,
//! `output_min`, `check_mot_pwm_params`) e
//! `libraries/GCS_MAVLink/GCS_Common.cpp` (`update_receive`).
//!
//! **Chi possiede che cosa.** La prova motori arma i motori senza passare
//! dall'armamento (`motors->armed(true)` e `set_soft_armed(true)`, non
//! `AP_Arming`): sulla scheda sono due stati diversi, e anche qui. Il modello
//! di ArduCopter (`CopterModel`) resta l'unico padrone dell'armamento del
//! pilota, del modo, di `system_status` e del failsafe radio; `MotorSim` è
//! l'unico padrone della sessione di prova, di `SimState::test_armed` e di
//! `SimState::servo`: le uscite vengono da un posto solo. L'heartbeat dice
//! armata con uno dei due armati (`base_mode` guarda `motors->armed()`), e
//! le calibrazioni e il riavvio rifiutano con uno dei due
//! (`SimState::soft_armed`, che è `hal.util->get_soft_armed()`).
//!
//! **Il comando** (`handle_MAV_CMD_DO_MOTOR_TEST`): `param1` è il numero nella
//! sequenza di prova (la lettera, mai l'uscita), `param2` il tipo di gas (0
//! percentuale, 1 PWM, 2 gas del pilota, 3 bussola), `param3` il valore,
//! `param4` il timeout in s, `param5` i motori (0 vale 1); `param6` non si
//! legge. Senza una prova in corso è un avvio, con i controlli nell'ordine
//! della scheda: CompassMot in corso → TEMPORARILY_REJECTED senza testo; poi
//! FAILED con un testo CRITICAL «Motor Test: …»: «Board initialising»,
//! «Check frame class and type», «Safety switch», «Motor Emergency Stopped»,
//! «RC not calibrated» (ogni tipo tranne il PWM), «vehicle not landed».
//! Nessun rifiuto per «già armato». Accettato: «starting motor test», uscite
//! dei motori al minimo (`output_min`), armata. Con una prova in corso un
//! comando salta tutti i controlli, riscrive lettera, motori, tipo, valore,
//! tempo e partenza, e risponde ACCEPTED: è così che un rinnovo tiene un
//! motore e che lo STOP (timeout 0) chiude la prova al giro dopo.
//!
//! **Il giro dei motori** (`motor_test_output`, nel ciclo veloce a
//! `SCHED_LOOP_RATE` 400 Hz): finché il tempo dalla partenza è sotto il
//! timeout scrive il PWM sulla sola uscita (o le uscite) del motore con
//! quell'ordine di prova; le altre tengono l'ultimo valore scritto. Il PWM: in
//! percentuale `MOT_PWM_MIN + (MAX − MIN) · % · 0,01` troncato (sopra 100 %
//! resta 0), in PWM il valore troncato, del pilota il gas della radio; fuori
//! da 800-2200 µs la prova si ferma, senza testo. Con l'interlock spento o
//! l'arresto d'emergenza le uscite vanno al minimo, «Motor Test: cancelled» e
//! la prova si ferma. Scaduto il tempo con altri motori da provare, le uscite
//! restano al minimo fino a 1,5 · T dalla partenza, poi il motore dopo (un
//! giro senza scrivere); con l'ultimo motore la prova si ferma
//! (`motor_test_stop`): «finished motor test», disarmata, e dal giro dopo le
//! uscite dei motori al valore da disarmata (`MOT_PWM_MIN`, 0 con
//! `MOT_SAFE_DISARM` 1, `output_to_pwm`).
//!
//! **Che cosa non la ferma:** un DISARM MAVLink (lo tratta il modello, che non
//! è armato: ACCEPTED, niente), la perdita del collegamento (il ciclo del
//! finto va avanti in `drop_link`; la scheda ha i failsafe del gas e della GCS
//! spenti). Solo un comando con timeout 0, il suo timeout, un PWM fuori
//! limite, l'interlock o l'arresto d'emergenza, un riavvio.
//!
//! **I comandi che arrivano insieme.** La scheda tratta in un colpo solo tutti
//! i messaggi che trova nel buffer (`GCS_MAVLINK::update_receive` analizza ogni
//! byte disponibile e chiama `handle_message` per ogni pacchetto completo,
//! fermandosi solo per tempo), mentre `motor_test_output` scrive solo
//! l'ultima lettera ricevuta. Il finto fa lo stesso: un comando arrivato entro
//! un giro (`MOTOR_LOOP`) da quello che ha aperto il giro in attesa lo
//! sostituisce prima che il giro scriva. Quattro comandi mandati di fila (uno
//! per lettera) scrivono così solo l'ultima lettera.
//!
//! **Calibrazione degli ESC al riavvio** (`esc_calibration_startup_check`,
//! dopo l'attesa di un ingresso RC fino a 2 s, 100 × 20 ms): con motori a
//! spazzole (`MOT_PWM_TYPE` 3) niente; con i parametri RC che non passano il
//! parametro torna a 0 (se non era 0 o 9) e niente; con 2 (gas del pilota,
//! qui senza radio quindi al minimo) e 3 (automatica: 5 s al massimo, poi il
//! minimo) il parametro torna a 0 subito (`esc_calibration_setup`) e la scheda
//! resta in un ciclo bloccante con `delay(3)`, sotto la soglia di 5 ms della
//! callback del ritardo: niente MAVLink, cieca. Master non esce mai da quel
//! ciclo (`while(1)`, `esc_calibration_auto`): il ritorno è del watchdog di
//! systemd, se c'è (`ESC_BLIND`, non verificato), o di uno spegnimento. Con 1
//! il gas della radio è basso (non c'è radio): niente, e il parametro torna a
//! 0; con 0 e 9 niente (9 resta 9). Il riavvio chiesto (`Reboot`) dura allora
//! `ESC_BLIND`, o non finisce da solo con `FakeVehicle::set_esc_blind(None)`,
//! invece di `REBOOT_PAUSE` (`boot_pause`). Che cosa ricevono intanto gli ESC lo dice solo
//! `FakeVehicle::esc_outputs`: la GCS non vede niente.
//!
//! **Semplificazioni**, ognuna con il suo lato e quello che nasconde:
//! - i giri si fanno agli istanti esatti (comando + `MOTOR_LOOP`, fine del
//!   motore, fine della pausa), dove la scheda li fa al primo giro dopo: a ogni
//!   passo della sequenza la scheda resta indietro fino a un giro (2,5 ms), il
//!   finto no. Lato veloce di al più 10 ms su una sequenza di quattro motori;
//!   nasconde una GCS con una scadenza più stretta di qualche giro, e
//!   G-Controller manda solo comandi singoli, con scadenze di centinaia di ms;
//! - il buffer di `update_receive` è un giro dal primo comando in attesa: la
//!   scheda raccoglie quello che arriva fra due chiamate, che dipende dal
//!   carico. Lato incerto (né più né meno severo in media): comandi distanti
//!   poco più di un giro sulla scheda possono ancora finire insieme, e il
//!   finto non lo prova;
//! - il gas del pilota (tipo 2) si legge solo ai giri del finto (comandi e
//!   scadenze), non a ogni giro: G-Controller non lo usa mai;
//! - il tipo 3 (bussola per motore) è la percentuale senza la calibrazione
//!   della bussola: G-Controller non lo manda mai (lo STOP usa il tipo 0);
//! - si scrivono solo le uscite 1-8 (quelle di SERVO_OUTPUT_RAW del finto);
//! - le uscite senza la funzione di un motore restano a 0 (non verificato:
//!   la scheda forse manda il trim);
//! - armata dal pilota (`CopterModel`), le uscite restano al valore da
//!   disarmata: lato permissivo, la scheda le porta a `MOT_SPIN_ARM` e oltre;
//!   nasconde una GCS che legge le uscite in volo, che si prova sulla scheda;
//! - un ARM accettato dal modello durante una prova resta dopo la fine della
//!   prova, e una prova avviata con il modello armato non lo disarma: la
//!   scheda disarma i motori (heartbeat disarmato) con `AP_Arming` ancora
//!   armato. Lato severo: il finto dice armata più a lungo;
//! - il telaio si controlla sui parametri dell'ultimo avvio (`FRAME_CLASS` 1 e
//!   `FRAME_TYPE` 1, `SimState::boot_config`), come la scheda, che inizializza
//!   il telaio solo allora: una scrittura vale dopo il riavvio. Un telaio
//!   valido diverso dal Quad X il finto lo rifiuta (lato severo, G-Controller
//!   conosce solo il Quad X);
//! - CompassMot in corso, scheda che si inizializza, interruttore di
//!   sicurezza, arresto d'emergenza e interlock esistono solo come ganci
//!   (`MotorCondition`), che restano dopo un riavvio come l'ambiente;
//! - un timeout negativo vale 0: sulla scheda è un float negativo convertito
//!   a `uint32_t`, non definito in C, che l'ARM del Pi satura a 0 (non
//!   verificato al banco); G-Controller non lo manda mai;
//! - la calibrazione degli ESC parte solo a un riavvio, non alla prima
//!   accensione del finto; lo STATUSTEXT «ESC calibration: Auto calibration»
//!   non parte (la coda non si svuota nel ciclo bloccante: lato severo, la GCS
//!   non deve contarci); `ESC_BLIND` (20 s, il predefinito) è il watchdog di
//!   systemd del documento, non verificato: master da solo non torna mai, e
//!   `set_esc_blind(None)` lo prova. Un riavvio dei ganci (`pause_heartbeat`,
//!   `reboot_board`) dura quello che chiede il test.
//!
//! **Ganci dei test** (in `FakeVehicle`): `set_motor_condition` (un rifiuto per
//! ogni causa, l'interlock), `set_command_ack_lost` con
//! `MAV_CMD_DO_MOTOR_TEST` (ACK perso, il comando si esegue),
//! `lose_motor_commands` (il comando perso in rete, la scheda non lo vede),
//! `set_esc_blind` (quanto resta cieca la scheda nella calibrazione degli ESC
//! dell'avvio, o per sempre), il riavvio a
//! metà prova (`reboot_board`, `pause_heartbeat`), `keep_outputs_on_reboot`
//! (il PCA9685 che tiene l'ultimo impulso durante il riavvio: la domanda
//! aperta del banco, voce 12, **non verificato**), `esc_outputs` e
//! `motor_test_active` per vedere che cosa fa la scheda quando la GCS non la
//! vede.

use std::collections::BTreeMap;
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::time::{Duration, Instant};

use mavlink::dialects::ardupilotmega::{
    MavCmd, MavMessage, MavResult, MavSeverity, COMMAND_LONG_DATA,
};

use super::{reply_message, set_param, Reply, Responder, SimState, COMPONENT_ID, REBOOT_PAUSE};
use crate::calc::motors::{
    quad_map, rc_params_ok, RcCheck, MOTOR_TEST_PERCENT_MAX, MOTOR_TEST_PWM_MAX,
    MOTOR_TEST_PWM_MIN, MOTOR_TEST_STEP_FACTOR, MOTOR_TEST_THROTTLE_PWM, MOTOR_TEST_TIMEOUT_MAX_S,
};
use crate::checks::ParamLookup;

/// Un giro del ciclo veloce della scheda: `SCHED_LOOP_RATE` 400 Hz (il
/// parametro della scheda del 18/11 e il valore di fabbrica di ArduCopter).
pub const MOTOR_LOOP: Duration = Duration::from_micros(2_500);

/// La scheda cieca nella calibrazione degli ESC (`ESC_CALIBRATION` 2 o 3), il
/// predefinito di `FakeVehicle::set_esc_blind`. Master: ciclo infinito
/// (`esc_calibration_auto`, `while(1)`); il ritorno è del watchdog di systemd,
/// circa 20 s dall'avvio (`Docs/Calibrazione_ESC.md`). **Non verificato**: è
/// nella lista del banco.
pub const ESC_BLIND: Duration = Duration::from_secs(20);
/// La pausa di una scheda che non torna da sola (`set_esc_blind(None)`): più
/// lunga di qualunque test, la finisce il test (`end_pause`, `reboot_board`).
const BLIND_FOREVER: Duration = Duration::from_secs(365 * 24 * 3600);
/// L'attesa di un ingresso RC prima della calibrazione degli ESC: 100 ×
/// `delay(20)` senza ricevente (`esc_calibration_startup_check`).
pub const ESC_RADIO_WAIT: Duration = Duration::from_secs(2);
/// La fase al massimo della calibrazione automatica: 5000 ms
/// (`esc_calibration_auto`).
pub const ESC_AUTO_MAX: Duration = Duration::from_secs(5);

/// `MOT_PWM_TYPE` dei motori a spazzole (`PWM_TYPE_BRUSHED`): niente
/// calibrazione degli ESC.
const PWM_TYPE_BRUSHED: f32 = 3.0;
/// `ESC_CALIBRATION`: passthrough sempre, automatica, disattivata.
const ESCCAL_PASSTHROUGH_ALWAYS: f32 = 2.0;
const ESCCAL_AUTO: f32 = 3.0;
const ESCCAL_DISABLED: f32 = 9.0;

/// Il prefisso dei rifiuti (`mavlink_motor_control_check` con `mode`
/// «Motor Test»).
const REFUSAL_PREFIX: &str = "Motor Test: ";
pub const STARTING: &str = "starting motor test";
pub const FINISHED: &str = "finished motor test";
pub const CANCELLED: &str = "Motor Test: cancelled";

/// Una condizione della scheda che un test accende con
/// `FakeVehicle::set_motor_condition`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MotorCondition {
    /// La scheda non ha finito l'avvio (`ap.initialised` falso).
    Initialising,
    /// I motori non hanno un telaio inizializzato (`initialised_ok` falso).
    FrameNotReady,
    /// L'interruttore di sicurezza tiene le uscite spente.
    SafetySwitch,
    /// L'arresto d'emergenza dei motori: rifiuta l'avvio e, in prova, spegne
    /// l'interlock.
    EmergencyStop,
    /// La CompassMot usa i motori.
    CompassMot,
    /// L'interlock dei motori spento (interruttore dell'interlock basso):
    /// l'avvio passa, il primo giro che scrive cancella la prova.
    InterlockOff,
}

/// Che cosa fa la scheda nel ciclo bloccante della calibrazione degli ESC.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum EscMode {
    /// `ESC_CALIBRATION` 3: massimo per `ESC_AUTO_MAX`, poi minimo.
    Auto,
    /// `ESC_CALIBRATION` 2: il gas del pilota, qui senza radio: minimo.
    Passthrough,
}

/// La calibrazione degli ESC in corso nel riavvio, con le uscite già
/// calcolate dai parametri.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) struct EscBoot {
    pub mode: EscMode,
    pub max: [u16; 8],
    pub min: [u16; 8],
}

impl EscBoot {
    /// Le uscite `since` dopo l'inizio del riavvio, da `REBOOT_PAUSE` più
    /// l'attesa della radio in poi; prima, `None` (la scheda si avvia).
    pub fn outputs(&self, since: Duration) -> Option<[u16; 8]> {
        let begin = REBOOT_PAUSE + ESC_RADIO_WAIT;
        let into = since.checked_sub(begin)?;
        Some(match self.mode {
            EscMode::Auto if into < ESC_AUTO_MAX => self.max,
            _ => self.min,
        })
    }
}

/// Quello che `MotorSim` condivide con `FakeVehicle`: i ganci e la copia delle
/// uscite per `esc_outputs`.
#[derive(Debug)]
pub(super) struct MotorHooks {
    /// Vedi `FakeVehicle::set_esc_blind`: `None` è per sempre.
    pub esc_blind: Option<Duration>,
    /// Vedi `FakeVehicle::lose_motor_commands`: quanti DO_MOTOR_TEST passano
    /// ancora prima dei persi, e quanti se ne perdono.
    pub lose_after: u32,
    pub lose: u32,
    pub conditions: Vec<MotorCondition>,
    /// Vedi `FakeVehicle::keep_outputs_on_reboot` (non verificato).
    pub keep_outputs_on_reboot: bool,
    /// Le uscite di adesso, copiate a ogni giro.
    pub outputs: [u16; 8],
    /// Ogni cambio delle uscite, con l'istante del giro che l'ha scritto
    /// (vedi `FakeVehicle::esc_history`).
    pub history: Vec<(Instant, [u16; 8])>,
    /// La calibrazione degli ESC del riavvio in corso.
    pub esc_boot: Option<EscBoot>,
    /// Una prova motori in corso (`ap.motor_test`).
    pub active: bool,
}

impl Default for MotorHooks {
    fn default() -> MotorHooks {
        MotorHooks {
            esc_blind: Some(ESC_BLIND),
            lose_after: 0,
            lose: 0,
            conditions: Vec::new(),
            keep_outputs_on_reboot: false,
            outputs: [0; 8],
            history: Vec::new(),
            esc_boot: None,
            active: false,
        }
    }
}

impl MotorHooks {
    fn has(&self, c: MotorCondition) -> bool {
        self.conditions.contains(&c)
    }

    /// Un DO_MOTOR_TEST arrivato: vero se si perde in rete
    /// (`lose_motor_commands`), e il conto va avanti.
    fn lost(&mut self) -> bool {
        if self.lose == 0 {
            return false;
        }
        if self.lose_after > 0 {
            self.lose_after -= 1;
            return false;
        }
        self.lose -= 1;
        true
    }
}

pub(super) type SharedMotors = Arc<Mutex<MotorHooks>>;

/// La prova in corso, come i campi di ArduCopter (`motor_test_seq`,
/// `motor_test_count`, `motor_test_throttle_type`, `motor_test_throttle_value`,
/// `motor_test_start_ms`, `motor_test_timeout_ms`).
#[derive(Debug, Clone, Copy)]
struct Test {
    seq: u8,
    count: u8,
    kind: u8,
    value: f32,
    start: Instant,
    timeout: Duration,
}

/// Il risponditore della prova motori e degli ESC.
pub(super) struct MotorSim {
    hooks: SharedMotors,
    test: Option<Test>,
    /// Il prossimo giro che fa qualcosa.
    next_loop: Option<Instant>,
    /// Appena accesa: il primo giro scrive le uscite da disarmata.
    booting: bool,
    /// Un istante passato, per `next_due` quando la scheda è appena accesa.
    epoch: Instant,
}

impl MotorSim {
    pub fn new(hooks: SharedMotors, now: Instant) -> MotorSim {
        MotorSim {
            hooks,
            test: None,
            next_loop: None,
            booting: true,
            epoch: now,
        }
    }

    fn hooks(&self) -> MutexGuard<'_, MotorHooks> {
        self.hooks.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// I giri dovuti fino a `now`, poi la copia delle uscite.
    fn run(&mut self, s: &mut SimState, now: Instant) -> Vec<MavMessage> {
        let mut out = Vec::new();
        if self.booting {
            self.booting = false;
            write_disarmed(s);
            self.hooks().esc_boot = None;
        }
        while let Some(at) = self.next_loop.filter(|t| *t <= now) {
            self.next_loop = None;
            self.turn(s, at, &mut out);
        }
        // A riposo il ciclo scrive le uscite da disarmata a ogni giro: un
        // `MOT_PWM_MIN` cambiato vale subito.
        if self.test.is_none() && self.next_loop.is_none() {
            write_disarmed(s);
        }
        self.publish(s);
        out
    }

    fn publish(&self, s: &SimState) {
        let mut hooks = self.hooks();
        if hooks.history.last().is_none_or(|&(_, o)| o != s.servo) {
            hooks.history.push((s.now, s.servo));
        }
        hooks.outputs = s.servo;
        hooks.active = self.test.is_some();
    }

    /// Un giro di `motor_test_output` a `at`.
    fn turn(&mut self, s: &mut SimState, at: Instant, out: &mut Vec<MavMessage>) {
        let Some(mut t) = self.test else {
            // Il giro dopo la fine: le uscite da disarmata.
            write_disarmed(s);
            return;
        };
        let elapsed = at.saturating_duration_since(t.start);
        if elapsed >= t.timeout {
            if t.count <= 1 {
                self.stop(s, at, out);
                return;
            }
            let gap_end = t.timeout.mul_f32(MOTOR_TEST_STEP_FACTOR);
            if elapsed < gap_end {
                write_min(s);
                self.next_loop = Some(t.start + gap_end);
            } else {
                // Il motore dopo: questo giro non scrive.
                t.seq = t.seq.wrapping_add(1);
                t.count -= 1;
                t.start = at;
                s.test_armed = true;
                self.test = Some(t);
                self.next_loop = Some(at + MOTOR_LOOP);
            }
            return;
        }
        let pwm = match t.kind {
            // Il tipo 3 (bussola) cade nella percentuale.
            0 | 3 => percent_pwm(s, t.value),
            1 => i32::from(t.value as i16),
            2 => pilot_throttle(s),
            _ => 0,
        };
        let Some(pwm) = u16::try_from(pwm)
            .ok()
            .filter(|p| (MOTOR_TEST_PWM_MIN..=MOTOR_TEST_PWM_MAX).contains(p))
        else {
            self.stop(s, at, out);
            return;
        };
        let interlock = {
            let hooks = self.hooks();
            !hooks.has(MotorCondition::InterlockOff) && !hooks.has(MotorCondition::EmergencyStop)
        };
        if !interlock {
            write_min(s);
            out.push(reply_message(Reply::Text(
                MavSeverity::MAV_SEVERITY_INFO,
                CANCELLED.into(),
            )));
            self.stop(s, at, out);
            return;
        }
        let outputs = motor_outputs(s, Some(t.seq));
        write_motors(&mut s.servo, &outputs, pwm);
        self.next_loop = Some(t.start + t.timeout);
    }

    /// `motor_test_stop`: «finished motor test», disarmata; le uscite da
    /// disarmata al giro dopo.
    fn stop(&mut self, s: &mut SimState, at: Instant, out: &mut Vec<MavMessage>) {
        out.push(reply_message(Reply::Text(
            MavSeverity::MAV_SEVERITY_INFO,
            FINISHED.into(),
        )));
        self.test = None;
        s.test_armed = false;
        self.next_loop = Some(at + MOTOR_LOOP);
    }

    /// Un `MAV_CMD_DO_MOTOR_TEST` (`handle_MAV_CMD_DO_MOTOR_TEST` e
    /// `mavlink_motor_test_start`): le risposte, l'ACK per ultimo.
    fn command(&mut self, c: &COMMAND_LONG_DATA, s: &mut SimState, now: Instant) -> Vec<Reply> {
        let mut replies = Vec::new();
        let kind = c.param2 as u8;
        if self.test.is_none() {
            if self.hooks().has(MotorCondition::CompassMot) {
                return vec![Reply::Ack(
                    c.command,
                    MavResult::MAV_RESULT_TEMPORARILY_REJECTED,
                )];
            }
            if let Some(reason) = self.refusal(s, kind) {
                return vec![
                    Reply::Text(
                        MavSeverity::MAV_SEVERITY_CRITICAL,
                        format!("{REFUSAL_PREFIX}{reason}"),
                    ),
                    Reply::Ack(c.command, MavResult::MAV_RESULT_FAILED),
                ];
            }
            replies.push(Reply::Text(MavSeverity::MAV_SEVERITY_INFO, STARTING.into()));
            write_min(s);
            s.test_armed = true;
        }
        self.test = Some(Test {
            seq: c.param1 as u8,
            // `param5` arriva come `x` di COMMAND_INT, un intero.
            count: (c.param5 as i32 as u8).max(1),
            kind,
            value: c.param3,
            start: now,
            timeout: timeout(c.param4),
        });
        // Il giro in attesa resta: i comandi arrivati prima tratta la scheda
        // insieme, e scrive solo l'ultimo.
        let tick = now + MOTOR_LOOP;
        self.next_loop = Some(self.next_loop.map_or(tick, |t| t.min(tick)));
        replies.push(Reply::Ack(c.command, MavResult::MAV_RESULT_ACCEPTED));
        replies
    }

    /// Il primo motivo di `mavlink_motor_control_check`, senza il prefisso.
    fn refusal(&self, s: &SimState, kind: u8) -> Option<&'static str> {
        let hooks = self.hooks();
        let p = lookup(s);
        let frame = s.boot_frame == Some((1.0, 1.0));
        if hooks.has(MotorCondition::Initialising) {
            Some("Board initialising")
        } else if hooks.has(MotorCondition::FrameNotReady) || !frame {
            Some("Check frame class and type")
        } else if hooks.has(MotorCondition::SafetySwitch) {
            Some("Safety switch")
        } else if hooks.has(MotorCondition::EmergencyStop) {
            Some("Motor Emergency Stopped")
        } else if kind != MOTOR_TEST_THROTTLE_PWM && rc_params_ok(&p) != RcCheck::Ok {
            Some("RC not calibrated")
        } else if s.copter.flying {
            Some("vehicle not landed")
        } else {
            None
        }
    }
}

impl Responder for MotorSim {
    fn handle(
        &mut self,
        m: &MavMessage,
        s: &mut SimState,
        now: Instant,
    ) -> Option<Vec<MavMessage>> {
        let MavMessage::COMMAND_LONG(c) = m else {
            return None;
        };
        if c.command != MavCmd::MAV_CMD_DO_MOTOR_TEST {
            return None;
        }
        // Perso in rete: la scheda non lo vede, niente risposta.
        if self.hooks().lost() {
            return Some(Vec::new());
        }
        // Il giro della scheda conta dall'arrivo, non da quando il finto arriva
        // a trattarlo: prima i giri dovuti fino all'arrivo.
        let arrived = s.arrived.map_or(now, |a| a.min(now));
        let mut out = self.run(s, arrived);
        // Per un altro componente dello stesso sistema: non è della scheda.
        if c.target_component == 0 || c.target_component == COMPONENT_ID {
            let mut replies = self.command(c, s, arrived);
            s.pilot.drop_lost_acks(&mut replies);
            out.extend(replies.into_iter().map(reply_message));
            self.publish(s);
        }
        Some(out)
    }

    /// Con messaggi già arrivati in coda niente giri: la scheda li avrebbe
    /// letti prima (`SimState::queued`).
    fn due(&mut self, s: &mut SimState, now: Instant) -> Vec<MavMessage> {
        if s.queued {
            return Vec::new();
        }
        self.run(s, now)
    }

    fn next_due(&self) -> Option<Instant> {
        if self.booting {
            Some(self.epoch)
        } else {
            self.next_loop
        }
    }

    /// La prova si perde con la scheda. Le uscite: a 0 (il PCA9685 senza
    /// impulsi) o, con `keep_outputs_on_reboot`, come erano. Poi la
    /// calibrazione degli ESC dell'avvio, se c'è.
    fn reboot(&mut self, s: &mut SimState) {
        self.test = None;
        self.next_loop = None;
        self.booting = true;
        s.test_armed = false;
        let keep = self.hooks().keep_outputs_on_reboot;
        if !keep {
            s.servo = [0; 8];
        }
        let esc = esc_startup(s);
        self.hooks().esc_boot = esc;
        self.publish(s);
    }
}

/// I parametri della scheda per i calcoli dei motori (i tipi non contano).
fn lookup(s: &SimState) -> super::SimParams<'_> {
    static NO_TYPES: BTreeMap<String, mavlink::dialects::ardupilotmega::MavParamType> =
        BTreeMap::new();
    s.lookup(&NO_TYPES)
}

/// Un parametro intero della scheda (gli `AP_Int16` dei motori), 0 se manca.
fn int_param(p: &dyn ParamLookup, name: &str) -> i32 {
    p.value(name).map_or(0, |v| v as i32)
}

/// Il timeout del comando: `MIN(param4, 600)` s (NaN dà 600), negativo 0.
fn timeout(param4: f32) -> Duration {
    let s = if param4 < MOTOR_TEST_TIMEOUT_MAX_S {
        param4
    } else {
        MOTOR_TEST_TIMEOUT_MAX_S
    };
    Duration::from_millis((s * 1000.0).max(0.0) as u64)
}

/// Il PWM in percentuale di `motor_test_output`, 0 sopra 100 %.
fn percent_pwm(s: &SimState, pct: f32) -> i32 {
    if pct.is_nan() || pct > MOTOR_TEST_PERCENT_MAX {
        return 0;
    }
    let p = lookup(s);
    let min = int_param(&p, "MOT_PWM_MIN") as f32;
    let max = int_param(&p, "MOT_PWM_MAX") as f32;
    (min + (max - min) * pct * 1e-2) as i16 as i32
}

/// Il gas della radio (`channel_throttle->get_radio_in()`): il canale di
/// `RCMAP_THROTTLE` fra i quattro del modello, 0 senza ingresso.
fn pilot_throttle(s: &SimState) -> i32 {
    let ch = int_param(&lookup(s), "RCMAP_THROTTLE");
    usize::try_from(ch - 1)
        .ok()
        .and_then(|i| s.copter.channels.get(i))
        .map_or(0, |v| i32::from(*v))
}

/// Le uscite dei motori (1-8) della mappa del Quad X: tutte, o quelle del
/// motore con l'ordine di prova `seq`. Senza mappa nessuna.
fn motor_outputs(s: &SimState, seq: Option<u8>) -> Vec<u8> {
    let Ok(map) = quad_map(&lookup(s)) else {
        return Vec::new();
    };
    map.slots
        .iter()
        .filter(|slot| seq.is_none_or(|q| slot.letter.seq() == q))
        .flat_map(|slot| slot.outputs.iter().copied())
        .filter(|o| (1..=8).contains(o))
        .collect()
}

/// Le uscite dei motori a `value`.
fn write_motors(servo: &mut [u16; 8], outputs: &[u8], value: u16) {
    for &o in outputs {
        if let Some(slot) = servo.get_mut(usize::from(o) - 1) {
            *slot = value;
        }
    }
}

fn pwm_min(s: &SimState) -> u16 {
    u16::try_from(int_param(&lookup(s), "MOT_PWM_MIN")).unwrap_or(0)
}

/// `output_min`: le uscite dei motori a `MOT_PWM_MIN`.
fn write_min(s: &mut SimState) {
    let outputs = motor_outputs(s, None);
    let min = pwm_min(s);
    write_motors(&mut s.servo, &outputs, min);
}

/// Disarmata: `MOT_PWM_MIN`, o 0 con `MOT_SAFE_DISARM` 1 (`output_to_pwm`).
fn write_disarmed(s: &mut SimState) {
    let outputs = motor_outputs(s, None);
    let value = if int_param(&lookup(s), "MOT_SAFE_DISARM") == 1 {
        0
    } else {
        pwm_min(s)
    };
    write_motors(&mut s.servo, &outputs, value);
}

/// `esc_calibration_startup_check` al riavvio: il parametro come lo lascia la
/// scheda, e la calibrazione in cui resta bloccata, se c'è.
fn esc_startup(s: &mut SimState) -> Option<EscBoot> {
    let mode = esc_mode(s)?;
    set_param(&mut s.params, "ESC_CALIBRATION", 0.0);
    let outputs = motor_outputs(s, None);
    let p = lookup(s);
    let to_u16 = |v: i32| u16::try_from(v).unwrap_or(0);
    let mut max = [0; 8];
    write_motors(&mut max, &outputs, to_u16(int_param(&p, "MOT_PWM_MAX")));
    let mut min = [0; 8];
    write_motors(&mut min, &outputs, to_u16(int_param(&p, "MOT_PWM_MIN")));
    Some(EscBoot { mode, max, min })
}

/// Che cosa fa la scheda all'avvio con il suo `ESC_CALIBRATION`, e il
/// parametro azzerato dove la scheda lo azzera senza bloccarsi.
fn esc_mode(s: &mut SimState) -> Option<EscMode> {
    let p = lookup(s);
    if p.value("MOT_PWM_TYPE") == Some(PWM_TYPE_BRUSHED) {
        return None;
    }
    let value = p.value("ESC_CALIBRATION")?;
    let rc_ok = rc_params_ok(&p) == RcCheck::Ok;
    let mode = match value {
        _ if !rc_ok => None,
        v if v == ESCCAL_AUTO => Some(EscMode::Auto),
        v if v == ESCCAL_PASSTHROUGH_ALWAYS => Some(EscMode::Passthrough),
        _ => None,
    };
    if mode.is_none() && value != 0.0 && value != ESCCAL_DISABLED {
        set_param(&mut s.params, "ESC_CALIBRATION", 0.0);
    }
    mode
}

/// Quanto dura il riavvio chiesto con il comando: se la scheda resterà nella
/// calibrazione degli ESC `SimState::esc_blind` (`BLIND_FOREVER` con `None`),
/// altrimenti `REBOOT_PAUSE`.
pub(super) fn boot_pause(s: &SimState) -> Duration {
    let p = lookup(s);
    let blocks = p.value("MOT_PWM_TYPE") != Some(PWM_TYPE_BRUSHED)
        && rc_params_ok(&p) == RcCheck::Ok
        && matches!(p.value("ESC_CALIBRATION"), Some(v) if v == ESCCAL_AUTO || v == ESCCAL_PASSTHROUGH_ALWAYS);
    if blocks {
        s.esc_blind.unwrap_or(BLIND_FOREVER)
    } else {
        REBOOT_PAUSE
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim::bench_params;

    const TEST: MavCmd = MavCmd::MAV_CMD_DO_MOTOR_TEST;
    const MIN: u16 = 1000;
    const STOP: [f32; 7] = [1.0, 0.0, 0.0, 0.0, 1.0, 1.0, 0.0];

    fn ms(n: u64) -> Duration {
        Duration::from_millis(n)
    }

    fn us(n: u64) -> Duration {
        Duration::from_micros(n)
    }

    /// La scheda del banco appena accesa, con il primo giro fatto.
    fn board() -> (MotorSim, SimState, Instant) {
        let t0 = Instant::now();
        let mut sim = MotorSim::new(SharedMotors::default(), t0);
        let mut s = SimState::new(bench_params());
        assert!(sim.due(&mut s, t0).is_empty());
        (sim, s, t0)
    }

    fn cmd(params: [f32; 7]) -> MavMessage {
        let [param1, param2, param3, param4, param5, param6, param7] = params;
        MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
            param1,
            param2,
            param3,
            param4,
            param5,
            param6,
            param7,
            command: TEST,
            target_system: 1,
            target_component: 1,
            ..COMMAND_LONG_DATA::DEFAULT
        })
    }

    fn send(sim: &mut MotorSim, s: &mut SimState, at: Instant, p: [f32; 7]) -> Vec<MavMessage> {
        sim.handle(&cmd(p), s, at)
            .expect("comando della prova motori")
    }

    fn result(out: &[MavMessage]) -> Option<MavResult> {
        out.iter().find_map(|m| match m {
            MavMessage::COMMAND_ACK(a) => Some(a.result),
            _ => None,
        })
    }

    fn texts(out: &[MavMessage]) -> Vec<String> {
        out.iter()
            .filter_map(|m| match m {
                MavMessage::STATUSTEXT(t) => Some(t.text.to_str().unwrap_or("").to_string()),
                _ => None,
            })
            .collect()
    }

    /// Un cambio di uscite 1-4 o di armamento, a un istante dall'inizio.
    type Change = (Duration, [u16; 4], bool);

    /// I giri del finto fino a `end` compreso: gli istanti in cui le uscite o
    /// l'armamento cambiano, e i messaggi.
    fn run(
        sim: &mut MotorSim,
        s: &mut SimState,
        t0: Instant,
        end: Duration,
    ) -> (Vec<Change>, Vec<MavMessage>) {
        let mut changes = Vec::new();
        let mut out = Vec::new();
        let mut last = (first4(s), s.test_armed);
        while let Some(at) = sim.next_due().filter(|t| *t <= t0 + end) {
            out.extend(sim.due(s, at));
            let now = (first4(s), s.test_armed);
            if now != last {
                changes.push((at - t0, now.0, now.1));
                last = now;
            }
        }
        out.extend(sim.due(s, t0 + end));
        (changes, out)
    }

    fn first4(s: &SimState) -> [u16; 4] {
        let [a, b, c, d, ..] = s.servo;
        [a, b, c, d]
    }

    fn only(i: usize, v: u16) -> [u16; 4] {
        let mut o = [MIN; 4];
        o[i] = v;
        o
    }

    #[test]
    fn disarmed_outputs_follow_mot_safe_disarm() {
        let (mut sim, mut s, t0) = board();
        assert_eq!(s.servo, [MIN, MIN, MIN, MIN, 0, 0, 0, 0]);
        set_param(&mut s.params, "MOT_SAFE_DISARM", 1.0);
        sim.due(&mut s, t0 + ms(1));
        assert_eq!(s.servo, [0; 8]);
    }

    #[test]
    fn sequence_runs_the_test_order_with_half_gaps_and_stops() {
        let (mut sim, mut s, t0) = board();
        let out = send(&mut sim, &mut s, t0, [1.0, 0.0, 10.0, 1.0, 4.0, 1.0, 0.0]);
        assert_eq!(texts(&out), [STARTING]);
        assert_eq!(result(&out), Some(MavResult::MAV_RESULT_ACCEPTED));
        assert!(s.test_armed);
        let (changes, out) = run(&mut sim, &mut s, t0, ms(6000));
        let at = |n: u64| ms(n) + MOTOR_LOOP;
        // A (OUT1), B (OUT4), C (OUT2), D (OUT3): T acceso, T/2 al minimo.
        assert_eq!(
            changes,
            [
                (at(0), only(0, 1100), true),
                (ms(1000), [MIN; 4], true),
                (at(1500), only(3, 1100), true),
                (ms(2500), [MIN; 4], true),
                (at(3000), only(1, 1100), true),
                (ms(4000), [MIN; 4], true),
                (at(4500), only(2, 1100), true),
                (ms(5500), only(2, 1100), false),
                (at(5500), [MIN; 4], false),
            ]
        );
        assert_eq!(texts(&out), [FINISHED]);
    }

    #[test]
    fn bunched_commands_write_only_the_last_letter() {
        let pwm = |seq: f32| [seq, 1.0, 2000.0, 2.0, 1.0, 1.0, 0.0];
        let (mut sim, mut s, t0) = board();
        for (i, seq) in [1.0, 2.0, 3.0, 4.0].into_iter().enumerate() {
            let out = send(&mut sim, &mut s, t0 + us(100 * i as u64), pwm(seq));
            assert_eq!(result(&out), Some(MavResult::MAV_RESULT_ACCEPTED));
        }
        run(&mut sim, &mut s, t0, ms(10));
        // Solo D (OUT3).
        assert_eq!(first4(&s), only(2, 2000));

        // Il finto lento: il secondo comando, arrivato prima del giro, si tratta
        // dopo; con lui in coda il giro aspetta, e conta il suo arrivo.
        let (mut sim, mut s, t0) = board();
        send(&mut sim, &mut s, t0, pwm(1.0));
        s.queued = true;
        assert!(sim.due(&mut s, t0 + ms(5)).is_empty());
        assert_eq!(first4(&s), [MIN; 4]);
        s.queued = false;
        s.arrived = Some(t0 + us(100));
        send(&mut sim, &mut s, t0 + ms(6), pwm(4.0));
        s.arrived = None;
        run(&mut sim, &mut s, t0, ms(10));
        assert_eq!(first4(&s), only(2, 2000));

        // Distanti più di un giro, le quattro uscite restano insieme.
        let (mut sim, mut s, t0) = board();
        for (i, seq) in [1.0, 2.0, 3.0, 4.0].into_iter().enumerate() {
            let at = 5 * i as u64;
            send(&mut sim, &mut s, t0 + ms(at), pwm(seq));
            run(&mut sim, &mut s, t0, ms(at + 4));
        }
        assert_eq!(first4(&s), [2000; 4]);
    }

    #[test]
    fn a_renewal_restarts_the_timeout_and_only_its_own_timeout_stops() {
        let (mut sim, mut s, t0) = board();
        let hold = [1.0, 0.0, 10.0, 2.0, 1.0, 1.0, 0.0];
        send(&mut sim, &mut s, t0, hold);
        for at in [1000, 2000, 3000] {
            run(&mut sim, &mut s, t0, ms(at));
            let out = send(&mut sim, &mut s, t0 + ms(at), hold);
            assert_eq!(result(&out), Some(MavResult::MAV_RESULT_ACCEPTED));
            assert!(texts(&out).is_empty());
        }
        let (changes, out) = run(&mut sim, &mut s, t0, ms(6000));
        assert_eq!(
            changes,
            [
                (ms(5000), only(0, 1100), false),
                (ms(5000) + MOTOR_LOOP, [MIN; 4], false)
            ]
        );
        assert_eq!(texts(&out), [FINISHED]);
    }

    #[test]
    fn stop_ends_a_motor_or_a_gap_at_the_next_loop() {
        for stop_at in [500, 1200] {
            let (mut sim, mut s, t0) = board();
            send(&mut sim, &mut s, t0, [1.0, 0.0, 10.0, 1.0, 4.0, 1.0, 0.0]);
            run(&mut sim, &mut s, t0, ms(stop_at));
            let out = send(&mut sim, &mut s, t0 + ms(stop_at), STOP);
            assert!(texts(&out).is_empty());
            assert_eq!(result(&out), Some(MavResult::MAV_RESULT_ACCEPTED));
            let (changes, out) = run(&mut sim, &mut s, t0, ms(3000));
            assert_eq!(texts(&out), [FINISHED], "STOP a {stop_at} ms");
            let stop = ms(stop_at) + MOTOR_LOOP;
            assert_eq!(changes.first().map(|c| (c.0, c.2)), Some((stop, false)));
            assert_eq!(first4(&s), [MIN; 4]);
        }
    }

    #[test]
    fn stop_at_rest_is_a_start_request() {
        // Parametri RC che non passano: FAILED, niente armato.
        let (mut sim, mut s, t0) = board();
        set_param(&mut s.params, "RC3_MIN", 1350.0);
        let out = send(&mut sim, &mut s, t0, STOP);
        assert_eq!(texts(&out), ["Motor Test: RC not calibrated"]);
        assert_eq!(result(&out), Some(MavResult::MAV_RESULT_FAILED));
        assert!(!s.test_armed);
        // Buoni: una prova di durata zero, armata per un giro, uscite ferme.
        let (mut sim, mut s, t0) = board();
        let out = send(&mut sim, &mut s, t0, STOP);
        assert_eq!(texts(&out), [STARTING]);
        assert_eq!(result(&out), Some(MavResult::MAV_RESULT_ACCEPTED));
        assert!(s.test_armed);
        let (changes, out) = run(&mut sim, &mut s, t0, ms(100));
        assert_eq!(texts(&out), [FINISHED]);
        assert_eq!(changes, [(MOTOR_LOOP, [MIN; 4], false)]);
    }

    fn refused(
        setup: &dyn Fn(&mut MotorSim, &mut SimState),
        p: [f32; 7],
    ) -> (Vec<String>, Option<MavResult>) {
        let (mut sim, mut s, t0) = board();
        setup(&mut sim, &mut s);
        let out = send(&mut sim, &mut s, t0, p);
        assert!(!s.test_armed);
        assert_eq!(first4(&s), [MIN; 4]);
        (texts(&out), result(&out))
    }

    fn failed(t: &str) -> (Vec<String>, Option<MavResult>) {
        (
            vec![format!("Motor Test: {t}")],
            Some(MavResult::MAV_RESULT_FAILED),
        )
    }

    const PERCENT: [f32; 7] = [1.0, 0.0, 10.0, 2.0, 1.0, 1.0, 0.0];

    #[test]
    fn start_refusals_in_firmware_order() {
        let condition = |c: MotorCondition| {
            move |sim: &mut MotorSim, _: &mut SimState| sim.hooks().conditions.push(c)
        };
        assert_eq!(
            refused(&condition(MotorCondition::CompassMot), PERCENT),
            (vec![], Some(MavResult::MAV_RESULT_TEMPORARILY_REJECTED))
        );
        for (c, t) in [
            (MotorCondition::Initialising, "Board initialising"),
            (MotorCondition::FrameNotReady, "Check frame class and type"),
            (MotorCondition::SafetySwitch, "Safety switch"),
            (MotorCondition::EmergencyStop, "Motor Emergency Stopped"),
        ] {
            assert_eq!(refused(&condition(c), PERCENT), failed(t));
        }
        // Il telaio sbagliato all'avvio: scritto, e la scheda riavviata.
        let frame = |_: &mut MotorSim, s: &mut SimState| {
            set_param(&mut s.params, "FRAME_TYPE", 0.0);
            s.boot_config();
        };
        assert_eq!(
            refused(&frame, PERCENT),
            failed("Check frame class and type")
        );
        let rc = |_: &mut MotorSim, s: &mut SimState| set_param(&mut s.params, "RC1_MAX", 1650.0);
        assert_eq!(refused(&rc, PERCENT), failed("RC not calibrated"));
        let flying = |_: &mut MotorSim, s: &mut SimState| s.copter.flying = true;
        assert_eq!(refused(&flying, PERCENT), failed("vehicle not landed"));
    }

    #[test]
    fn the_frame_counts_as_initialised_at_the_last_boot() {
        let frame_refused = |setup: &dyn Fn(&mut SimState)| {
            let (mut sim, mut s, t0) = board();
            setup(&mut s);
            let out = send(&mut sim, &mut s, t0, PERCENT);
            texts(&out) == ["Motor Test: Check frame class and type"]
        };
        let class = |s: &mut SimState, v: f32| set_param(&mut s.params, "FRAME_CLASS", v);
        // Scritto un telaio diverso senza riavvio: la scheda ha ancora il Quad X.
        assert!(!frame_refused(&|s| class(s, 2.0)));
        // Scritto e riavviata: rifiutata.
        assert!(frame_refused(&|s| {
            class(s, 2.0);
            s.boot_config();
        }));
        // Riscritto il Quad X senza riavvio: ancora rifiutata.
        assert!(frame_refused(&|s| {
            class(s, 2.0);
            s.boot_config();
            class(s, 1.0);
        }));
        // Dopo il riavvio la scheda accetta.
        let (mut sim, mut s, t0) = board();
        class(&mut s, 2.0);
        s.boot_config();
        class(&mut s, 1.0);
        s.boot_config();
        let out = send(&mut sim, &mut s, t0, PERCENT);
        assert_eq!(result(&out), Some(MavResult::MAV_RESULT_ACCEPTED));
    }

    #[test]
    fn pwm_skips_the_rc_check_armed_is_no_refusal_and_a_running_test_skips_all() {
        let (mut sim, mut s, t0) = board();
        set_param(&mut s.params, "RC1_MAX", 1650.0);
        let out = send(&mut sim, &mut s, t0, [1.0, 1.0, 1100.0, 2.0, 1.0, 1.0, 0.0]);
        assert_eq!(result(&out), Some(MavResult::MAV_RESULT_ACCEPTED));
        // Già armata dal pilota: nessun rifiuto.
        let (mut sim, mut s, t0) = board();
        s.copter.armed = true;
        let out = send(&mut sim, &mut s, t0, PERCENT);
        assert_eq!(result(&out), Some(MavResult::MAV_RESULT_ACCEPTED));
        // Durante una prova un comando salta ogni controllo.
        sim.hooks().conditions.push(MotorCondition::SafetySwitch);
        set_param(&mut s.params, "RC1_MAX", 1650.0);
        let out = send(&mut sim, &mut s, t0 + ms(500), PERCENT);
        assert_eq!(
            (texts(&out), result(&out)),
            (vec![], Some(MavResult::MAV_RESULT_ACCEPTED))
        );
    }

    #[test]
    fn interlock_and_emergency_stop_cancel_at_the_next_write() {
        for c in [MotorCondition::InterlockOff, MotorCondition::EmergencyStop] {
            let (mut sim, mut s, t0) = board();
            if c == MotorCondition::InterlockOff {
                // L'interlock non è un controllo dell'avvio.
                sim.hooks().conditions.push(c);
            }
            let out = send(&mut sim, &mut s, t0, [1.0, 0.0, 10.0, 1.0, 2.0, 1.0, 0.0]);
            assert_eq!(result(&out), Some(MavResult::MAV_RESULT_ACCEPTED));
            if c == MotorCondition::EmergencyStop {
                // Acceso nella pausa: niente finché il motore dopo non scrive.
                run(&mut sim, &mut s, t0, ms(1200));
                sim.hooks().conditions.push(c);
                let (_, out) = run(&mut sim, &mut s, t0, ms(1500));
                assert!(texts(&out).is_empty());
                assert!(s.test_armed);
            }
            let (_, out) = run(&mut sim, &mut s, t0, ms(3000));
            assert_eq!(texts(&out), [CANCELLED, FINISHED], "{c:?}");
            assert!(!s.test_armed);
            assert_eq!(first4(&s), [MIN; 4]);
        }
    }

    #[test]
    fn limits_of_the_command() {
        // Oltre 100 %, un PWM fuori da 800-2200 o un tipo ignoto: si ferma al
        // primo giro, senza scrivere.
        for p in [
            [1.0, 0.0, 101.0, 2.0, 1.0, 1.0, 0.0],
            [1.0, 1.0, 2201.0, 2.0, 1.0, 1.0, 0.0],
            [1.0, 1.0, 799.0, 2.0, 1.0, 1.0, 0.0],
            [1.0, 7.0, 1100.0, 2.0, 1.0, 1.0, 0.0],
        ] {
            let (mut sim, mut s, t0) = board();
            send(&mut sim, &mut s, t0, p);
            let (changes, out) = run(&mut sim, &mut s, t0, ms(100));
            assert_eq!(texts(&out), [FINISHED], "{p:?}");
            assert_eq!(changes, [(MOTOR_LOOP, [MIN; 4], false)], "{p:?}");
        }
        assert_eq!(timeout(f32::NAN), ms(600_000));
        assert_eq!(timeout(1e9), ms(600_000));
        assert_eq!(timeout(-3.0), Duration::ZERO);
        assert_eq!(timeout(1.5), ms(1500));
        // Il PWM si tronca; 0 motori sono 1.
        let (mut sim, mut s, t0) = board();
        send(&mut sim, &mut s, t0, [2.0, 1.0, 1234.9, 1.0, 0.0, 1.0, 0.0]);
        let (changes, _) = run(&mut sim, &mut s, t0, ms(2000));
        assert_eq!(changes[0], (MOTOR_LOOP, only(3, 1234), true));
        assert_eq!((changes[1].0, changes[1].2), (ms(1000), false));
    }

    #[test]
    fn a_lost_ack_still_runs_the_command_and_other_components_are_ignored() {
        let (mut sim, mut s, t0) = board();
        s.pilot.set_acks_lost(TEST, 1);
        let out = send(&mut sim, &mut s, t0, PERCENT);
        assert_eq!(
            (texts(&out), result(&out)),
            (vec![STARTING.to_string()], None)
        );
        run(&mut sim, &mut s, t0, ms(10));
        assert_eq!(first4(&s), only(0, 1100));
        let mut other = cmd(STOP);
        if let MavMessage::COMMAND_LONG(c) = &mut other {
            c.target_component = 2;
        }
        assert_eq!(sim.handle(&other, &mut s, t0 + ms(20)), Some(vec![]));
        run(&mut sim, &mut s, t0, ms(30));
        assert_eq!(first4(&s), only(0, 1100));
    }

    #[test]
    fn a_reboot_loses_the_test_and_the_outputs_unless_the_pca9685_keeps_them() {
        for keep in [false, true] {
            let (mut sim, mut s, t0) = board();
            sim.hooks().keep_outputs_on_reboot = keep;
            send(&mut sim, &mut s, t0, PERCENT);
            run(&mut sim, &mut s, t0, ms(10));
            sim.reboot(&mut s);
            assert!(!s.test_armed && !sim.hooks().active);
            let during = if keep { only(0, 1100) } else { [0; 4] };
            assert_eq!(first4(&s), during);
            assert_eq!(sim.hooks().outputs[..4], during);
            // Ripartita, il primo giro scrive le uscite da disarmata.
            assert!(sim.next_due().is_some());
            let (_, out) = run(&mut sim, &mut s, t0, ms(5000));
            assert!(out.is_empty());
            assert_eq!(first4(&s), [MIN; 4]);
        }
    }

    type Boot = (Duration, Option<f32>, Option<EscMode>);

    fn boot(value: f32, setup: &dyn Fn(&mut SimState)) -> Boot {
        let (mut sim, mut s, _) = board();
        set_param(&mut s.params, "ESC_CALIBRATION", value);
        setup(&mut s);
        let pause = boot_pause(&s);
        sim.reboot(&mut s);
        let left = lookup(&s).value("ESC_CALIBRATION");
        let mode = sim.hooks().esc_boot.map(|e| e.mode);
        (pause, left, mode)
    }

    #[test]
    fn esc_calibration_at_the_next_boot() {
        let none = |_: &mut SimState| {};
        let bad_rc = |s: &mut SimState| set_param(&mut s.params, "RC3_MIN", 1350.0);
        let brushed = |s: &mut SimState| set_param(&mut s.params, "MOT_PWM_TYPE", 3.0);
        let normal = |left: f32| (REBOOT_PAUSE, Some(left), None);
        assert_eq!(boot(0.0, &none), normal(0.0));
        assert_eq!(boot(1.0, &none), normal(0.0));
        assert_eq!(
            boot(2.0, &none),
            (ESC_BLIND, Some(0.0), Some(EscMode::Passthrough))
        );
        assert_eq!(
            boot(3.0, &none),
            (ESC_BLIND, Some(0.0), Some(EscMode::Auto))
        );
        assert_eq!(boot(9.0, &none), normal(9.0));
        assert_eq!(boot(3.0, &bad_rc), normal(0.0));
        assert_eq!(boot(9.0, &bad_rc), normal(9.0));
        assert_eq!(boot(3.0, &brushed), normal(3.0));
        // Senza watchdog la scheda non torna da sola, come master.
        let forever = |s: &mut SimState| s.esc_blind = None;
        assert_eq!(
            boot(3.0, &forever),
            (BLIND_FOREVER, Some(0.0), Some(EscMode::Auto))
        );
        assert_eq!(boot(0.0, &forever), normal(0.0));
    }

    #[test]
    fn a_lost_motor_command_is_not_seen_by_the_board() {
        let (mut sim, mut s, t0) = board();
        {
            let mut h = sim.hooks();
            h.lose_after = 1;
            h.lose = 1;
        }
        let a = cmd([1.0, 1.0, 1100.0, 2.0, 1.0, 1.0, 0.0]);
        let b = cmd([2.0, 1.0, 1100.0, 2.0, 1.0, 1.0, 0.0]);
        assert!(sim.handle(&a, &mut s, t0).is_some_and(|r| !r.is_empty()));
        assert_eq!(sim.handle(&b, &mut s, t0 + ms(100)), Some(Vec::new()));
        run(&mut sim, &mut s, t0, ms(200));
        assert_eq!(first4(&s), [1100, MIN, MIN, MIN]);
        // Il conto è finito: il comando dopo arriva.
        assert!(sim
            .handle(&b, &mut s, t0 + ms(300))
            .is_some_and(|r| !r.is_empty()));
        run(&mut sim, &mut s, t0, ms(400));
        assert_eq!(first4(&s), [1100, MIN, MIN, 1100]);
    }

    #[test]
    fn esc_auto_outputs_then_forgotten_at_the_resume() {
        let (mut sim, mut s, _) = board();
        set_param(&mut s.params, "ESC_CALIBRATION", 3.0);
        sim.reboot(&mut s);
        let Some(esc) = sim.hooks().esc_boot else {
            panic!("nessuna calibrazione automatica");
        };
        let four = |o: Option<[u16; 8]>| o.map(|o| [o[0], o[1], o[2], o[3]]);
        let begin = REBOOT_PAUSE + ESC_RADIO_WAIT;
        assert_eq!(four(esc.outputs(begin - ms(1))), None);
        assert_eq!(four(esc.outputs(begin)), Some([2000; 4]));
        assert_eq!(four(esc.outputs(begin + ESC_AUTO_MAX)), Some([MIN; 4]));
        assert_eq!(four(esc.outputs(ESC_BLIND)), Some([MIN; 4]));
        // Alla ripresa il ciclo dimentica la calibrazione.
        sim.due(&mut s, Instant::now());
        assert_eq!(sim.hooks().esc_boot, None);
        assert_eq!(first4(&s), [MIN; 4]);
    }
}
