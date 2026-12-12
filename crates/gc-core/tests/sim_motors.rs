//! La prova motori e la calibrazione degli ESC del veicolo finto, viste da un
//! ricevitore nudo (`Bare`): quello che la scheda manda (ACK, STATUSTEXT,
//! heartbeat, SERVO_OUTPUT_RAW) e quello che arriva agli ESC quando la GCS non
//! vede niente (`FakeVehicle::esc_outputs`).
//!
//! Qui solo le sequenze e i limiti larghi, che valgono con qualunque carico:
//! ogni attesa è di un messaggio o di uno stato del finto, con una scadenza
//! generosa. I tempi esatti (giri, pause, rinnovi, comandi raccolti nello
//! stesso giro) li provano i test con istanti virtuali (`sim::motors::tests`).

use std::time::{Duration, Instant};

use gc_core::sim::{bench_params, ESC_AUTO_MAX, ESC_RADIO_WAIT, REBOOT_PAUSE};
use mavlink::dialects::ardupilotmega::{
    MavCmd, MavMessage, MavModeFlag, MavParamType, MavResult, COMMAND_LONG_DATA, PARAM_SET_DATA,
    SERVO_OUTPUT_RAW_DATA,
};
use mavlink::types::CharArray;

mod common;
use common::bare::Bare;
use common::LONG_WAIT;

const TEST: MavCmd = MavCmd::MAV_CMD_DO_MOTOR_TEST;
const STOP: [f32; 7] = [1.0, 0.0, 0.0, 0.0, 1.0, 1.0, 0.0];
const MIN: u16 = 1000;
const STARTING: &str = "starting motor test";
const FINISHED: &str = "finished motor test";
const FORCE_REBOOT: f32 = 20_190_226.0;

fn command(command: MavCmd, params: [f32; 7]) -> MavMessage {
    let [param1, param2, param3, param4, param5, param6, param7] = params;
    MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
        param1,
        param2,
        param3,
        param4,
        param5,
        param6,
        param7,
        command,
        target_system: 1,
        target_component: 1,
        ..COMMAND_LONG_DATA::DEFAULT
    })
}

fn motor_test(params: [f32; 7]) -> MavMessage {
    command(TEST, params)
}

/// Il finto del banco con SERVO_OUTPUT_RAW chiesto a 50 Hz, arrivato almeno una
/// volta.
fn bare_with(params: Vec<(String, f32)>) -> Bare {
    let bare = Bare::with_params(params);
    bare.send(command(
        MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL,
        [36.0, 20_000.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    ));
    assert!(bare.wait_message("SERVO_OUTPUT_RAW", LONG_WAIT));
    bare
}

fn bare() -> Bare {
    bare_with(bench_params())
}

/// I parametri del banco con quelli RC che non passano il controllo.
fn bad_rc() -> Vec<(String, f32)> {
    let mut params = bench_params();
    for (name, value) in &mut params {
        if name == "RC3_MIN" {
            *value = 1350.0;
        }
    }
    params
}

fn outputs(o: &SERVO_OUTPUT_RAW_DATA) -> [u16; 4] {
    [o.servo1_raw, o.servo2_raw, o.servo3_raw, o.servo4_raw]
}

fn text(m: &MavMessage) -> Option<String> {
    match m {
        MavMessage::STATUSTEXT(t) => Some(t.text.to_str().unwrap_or("").to_string()),
        _ => None,
    }
}

fn armed(m: &MavMessage) -> Option<bool> {
    match m {
        MavMessage::HEARTBEAT(h) => Some(
            h.base_mode
                .contains(MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED),
        ),
        _ => None,
    }
}

fn ack(m: &MavMessage, command: MavCmd) -> Option<MavResult> {
    match m {
        MavMessage::COMMAND_ACK(a) if a.command == command => Some(a.result),
        _ => None,
    }
}

/// I messaggi fino al primo per cui `stop` è vero (compreso), al più per
/// `timeout`; `None` se non arriva.
fn until(
    bare: &Bare,
    timeout: Duration,
    stop: impl Fn(&MavMessage) -> bool,
) -> Option<Vec<MavMessage>> {
    let deadline = Instant::now() + timeout;
    let mut seen = Vec::new();
    while let Some(m) = bare.next(deadline) {
        let done = stop(&m);
        seen.push(m);
        if done {
            return Some(seen);
        }
    }
    None
}

/// Le uscite 1-4 di ogni SERVO_OUTPUT_RAW fra `messages`.
fn servo(messages: &[MavMessage]) -> Vec<[u16; 4]> {
    messages
        .iter()
        .filter_map(|m| match m {
            MavMessage::SERVO_OUTPUT_RAW(o) => Some(outputs(o)),
            _ => None,
        })
        .collect()
}

/// Il primo SERVO_OUTPUT_RAW con le uscite 1-4 che soddisfano `ok`.
fn servo_until(bare: &Bare, what: &str, ok: impl Fn([u16; 4]) -> bool) -> Vec<MavMessage> {
    until(
        bare,
        LONG_WAIT,
        |m| matches!(m, MavMessage::SERVO_OUTPUT_RAW(o) if ok(outputs(o))),
    )
    .unwrap_or_else(|| panic!("uscite mai viste: {what}"))
}

/// I testi della prova motori: senza i «PreArm: » periodici.
fn texts(messages: &[MavMessage]) -> Vec<String> {
    messages
        .iter()
        .filter_map(text)
        .filter(|t| !t.starts_with("PreArm: "))
        .collect()
}

fn acks(messages: &[MavMessage], command: MavCmd) -> Vec<MavResult> {
    messages.iter().filter_map(|m| ack(m, command)).collect()
}

/// Aspetta che `cond` valga sul finto, con l'istante in cui lo vede.
fn wait_fake(timeout: Duration, cond: impl Fn() -> bool) -> Option<Instant> {
    let deadline = Instant::now() + timeout;
    while Instant::now() < deadline {
        if cond() {
            return Some(Instant::now());
        }
        std::thread::sleep(Duration::from_millis(2));
    }
    None
}

#[test]
fn sim_sequence_raises_outputs_1_4_2_3() {
    let bare = bare();
    let sent = Instant::now();
    bare.send(motor_test([1.0, 0.0, 10.0, 1.0, 4.0, 1.0, 0.0]));
    let seen = until(&bare, Duration::from_secs(6) + LONG_WAIT, |m| {
        text(m).as_deref() == Some(FINISHED)
    })
    .expect("la sequenza non finisce");
    let finished = Instant::now();
    assert_eq!(acks(&seen, TEST), [MavResult::MAV_RESULT_ACCEPTED]);
    assert_eq!(texts(&seen), [STARTING, FINISHED]);
    // L'ordine in cui le uscite salgono a 1100, una alla volta.
    let mut order: Vec<usize> = Vec::new();
    for o in servo(&seen) {
        let up: Vec<usize> = (0..4).filter(|&i| o[i] != MIN).collect();
        assert!(up.len() <= 1, "due uscite insieme: {o:?}");
        if let Some(&i) = up.first() {
            assert_eq!(o[i], 1100);
            if order.last() != Some(&(i + 1)) {
                order.push(i + 1);
            }
        }
    }
    assert_eq!(order, [1, 4, 2, 3]);
    // Mai più veloce della scheda (5,5 · T), e finita entro mezzo secondo.
    let took = finished - sent;
    assert!(took >= Duration::from_millis(5500), "{took:?}");
    assert!(took <= Duration::from_millis(6000), "{took:?}");
}

#[test]
fn sim_pwm_commands_keep_other_outputs() {
    let bare = bare();
    // Uno per lettera, ognuno quando il precedente si vede in uscita: le
    // altre uscite tengono l'ultimo valore.
    for (seq, out) in [(1.0, 0), (2.0, 3), (3.0, 1), (4.0, 2)] {
        bare.send(motor_test([seq, 1.0, 2000.0, 2.0, 1.0, 1.0, 0.0]));
        servo_until(&bare, "la lettera al massimo", |o| o[out] == 2000);
    }
    servo_until(&bare, "le quattro uscite al massimo", |o| o == [2000; 4]);
    bare.send(motor_test(STOP));
    servo_until(&bare, "le uscite al minimo", |o| o == [MIN; 4]);
}

#[test]
fn sim_four_bunched_commands_raise_only_the_last_letter() {
    let bare = bare();
    // Di fila, come li manda il worker per `EscMax`: la scheda li tratta nello
    // stesso giro e scrive solo D (OUT3).
    for seq in [1.0, 2.0, 3.0, 4.0] {
        bare.send(motor_test([seq, 1.0, 2000.0, 2.0, 1.0, 1.0, 0.0]));
    }
    servo_until(&bare, "D al massimo", |o| o[2] == 2000);
    let seen = bare.received(Duration::from_millis(500));
    let servo = servo(&seen);
    assert!(!servo.is_empty());
    assert!(
        servo.iter().all(|o| *o == [MIN, MIN, 2000, MIN]),
        "{servo:?}"
    );
}

#[test]
fn sim_stop_disarms_at_once() {
    let bare = bare();
    bare.send(motor_test([1.0, 0.0, 10.0, 10.0, 1.0, 1.0, 0.0]));
    until(&bare, LONG_WAIT, |m| armed(m) == Some(true)).expect("mai armata");
    servo_until(&bare, "A al 10 %", |o| o[0] == 1100);
    let sent = Instant::now();
    bare.send(motor_test(STOP));
    let seen = until(&bare, LONG_WAIT, |m| text(m).as_deref() == Some(FINISHED))
        .expect("nessun «finished motor test»");
    // Subito: il giro dopo, non al timeout di 10 s.
    assert!(sent.elapsed() < Duration::from_secs(1));
    assert_eq!(acks(&seen, TEST), [MavResult::MAV_RESULT_ACCEPTED]);
    until(&bare, LONG_WAIT, |m| armed(m) == Some(false)).expect("mai disarmata");
    servo_until(&bare, "uscite da disarmata", |o| o == [MIN; 4]);
}

#[test]
fn sim_stop_without_test_moves_nothing() {
    // Parametri RC che non passano: FAILED, niente armato.
    let refusing = bare_with(bad_rc());
    refusing.send(motor_test(STOP));
    let seen = until(&refusing, LONG_WAIT, |m| ack(m, TEST).is_some()).expect("nessun ACK");
    assert_eq!(acks(&seen, TEST), [MavResult::MAV_RESULT_FAILED]);
    assert_eq!(texts(&seen), ["Motor Test: RC not calibrated"]);
    let after = refusing.received(Duration::from_millis(1500));
    assert!(after.iter().all(|m| armed(m) != Some(true)));
    assert!(servo(&after).iter().all(|o| *o == [MIN; 4]));
    assert!(texts(&after).is_empty());

    // Buoni: una prova di durata zero, che non muove niente.
    let bare = bare();
    bare.send(motor_test(STOP));
    let seen = until(&bare, LONG_WAIT, |m| text(m).as_deref() == Some(FINISHED))
        .expect("nessun «finished motor test»");
    assert_eq!(acks(&seen, TEST), [MavResult::MAV_RESULT_ACCEPTED]);
    assert_eq!(texts(&seen), [STARTING, FINISHED]);
    let after = bare.received(Duration::from_millis(500));
    assert!(servo(&seen)
        .iter()
        .chain(servo(&after).iter())
        .all(|o| *o == [MIN; 4]));
}

#[test]
fn sim_percent_refused_with_bad_rc_params() {
    let bare = bare_with(bad_rc());
    bare.send(motor_test([1.0, 0.0, 10.0, 2.0, 1.0, 1.0, 0.0]));
    let seen = until(&bare, LONG_WAIT, |m| ack(m, TEST).is_some()).expect("nessun ACK");
    assert_eq!(acks(&seen, TEST), [MavResult::MAV_RESULT_FAILED]);
    assert_eq!(texts(&seen), ["Motor Test: RC not calibrated"]);
    // Il PWM non guarda i parametri RC.
    bare.send(motor_test([1.0, 1.0, 1100.0, 2.0, 1.0, 1.0, 0.0]));
    let seen = until(&bare, LONG_WAIT, |m| ack(m, TEST).is_some()).expect("nessun ACK");
    assert_eq!(acks(&seen, TEST), [MavResult::MAV_RESULT_ACCEPTED]);
    assert_eq!(texts(&seen), [STARTING]);
    servo_until(&bare, "A a 1100", |o| o[0] == 1100);
}

#[test]
fn sim_disarm_does_not_stop_a_test() {
    let bare = bare();
    bare.send(motor_test([1.0, 1.0, 1100.0, 3.0, 1.0, 1.0, 0.0]));
    servo_until(&bare, "A a 1100", |o| o[0] == 1100);
    let disarm = MavCmd::MAV_CMD_COMPONENT_ARM_DISARM;
    bare.send(command(disarm, [0.0; 7]));
    let seen = until(&bare, LONG_WAIT, |m| ack(m, disarm).is_some()).expect("nessun ACK");
    assert_eq!(acks(&seen, disarm), [MavResult::MAV_RESULT_ACCEPTED]);
    // Il motore continua fino al suo timeout.
    let after = bare.received(Duration::from_millis(500));
    assert!(!texts(&after).contains(&FINISHED.to_string()));
    assert!(servo(&after).iter().all(|o| o[0] == 1100), "{after:?}");
    assert!(bare.vehicle.motor_test_active());
    until(&bare, LONG_WAIT, |m| text(m).as_deref() == Some(FINISHED)).expect("mai finita");
}

#[test]
fn sim_link_loss_does_not_stop_a_test() {
    let bare = bare();
    let fake = &bare.vehicle;
    bare.send(motor_test([1.0, 1.0, 1100.0, 2.0, 1.0, 1.0, 0.0]));
    servo_until(&bare, "A a 1100", |o| o[0] == 1100);
    let dropped = Instant::now();
    fake.drop_link(LONG_WAIT);
    // La scheda va avanti da sola e chiude al suo timeout, 2 s dal comando.
    assert!(fake.motor_test_active());
    assert_eq!(fake.esc_outputs()[0], 1100);
    let ended = wait_fake(LONG_WAIT, || !fake.motor_test_active()).expect("la prova non finisce");
    assert!(
        ended - dropped >= Duration::from_millis(1000),
        "{:?}",
        ended - dropped
    );
    assert!(
        wait_fake(LONG_WAIT, || fake.esc_outputs()[..4] == [MIN; 4]).is_some(),
        "{:?}",
        fake.esc_outputs()
    );
    fake.end_pause();
}

#[test]
fn sim_reboot_mid_test_needs_the_force_and_the_pca9685_may_keep_the_pulse() {
    for keep in [false, true] {
        let bare = bare();
        let fake = &bare.vehicle;
        fake.keep_outputs_on_reboot(keep);
        bare.send(motor_test([1.0, 1.0, 1100.0, 2.0, 1.0, 1.0, 0.0]));
        servo_until(&bare, "A a 1100", |o| o[0] == 1100);
        // Armata dalla prova: il riavvio vuole la forza.
        let reboot = MavCmd::MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN;
        bare.send(command(reboot, [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]));
        let seen = until(&bare, LONG_WAIT, |m| ack(m, reboot).is_some()).expect("nessun ACK");
        assert_eq!(acks(&seen, reboot), [MavResult::MAV_RESULT_FAILED]);
        bare.send(command(
            reboot,
            [1.0, 0.0, 0.0, 0.0, 0.0, FORCE_REBOOT, 0.0],
        ));
        let seen = until(&bare, LONG_WAIT, |m| ack(m, reboot).is_some()).expect("nessun ACK");
        assert_eq!(acks(&seen, reboot), [MavResult::MAV_RESULT_ACCEPTED]);
        assert!(
            wait_fake(LONG_WAIT, || !fake.motor_test_active()).is_some(),
            "la prova resta dopo il riavvio"
        );
        let during = if keep { 1100 } else { 0 };
        assert!(fake.paused());
        assert_eq!(fake.esc_outputs()[0], during, "PCA9685 che tiene: {keep}");
        fake.end_pause();
        assert!(
            wait_fake(LONG_WAIT, || fake.esc_outputs()[..4] == [MIN; 4]).is_some(),
            "{:?}",
            fake.esc_outputs()
        );
        until(&bare, LONG_WAIT, |m| armed(m) == Some(false)).expect("non torna");
    }
}

/// Come master la scheda non esce dal ciclo bloccante (`set_esc_blind(None)`):
/// cieca dopo il massimo e il minimo, finché il test non la spegne.
#[test]
fn sim_esc_calibration_3_blinds_the_board_until_it_is_switched_off() {
    let bare = bare();
    let fake = &bare.vehicle;
    fake.set_esc_blind(None);
    bare.send(MavMessage::PARAM_SET(PARAM_SET_DATA {
        param_value: 3.0,
        target_system: 1,
        target_component: 1,
        param_id: CharArray::from("ESC_CALIBRATION"),
        param_type: MavParamType::MAV_PARAM_TYPE_INT8,
    }));
    assert!(bare.wait_message("PARAM_VALUE", LONG_WAIT));
    let reboot = MavCmd::MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN;
    bare.send(command(reboot, [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]));
    let seen = until(&bare, LONG_WAIT, |m| ack(m, reboot).is_some()).expect("nessun ACK");
    let acked = Instant::now();
    assert_eq!(acks(&seen, reboot), [MavResult::MAV_RESULT_ACCEPTED]);
    // Agli ESC: il massimo dopo l'avvio e l'attesa della radio, poi il minimo.
    let max =
        wait_fake(LONG_WAIT, || fake.esc_outputs()[..4] == [2000; 4]).expect("mai al massimo");
    assert!(max - acked >= REBOOT_PAUSE + ESC_RADIO_WAIT - Duration::from_millis(100));
    let min = wait_fake(ESC_AUTO_MAX + LONG_WAIT, || {
        fake.esc_outputs()[..4] == [MIN; 4]
    })
    .expect("mai al minimo");
    assert!(min - max >= ESC_AUTO_MAX - Duration::from_millis(100));
    // Ancora cieca oltre il minimo: niente arriva, la scheda non torna da sola.
    assert!(bare.next(Instant::now() + Duration::from_secs(1)).is_none());
    assert!(fake.paused());
    // Lo spegnimento: la prima cosa che arriva è l'heartbeat.
    fake.end_pause();
    let first = bare
        .next(Instant::now() + LONG_WAIT)
        .expect("la scheda non torna");
    assert!(armed(&first).is_some(), "{first:?}");
    // Il parametro è tornato a 0.
    bare.send(MavMessage::PARAM_REQUEST_READ(
        mavlink::dialects::ardupilotmega::PARAM_REQUEST_READ_DATA {
            param_index: -1,
            target_system: 1,
            target_component: 1,
            param_id: CharArray::from("ESC_CALIBRATION"),
        },
    ));
    let value = until(&bare, LONG_WAIT, |m| {
        matches!(m, MavMessage::PARAM_VALUE(_))
    })
    .and_then(|seen| seen.into_iter().last())
    .expect("nessun PARAM_VALUE");
    assert!(
        matches!(&value, MavMessage::PARAM_VALUE(v) if v.param_value == 0.0),
        "{value:?}"
    );
}
