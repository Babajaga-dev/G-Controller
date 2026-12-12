//! Il lato del pilota nel veicolo finto (il modello di ArduCopter nel ciclo),
//! visto da un ricevitore nudo (`Bare`, sysid 255, la GCS della scheda):
//! MANUAL_CONTROL, l'eco nei canali RC, il failsafe radio, la home, i comandi
//! e i testi di rifiuto.
//!
//! Le regole della scheda le provano i test del modello con istanti virtuali
//! (`sim::copter::tests`); qui solo il collegamento, con qualunque carico:
//! ogni attesa è di una condizione, con una scadenza generosa (`LONG_WAIT`).
//! Le due prove con un limite di tempo verso l'alto (l'eco, il failsafe)
//! non dicono niente se il carico le ha rallentate, e si ripetono (vedi
//! `until_valid`); il limite verso il basso vale sempre. Un cambio fatto dal
//! modello si vede nell'heartbeat al suo turno, come sulla scheda (1 Hz): i
//! limiti contano un periodo dell'heartbeat, che le prove accorciano.
//! Nessuna asserzione mentre un flusso gira (vedi `streaming`).

use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::thread;
use std::time::{Duration, Instant};

use mavlink::dialects::ardupilotmega::{
    GpsFixType, MavCmd, MavMessage, MavModeFlag, MavParamType, MavResult, MavSeverity, MavState,
    COMMAND_LONG_DATA, HEARTBEAT_DATA, MANUAL_CONTROL_DATA, PARAM_SET_DATA,
};
use mavlink::Message;

mod common;
use common::bare::Bare;
use common::{until_valid, HELD_PAUSE, LONG_WAIT};
use gc_core::sim::{
    bench_params, simulator_board, CopterView, FakeVehicle, SimBoard, SimMemory, OVERRIDES_CLEARED,
};

/// Il sistema MAVLink del finto, il `target` giusto di MANUAL_CONTROL.
const VEHICLE: u8 = 1;
/// Dal fix 3D all'EKF che lo usa e fissa la home (`calcGpsGoodToAlign`, vedi
/// `sim::flight`): 10 s.
const GPS_ALIGN: Duration = Duration::from_secs(10);
/// Il periodo del flusso del joypad: 50 Hz.
const STREAM_PERIOD: Duration = Duration::from_millis(20);
/// L'eco di un MANUAL_CONTROL nei canali deve arrivare entro questo tempo.
const ECHO_WITHIN: Duration = Duration::from_millis(500);
/// `RC_FS_TIMEOUT` di fabbrica: il failsafe radio non scatta prima.
const RC_FS_TIMEOUT: Duration = Duration::from_secs(1);
/// Il giro del finto con un'ora del modello che può scadere (`PILOT_TICK`).
const PILOT_TICK: Duration = Duration::from_millis(100);
/// L'heartbeat della prova del failsafe: più corto del secondo della scheda,
/// perché la prova non duri. Un cambio fatto dal modello (il failsafe) si vede
/// al prossimo heartbeat, come sulla scheda.
const FAST_HEARTBEAT: Duration = Duration::from_millis(200);
/// Il margine per i giri del finto e la ricezione.
const MARGIN: Duration = Duration::from_millis(200);
/// Il failsafe radio deve vedersi nell'heartbeat entro questo tempo
/// dall'ultimo pacchetto: `RC_FS_TIMEOUT`, il giro del finto, un periodo
/// dell'heartbeat e il margine.
const FAILSAFE_WITHIN: Duration = Duration::from_millis(
    (RC_FS_TIMEOUT.as_millis()
        + PILOT_TICK.as_millis()
        + FAST_HEARTBEAT.as_millis()
        + MARGIN.as_millis()) as u64,
);
/// Il sysid di una seconda GCS, che la scheda non ascolta (`MAV_GCS_SYSID` 255).
const OTHER_GCS: u8 = 254;
const STABILIZE: u32 = 0;
const ALT_HOLD: u32 = 2;
const LOITER: u32 = 5;
const RTL: u32 = 6;

fn manual(y: i16, z: i16, target: u8) -> MavMessage {
    MavMessage::MANUAL_CONTROL(MANUAL_CONTROL_DATA {
        y,
        z,
        target,
        ..MANUAL_CONTROL_DATA::DEFAULT
    })
}

/// Le levette al centro e il gas a metà.
fn neutral() -> MavMessage {
    manual(0, 500, VEHICLE)
}

fn command(command: MavCmd, param1: f32, param2: f32) -> MavMessage {
    MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
        param1,
        param2,
        command,
        target_system: VEHICLE,
        target_component: 1,
        ..COMMAND_LONG_DATA::DEFAULT
    })
}

fn interval(id: f32, interval_us: f32) -> MavMessage {
    command(MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL, id, interval_us)
}

/// DO_SET_MODE con il flag del modo personalizzato.
fn set_mode(mode: u32) -> MavMessage {
    command(MavCmd::MAV_CMD_DO_SET_MODE, 1.0, mode as f32)
}

/// Un segno: la richiesta di AUTOPILOT_VERSION. Il finto tratta i messaggi
/// nell'ordine di arrivo: quando risponde ha già trattato quelli prima.
fn marker() -> MavMessage {
    command(MavCmd::MAV_CMD_REQUEST_MESSAGE, 148.0, 0.0)
}

fn is_marker_reply(m: &MavMessage) -> Option<()> {
    matches!(m, MavMessage::AUTOPILOT_VERSION(_)).then_some(())
}

fn text(m: &MavMessage) -> Option<String> {
    match m {
        MavMessage::STATUSTEXT(t) => {
            let len = t.text.iter().position(|&b| b == 0).unwrap_or(t.text.len());
            Some(String::from_utf8_lossy(&t.text[..len]).into_owned())
        }
        _ => None,
    }
}

fn ack(m: &MavMessage, cmd: MavCmd) -> Option<MavResult> {
    match m {
        MavMessage::COMMAND_ACK(a) if a.command == cmd => Some(a.result),
        _ => None,
    }
}

/// Un testo del failsafe radio: «Radio Failsafe» o una sua variante
/// («Radio Failsafe - Disarming», …), mai «Radio Failsafe Cleared».
fn is_radio_failsafe(t: &str) -> bool {
    t == "Radio Failsafe" || t.starts_with("Radio Failsafe - ")
}

/// Riceve fino al primo messaggio per cui `f` dà un valore, entro
/// `LONG_WAIT`; restituisce quel valore e i messaggi arrivati prima.
fn until<T>(b: &Bare, f: impl Fn(&MavMessage) -> Option<T>) -> (T, Vec<MavMessage>) {
    until_within(b, LONG_WAIT, f)
}

/// Come `until`, entro `wait`.
fn until_within<T>(
    b: &Bare,
    wait: Duration,
    f: impl Fn(&MavMessage) -> Option<T>,
) -> (T, Vec<MavMessage>) {
    let deadline = Instant::now() + wait;
    let mut before = Vec::new();
    while let Some(m) = b.next(deadline) {
        if let Some(v) = f(&m) {
            return (v, before);
        }
        before.push(m);
    }
    let names: Vec<&str> = before.iter().map(|m| m.message_name()).collect();
    panic!("messaggio atteso non arrivato; arrivati: {names:?}");
}

/// Aspetta, entro `LONG_WAIT`, che `cond` sia vera.
fn wait_until(cond: impl Fn() -> bool) -> bool {
    let deadline = Instant::now() + LONG_WAIT;
    while !cond() {
        if Instant::now() >= deadline {
            return false;
        }
        thread::sleep(Duration::from_millis(5));
    }
    true
}

/// Manda `m` al passo del joypad (50 Hz) mentre gira `during`, poi ferma il
/// flusso e aspetta che il finto l'abbia ricevuto tutto: dopo, l'ultimo di
/// `manual_controls` è l'ultimo mandato. `during` non deve andare in panico
/// (niente `assert`): il flusso resterebbe acceso e il test non finirebbe.
fn streaming<R>(b: &Bare, m: MavMessage, during: impl FnOnce() -> R) -> R {
    let before = b.vehicle.manual_count();
    let sent = AtomicU64::new(0);
    let stop = AtomicBool::new(false);
    let result = thread::scope(|scope| {
        let stream = scope.spawn(|| {
            while !stop.load(Ordering::Relaxed) {
                b.send(m.clone());
                sent.fetch_add(1, Ordering::Relaxed);
                // Il passo del joypad, non un'attesa di una condizione.
                thread::sleep(STREAM_PERIOD);
            }
        });
        let result = during();
        stop.store(true, Ordering::Relaxed);
        stream.join().expect("il flusso");
        result
    });
    let total = before + sent.load(Ordering::Relaxed);
    assert!(
        wait_until(|| b.vehicle.manual_count() == total),
        "arrivati {} su {total}",
        b.vehicle.manual_count()
    );
    result
}

/// `chancount` e i canali 1-4 di RC_CHANNELS.
fn rc_channels(m: &MavMessage) -> Option<(u8, [u16; 4])> {
    match m {
        MavMessage::RC_CHANNELS(r) => Some((
            r.chancount,
            [r.chan1_raw, r.chan2_raw, r.chan3_raw, r.chan4_raw],
        )),
        _ => None,
    }
}

#[test]
fn radio_failsafe_matcher() {
    assert!(is_radio_failsafe("Radio Failsafe"));
    assert!(is_radio_failsafe("Radio Failsafe - Disarming"));
    assert!(is_radio_failsafe("Radio Failsafe - Continuing Landing"));
    assert!(!is_radio_failsafe("Radio Failsafe Cleared"));
    assert!(!is_radio_failsafe("GCS Failsafe"));
}

#[test]
fn manual_control_log_is_bounded() {
    let b = Bare::start();
    // A gruppi di 100, ognuno arrivato prima del successivo: niente si perde
    // nel buffer del socket, con qualunque carico.
    for group in 0..20u16 {
        for i in 0..100u16 {
            b.send(MavMessage::MANUAL_CONTROL(MANUAL_CONTROL_DATA {
                buttons: group * 100 + i,
                target: VEHICLE,
                z: 500,
                ..MANUAL_CONTROL_DATA::DEFAULT
            }));
        }
        let sent = u64::from(group + 1) * 100;
        assert!(
            wait_until(|| b.vehicle.manual_count() >= sent),
            "arrivati {} su {sent}",
            b.vehicle.manual_count()
        );
    }
    assert_eq!(b.vehicle.manual_count(), 2000);
    let kept = b.vehicle.manual_controls();
    assert_eq!(kept.len(), 512);
    // Gli ultimi, in ordine di arrivo.
    let buttons: Vec<u16> = kept.iter().map(|(_, m)| m.buttons).collect();
    assert_eq!(buttons, (1488..2000).collect::<Vec<u16>>());
    assert!(kept.windows(2).all(|w| w[0].0 <= w[1].0));
    assert!(!b
        .vehicle
        .received()
        .iter()
        .any(|m| matches!(m, MavMessage::MANUAL_CONTROL(_))));
    b.vehicle.stop();
}

#[test]
fn echo_follows_manual_control() {
    until_valid(echo);
}

/// Una prova di `echo_follows_manual_control`; `Err` se il carico ha
/// rallentato l'eco oltre `ECHO_WITHIN`.
fn echo() -> Result<(), String> {
    let b = Bare::start();
    b.send(interval(65.0, 20_000.0));
    // Prima del primo override nessun canale.
    let (first, _) = until(&b, rc_channels);
    assert_eq!(first, (0, [0; 4]));
    // Un MANUAL_CONTROL per un altro sistema, o da una GCS che non è la sua,
    // non è un override (fatto 12).
    b.send(manual(-1000, 500, VEHICLE + 1));
    b.send_from(OTHER_GCS, manual(-1000, 500, VEHICLE));
    b.send(marker());
    until(&b, is_marker_reply);
    assert_eq!(b.vehicle.manual_count(), 2);
    assert!(!b.vehicle.copter().rc_seen);
    let (after, _) = until(&b, rc_channels);
    assert_eq!(after, (0, [0; 4]), "eco di un MANUAL_CONTROL non suo");

    let sent = Instant::now();
    b.send(manual(1000, 500, VEHICLE));
    let (echo, _) = until(&b, |m| {
        rc_channels(m).filter(|(count, ch)| *count == 4 && ch[0] == 1900)
    });
    let seen = sent.elapsed();
    assert_eq!(echo, (4, [1900, 1500, 1500, 1500]));
    b.vehicle.stop();
    if seen > ECHO_WITHIN {
        return Err(format!("eco vista dopo {seen:?}"));
    }
    Ok(())
}

#[test]
fn radio_failsafe_when_the_stream_stops() {
    until_valid(radio_failsafe);
}

/// Una prova di `radio_failsafe_when_the_stream_stops`; `Err` se il carico ha
/// fermato il flusso prima della fine (un failsafe chiuso dal flusso che
/// riprende, o l'armamento perso) o ha rallentato il failsafe oltre
/// `FAILSAFE_WITHIN`.
fn radio_failsafe() -> Result<(), String> {
    // Con il fix 3D e l'EKF allineato l'azione del failsafe (FS_THR_ENABLE 1) è RTL.
    let b = Bare::with_setup(Vec::new(), |v| {
        v.start_aligned();
        v.set_gps_fix(3);
        v.set_heartbeat_period(FAST_HEARTBEAT);
    });
    // Niente `assert` mentre il flusso gira: un panico lo lascerebbe acceso.
    let (overridden, flowing, in_flight) = streaming(&b, neutral(), || {
        if !wait_until(|| b.vehicle.copter().rc_seen) {
            return (false, false, b.vehicle.copter());
        }
        b.vehicle.set_mode(ALT_HOLD);
        b.vehicle.set_armed(true);
        b.vehicle.set_flying(true);
        // Un po' di flusso in volo, contato in pacchetti arrivati.
        let at_arming = b.vehicle.manual_count();
        let flowing = wait_until(|| b.vehicle.manual_count() >= at_arming + 10);
        (true, flowing, b.vehicle.copter())
    });
    assert!(overridden, "nessun override");
    assert!(flowing, "il flusso in volo non arriva");
    // Un flusso fermo per più di RC_FS_TIMEOUT prima della fine fa scattare il
    // failsafe prima: niente armamento o un altro modo.
    let c = in_flight;
    if !(c.armed && c.flying && c.mode == ALT_HOLD && !c.radio_failsafe) {
        return Err(format!("flusso fermato dal carico prima della fine: {c:?}"));
    }
    let (last, _) = *b.vehicle.manual_controls().last().expect("il flusso");

    // Fino al primo heartbeat del failsafe, poi fino a un segno: tutti i testi
    // mandati fin lì.
    let (beat, mut messages) = until(&b, |m| match m {
        MavMessage::HEARTBEAT(h) if h.system_status == MavState::MAV_STATE_CRITICAL => {
            Some(h.clone())
        }
        _ => None,
    });
    let seen = last.elapsed();
    b.send(marker());
    messages.extend(until(&b, is_marker_reply).1);
    let texts: Vec<String> = messages.iter().filter_map(text).collect();
    // Un failsafe chiuso vuol dire un flusso fermo e ripreso: il primo
    // heartbeat CRITICAL non è quello della fine.
    if texts.iter().any(|t| t == "Radio Failsafe Cleared") {
        return Err(format!("flusso fermato dal carico: {texts:?}"));
    }
    // Uno solo, dopo l'ultimo pacchetto (uno dopo l'avrebbe chiuso). In volo
    // in AltHold: «Radio Failsafe», poi RTL.
    let failsafes: Vec<&String> = texts.iter().filter(|t| is_radio_failsafe(t)).collect();
    assert_eq!(failsafes, ["Radio Failsafe"], "{texts:?}");
    assert_eq!(beat.custom_mode, RTL);
    assert!(beat
        .base_mode
        .contains(MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED));
    // Non prima di RC_FS_TIMEOUT dall'ultimo pacchetto: l'heartbeat si vede,
    // al più, in ritardo.
    assert!(
        seen >= RC_FS_TIMEOUT,
        "failsafe {seen:?} dopo l'ultimo pacchetto"
    );
    assert!(b.vehicle.copter().radio_failsafe);
    b.vehicle.stop();
    if seen > FAILSAFE_WITHIN {
        return Err(format!("failsafe visto {seen:?} dopo l'ultimo pacchetto"));
    }
    Ok(())
}

/// Il `fix_type` di GPS_RAW_INT.
fn gps_fix(m: &MavMessage) -> Option<GpsFixType> {
    match m {
        MavMessage::GPS_RAW_INT(g) => Some(g.fix_type),
        _ => None,
    }
}

#[test]
fn home_position_streamed_with_fix() {
    // Una scheda che si accende senza GPS (il ricevitore pronto subito).
    let b = Bare::with_setup(Vec::new(), |v| {
        v.start_aligned();
        v.set_gps_fix(0);
    });
    b.send(interval(242.0, 100_000.0));
    b.send(interval(24.0, 100_000.0));
    let (fix, _) = until(&b, gps_fix);
    assert_eq!(fix, GpsFixType::GPS_FIX_TYPE_NO_GPS);
    // Senza home nessuna HOME_POSITION, in almeno 1 s di scheda dopo che le
    // richieste sono state trattate.
    let others = b.one_board_second();
    assert!(!others.contains("HOME_POSITION"), "{others:?}");
    assert!(!b.vehicle.copter().home);

    // Il primo fix 3D fa allineare l'EKF, che fissa la home, e la home va nel
    // flusso.
    b.vehicle.set_gps_fix(3);
    let (home, _) = until_within(&b, GPS_ALIGN + LONG_WAIT, |m| match m {
        MavMessage::HOME_POSITION(h) => Some(h.clone()),
        _ => None,
    });
    assert!(home.latitude != 0 && home.longitude != 0, "{home:?}");
    let (fix, _) = until(&b, gps_fix);
    assert_eq!(fix, GpsFixType::GPS_FIX_TYPE_3D_FIX);
    // Il fix che va via non toglie la home.
    b.vehicle.set_gps_fix(0);
    until(&b, |m| {
        (gps_fix(m) == Some(GpsFixType::GPS_FIX_TYPE_NO_GPS)).then_some(())
    });
    until(&b, |m| {
        matches!(m, MavMessage::HOME_POSITION(_)).then_some(())
    });
    assert!(b.vehicle.copter().home);
    b.vehicle.stop();
}

#[test]
fn mode_command_refused_without_gps() {
    // Senza GPS, e senza il failsafe radio: la scheda resta armata senza
    // flusso.
    let b = Bare::with_setup(vec![("FS_THR_ENABLE".to_string(), 0.0)], |v| {
        v.set_gps_fix(0)
    });
    // Da disarmata la scheda accetta ogni modo (`ignore_checks`).
    b.send(set_mode(LOITER));
    let (result, _) = until(&b, |m| ack(m, MavCmd::MAV_CMD_DO_SET_MODE));
    assert_eq!(result, MavResult::MAV_RESULT_ACCEPTED);
    assert_eq!(b.vehicle.copter().mode, LOITER);

    b.vehicle.set_mode(ALT_HOLD);
    b.vehicle.set_armed(true);
    assert!(b.vehicle.copter().armed);
    b.send(set_mode(LOITER));
    b.send(marker());
    let (_, replies) = until(&b, is_marker_reply);
    let results: Vec<MavResult> = replies
        .iter()
        .filter_map(|m| ack(m, MavCmd::MAV_CMD_DO_SET_MODE))
        .collect();
    assert_eq!(results, [MavResult::MAV_RESULT_FAILED], "un solo ACK");
    // Il motivo prima dell'ACK.
    let reason = replies.iter().position(|m| {
        text(m).as_deref() == Some("Mode change to Loiter failed: requires position")
    });
    let acked = replies
        .iter()
        .position(|m| ack(m, MavCmd::MAV_CMD_DO_SET_MODE).is_some());
    assert!(
        matches!((reason, acked), (Some(r), Some(a)) if r < a),
        "{replies:?}"
    );
    let c = b.vehicle.copter();
    assert!(c.armed && c.mode == ALT_HOLD, "{c:?}");
    b.vehicle.stop();
}

#[test]
fn arm_command_refusals_carry_the_arm_prefix() {
    // Senza flusso, con le calibrazioni del banco che mancano: ogni motivo con
    // «Arm: », gravità CRITICAL, poi l'ACK FAILED. «PreArm: » è solo dei testi
    // periodici, che senza flussi chiesti non partono.
    let b = Bare::start();
    b.send(command(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, 1.0, 0.0));
    let (result, before) = until(&b, |m| ack(m, MavCmd::MAV_CMD_COMPONENT_ARM_DISARM));
    assert_eq!(result, MavResult::MAV_RESULT_FAILED);
    let texts: Vec<String> = before.iter().filter_map(text).collect();
    assert_eq!(
        texts,
        [
            "Arm: RC not found",
            "Arm: 3D Accel calibration needed",
            "Arm: Compass not calibrated",
        ]
    );
    assert!(before.iter().all(|m| match m {
        MavMessage::STATUSTEXT(t) => t.severity == MavSeverity::MAV_SEVERITY_CRITICAL,
        _ => true,
    }));
    assert!(!b.vehicle.copter().armed);
    b.vehicle.stop();
}

/// I tre testi periodici del primo giro, dopo la prima richiesta di un
/// flusso. Gli altri testi (un failsafe) non contano.
fn first_prearm_texts(b: &Bare) -> Vec<String> {
    b.send(interval(30.0, 100_000.0));
    let prearm = |m: &MavMessage| text(m).filter(|t| t.starts_with("PreArm: "));
    (0..3).map(|_| until(b, prearm).0).collect()
}

#[test]
fn prearm_text_rc_not_found_until_first_override() {
    // Con FS_THR_ENABLE di fabbrica (1) e nessun override: «RC not found».
    let b = Bare::start();
    let texts = first_prearm_texts(&b);
    assert!(
        texts.iter().any(|t| t == "PreArm: RC not found"),
        "{texts:?}"
    );
    assert!(
        !texts.iter().any(|t| t == "PreArm: RC not calibrated"),
        "{texts:?}"
    );
    b.vehicle.stop();

    // Dopo il primo override torna la calibrazione della radio.
    let b = Bare::start();
    b.send(neutral());
    assert!(wait_until(|| b.vehicle.copter().rc_seen), "nessun override");
    let texts = first_prearm_texts(&b);
    assert!(
        texts.iter().any(|t| t == "PreArm: RC not calibrated"),
        "{texts:?}"
    );
    assert!(
        !texts.iter().any(|t| t == "PreArm: RC not found"),
        "{texts:?}"
    );
    b.vehicle.stop();

    // Con il failsafe radio spento la scheda non dice «RC not found».
    let mut params = bench_params();
    params.retain(|(n, _)| n != "FS_THR_ENABLE");
    params.push(("FS_THR_ENABLE".to_string(), 0.0));
    let b = Bare::with_params(params);
    let texts = first_prearm_texts(&b);
    assert!(
        texts.iter().any(|t| t == "PreArm: RC not calibrated"),
        "{texts:?}"
    );
    b.vehicle.stop();
}

/// Aspetta, entro `LONG_WAIT`, uno stato del modello per cui `cond` è vera, e
/// lo restituisce: la stessa lettura che ha soddisfatto la condizione.
fn copter_until(b: &Bare, cond: impl Fn(&CopterView) -> bool) -> Option<CopterView> {
    let deadline = Instant::now() + LONG_WAIT;
    loop {
        let c = b.vehicle.copter();
        if cond(&c) {
            return Some(c);
        }
        if Instant::now() >= deadline {
            return None;
        }
        thread::sleep(Duration::from_millis(5));
    }
}

#[test]
fn a_reboot_is_a_new_model_with_the_same_gps() {
    let b = Bare::with_setup(Vec::new(), FakeVehicle::start_aligned);
    b.vehicle.set_mode(ALT_HOLD);
    b.send(neutral());
    assert!(wait_until(|| b.vehicle.copter().rc_seen), "nessun override");
    assert_eq!(b.vehicle.copter().mode, ALT_HOLD);
    b.vehicle.pause_heartbeat(HELD_PAUSE);
    b.vehicle.end_pause();
    // Il riavvio vale anche se il ciclo vede la pausa solo dopo la sua fine.
    // Il GPS del banco resta, e con lui la home appena la scheda già allineata
    // si riaccende.
    let c = copter_until(&b, |c| c.mode == STABILIZE && c.home)
        .unwrap_or_else(|| panic!("nessun riavvio: {:?}", b.vehicle.copter()));
    assert!(!c.rc_seen && !c.armed, "{c:?}");
    assert_eq!(c.gps_fix, 3);
    b.vehicle.stop();
}

/// «RC overrides cleared by pilot input» con la sua gravità, se `m` è quel testo.
fn overrides_cleared(m: &MavMessage) -> Option<MavSeverity> {
    match m {
        MavMessage::STATUSTEXT(t) if text(m).as_deref() == Some(OVERRIDES_CLEARED) => {
            Some(t.severity)
        }
        _ => None,
    }
}

#[test]
fn rc_options_bit_14_without_receiver_drops_the_joypad_at_the_first_packet() {
    // Bit 14 di RC_OPTIONS (master 4.8.0-dev), nessuna ricevente: il valore grezzo dei
    // canali è 0, fuori dal centro, e la scheda spegne gli override al primo pacchetto.
    let b = Bare::with_setup(vec![("RC_OPTIONS".into(), 33.0 + 16384.0)], |_| {});
    b.send(interval(65.0, 20_000.0));
    b.send(manual(1000, 500, VEHICLE));
    let (severity, _) = until(&b, overrides_cleared);
    assert_eq!(severity, MavSeverity::MAV_SEVERITY_NOTICE);
    // Il primo pacchetto vale (eco), i prossimi si scartano.
    until(&b, |m| {
        rc_channels(m).filter(|(count, ch)| *count == 4 && ch[0] == 1900)
    });
    b.send(manual(-1000, 500, VEHICLE));
    b.send(marker());
    until(&b, is_marker_reply);
    let c = b.vehicle.copter();
    assert_eq!(c.channels[0], 1900);
    assert!(!c.gcs_overrides);
    // Il riavvio è un modello nuovo, con gli override accesi.
    b.vehicle.pause_heartbeat(HELD_PAUSE);
    b.vehicle.end_pause();
    assert!(
        copter_until(&b, |c| c.gcs_overrides).is_some(),
        "{:?}",
        b.vehicle.copter()
    );
    b.vehicle.stop();
}

#[test]
fn a_real_stick_with_rc_options_bit_14_drops_the_joypad() {
    // `move_rc_stick`, una radio con la ricevente: il bit 14 si accende dopo l'eco (una
    // PARAM_SET), la levetta lo fa valere prima del prossimo pacchetto.
    // RC_OVERRIDE_TIME −1: gli override restano attivi con qualunque carico.
    let b = Bare::with_setup(
        vec![
            ("RC_OPTIONS".into(), 33.0),
            ("RC_OVERRIDE_TIME".into(), -1.0),
            ("FS_GCS_ENABLE".into(), 0.0),
        ],
        |_| {},
    );
    b.send(interval(65.0, 20_000.0));
    b.send(manual(1000, 500, VEHICLE));
    until(&b, |m| {
        rc_channels(m).filter(|(count, ch)| *count == 4 && ch[0] == 1900)
    });
    // Senza il bit la levetta non cambia niente.
    b.vehicle.move_rc_stick();
    b.send(marker());
    until(&b, is_marker_reply);
    assert!(b.vehicle.copter().gcs_overrides);
    b.send(MavMessage::PARAM_SET(PARAM_SET_DATA {
        param_value: 33.0 + 16384.0,
        target_system: VEHICLE,
        target_component: 1,
        param_id: "RC_OPTIONS".into(),
        param_type: MavParamType::MAV_PARAM_TYPE_REAL32,
    }));
    until(&b, |m| match m {
        MavMessage::PARAM_VALUE(v) if v.param_id.to_str().ok() == Some("RC_OPTIONS") => Some(()),
        _ => None,
    });
    b.vehicle.move_rc_stick();
    let (severity, _) = until(&b, overrides_cleared);
    assert_eq!(severity, MavSeverity::MAV_SEVERITY_NOTICE);
    assert!(!b.vehicle.copter().gcs_overrides);
    // Da qui ogni MANUAL_CONTROL si scarta: i canali non lo seguono.
    b.send(manual(-1000, 500, VEHICLE));
    b.send(marker());
    until(&b, is_marker_reply);
    assert_eq!(b.vehicle.copter().channels[0], 1900);
    b.vehicle.stop();
}

/// Le levette al centro e il gas a zero: quello che vuole l'armamento in
/// Stabilize (gas manuale, `RC_OPTIONS` bit 5 di fabbrica).
fn armable() -> MavMessage {
    manual(0, 0, VEHICLE)
}

#[test]
fn arm_command_accepted_when_calibrated_and_streaming() {
    until_valid(arm_accepted);
}

/// Una prova di `arm_command_accepted_when_calibrated_and_streaming`; `Err` se
/// il carico ha fermato il flusso per più di `RC_FS_TIMEOUT` prima della fine
/// (l'armamento perso, o un failsafe chiuso dal flusso che riprende).
fn arm_accepted() -> Result<(), String> {
    // Le calibrazioni fatte: restano solo i controlli del modello, che il
    // flusso del joypad soddisfa. L'heartbeat corto: l'armamento (più di un
    // periodo, fino al failsafe a fine flusso) ne ha di sicuro uno.
    let b = Bare::with_setup(Vec::new(), |v| {
        v.set_calibrated(true);
        v.set_heartbeat_period(FAST_HEARTBEAT);
    });
    let (overridden, armed) = streaming(&b, armable(), || {
        if !wait_until(|| b.vehicle.copter().rc_seen) {
            return (false, None);
        }
        b.send(command(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, 1.0, 0.0));
        // L'armamento tiene finché il flusso continua: un po' di pacchetti
        // dopo l'ACK (meno del disarmo automatico di 10 s).
        let held = copter_until(&b, |c| c.armed).and_then(|_| {
            let at = b.vehicle.manual_count();
            wait_until(|| b.vehicle.manual_count() >= at + 10).then(|| b.vehicle.copter())
        });
        (true, held)
    });
    assert!(overridden, "nessun override");
    let held = match armed {
        Some(c) if c.armed => c,
        other => return Err(format!("armamento perso, flusso fermo: {other:?}")),
    };
    assert_eq!(held.mode, STABILIZE, "{held:?}");
    // ACK ACCEPTED, senza testi di rifiuto prima.
    let (result, mut messages) = until(&b, |m| ack(m, MavCmd::MAV_CMD_COMPONENT_ARM_DISARM));
    assert_eq!(result, MavResult::MAV_RESULT_ACCEPTED);
    let refusals: Vec<String> = messages
        .iter()
        .filter_map(text)
        .filter(|t| t.starts_with("Arm: "))
        .collect();
    assert!(refusals.is_empty(), "{refusals:?}");
    // L'heartbeat lo dice al suo turno.
    let armed_beat = until(&b, |m| match m {
        MavMessage::HEARTBEAT(h)
            if h.base_mode
                .contains(MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED) =>
        {
            Some(())
        }
        _ => None,
    });
    messages.extend(armed_beat.1);
    // Senza flusso, a terra: il failsafe radio disarma.
    let (fs, before) = until(&b, |m| text(m).filter(|t| is_radio_failsafe(t)));
    messages.extend(before);
    let texts: Vec<String> = messages.iter().filter_map(text).collect();
    if texts
        .iter()
        .any(|t| is_radio_failsafe(t) || t == "Radio Failsafe Cleared")
    {
        return Err(format!(
            "failsafe durante il flusso, per il carico: {texts:?}"
        ));
    }
    assert_eq!(fs, "Radio Failsafe - Disarming");
    assert!(copter_until(&b, |c| !c.armed).is_some());
    b.vehicle.stop();
    Ok(())
}

/// Il simulatore dell'app, avviato come lo avvia l'app (`FakeVehicle::try_simulator`,
/// senza `set_calibrated`), si arma in AltHold con il flusso del joypad: la radio
/// sta nei parametri `RCn_*`, e quelli della scheda configurata passano.
#[test]
fn the_app_simulator_arms_with_the_joypad_stream_in_alt_hold() {
    until_valid(|| {
        let b = Bare::with_vehicle(|listen| {
            FakeVehicle::try_simulator(listen, SimMemory::Off).expect("simulatore")
        });
        b.vehicle.set_heartbeat_period(FAST_HEARTBEAT);
        let (overridden, armed) = streaming(&b, neutral(), || {
            if !wait_until(|| b.vehicle.copter().rc_seen) {
                return (false, None);
            }
            b.vehicle.set_mode(ALT_HOLD);
            b.send(command(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, 1.0, 0.0));
            (true, copter_until(&b, |c| c.armed))
        });
        assert!(overridden, "nessun override");
        let (result, messages) = until(&b, |m| ack(m, MavCmd::MAV_CMD_COMPONENT_ARM_DISARM));
        let texts: Vec<String> = messages.iter().filter_map(text).collect();
        assert_eq!(result, MavResult::MAV_RESULT_ACCEPTED, "{texts:?}");
        assert!(
            !texts.iter().any(|t| t.contains("RC not calibrated")),
            "{texts:?}"
        );
        match armed {
            Some(c) if c.armed && c.mode == ALT_HOLD => {}
            other => return Err(format!("non armata: {other:?}")),
        }
        b.vehicle.stop();
        Ok(())
    });
}

/// Un file come quello che la 0.2.10 lasciava all'utente: la scheda configurata con
/// la radio di fabbrica sui canali 1-4, senza etichetta.
fn release_0_2_10_file() -> (std::path::PathBuf, std::path::PathBuf) {
    static N: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);
    let dir = std::env::temp_dir().join(format!(
        "gc-core-sim-radio-{}-{}",
        std::process::id(),
        N.fetch_add(1, Ordering::Relaxed)
    ));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("cartella");
    let mut params = simulator_board(SimBoard::Configured);
    for (name, value) in &mut params {
        if let Some(rest) = name.strip_prefix("RC") {
            let on_flight = ["1", "2", "3", "4"]
                .iter()
                .any(|c| rest.starts_with(&format!("{c}_")));
            match (on_flight, rest.split_once('_').map(|(_, w)| w)) {
                (true, Some("MIN")) => *value = 1100.0,
                (true, Some("MAX")) => *value = 1900.0,
                _ => {}
            }
        }
    }
    let file = dir.join("scheda.parm");
    let text =
        gc_core::params::file::write_param_file(params.iter().map(|(n, v)| (n.as_str(), *v)));
    std::fs::write(&file, text).expect("file");
    (dir, file)
}

/// Collega il joypad (flusso in AltHold) e prova ad armare: i testi arrivati e
/// se la scheda si è armata.
fn joypad_arms(b: &Bare) -> Result<(Vec<String>, bool), String> {
    let (overridden, armed) = streaming(b, neutral(), || {
        if !wait_until(|| b.vehicle.copter().rc_seen) {
            return (false, false);
        }
        b.vehicle.set_mode(ALT_HOLD);
        b.send(command(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, 1.0, 0.0));
        (true, copter_until(b, |c| c.armed).is_some())
    });
    if !overridden {
        return Err("nessun override".into());
    }
    let mut texts: Vec<String> = Vec::new();
    let until = Instant::now() + Duration::from_millis(300);
    while let Some(m) = b.next(until) {
        texts.extend(text(&m));
    }
    Ok((texts, armed))
}

/// La sequenza dell'utente con il file della 0.2.10: collegamento, joypad vivo,
/// armo; poi un riavvio della scheda finta; poi chiusura e riapertura sul file.
/// In nessun passo si dice «RC not calibrated», e la scheda si arma.
#[test]
fn the_app_simulator_on_a_0_2_10_file_arms_after_a_reboot_and_a_reopen() {
    let (dir, file) = release_0_2_10_file();
    let start = |file: &std::path::Path| {
        let file = file.to_path_buf();
        let b = Bare::with_vehicle(|listen| {
            FakeVehicle::try_simulator(listen, SimMemory::File(file)).expect("simulatore")
        });
        b.vehicle.set_heartbeat_period(FAST_HEARTBEAT);
        b
    };
    let check = |step: &str, got: Result<(Vec<String>, bool), String>| {
        let (texts, armed) = got.unwrap_or_else(|e| panic!("{step}: {e}"));
        assert!(
            !texts.iter().any(|t| t.contains("RC not calibrated")),
            "{step}: {texts:?}"
        );
        assert!(armed, "{step}: non armata, {texts:?}");
    };
    {
        let b = start(&file);
        check("primo collegamento", joypad_arms(&b));
        b.vehicle.set_armed(false);
        b.vehicle.reboot_board();
        b.vehicle.end_pause();
        // Il riavvio ha rifatto il modello: l'ingresso RC di prima non c'è più.
        assert!(wait_until(|| !b.vehicle.copter().rc_seen));
        check("dopo il riavvio", joypad_arms(&b));
        b.vehicle.stop();
    }
    let b = start(&file);
    check("dopo la riapertura", joypad_arms(&b));
    b.vehicle.stop();
    let _ = std::fs::remove_dir_all(dir);
}

/// Il registro di debug nasce solo con il simulatore dell'app (memoria su file),
/// non con altri veicoli finti.
#[test]
fn the_debug_log_exists_only_for_the_simulator_with_a_memory_file() {
    let (dir, file) = release_0_2_10_file();
    let log = dir.join(gc_core::sim::DEBUG_LOG_NAME);
    assert!(!log.exists());
    let b = Bare::with_vehicle(|listen| {
        FakeVehicle::try_simulator(listen, SimMemory::File(file.clone())).expect("simulatore")
    });
    assert!(b.vehicle.debug_log().is_some());
    assert!(log.exists());
    b.vehicle.stop();
    let other = Bare::start();
    assert!(other.vehicle.debug_log().is_none());
    other.vehicle.stop();
    let off = Bare::with_vehicle(|listen| {
        FakeVehicle::try_simulator(listen, SimMemory::Off).expect("simulatore")
    });
    assert!(off.vehicle.debug_log().is_none());
    off.vehicle.stop();
    let _ = std::fs::remove_dir_all(dir);
}

/// Due collegamenti di fila sulla stessa cartella: il registro del secondo riparte da
/// vuoto, con la sua intestazione e il suo stato iniziale, senza una riga del primo.
#[test]
fn the_second_simulator_starts_its_log_from_empty() {
    let (dir, file) = release_0_2_10_file();
    let start = || {
        let file = file.clone();
        Bare::with_vehicle(|listen| {
            FakeVehicle::try_simulator(listen, SimMemory::File(file)).expect("simulatore")
        })
    };
    let first = start();
    first
        .vehicle
        .debug_log()
        .expect("registro")
        .event("riga del primo collegamento");
    first.vehicle.stop();
    let second = start();
    assert!(wait_until(|| {
        std::fs::read_to_string(dir.join(gc_core::sim::DEBUG_LOG_NAME))
            .is_ok_and(|t| t.contains("stato iniziale"))
    }));
    second.vehicle.stop();
    let text = std::fs::read_to_string(dir.join(gc_core::sim::DEBUG_LOG_NAME)).expect("registro");
    assert!(!text.contains("riga del primo collegamento"), "{text}");
    assert!(
        text.lines()
            .next()
            .unwrap_or("")
            .contains("simulatore avviato"),
        "{text}"
    );
    let _ = std::fs::remove_dir_all(dir);
}

/// Una sequenza nota (collegamento, PARAM_SET, override, armo, Land, disarmo) lascia
/// nel registro le righe attese, in ordine; il flusso dei MANUAL_CONTROL no.
#[test]
fn the_debug_log_records_a_known_sequence_in_order() {
    let (dir, file) = release_0_2_10_file();
    let b = Bare::with_vehicle(|listen| {
        FakeVehicle::try_simulator(listen, SimMemory::File(file.clone())).expect("simulatore")
    });
    b.vehicle.set_heartbeat_period(FAST_HEARTBEAT);
    b.send(MavMessage::PARAM_SET(PARAM_SET_DATA {
        param_value: 4200.0,
        target_system: 1,
        target_component: 1,
        param_id: mavlink::types::CharArray::from("BATT_CAPACITY"),
        param_type: MavParamType::MAV_PARAM_TYPE_REAL32,
    }));
    let (overridden, armed) = streaming(&b, neutral(), || {
        if !wait_until(|| b.vehicle.copter().rc_seen) {
            return (false, false);
        }
        b.vehicle.set_mode(ALT_HOLD);
        b.send(command(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, 1.0, 0.0));
        (true, copter_until(&b, |c| c.armed).is_some())
    });
    assert!(overridden && armed);
    b.send(set_mode(9));
    assert!(wait_until(|| b.vehicle.copter().mode == 9));
    b.send(command(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, 0.0, 0.0));
    assert!(wait_until(|| !b.vehicle.copter().armed));
    // L'ultimo cambio arriva al registro dopo il giro che lo vede.
    b.send(marker());
    until(&b, is_marker_reply);
    b.vehicle.stop();
    let text = std::fs::read_to_string(dir.join(gc_core::sim::DEBUG_LOG_NAME)).expect("registro");
    let expected = [
        "simulatore avviato",
        "file della scheda: trovato, senza etichetta",
        "migrate_radio",
        "parametri di partenza: RC1 1000/2000/1500",
        "PARAM_SET BATT_CAPACITY: richiesto 4200, prima",
        "ingresso RC visto: true",
        "ARMATA dopo:",
        "comando ricevuto COMMAND_LONG MAV_CMD_DO_SET_MODE",
        "modo 2 -> 9",
        "DISARMATA dopo:",
    ];
    let mut at = 0;
    for want in expected {
        let found = text[at..].find(want);
        assert!(
            found.is_some(),
            "manca «{want}» dopo la posizione {at}, registro: {text}"
        );
        at += found.unwrap_or(0);
    }
    assert!(
        text.lines()
            .all(|l| l.len() > 18 && l.as_bytes()[2] == b':'),
        "{text}"
    );
    assert!(text.lines().count() < 60, "il flusso non si scrive: {text}");
    let _ = std::fs::remove_dir_all(dir);
}

/// La scheda nuova del simulatore (`SimBoard::New`) rifiuta ancora l'armamento
/// con «RC not calibrated»: la radio non è stata calibrata.
#[test]
fn the_new_simulator_board_still_refuses_to_arm_for_the_radio() {
    let b = Bare::with_setup(simulator_board(SimBoard::New), |_| {});
    b.vehicle.set_mode(ALT_HOLD);
    b.send(armable());
    b.send(command(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, 1.0, 0.0));
    let (result, messages) = until(&b, |m| ack(m, MavCmd::MAV_CMD_COMPONENT_ARM_DISARM));
    assert_ne!(result, MavResult::MAV_RESULT_ACCEPTED);
    let texts: Vec<String> = messages.iter().filter_map(text).collect();
    assert!(
        texts.iter().any(|t| t == "Arm: RC not calibrated"),
        "{texts:?}"
    );
    b.vehicle.stop();
}

#[test]
fn command_ack_lost_hook_loses_the_next_answers() {
    // Il failsafe radio spento: la prova guarda solo le risposte, con qualunque carico.
    let b = Bare::with_setup(vec![("FS_THR_ENABLE".into(), 0.0)], |v| {
        v.set_calibrated(true);
        v.set_command_ack_lost(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, 2);
    });
    let arm = || command(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, 1.0, 0.0);
    let answers = |messages: &[MavMessage]| -> Vec<MavResult> {
        messages
            .iter()
            .filter_map(|m| ack(m, MavCmd::MAV_CMD_COMPONENT_ARM_DISARM))
            .collect()
    };
    // Dentro il flusso niente asserzioni: si raccolgono i fatti.
    let (seen, first, armed, second, third, after_reboot) = streaming(&b, armable(), || {
        let seen = wait_until(|| b.vehicle.copter().rc_seen);
        b.send(arm());
        let first = up_to_marker(&b);
        let armed = copter_until(&b, |c| c.armed).is_some();
        b.send(arm());
        let second = up_to_marker(&b);
        b.send(arm());
        let third = up_to_marker(&b);
        // Un'altra perdita chiesta, poi un riavvio: il gancio non c'è più.
        b.vehicle
            .set_command_ack_lost(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, 1);
        b.vehicle.pause_heartbeat(HELD_PAUSE);
        b.vehicle.end_pause();
        let rebooted = copter_until(&b, |c| c.mode == STABILIZE && !c.armed && c.rc_seen);
        b.send(arm());
        let after_reboot = rebooted.and_then(|_| up_to_marker(&b));
        (seen, first, armed, second, third, after_reboot)
    });
    assert!(seen, "nessun override");
    assert_eq!(answers(&first.expect("segno")), [], "il primo ARM");
    assert!(armed, "il comando si esegue anche senza risposta");
    assert_eq!(answers(&second.expect("segno")), [], "il secondo ARM");
    assert_eq!(
        answers(&third.expect("segno")),
        [MavResult::MAV_RESULT_ACCEPTED],
        "il terzo ARM"
    );
    assert_eq!(
        answers(&after_reboot.expect("riavvio")).len(),
        1,
        "dopo il riavvio la risposta arriva"
    );
    b.vehicle.stop();
}

#[test]
fn a_denied_command_is_not_executed() {
    let b = Bare::with_setup(vec![("FS_THR_ENABLE".into(), 0.0)], |v| {
        v.set_armed(true);
        v.deny_command(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, true);
    });
    assert!(copter_until(&b, |c| c.armed).is_some());
    b.send(command(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, 0.0, 21196.0));
    let (result, _) = until(&b, |m| ack(m, MavCmd::MAV_CMD_COMPONENT_ARM_DISARM));
    assert_eq!(result, MavResult::MAV_RESULT_DENIED);
    assert!(b.vehicle.copter().armed, "eseguito lo stesso");
    // Tolto il gancio, il comando si esegue.
    b.vehicle
        .deny_command(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, false);
    b.send(command(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, 0.0, 21196.0));
    let (result, _) = until(&b, |m| ack(m, MavCmd::MAV_CMD_COMPONENT_ARM_DISARM));
    assert_eq!(result, MavResult::MAV_RESULT_ACCEPTED);
    assert!(copter_until(&b, |c| !c.armed).is_some());
    b.vehicle.stop();
}

#[test]
fn the_version_answer_and_the_uid_follow_the_hooks() {
    let b = Bare::with_setup(Vec::new(), |v| v.set_uid(0x5EA_C0DE));
    // La versione e poi l'ACK della richiesta: dopo, non resta niente di questa richiesta.
    let uid = |b: &Bare| {
        b.send(marker());
        let (uid, _) = until(b, |m| match m {
            MavMessage::AUTOPILOT_VERSION(v) => Some(v.uid),
            _ => None,
        });
        until(b, |m| ack(m, MavCmd::MAV_CMD_REQUEST_MESSAGE));
        uid
    };
    assert_eq!(uid(&b), 0x5EA_C0DE);
    b.vehicle.set_uid(7);
    assert_eq!(uid(&b), 7);
    // Senza risposta: l'ACK della richiesta arriva, la versione (che lo precede) no.
    b.vehicle.answer_version(false);
    b.send(marker());
    let (_, before) = until(&b, |m| ack(m, MavCmd::MAV_CMD_REQUEST_MESSAGE));
    assert!(!before
        .iter()
        .any(|m| matches!(m, MavMessage::AUTOPILOT_VERSION(_))));
    b.vehicle.stop();
}

#[test]
fn a_board_param_set_from_outside_applies_at_the_next_turn() {
    // Il bit 14 di RC_OPTIONS acceso dalla scheda: al pacchetto dopo, «RC overrides
    // cleared by pilot input» (senza ricevente).
    let b = Bare::with_setup(vec![("RC_OPTIONS".into(), 33.0)], |_| {});
    b.send(manual(0, 500, VEHICLE));
    assert!(wait_until(|| b.vehicle.copter().rc_seen));
    b.vehicle.set_board_param("RC_OPTIONS", 33.0 + 16384.0);
    b.send(marker());
    until(&b, is_marker_reply);
    b.send(manual(0, 500, VEHICLE));
    let (severity, _) = until(&b, overrides_cleared);
    assert_eq!(severity, MavSeverity::MAV_SEVERITY_NOTICE);
    b.vehicle.stop();
}

/// Come `until`, entro `LONG_WAIT`, ma senza panico (per i passi fatti mentre
/// un flusso gira, vedi `streaming`): `None` se non arriva.
fn until_quiet<T>(b: &Bare, f: impl Fn(&MavMessage) -> Option<T>) -> Option<(T, Vec<MavMessage>)> {
    let deadline = Instant::now() + LONG_WAIT;
    let mut before = Vec::new();
    while let Some(m) = b.next(deadline) {
        if let Some(v) = f(&m) {
            return Some((v, before));
        }
        before.push(m);
    }
    None
}

/// I messaggi fino alla risposta a un segno mandato adesso: il finto ha
/// trattato tutto quello che c'era prima. `None` se il segno non ha risposta.
fn up_to_marker(b: &Bare) -> Option<Vec<MavMessage>> {
    b.send(marker());
    until_quiet(b, is_marker_reply).map(|(_, before)| before)
}

fn heartbeats(messages: &[MavMessage]) -> Vec<&HEARTBEAT_DATA> {
    messages
        .iter()
        .filter_map(|m| match m {
            MavMessage::HEARTBEAT(h) => Some(h),
            _ => None,
        })
        .collect()
}

#[test]
fn a_model_change_waits_for_the_heartbeat_turn() {
    until_valid(model_change_waits);
}

/// Una prova di `a_model_change_waits_for_the_heartbeat_turn`; `Err` se il
/// carico ha fermato il flusso (un failsafe radio).
fn model_change_waits() -> Result<(), String> {
    // L'heartbeat al minuto: dopo il primo, nessuno parte da solo durante la
    // prova. Un heartbeat qui può venire solo da un annuncio.
    let b = Bare::with_setup(Vec::new(), |v| {
        v.set_calibrated(true);
        v.set_heartbeat_period(HELD_PAUSE);
    });
    let steps = streaming(&b, armable(), || {
        if !wait_until(|| b.vehicle.copter().rc_seen) {
            return None;
        }
        // Un ARM accettato (un cambio del modello): nessun heartbeat subito.
        b.send(command(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, 1.0, 0.0));
        let armed = up_to_marker(&b)?;
        // Un gancio che cambia l'heartbeat (in volo: ACTIVE) mentre
        // l'armamento aspetta il suo turno: non lo porta con sé.
        b.vehicle.set_flying(true);
        let flying = up_to_marker(&b)?;
        // Un gancio che non cambia niente (il modo che c'è già): niente.
        b.vehicle.set_mode(STABILIZE);
        let same = up_to_marker(&b)?;
        // Un segno in più: un heartbeat lasciato dall'ultimo gancio dopo la
        // risposta al suo segno (la risposta parte prima dell'annuncio) cade
        // qui, in una finestra controllata, e non nell'attesa finale.
        let late = up_to_marker(&b)?;
        // Al turno dell'heartbeat (accorciato) tutto insieme.
        b.vehicle.set_heartbeat_period(FAST_HEARTBEAT);
        let (beat, before_beat) = until_quiet(&b, |m| match m {
            MavMessage::HEARTBEAT(h) => Some(h.clone()),
            _ => None,
        })?;
        Some((armed, flying, same, late, before_beat, beat))
    });
    let (armed, flying, same, late, before_beat, beat) = steps.ok_or("passi senza risposta")?;
    // Un flusso fermo oltre RC_FS_TIMEOUT, in qualunque passo, fino
    // all'heartbeat finale compreso: la prova non dice niente.
    let texts: Vec<String> = [&armed, &flying, &same, &late, &before_beat]
        .into_iter()
        .flatten()
        .filter_map(text)
        .collect();
    if texts.iter().any(|t| t.starts_with("Radio Failsafe")) {
        return Err(format!("flusso fermato dal carico: {texts:?}"));
    }
    let acks: Vec<MavResult> = armed
        .iter()
        .filter_map(|m| ack(m, MavCmd::MAV_CMD_COMPONENT_ARM_DISARM))
        .collect();
    assert_eq!(acks, [MavResult::MAV_RESULT_ACCEPTED]);
    assert!(heartbeats(&armed).is_empty(), "armamento detto subito");
    assert!(
        heartbeats(&flying).is_empty(),
        "il gancio porta l'armamento"
    );
    assert!(heartbeats(&same).is_empty(), "un gancio senza cambi");
    assert!(
        heartbeats(&late).is_empty(),
        "un heartbeat in ritardo dai ganci"
    );
    assert!(beat
        .base_mode
        .contains(MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED));
    assert_eq!(beat.system_status, MavState::MAV_STATE_ACTIVE);
    b.vehicle.stop();
    Ok(())
}

#[test]
fn a_hook_does_not_announce_the_failsafe_it_causes() {
    // Senza flusso, con FS_THR_ENABLE 1: armata dal gancio, il modello va in
    // failsafe radio e disarma. Il failsafe è della scheda: aspetta il turno
    // dell'heartbeat (al minuto), mai un heartbeat CRITICAL subito.
    let b = Bare::with_setup(Vec::new(), |v| v.set_heartbeat_period(HELD_PAUSE));
    b.vehicle.set_armed(true);
    let (fs, mut messages) = until(&b, |m| text(m).filter(|t| is_radio_failsafe(t)));
    assert_eq!(fs, "Radio Failsafe - Disarming");
    b.send(marker());
    messages.extend(until(&b, is_marker_reply).1);
    let critical: Vec<_> = heartbeats(&messages)
        .into_iter()
        .filter(|h| h.system_status == MavState::MAV_STATE_CRITICAL)
        .collect();
    assert!(critical.is_empty(), "failsafe detto subito: {critical:?}");
    let c = b.vehicle.copter();
    assert!(c.radio_failsafe && !c.armed, "{c:?}");
    b.vehicle.stop();
}

#[test]
fn calibrated_board_still_refuses_for_the_model_checks() {
    // Calibrata ma senza flusso: rifiuta per «RC not found», non per le
    // calibrazioni.
    let b = Bare::with_setup(Vec::new(), |v| v.set_calibrated(true));
    b.send(command(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, 1.0, 0.0));
    let (result, before) = until(&b, |m| ack(m, MavCmd::MAV_CMD_COMPONENT_ARM_DISARM));
    assert_eq!(result, MavResult::MAV_RESULT_FAILED);
    let texts: Vec<String> = before.iter().filter_map(text).collect();
    assert_eq!(texts, ["Arm: RC not found"]);
    // E la calibrazione resta dopo un riavvio.
    b.vehicle.pause_heartbeat(HELD_PAUSE);
    b.vehicle.end_pause();
    b.send(command(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, 1.0, 0.0));
    let (_, before) = until(&b, |m| ack(m, MavCmd::MAV_CMD_COMPONENT_ARM_DISARM));
    let texts: Vec<String> = before.iter().filter_map(text).collect();
    assert_eq!(texts, ["Arm: RC not found"]);
    b.vehicle.stop();
}
