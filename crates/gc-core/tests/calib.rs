//! Le calibrazioni nel worker con il veicolo finto: controlli prima del
//! riavvio, ritorno della scheda e conferma delle eliche.
//!
//! Nessuna attesa conta sul tempo: si aspetta un evento entro `LONG_WAIT`, e
//! che un comando non sia partito lo dice un segno mandato dopo di lui.

use std::thread;
use std::time::{Duration, Instant};

use gc_core::calib::{CalError, CalRequest};
use gc_core::link::{Command, Gcs, LinkState, Shared};
use gc_core::params::Download;
use gc_core::sim::{baseline_params, FakeVehicle};
use mavlink::dialects::ardupilotmega::{MavCmd, MavMessage, COMMAND_LONG_DATA};

mod common;
use common::{listening_gcs, sent_until, wait_for, without_radio_failsafe, HELD_PAUSE, LONG_WAIT};

/// La GCS collegata al veicolo finto con i parametri `params`, scaricati per
/// intero, e con l'identità della scheda dimostrata: senza, una scheda che
/// torna dopo un silenzio si conta come un'altra (`LinkStats::board_changes`)
/// e niente delle calibrazioni di prima resta.
fn connected_with(params: Vec<(String, f32)>) -> (Gcs, FakeVehicle) {
    let (gcs, listen) = listening_gcs();
    let vehicle = FakeVehicle::with_params(listen, params);
    assert!(wait_for(&gcs, LONG_WAIT, |s| {
        s.link.state == LinkState::Connected
            && *s.params.state() == Download::Complete
            && s.link.identity_confirmed
    }));
    (gcs, vehicle)
}

/// Come `connected_with`, con i parametri della baseline (`ESC_CALIBRATION`
/// 0).
fn connected() -> (Gcs, FakeVehicle) {
    connected_with(baseline_params())
}

/// I COMMAND_LONG di riavvio (246) arrivati al finto.
fn reboots(v: &FakeVehicle) -> Vec<COMMAND_LONG_DATA> {
    reboot_commands(v.received())
}

/// I COMMAND_LONG di riavvio (246) fra `messages`.
fn reboot_commands(messages: Vec<MavMessage>) -> Vec<COMMAND_LONG_DATA> {
    messages
        .into_iter()
        .filter_map(|m| match m {
            MavMessage::COMMAND_LONG(c)
                if c.command == MavCmd::MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN =>
            {
                Some(c)
            }
            _ => None,
        })
        .collect()
}

fn param_lists(v: &FakeVehicle) -> usize {
    v.received()
        .iter()
        .filter(|m| matches!(m, MavMessage::PARAM_REQUEST_LIST(_)))
        .count()
}

/// Nessun riavvio è arrivato al finto per i comandi già eseguiti dal worker.
/// Il segno è un `RequestParams`, che parte dopo di loro sullo stesso socket
/// (PARAM_REQUEST_LIST): il finto registra i messaggi nell'ordine di arrivo, e
/// un 246 partito prima è già registrato quando arriva il segno. A
/// scaricamento completo nessun altro PARAM_REQUEST_LIST parte da solo.
fn assert_no_reboot_before_a_marker(gcs: &Gcs, vehicle: &FakeVehicle) {
    gcs.read(|s| assert_eq!(*s.params.state(), Download::Complete));
    let before = param_lists(vehicle);
    gcs.send(Command::RequestParams);
    assert!(
        wait_for(gcs, LONG_WAIT, |_| param_lists(vehicle) > before),
        "il segno non arriva"
    );
    assert!(reboots(vehicle).is_empty(), "riavvio arrivato al finto");
}

/// Aspetta che `cond` valga, al più per `LONG_WAIT`.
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

/// `f` sulla prima lettura dello stato condiviso in cui dà un valore, entro
/// `LONG_WAIT`: le verifiche si fanno sullo stesso stato che soddisfa l'attesa.
fn first_read<T>(gcs: &Gcs, f: impl Fn(&Shared) -> Option<T>) -> Option<T> {
    let deadline = Instant::now() + LONG_WAIT;
    loop {
        if let Some(v) = gcs.read(&f) {
            return Some(v);
        }
        if Instant::now() >= deadline {
            return None;
        }
        thread::sleep(Duration::from_millis(5));
    }
}

/// Il primo rifiuto pubblicato, con il riavvio partito o no nella stessa
/// lettura.
fn first_refusal(gcs: &Gcs) -> Option<(CalError, Option<Instant>)> {
    first_read(gcs, |s| {
        let refusal = s.calib.refusals.back()?;
        Some((refusal.error.clone(), s.calib.reboot.sent_at))
    })
}

#[test]
fn reboot_refused_when_armed() {
    // Il failsafe radio spento: il finto resta armato senza MANUAL_CONTROL.
    let (gcs, vehicle) = connected_with(without_radio_failsafe(baseline_params()));
    vehicle.set_armed(true);
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.vehicle.armed));
    gcs.send(Command::Calib(CalRequest::Reboot));
    assert_eq!(first_refusal(&gcs), Some((CalError::Armed, None)));
    assert_no_reboot_before_a_marker(&gcs, &vehicle);
    vehicle.stop();
}

#[test]
fn reboot_sent_when_disarmed() {
    let (gcs, vehicle) = connected();
    gcs.send(Command::Calib(CalRequest::PropsRemoved(true)));
    gcs.send(Command::Calib(CalRequest::Reboot));
    // Il worker manda il comando, poi segna e pubblica `sent_at`.
    let after_send = first_read(&gcs, |s| {
        s.calib
            .reboot
            .sent_at
            .map(|_| (s.calib.reboot.back, s.calib.refusals.len()))
    });
    assert_eq!(after_send, Some((false, 0)));
    assert!(wait_for(&gcs, LONG_WAIT, |_| !reboots(&vehicle).is_empty()));
    // Contati su tutto quello che la GCS ha mandato fino a qui (vedi
    // `sent_until`): un secondo riavvio partito prima non sfugge.
    let sent = reboot_commands(sent_until(&vehicle, Instant::now()));
    assert_eq!(sent.len(), 1);
    assert_eq!(sent[0].param1, 1.0);
    assert_eq!(sent[0].target_system, 1);
    vehicle.stop();
}

#[test]
fn reboot_needs_props_even_with_esc_calibration_0() {
    let (gcs, vehicle) = connected();
    gcs.read(|s| assert_eq!(s.params.settled("ESC_CALIBRATION"), Some(0.0)));
    gcs.send(Command::Calib(CalRequest::Reboot));
    assert_eq!(
        first_refusal(&gcs),
        Some((CalError::PropsNeededForReboot, None))
    );
    assert_no_reboot_before_a_marker(&gcs, &vehicle);
    // Con le eliche tolte il riavvio parte.
    gcs.send(Command::Calib(CalRequest::PropsRemoved(true)));
    gcs.send(Command::Calib(CalRequest::Reboot));
    assert!(wait_for(&gcs, LONG_WAIT, |_| !reboots(&vehicle).is_empty()));
    vehicle.stop();
}

#[test]
fn reboot_is_seen_back() {
    let (gcs, vehicle) = connected();
    gcs.send(Command::Calib(CalRequest::PropsRemoved(true)));
    gcs.send(Command::Calib(CalRequest::Reboot));
    assert!(wait_for(&gcs, LONG_WAIT, |s| s
        .calib
        .reboot
        .sent_at
        .is_some()));
    // Il finto riavvia da solo per 4 s dopo l'ACK: quando la sua pausa è
    // cominciata, una pausa tenuta la sostituisce e resta finché la GCS non
    // è passata a Lost.
    assert!(
        wait_until(|| vehicle.paused()),
        "il finto non riavvia dopo il comando"
    );
    vehicle.pause_heartbeat(HELD_PAUSE);
    let back_while_lost = first_read(&gcs, |s| {
        (s.link.state == LinkState::Lost).then_some(s.calib.reboot.back)
    });
    assert_eq!(
        back_while_lost,
        Some(false),
        "Lost con la scheda non tornata"
    );
    vehicle.end_pause();
    assert!(wait_for(&gcs, LONG_WAIT, |s| {
        s.link.state == LinkState::Connected && s.calib.reboot.back
    }));
    vehicle.stop();
}

#[test]
fn props_confirmation_drops_with_the_link() {
    let (gcs, vehicle) = connected();
    gcs.send(Command::Calib(CalRequest::PropsRemoved(true)));
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.calib.props_removed));
    // La pausa resta finché la GCS non è passata a Lost.
    vehicle.pause_heartbeat(HELD_PAUSE);
    let props_at_lost = first_read(&gcs, |s| {
        (s.link.state == LinkState::Lost).then_some(s.calib.props_removed)
    });
    assert_eq!(props_at_lost, Some(false), "eliche confermate a Lost");
    vehicle.end_pause();
    assert!(wait_for(&gcs, LONG_WAIT, |s| {
        s.link.state == LinkState::Connected
    }));
    gcs.read(|s| assert!(!s.calib.props_removed, "eliche confermate al ritorno"));
    vehicle.stop();
}
