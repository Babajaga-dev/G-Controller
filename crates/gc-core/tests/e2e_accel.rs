//! La GCS vera contro il veicolo finto: una calibrazione degli accelerometri
//! intera, dal comando alla rilettura dei parametri dopo il riavvio. Il test
//! fa solo quello che farebbe l'operatore: porta il drone nella posa chiesta.
//! Ogni attesa è di una condizione, con una scadenza che non conta sulla
//! durata della procedura: quella della calibrazione riparte a ogni passo
//! avanti, quella del ritorno somma la pausa del riavvio a `LONG_WAIT`.

use std::thread;
use std::time::{Duration, Instant};

use gc_core::calc::pose::AccelPose;
use gc_core::calib::accel::{AccelOutcome, AccelPhase, AccelRequest, AccelView, InterruptCause};
use gc_core::calib::CalRequest;
use gc_core::link::{Command, Gcs, LinkState, Shared};
use gc_core::params::Download;
use gc_core::sim::{bench_params, FakeVehicle, SimMotion, REBOOT_PAUSE};

mod common;
use common::{listening_gcs, quick_reboot, until_valid, wait_for, HELD_PAUSE, LONG_WAIT};
use gc_core::sim::with_board_streams_at_0;

/// Dove è arrivata la calibrazione: cambia a ogni passo avanti (fase, posa,
/// eco, campionamento, pose fatte).
fn progress(v: &AccelView) -> (String, usize) {
    let phase = match v.phase {
        AccelPhase::Pose {
            pose,
            echoed_at,
            sampling,
        } => format!("{pose:?} {} {sampling}", echoed_at.is_some()),
        other => format!("{other:?}"),
    };
    (phase, v.done.len())
}

fn accel(gcs: &Gcs, r: AccelRequest) {
    gcs.send(Command::Calib(CalRequest::Accel(r)));
}

#[test]
fn gcs_runs_a_full_accel_calibration_on_the_fake() {
    let (gcs, listen) = listening_gcs();
    let fake = FakeVehicle::with_setup(listen, bench_params(), |f| {
        f.set_cal_timing(Duration::from_millis(200), Duration::from_millis(100));
    });
    // L'identità della scheda dimostrata: senza, il worker rifiuta ogni
    // comando delle calibrazioni (`CalError::BoardUnconfirmed`).
    assert!(wait_for(&gcs, LONG_WAIT, |s| {
        s.link.state == LinkState::Connected
            && s.link.identity_confirmed
            && *s.params.state() == Download::Complete
    }));
    gcs.send(Command::Calib(CalRequest::PropsRemoved(true)));
    accel(&gcs, AccelRequest::SetAutoConfirm(true));
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.calib.props_removed
        && s.calib.accel.auto_confirm));
    // I contatori che spiegano una conferma delle eliche caduta: i ritorni
    // dell'heartbeat dopo più di 2 s di silenzio (`resumed_after_gap`, che
    // conta anche il ritorno da Lost: su UDP Lost non dimentica l'ultimo
    // heartbeat) e i riavvii della scheda riconosciuti.
    let gaps = |s: &Shared| (s.link.resumed_after_gap, s.link.reboots);
    let before = gcs.read(gaps);
    accel(&gcs, AccelRequest::Start);

    // A ogni posa chiesta l'operatore porta il drone nella posa. Fallisce
    // solo se per `LONG_WAIT` non va avanti niente.
    let mut deadline = Instant::now() + LONG_WAIT;
    let mut seen = None;
    let mut placed = None;
    let view = loop {
        let view = gcs.read(|s| s.calib.accel.clone());
        let now_at = progress(&view);
        if seen.as_ref() != Some(&now_at) {
            seen = Some(now_at);
            deadline = Instant::now() + LONG_WAIT;
        }
        match view.phase {
            AccelPhase::Pose { pose, .. } if placed != Some(pose) => {
                fake.set_motion(SimMotion::pose(pose));
                placed = Some(pose);
                // La livella si conferma nella sessione: ogni sessione
                // comincia senza.
                if pose == AccelPose::Level {
                    accel(&gcs, AccelRequest::SetLevelChecked(true));
                }
            }
            AccelPhase::Finished(_) => break view,
            _ => {}
        }
        assert!(
            Instant::now() < deadline,
            "calibrazione ferma da {LONG_WAIT:?}: {view:?}"
        );
        thread::sleep(Duration::from_millis(5));
    };
    assert_eq!(
        view.phase,
        AccelPhase::Finished(AccelOutcome::Success),
        "{:?}",
        gcs.read(|s| s.calib.refusals.clone())
    );
    assert_eq!(view.done, AccelPose::ALL);

    // Il riavvio: la scheda torna e i parametri riletti hanno gli offset
    // nuovi. La conferma delle eliche serve ancora; cade solo con un Lost o
    // con un riavvio della scheda, che il sistema carico può provocare: in
    // quel caso l'operatore la ridà. Caduta senza un motivo, è un errore del
    // worker.
    // Stato, conferma e contatori nella stessa lettura: `Connected` con la
    // conferma caduta vuol dire che uno dei contatori è già cresciuto.
    let deadline = Instant::now() + LONG_WAIT;
    let (props, after) = loop {
        let (connected, props, after) = gcs.read(|s| {
            (
                s.link.state == LinkState::Connected && s.link.identity_confirmed,
                s.calib.props_removed,
                gaps(s),
            )
        });
        if connected {
            break (props, after);
        }
        assert!(
            Instant::now() < deadline,
            "il collegamento non torna, o la scheda non è riconosciuta"
        );
        thread::sleep(Duration::from_millis(5));
    };
    if !props {
        assert!(
            after.0 > before.0 || after.1 > before.1,
            "conferma delle eliche caduta senza Lost né riavvio: {before:?} → {after:?}"
        );
        gcs.send(Command::Calib(CalRequest::PropsRemoved(true)));
        assert!(wait_for(&gcs, LONG_WAIT, |s| s.calib.props_removed));
    }
    gcs.send(Command::Calib(CalRequest::Reboot));
    assert!(
        wait_for(&gcs, REBOOT_PAUSE + LONG_WAIT, |s| s.calib.reboot.back),
        "la scheda non torna: {:?}",
        gcs.read(|s| s.calib.clone())
    );
    assert!(wait_for(&gcs, LONG_WAIT, |s| {
        *s.params.state() == Download::Complete
            && s.params
                .get("INS_ACCOFFS_X")
                .is_some_and(|p| (p.value + 0.118).abs() < 1e-3)
    }));
    fake.stop();
}

/// Il riavvio vero della scheda nel mezzo della procedura, più lungo di
/// `LOST_AFTER` (3 s): il collegamento passa da Lost, la scheda torna con
/// l'orologio ripartito e senza la calibrazione. La sessione finisce
/// interrotta dal riavvio, contato una volta.
#[test]
fn a_restart_longer_than_lost_interrupts_the_accel_calibration() {
    let (gcs, listen) = listening_gcs();
    let fake = FakeVehicle::with_setup(listen, bench_params(), |f| {
        f.set_cal_timing(Duration::from_millis(200), Duration::from_millis(100));
    });
    // L'orologio della scheda oltre 3 s: i primi valori dopo il riavvio
    // restano più di 1 s sotto quelli di prima (il margine dei pacchetti
    // fuori ordine).
    assert!(wait_for(&gcs, LONG_WAIT, |s| {
        s.link.state == LinkState::Connected
            && s.link.identity_confirmed
            && *s.params.state() == Download::Complete
            && s.vehicle.baro[0].is_some_and(|b| b.at_ms >= 3000)
    }));
    gcs.send(Command::Calib(CalRequest::PropsRemoved(true)));
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.calib.props_removed));
    accel(&gcs, AccelRequest::Start);
    assert!(wait_for(&gcs, LONG_WAIT, |s| matches!(
        s.calib.accel.phase,
        AccelPhase::Pose { .. }
    )));
    fake.pause_heartbeat(HELD_PAUSE);
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.link.state == LinkState::Lost));
    fake.end_pause();
    assert!(
        wait_for(&gcs, LONG_WAIT, |s| s.calib.accel.phase
            == AccelPhase::Finished(AccelOutcome::Interrupted(
                InterruptCause::BoardRestart
            ))),
        "{:?}",
        gcs.read(|s| (s.calib.accel.phase, s.link.reboots))
    );
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.link.identity_confirmed
        && s.vehicle.baro[0].is_some_and(|b| b.at_ms >= 500)));
    assert_eq!(gcs.read(|s| (s.link.reboots, s.link.board_changes)), (1, 0));
    fake.stop();
}

/// Un riavvio di 1,5 s senza ripresa dell'heartbeat e con i flussi della
/// scheda a 0: il riavvio si vede solo dai flussi chiesti di nuovo dalla
/// sorveglianza, e la sessione finisce interrotta dal riavvio, contato una
/// volta. Vista fallire senza la sorveglianza: la sessione resta su una posa.
#[test]
fn a_quick_reboot_with_the_board_streams_at_0_interrupts_the_accel_calibration() {
    until_valid(|| {
        let (gcs, listen) = listening_gcs();
        let fake = FakeVehicle::with_setup(listen, with_board_streams_at_0(bench_params()), |f| {
            f.set_cal_timing(Duration::from_millis(200), Duration::from_millis(100));
        });
        fake.power_on_earlier(Duration::from_secs(30));
        assert!(wait_for(&gcs, LONG_WAIT, |s| {
            s.link.state == LinkState::Connected
                && s.link.identity_confirmed
                && *s.params.state() == Download::Complete
                && s.vehicle.baro[0].is_some_and(|b| b.at_ms >= 30_000)
        }));
        gcs.send(Command::Calib(CalRequest::PropsRemoved(true)));
        assert!(wait_for(&gcs, LONG_WAIT, |s| s.calib.props_removed));
        accel(&gcs, AccelRequest::Start);
        assert!(wait_for(&gcs, LONG_WAIT, |s| matches!(
            s.calib.accel.phase,
            AccelPhase::Pose { .. }
        )));
        quick_reboot(&gcs, &fake)?;
        assert!(
            wait_for(&gcs, LONG_WAIT, |s| s.calib.accel.phase
                == AccelPhase::Finished(AccelOutcome::Interrupted(
                    InterruptCause::BoardRestart
                ))),
            "{:?}",
            gcs.read(|s| (s.calib.accel.phase, s.link.reboots))
        );
        let (reboots, changes, gaps) = gcs.read(|s| {
            (
                s.link.reboots,
                s.link.board_changes,
                s.link.resumed_after_gap,
            )
        });
        if gaps > 0 {
            return Err(format!("{gaps} riprese: la prova non dice niente"));
        }
        assert_eq!((reboots, changes), (1, 0));
        fake.stop();
        Ok(())
    });
}
