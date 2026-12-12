//! La GCS vera contro il veicolo finto: la calibrazione della bussola, dal
//! comando all'«Accetta», alla verifica del salvataggio (`save_check`) e alla
//! rilettura dopo il riavvio; e le strade del fallimento: «Accetta» FAILED con
//! una bussola salvata, «Annulla», riavvio della scheda a metà.
//!
//! Il test fa solo quello che farebbe l'operatore: gira il drone
//! (`SimMotion::Tumble`). Ogni attesa è di una condizione, con una scadenza
//! che riparte a ogni passo avanti della calibrazione (come `e2e_accel`): non
//! conta sulla durata della procedura. Campioni ogni 10 ms.

use std::thread;
use std::time::{Duration, Instant};

use gc_core::calc::geodesic::covered_count;
use gc_core::calib::mag::{save_check, MagOutcome, MagPhase, MagRequest, MagView, SaveVerdict};
use gc_core::calib::CalRequest;
use gc_core::link::{Command, Gcs, LinkState};
use gc_core::params::Download;
use gc_core::sim::{bench_params, FakeVehicle, SimMotion, REBOOT_PAUSE};
use mavlink::dialects::ardupilotmega::MagCalStatus;

mod common;
use common::{
    listening_gcs, quick_reboot, until_valid, wait_for, without_radio_failsafe, ShortReboot,
    LONG_WAIT,
};
use gc_core::sim::with_board_streams_at_0;

/// I settori coperti alla fine (vedi `sim_mag.rs`, `MIN_SECTORS`): la scheda
/// chiude a 300 campioni, non a sfera piena.
const MIN_SECTORS: usize = 45;
const TUMBLE: SimMotion = SimMotion::Tumble { speed: 10.0 };

fn mag(gcs: &Gcs, r: MagRequest) {
    gcs.send(Command::Calib(CalRequest::Mag(r)));
}

fn view(gcs: &Gcs) -> MagView {
    gcs.read(|s| s.calib.mag.clone())
}

/// Dove è arrivata la calibrazione: cambia a ogni avanzamento.
fn step(v: &MagView) -> String {
    format!(
        "{:?} {:?}",
        v.phase,
        v.progress
            .values()
            .map(|p| (p.status, p.completion_pct, p.completion_mask))
            .collect::<Vec<_>>()
    )
}

/// Aspetta la vista per cui `done` è vero; fallisce solo se per `LONG_WAIT`
/// la calibrazione non va avanti.
fn until(gcs: &Gcs, what: &str, done: impl Fn(&MagView) -> bool) -> MagView {
    let mut deadline = Instant::now() + LONG_WAIT;
    let mut seen = String::new();
    loop {
        let v = view(gcs);
        if done(&v) {
            return v;
        }
        let now_at = step(&v);
        if now_at != seen {
            seen = now_at;
            deadline = Instant::now() + LONG_WAIT;
        }
        assert!(
            Instant::now() < deadline,
            "{what}: ferma da {LONG_WAIT:?}: {v:?} {:?}",
            gcs.read(|s| s.calib.refusals.clone())
        );
        thread::sleep(Duration::from_millis(5));
    }
}

/// Il finto con `params`, campioni ogni 10 ms e il drone che gira; la GCS
/// collegata, con l'identità dimostrata, i parametri letti e le eliche tolte.
fn ready(params: Vec<(String, f32)>) -> (Gcs, FakeVehicle) {
    let (gcs, listen) = listening_gcs();
    // Senza il failsafe della radio: `ShortReboot` arma il finto.
    let fake = FakeVehicle::with_setup(listen, without_radio_failsafe(params), |f| {
        f.set_mag_sample_period(Duration::from_millis(10));
        f.set_motion(TUMBLE);
    });
    assert!(wait_for(&gcs, LONG_WAIT, |s| {
        s.link.state == LinkState::Connected
            && s.link.identity_confirmed
            && *s.params.state() == Download::Complete
    }));
    gcs.send(Command::Calib(CalRequest::PropsRemoved(true)));
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.calib.props_removed));
    (gcs, fake)
}

/// Due bussole: la priorità 1 su una seconda bussola nell'istanza 1.
fn two_compasses() -> Vec<(String, f32)> {
    let mut params = bench_params();
    for (name, value) in [
        ("COMPASS_DEV_ID2", 1_000_001.0),
        ("COMPASS_PRIO2_ID", 1_000_001.0),
    ] {
        if let Some(p) = params.iter_mut().find(|(n, _)| n == name) {
            p.1 = value;
        }
    }
    params
}

/// Il verdetto di `save_check` per la bussola `id`, con i parametri della GCS.
fn verdict(gcs: &Gcs, id: u8) -> Option<SaveVerdict> {
    gcs.read(|s| {
        let report = s.calib.mag.reports.get(&id)?;
        Some(save_check(report, &s.params, &s.calib.mag.params_after).verdict)
    })
}

/// Aspetta il verdetto `want` per la bussola `id`: la rilettura dei
/// parametri dopo l'«Accetta» arriva un po' alla volta.
fn wait_verdict(gcs: &Gcs, id: u8, want: impl Fn(&SaveVerdict) -> bool) {
    let deadline = Instant::now() + LONG_WAIT;
    loop {
        let got = verdict(gcs, id);
        if got.as_ref().is_some_and(&want) {
            return;
        }
        assert!(Instant::now() < deadline, "bussola {id}: verdetto {got:?}");
        thread::sleep(Duration::from_millis(5));
    }
}

/// Avvia la calibrazione di `mask` e aspetta i rapporti.
fn reported(gcs: &Gcs, mask: u8) -> MagView {
    mag(gcs, MagRequest::Start { mask });
    until(gcs, "rapporti", |v| v.phase == MagPhase::Reported)
}

#[test]
fn gcs_runs_a_mag_calibration_on_the_fake() {
    let (gcs, fake) = ready(bench_params());
    let v = reported(&gcs, 1);
    let report = &v.reports[&0];
    assert_eq!(report.status, MagCalStatus::MAG_CAL_SUCCESS);
    let covered = covered_count(&v.progress[&0].completion_mask);
    assert!(covered >= MIN_SECTORS, "settori: {covered}");

    mag(&gcs, MagRequest::Accept);
    let v = until(&gcs, "«Accetta»", |v| {
        matches!(v.phase, MagPhase::Finished(_))
    });
    assert_eq!(v.phase, MagPhase::Finished(MagOutcome::Accepted));
    // I parametri riletti sono quelli del rapporto: il verdetto del task 15.
    wait_verdict(&gcs, 0, |v| *v == SaveVerdict::Saved);

    gcs.send(Command::Calib(CalRequest::Reboot));
    assert!(
        wait_for(&gcs, REBOOT_PAUSE + LONG_WAIT, |s| s.calib.reboot.back),
        "la scheda non torna: {:?}",
        gcs.read(|s| s.calib.clone())
    );
    assert!(wait_for(&gcs, LONG_WAIT, |s| {
        *s.params.state() == Download::Complete
            && s.params
                .get("COMPASS_OFS_X")
                .is_some_and(|p| p.value == 62.0)
    }));
    fake.stop();
}

#[test]
fn accept_failed_with_one_compass_saved() {
    let (gcs, fake) = ready(two_compasses());
    let v = reported(&gcs, 3);
    assert!(v
        .reports
        .values()
        .all(|r| r.status == MagCalStatus::MAG_CAL_SUCCESS));
    // Un'altra GCS fa ripartire la bussola 1 un attimo prima dell'«Accetta».
    fake.restart_mag_cal_before_next_accept(2);
    mag(&gcs, MagRequest::Accept);
    let v = until(&gcs, "«Accetta»", |v| {
        matches!(v.phase, MagPhase::Finished(_))
    });
    assert_eq!(
        v.phase,
        MagPhase::Finished(MagOutcome::AcceptFailed { maybe_saved: 3 })
    );
    // La bussola 0 è salvata, la 1 no: lo dicono i parametri riletti.
    wait_verdict(&gcs, 0, |v| *v == SaveVerdict::Saved);
    wait_verdict(&gcs, 1, |v| matches!(v, SaveVerdict::Differs(_)));
    fake.stop();
}

/// Dopo una fine e «Pulisci», la scheda non manda più avanzamenti: la vista
/// resta `Idle` (un avanzamento la riaggancerebbe). «Pulisci» parte solo
/// quando la GCS non riceve avanzamenti da una finestra delle frequenze (2 s):
/// la scheda cambia lo stato del calibratore solo al suo `update` dopo lo
/// STOP (`CompassCalibrator::stop` chiede, `update` applica), e un
/// avanzamento mandato prima, ancora «in corso», può arrivare subito dopo un
/// «Pulisci» dato dal test nello stesso millisecondo della fine.
fn board_stays_quiet(gcs: &Gcs) {
    assert!(
        wait_for(gcs, LONG_WAIT, |s| !s
            .link
            .rate_by_msg
            .contains_key("MAG_CAL_PROGRESS")),
        "la scheda manda ancora avanzamenti"
    );
    mag(gcs, MagRequest::Clear);
    assert!(wait_for(gcs, LONG_WAIT, |s| s.calib.mag.phase == MagPhase::Idle));
    thread::sleep(Duration::from_millis(1500));
    let v = view(gcs);
    assert_eq!(v.phase, MagPhase::Idle, "{v:?}");
    assert!(!v.reattached);
}

#[test]
fn cancel_stops_the_board_and_saves_nothing() {
    let (gcs, fake) = ready(bench_params());
    mag(&gcs, MagRequest::Start { mask: 1 });
    until(&gcs, "in corso", |v| {
        v.progress
            .get(&0)
            .is_some_and(|p| p.status == MagCalStatus::MAG_CAL_RUNNING_STEP_ONE)
    });
    mag(&gcs, MagRequest::Cancel);
    let v = until(&gcs, "annullata", |v| {
        matches!(v.phase, MagPhase::Finished(_))
    });
    assert_eq!(
        v.phase,
        MagPhase::Finished(MagOutcome::Cancelled { accept_sent: false })
    );
    board_stays_quiet(&gcs);
    assert!(gcs.read(|s| s
        .params
        .get("COMPASS_OFS_X")
        .is_some_and(|p| p.value == 0.0)));
    fake.stop();
}

#[test]
fn a_reboot_during_the_calibration_interrupts_it() {
    until_valid(|| {
        let (gcs, fake) = ready(bench_params());
        // L'orologio della scheda oltre 3 s: i primi valori dopo il riavvio
        // restano più di 1 s sotto quelli di prima (il margine dei pacchetti
        // fuori ordine, `REORDER_MARGIN_MS`).
        assert!(wait_for(&gcs, LONG_WAIT, |s| s.vehicle.baro[0]
            .is_some_and(|b| b.at_ms >= 3000)));
        mag(&gcs, MagRequest::Start { mask: 1 });
        until(&gcs, "in corso", |v| v.phase == MagPhase::Running);
        // Un riavvio breve, sotto i 3 s di Lost: il collegamento lo
        // riconosce dal `time_boot_ms` tornato indietro (vedi il rapporto del
        // task 17 per un riavvio che passa da Lost).
        let _reboot = ShortReboot::start(&gcs, &fake)?;
        let deadline = Instant::now() + REBOOT_PAUSE + LONG_WAIT;
        let phase = loop {
            let (phase, state) = gcs.read(|s| (s.calib.mag.phase, s.link.state.clone()));
            if state == LinkState::Lost {
                return Err("passata da Lost: la prova non dice niente".to_string());
            }
            if matches!(phase, MagPhase::Finished(_)) {
                break phase;
            }
            assert!(
                Instant::now() < deadline,
                "riavvio non riconosciuto: {phase:?}"
            );
            thread::sleep(Duration::from_millis(5));
        };
        assert_eq!(
            phase,
            MagPhase::Finished(MagOutcome::Interrupted { accept_sent: false })
        );
        // La sessione era in RAM: la scheda ripartita non calibra.
        board_stays_quiet(&gcs);
        fake.stop();
        Ok(())
    });
}

/// Un riavvio di 1,5 s senza ripresa dell'heartbeat e con i flussi della
/// scheda a 0 tranne EXTRA3 (gli avanzamenti della calibrazione): il riavvio
/// si vede solo dai flussi chiesti di nuovo dalla sorveglianza, e la sessione
/// finisce interrotta dal riavvio, contato una volta. Vista fallire senza la
/// sorveglianza: la sessione resta in corso.
#[test]
fn a_quick_reboot_with_the_board_streams_at_0_interrupts_the_calibration() {
    until_valid(|| {
        let mut params = with_board_streams_at_0(bench_params());
        for entry in params.iter_mut().filter(|(n, _)| n == "MAV1_EXTRA3") {
            entry.1 = 2.0;
        }
        let (gcs, fake) = ready(params);
        fake.power_on_earlier(Duration::from_secs(30));
        assert!(wait_for(&gcs, LONG_WAIT, |s| s.vehicle.baro[0]
            .is_some_and(|b| b.at_ms >= 30_000)));
        mag(&gcs, MagRequest::Start { mask: 1 });
        until(&gcs, "in corso", |v| v.phase == MagPhase::Running);
        quick_reboot(&gcs, &fake)?;
        assert!(
            wait_for(&gcs, LONG_WAIT, |s| matches!(
                s.calib.mag.phase,
                MagPhase::Finished(_)
            )),
            "{:?}",
            view(&gcs)
        );
        assert_eq!(
            view(&gcs).phase,
            MagPhase::Finished(MagOutcome::Interrupted { accept_sent: false })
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
