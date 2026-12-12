//! Il worker del collegamento e il veicolo finto a passi (`Gcs::stepped`,
//! `FakeVehicle::stepped`) sul trasporto in memoria: l'ora la dà la prova, un
//! passo di `STEP` alla volta, così i secondi delle attese di sicurezza passano
//! in millisecondi e l'esito non dipende dal carico della macchina. Le stesse
//! cose a tempo vero restano nelle loro prove (`e2e_motors`, `link`).

use std::time::{Duration, Instant};

use gc_core::calc::motors::Letter;
use gc_core::calib::motors::{
    MotorPhase, MotorRequest, MotorView, StopReason, HOLD_TIMEOUT_S, REARM_WATCH,
};
use gc_core::calib::CalRequest;
use gc_core::link::{Command, Gcs, LinkState, LinkStepper, Shared};
use gc_core::params::Download;
use gc_core::sim::{bench_params, FakeVehicle, SimStepper};
use gc_core::transport::memory_pair;
use mavlink::dialects::ardupilotmega::{MavCmd, MavMessage};

/// Il passo dell'ora: un giro della scheda e uno della GCS.
const STEP: Duration = Duration::from_millis(10);
/// Il segnale di vita della pagina della prova motori, ogni 100 ms come la
/// pagina.
const ALIVE: Duration = Duration::from_millis(100);
/// L'attesa massima di una condizione, in ora virtuale.
const LIMIT: Duration = Duration::from_secs(60);
/// Il silenzio dell'heartbeat dopo cui il collegamento è `Lost` (link.rs).
const LOST_AFTER: Duration = Duration::from_secs(3);
/// Il giro periodico del worker (`PUBLISH_TICK`, link.rs), che decide `Lost`.
const PUBLISH_TICK: Duration = Duration::from_millis(50);
/// Un collegamento caduto che dura più di ogni prova: lo chiude `end_pause`.
const HELD: Duration = Duration::from_secs(600);
/// I flussi chiesti con un intervallo.
const FLOWS: usize = gc_core::streams::STREAMS.len();

/// La GCS e la scheda finta collegate in memoria, fatte girare a passi.
struct Bench {
    gcs: Gcs,
    fake: FakeVehicle,
    link: LinkStepper,
    sim: SimStepper,
    now: Instant,
    /// Il segnale di vita della pagina è acceso, con il prossimo invio.
    alive: Option<Instant>,
}

impl Bench {
    fn new() -> Bench {
        let now = Instant::now();
        let (ours, theirs) = memory_pair();
        let (fake, sim) = FakeVehicle::stepped(theirs, bench_params(), |_| {}, now);
        let (gcs, link) = Gcs::stepped(ours, Box::new(|| {}), false, now);
        Bench {
            gcs,
            fake,
            link,
            sim,
            now,
            alive: None,
        }
    }

    /// Collegata, scheda riconosciuta, parametri scaricati, eliche tolte
    /// confermate.
    fn ready() -> Bench {
        let mut b = Bench::new();
        b.until("collegata", |b| {
            b.read(|s| {
                s.link.state == LinkState::Connected
                    && s.link.identity_confirmed
                    && *s.params.state() == Download::Complete
            })
        });
        b.gcs.send(Command::Calib(CalRequest::PropsRemoved(true)));
        b.until("eliche tolte", |b| b.read(|s| s.calib.props_removed));
        b
    }

    /// Un passo: prima la scheda, poi la GCS, all'ora di dopo il passo.
    fn step(&mut self) {
        self.now += STEP;
        if self.alive.is_some_and(|t| self.now >= t) {
            self.motor(MotorRequest::KeepAlive);
            self.alive = Some(self.now + ALIVE);
        }
        assert!(self.sim.step(self.now), "la scheda finta si è fermata");
        assert!(self.link.step(self.now), "il worker si è fermato");
    }

    /// Passi finché vale `cond`, al più per `LIMIT`: l'ora in cui vale.
    fn until(&mut self, what: &str, cond: impl Fn(&Bench) -> bool) -> Instant {
        let end = self.now + LIMIT;
        while !cond(self) {
            assert!(
                self.now < end,
                "{what}: non arriva in {LIMIT:?}; {:?}, rifiuti {:?}",
                self.motors(),
                self.read(|s| s.calib.refusals.clone())
            );
            self.step();
        }
        self.now
    }

    /// Passi per `d`.
    fn run_for(&mut self, d: Duration) {
        let end = self.now + d;
        while self.now < end {
            self.step();
        }
    }

    fn read<R>(&self, f: impl FnOnce(&Shared) -> R) -> R {
        self.gcs.read(f)
    }

    fn motor(&self, r: MotorRequest) {
        self.gcs.send(Command::Calib(CalRequest::Motor(r)));
    }

    fn motors(&self) -> MotorView {
        self.read(|s| s.calib.motors.clone())
    }

    fn state(&self) -> LinkState {
        self.read(|s| s.link.state.clone())
    }

    /// Il motore A tenuto al 10 %, visto girare dalla scheda, con il segnale
    /// di vita acceso.
    fn hold_a(&mut self) {
        self.alive = Some(self.now);
        self.motor(MotorRequest::Hold {
            letter: Letter::A,
            throttle_pct: 10.0,
        });
        self.until("A a 1100", |b| {
            b.fake.esc_outputs()[0] == 1100 && b.fake.motor_test_active()
        });
    }

    /// I `MAV_CMD_DO_MOTOR_TEST` ricevuti dalla scheda.
    fn motor_commands(&self) -> usize {
        self.fake
            .received()
            .iter()
            .filter(|m| {
                matches!(m, MavMessage::COMMAND_LONG(c) if c.command == MavCmd::MAV_CMD_DO_MOTOR_TEST)
            })
            .count()
    }
}

/// L'heartbeat che tace: `Lost` passati `LOST_AFTER` di silenzio, mai prima,
/// al più un giro dopo; il ritorno lo chiude.
#[test]
fn stepped_lost_after_three_silent_seconds_and_back() {
    let mut b = Bench::ready();
    b.fake.drop_link(HELD);
    let dropped = b.now;
    b.until("Lost", |b| b.state() == LinkState::Lost);
    let age = b
        .read(|s| s.link.heartbeat_age)
        .expect("l'età dell'ultimo heartbeat");
    assert!(age > LOST_AFTER, "Lost con {age:?} di silenzio");
    assert!(
        age <= LOST_AFTER + PUBLISH_TICK + STEP,
        "Lost con {age:?} di silenzio"
    );
    assert!(b.now - dropped <= LOST_AFTER + PUBLISH_TICK + STEP);
    b.fake.end_pause();
    b.until("di nuovo Connected", |b| b.state() == LinkState::Connected);
}

/// La scheda che tace con un motore tenuto: la scheda lo ferma da sola al
/// timeout dell'ultimo comando arrivato (`HOLD_TIMEOUT_S`), la GCS dice
/// collegamento perso e «non si sa se i motori girano», e al ritorno lo STOP
/// partito e confermato lo chiude.
#[test]
fn stepped_silent_board_stops_the_motor_and_gets_the_stop_on_return() {
    let mut b = Bench::ready();
    b.hold_a();
    b.fake.drop_link(HELD);
    let dropped = b.now;
    assert!(b.fake.motor_test_active());
    let ended = b.until("la scheda chiude la prova", |b| !b.fake.motor_test_active());
    let ran = ended - dropped;
    assert!(
        ran <= Duration::from_secs_f32(HOLD_TIMEOUT_S) + STEP,
        "il motore gira {ran:?} dopo il silenzio"
    );
    // Le uscite da disarmata arrivano al giro dopo la fine della prova.
    b.until("A al minimo", |b| b.fake.esc_outputs()[0] == 1000);
    b.until("collegamento perso", |b| {
        let v = b.motors();
        v.phase == MotorPhase::Stopped(StopReason::LinkLost)
            && v.spin_unknown
            && v.remaining_after_loss.is_some()
    });
    let before = b.motor_commands();
    b.fake.end_pause();
    b.until("STOP confermato al ritorno", |b| !b.motors().spin_unknown);
    assert!(b.motor_commands() > before, "nessuno STOP al ritorno");
    assert!(!b.fake.motor_test_active());
    assert_eq!(b.fake.esc_outputs()[..4], [1000; 4]);
}

/// Uno STOP confermato da meno di `REARM_WATCH` quando il collegamento cade
/// può essere falso: la GCS non sa se i motori girano e al ritorno lo manda di
/// nuovo. Confermato da più di `REARM_WATCH`, al ritorno niente.
#[test]
fn stepped_rearm_watch_decides_the_stop_on_return() {
    // Il collegamento cade subito dopo la conferma: Lost entro `REARM_WATCH`.
    let mut b = Bench::ready();
    b.hold_a();
    b.motor(MotorRequest::Release);
    let confirmed = b.until("STOP confermato", |b| {
        let v = b.motors();
        v.phase == MotorPhase::Stopped(StopReason::User) && v.disarmed_after_stop
    });
    b.fake.drop_link(HELD);
    let lost = b.until("Lost", |b| b.state() == LinkState::Lost);
    assert!(lost - confirmed <= REARM_WATCH, "{:?}", lost - confirmed);
    assert!(b.motors().spin_unknown);
    let before = b.motor_commands();
    b.fake.end_pause();
    b.until("STOP confermato al ritorno", |b| !b.motors().spin_unknown);
    assert!(b.motor_commands() > before, "nessuno STOP al ritorno");
    assert_eq!(b.motors().phase, MotorPhase::Stopped(StopReason::User));

    // Il collegamento cade 3,5 s dopo la conferma: l'ultimo heartbeat è di
    // dopo 2,5 s, Lost oltre i 5,5 s.
    let mut b = Bench::ready();
    b.hold_a();
    b.motor(MotorRequest::Release);
    let confirmed = b.until("STOP confermato", |b| {
        let v = b.motors();
        v.phase == MotorPhase::Stopped(StopReason::User) && v.disarmed_after_stop
    });
    b.run_for(Duration::from_millis(3500));
    b.fake.drop_link(HELD);
    let lost = b.until("Lost", |b| b.state() == LinkState::Lost);
    assert!(lost - confirmed > REARM_WATCH, "{:?}", lost - confirmed);
    assert!(!b.motors().spin_unknown);
    let before = b.motor_commands();
    b.fake.end_pause();
    b.until("di nuovo riconosciuta", |b| {
        b.read(|s| s.link.state == LinkState::Connected && s.link.identity_confirmed)
    });
    b.run_for(Duration::from_secs(2));
    assert_eq!(
        b.motor_commands(),
        before,
        "uno STOP a una prova già chiusa"
    );
    assert_eq!(b.motors().phase, MotorPhase::Stopped(StopReason::User));
}

/// Dopo Lost e la ripresa la GCS chiede di nuovo i flussi e la versione, una
/// volta: due volte gli intervalli di tutti i flussi e 2 versioni in tutto, e
/// una sola ripresa dopo un buco. A tempo vero un buco in più dal carico
/// faceva chiedere un giro in più, e la prova si ripeteva finché non diceva
/// qualcosa; a passi il buco non c'è.
#[test]
fn stepped_requests_again_after_lost() {
    let is_command = |cmd: MavCmd| move |m: &MavMessage| matches!(m, MavMessage::COMMAND_LONG(c) if c.command == cmd);
    let intervals = is_command(MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL);
    let versions = is_command(MavCmd::MAV_CMD_REQUEST_MESSAGE);
    let counts = |b: &Bench| {
        let received = b.fake.received();
        (
            received.iter().filter(|m| intervals(m)).count(),
            received.iter().filter(|m| versions(m)).count(),
        )
    };
    let mut b = Bench::new();
    // La versione chiesta al collegamento ha avuto risposta: senza, la GCS la
    // chiederebbe di nuovo dopo 2 s, a ragione.
    b.until("versione", |b| {
        b.read(|s| s.link.state == LinkState::Connected && s.vehicle.firmware.is_some())
    });
    assert_eq!(counts(&b), (FLOWS, 1));
    b.fake.pause_heartbeat(HELD);
    b.until("Lost", |b| b.state() == LinkState::Lost);
    b.fake.end_pause();
    b.until("flussi e versione di nuovo", |b| {
        let (i, v) = counts(b);
        i >= 2 * FLOWS && v >= 2
    });
    // Meno di `RESUME_GAP` (2 s) dopo: nessun giro in più.
    b.run_for(Duration::from_millis(1500));
    assert_eq!(counts(&b), (2 * FLOWS, 2), "intervalli e versioni");
    assert_eq!(b.read(|s| s.link.resumed_after_gap), 1);
}
