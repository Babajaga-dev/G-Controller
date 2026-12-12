//! Il runtime del pilota (task 18) con il veicolo finto e il joypad finto: il worker vero
//! e il finto. Nessun joypad vero, nessuna scheda vera.
//!
//! Il runtime e il lettore del joypad girano a passi sullo stesso orologio virtuale
//! (`PilotRuntime::stepped`, `stepped_reader`): un passo è un giro del pilota ogni
//! `SEND_PERIOD`, con quattro letture del joypad prima. Anche il worker e il finto vanno
//! a passi (`SteppedNet`, sul trasporto in memoria), con un'ora che non resta mai
//! indietro rispetto a quella del pilota, come il tempo vero di prima. Così i gesti, le perdite e i tempi della procedura non dipendono dal carico
//! della macchina: nessuna prova si ripete. Le attese sono di eventi (una risposta del
//! finto, uno stato), con la scadenza `LONG_WAIT` in ora virtuale. Il worker e il finto
//! sono thread veri, su UDP, solo nelle prove che misurano il thread del pilota o che
//! riaprono il collegamento (`Setup::real_net`).

use std::cell::{Cell, RefCell};
use std::path::PathBuf;
use std::sync::{Arc, PoisonError, RwLock, RwLockReadGuard, RwLockWriteGuard};
use std::thread;
use std::time::{Duration, Instant};

use gc_core::calib::CalRequest;
use gc_core::link::{Command, Gcs, KillCause, LinkState, Shared};
use gc_core::params::Download;
use gc_core::pilot::bench::{BenchObs, BenchStep};
use gc_core::pilot::bench_run::BenchIdentity;
use gc_core::pilot::config::{
    BenchPass, ConfigError, ConfigIssue, PadConfig, PadStore, PassFacts, StepAttempts,
    BENCH_WITHDRAWN, BENCH_WITHDRAWN_IN_FILE,
};
use gc_core::pilot::fake::{fake_pad, FakePadHandle, FAKE_GUID, FAKE_MAPPING, FAKE_NAME};
use gc_core::pilot::gestures::{hold_time, validate, KillCancel, KillGesture};
use gc_core::pilot::input::{spawn_reader, stepped_reader, PadSlot, ReaderHandle, SteppedReader};
use gc_core::pilot::preflight::{CheckState, EchoVerdict, IDENTITY_ITEM};
use gc_core::pilot::runtime::{
    KillFollowUp, PilotHandle, PilotRuntime, PilotStatus, PilotStepper, RuntimeOptions,
    ARM_OVERRIDDEN, BENCH_CHANGED, FAKE_PAD_PASS, FAKE_PAD_SIM_ONLY, INTENT_LATE, MAPPING_CHANGED,
    NO_SDL_MAPPING, PILOT_STOPPED, SCREEN_CALIBRATING, SIMULATOR_PASS,
};
use gc_core::pilot::safety::{
    FallbackKind, SafetyState, ALREADY_ACTIVE, BENCH_ARM_REFUSED, DRY_RUN_NOT_IDLE, NOT_ACTIVE,
    SCREEN_ARM_PENDING, SCREEN_MAY_BE_GUIDED_DISARMED, SCREEN_NOT_FLYING, SCREEN_STAYS_GUIDED,
    SCREEN_STAYS_GUIDED_DISARMED, SCREEN_TAKEOFF_ARM_FIRST, SCREEN_TAKEOFF_OVERRIDDEN,
};
use gc_core::pilot::{
    Action, Activation, CommandResult, FlightMode, Gesture, Intent, Interruption, ManualControl,
    PadAxis, PadButton, PadHealth, Refusal, VehicleCommand, ECHO_STABLE, ECHO_STILL_US,
    GUIDED_MODE, LIFE_SILENCE, READ_PERIOD, SEND_PERIOD,
};
use gc_core::sim::{joypad_params, FakeVehicle};
use gc_core::stepped::{SteppedNet, NET_STEP};
use gc_core::transport::Endpoint;
use mavlink::dialects::ardupilotmega::{MavCmd, MavMessage, COMMAND_LONG_DATA};

mod common;
use common::{listening_gcs, wait_for, LONG_WAIT};

/// Il passo dell'attesa nelle prove del thread vero.
const POLL: Duration = Duration::from_millis(5);
/// «Arma / disarma» (LB + RB) tenuto un po' più di 1,5 s.
const ARM_HOLD: Duration = Duration::from_millis(1600);
/// Le attivazioni al più con il thread vero del lettore, in `Rig::activation`.
const ACTIVATION_TRIES: usize = 3;
/// «Riprendi il comando» (A) tenuto un po' più di 1 s.
const RESUME_HOLD: Duration = Duration::from_millis(1100);
/// «Spegni i motori» (Back + Start) tenuto un po' più di 1 s.
const KILL_HOLD: Duration = Duration::from_millis(1100);
/// Il Loiter della perdita parte entro questo tempo dalla perdita (piano, task 18).
const LOITER_WITHIN: Duration = Duration::from_millis(250);
/// Una caduta del collegamento più lunga della ripresa (2 s), che toglie la conferma
/// dell'identità, e più corta di `KILL_RESEND_MAX_AGE`.
const SHORT_DROP: Duration = Duration::from_millis(2200);
/// L'HEARTBEAT del finto nelle prove, più fitto del secondo della scheda: una ripresa
/// (`RESUME_GAP`, 2 s senza HEARTBEAT al worker) vuole dieci HEARTBEAT persi. Le prove
/// che vogliono un silenzio lo fanno (`drop_link`, `pause_heartbeat`).
const BEAT: Duration = Duration::from_millis(200);
/// Il limite delle attese del solo worker (senza giri del pilota): si raggiunge solo se
/// la prova fallisce.
const WORKER_WAIT: Duration = Duration::from_secs(30);
/// L'UID della scheda finta nelle prove dell'identità.
const UID: u64 = 0x5EA_C0DE;
const LOITER: f32 = 5.0;
const RTL: f32 = 6.0;
const LAND: f32 = 9.0;
const FORCE: f32 = 21196.0;
/// Una mappa di SDL diversa da quella del joypad finto.
const OTHER_MAPPING: &str = "00000000000000000000000000000001,Altro,a:b1,platform:Windows,";

/// Le prove che chiudono e riaprono la porta della GCS (Scollega e Collega) la tengono da
/// sole: nessun'altra prova del processo apre intanto una porta effimera che potrebbe
/// prendersela (revisione B del task 18, m-12).
static PORTS: RwLock<()> = RwLock::new(());

/// La parte di `PORTS` che una prova tiene.
enum Ports {
    Shared {
        _guard: RwLockReadGuard<'static, ()>,
    },
    Exclusive {
        _guard: RwLockWriteGuard<'static, ()>,
    },
}

/// La prova al banco valida per `c` con la mappa del joypad finto.
fn passed(mut c: PadConfig) -> PadConfig {
    c.bench =
        Some(BenchPass::for_config(&c, FAKE_MAPPING, facts("2026-12-01")).expect("prova valida"));
    c
}

fn facts(date: &str) -> PassFacts {
    PassFacts {
        date: date.into(),
        gc_version: "prova".into(),
        sdl_version: "3.4.20".into(),
        board: "finta".into(),
        measures: Vec::new(),
        attempts: vec![StepAttempts {
            step: "Eco delle levette".into(),
            discarded: 0,
            failures: 0,
        }],
    }
}

/// Un'identità che non è di nessuno: per i rifiuti che vengono prima del confronto.
fn nobody() -> BenchIdentity {
    BenchIdentity::new(
        "00000000000000000000000000000000",
        0,
        gc_core::link::BoardIdentity {
            system: 0,
            component: 0,
            uid: gc_core::link::BoardUid::NotReported,
        },
    )
}

/// Registra la prova per il joypad, la configurazione e la scheda di adesso (quelli fissati
/// all'avvio di una prova senza cambi); se adesso non si sanno, per nessuno.
fn record(pilot: &PilotHandle, date: &str) -> Result<(), ConfigError> {
    let tested = pilot
        .bench_identity(&pilot.status())
        .unwrap_or_else(|_| nobody());
    pilot.record_bench_pass(facts(date), &tested)
}

/// Come preparare la prova.
struct Setup {
    params: Vec<(String, f32)>,
    store: PadStore,
    gps_fix: u8,
    uid: u64,
    /// Il periodo dell'HEARTBEAT del finto.
    beat: Duration,
    activate: Option<Activation>,
    version: bool,
    /// Il runtime con il suo thread vero, non a passi.
    thread: bool,
    /// La prova chiude e riapre la porta della GCS.
    exclusive: bool,
    /// Il runtime sa che il joypad è quello finto (`RuntimeOptions::fake_pad`).
    fake_pad: bool,
    /// Il collegamento è aperto come simulatore (`Command::ConnectSimulator`).
    simulator: bool,
}

impl Setup {
    /// L'aiutante del piano: parametri del cancello, AltHold, GPS 3D, prova valida in
    /// memoria, joypad finto scelto e attivato per il volo.
    fn flight() -> Setup {
        let mut store = PadStore::in_memory();
        store
            .save(&passed(PadConfig::defaults(FAKE_GUID, FAKE_NAME)))
            .expect("salvata");
        Setup {
            params: joypad_params(),
            store,
            gps_fix: 3,
            uid: UID,
            beat: BEAT,
            activate: Some(Activation::Flight),
            version: true,
            thread: false,
            exclusive: false,
            fake_pad: false,
            simulator: false,
        }
    }

    fn idle() -> Setup {
        Setup {
            activate: None,
            ..Setup::flight()
        }
    }

    /// Il worker e il finto sono thread veri, su UDP: il thread vero del pilota non fa
    /// passi, e il simulatore e la riapertura della porta vogliono un socket.
    fn real_net(&self) -> bool {
        self.thread || self.simulator || self.exclusive
    }
}

/// Chi fa girare il runtime e il lettore.
enum Drive {
    /// Il thread vero del runtime e quello del lettore.
    Thread { _reader: ReaderHandle },
    /// A passi, all'ora virtuale `now`.
    Steps {
        reader: Option<Box<SteppedReader>>,
        pilot: Box<PilotStepper>,
        now: Instant,
    },
}

/// La prova: GCS, veicolo finto, joypad finto con il suo lettore, runtime.
struct Rig {
    gcs: Gcs,
    /// La porta della GCS, solo con il worker vero (`Setup::real_net`).
    listen: Option<std::net::SocketAddr>,
    vehicle: FakeVehicle,
    pad: FakePadHandle,
    pilot: PilotHandle,
    drive: RefCell<Drive>,
    /// Il worker e il finto a passi; `None` con quelli veri (`Setup::real_net`). Fuori da
    /// `drive`: le attese dentro il giro del pilota (`step_between`) li fanno girare.
    net: RefCell<Option<SteppedNet>>,
    /// L'ultima `drop_short`: le riprese contate prima e l'istante.
    dropped: RefCell<Option<(u32, Instant)>>,
    /// I giri a passi che hanno dato un MANUAL_CONTROL (`PilotStatus::sent`): un limite
    /// sopra di quelli messi nella coda del worker.
    generated: Cell<u64>,
    /// Solo con il worker vero: le prove a passi non aprono porte.
    _ports: Option<Ports>,
}

impl Rig {
    fn start(s: Setup) -> Rig {
        let (gps, uid, version, beat) = (s.gps_fix, s.uid, s.version, s.beat);
        let setup = move |v: &FakeVehicle| {
            // La scheda già allineata, come in volo: l'accensione a freddo non
            // darebbe la posizione che il Loiter e l'RTL della perdita chiedono.
            v.start_aligned();
            v.set_calibrated(true);
            v.set_mode(2);
            v.set_gps_fix(gps);
            v.set_uid(uid);
            v.answer_version(version);
            v.set_heartbeat_period(beat);
        };
        let start = Instant::now();
        let (gcs, vehicle, listen, net, ports) = if s.real_net() {
            let ports = if s.exclusive {
                Ports::Exclusive {
                    _guard: PORTS.write().unwrap_or_else(PoisonError::into_inner),
                }
            } else {
                Ports::Shared {
                    _guard: PORTS.read().unwrap_or_else(PoisonError::into_inner),
                }
            };
            let (gcs, listen) = listening_gcs();
            let vehicle = FakeVehicle::with_setup(listen, s.params, setup);
            if s.simulator {
                // Il simulatore è il veicolo finto partito qui: il collegamento ascolta
                // solo il suo socket.
                let fake = vehicle.local_addr().expect("socket del finto");
                gcs.send(Command::ConnectSimulator { listen, fake });
                assert!(wait_for(&gcs, LONG_WAIT, |sh| sh.link.simulator));
            }
            (gcs, vehicle, Some(listen), None, Some(ports))
        } else {
            let (gcs, vehicle, net) = SteppedNet::start(s.params, setup, false, start);
            (gcs, vehicle, None, Some(net), None)
        };
        let (factory, pad) = fake_pad();
        let slot = PadSlot::new();
        let opts = RuntimeOptions {
            sim: true,
            aux: vec![],
            fake_pad: s.fake_pad,
        };
        let (pilot, drive) = if s.thread {
            let reader = spawn_reader(factory, Arc::clone(&slot));
            let pilot = PilotRuntime::start(gcs.clone(), slot, s.store, opts);
            (pilot, Drive::Thread { _reader: reader })
        } else {
            let reader = stepped_reader(factory, Arc::clone(&slot)).map(Box::new);
            let (pilot, stepper) = PilotRuntime::stepped(gcs.clone(), slot, s.store, opts);
            let drive = Drive::Steps {
                reader,
                pilot: Box::new(stepper),
                // Con il worker vero l'ora del pilota parte adesso, dopo il collegamento
                // aperto: i passi non vanno mai avanti rispetto al tempo vero.
                now: if net.is_some() { start } else { Instant::now() },
            };
            (pilot, drive)
        };
        pilot.select_pad(Some(FAKE_GUID.into()));
        let rig = Rig {
            gcs,
            listen,
            vehicle,
            pad,
            pilot,
            drive: RefCell::new(drive),
            net: RefCell::new(net),
            dropped: RefCell::new(None),
            generated: Cell::new(0),
            _ports: ports,
        };
        rig.gcs_until("la GCS si collega al finto", |sh| {
            sh.link.state == LinkState::Connected
                && matches!(sh.params.state(), Download::Complete)
                && (!version || sh.link.identity_confirmed)
        });
        // Un giro dopo: il pilota ha letto lo stato aspettato (lo scaricamento completo),
        // non solo il worker.
        rig.step();
        if let Some(kind) = s.activate {
            rig.activate(kind);
        }
        rig
    }

    /// L'ora del pilota: virtuale a passi, vera con il thread.
    fn now(&self) -> Instant {
        match &*self.drive.borrow() {
            Drive::Thread { .. } => Instant::now(),
            Drive::Steps { now, .. } => *now,
        }
    }

    /// La porta della GCS: solo le prove con il worker vero (`Setup::real_net`) ne hanno una.
    fn listen(&self) -> std::net::SocketAddr {
        self.listen.expect("una prova con il worker vero")
    }

    /// L'ora del worker: quella dei suoi passi, o quella vera con il worker vero.
    fn net_now(&self) -> Instant {
        self.net
            .borrow()
            .as_ref()
            .map_or_else(Instant::now, SteppedNet::now)
    }

    /// Il worker e il finto a passi fino a `end` (non indietro); con quelli veri, un'attesa
    /// di tempo vero fino a `end`.
    fn net_to(&self, end: Instant) {
        match self.net.borrow_mut().as_mut() {
            Some(net) => net.run_to(end),
            None => thread::sleep(end.saturating_duration_since(Instant::now())),
        }
    }

    /// Aspetta `cond` senza giri del pilota, entro `limit` dell'ora del worker: il worker e
    /// il finto vanno avanti, l'ora del pilota resta ferma. `false` se non arriva.
    fn net_until(&self, limit: Duration, mut cond: impl FnMut() -> bool) -> bool {
        let end = self.net_now() + limit;
        loop {
            if cond() {
                return true;
            }
            let now = self.net_now();
            if now >= end {
                return false;
            }
            self.net_to(now + NET_STEP);
        }
    }

    /// Un passo: quattro letture del joypad e un giro del pilota, `SEND_PERIOD` dopo il
    /// passo di prima. Con il thread vero, un'attesa breve.
    fn step(&self) {
        self.advance(SEND_PERIOD, true, true);
    }

    /// Avanza l'ora di `d`, con le letture del joypad ogni `READ_PERIOD` se `read` e, se
    /// `pilot`, un giro del pilota alla fine: senza letture il lettore è fermo, senza giro il
    /// pilota resta fermo (un thread rallentato dal PC). Il worker e il finto arrivano
    /// almeno a quell'ora, e trattano subito quello che il giro ha messo in coda.
    fn advance(&self, d: Duration, read: bool, pilot: bool) {
        self.advance_between(d, read, pilot, || {});
    }

    /// Come `advance`, con `between` dentro il giro del pilota (`PilotStepper::step_between`).
    fn advance_between(&self, d: Duration, read: bool, pilot: bool, between: impl FnOnce()) {
        let mut drive = self.drive.borrow_mut();
        let Drive::Steps {
            reader,
            pilot: stepper,
            now,
        } = &mut *drive
        else {
            thread::sleep(POLL);
            return;
        };
        let end = *now + d;
        // Le letture cadono fra un giro e l'altro, l'ultima un periodo prima del giro: la
        // fotografia ha sempre un'ora diversa da quella del giro.
        let mut t = *now;
        while read && t < end {
            self.net_to(t);
            if let Some(r) = reader.as_mut() {
                r.turn_at(t);
            }
            t += READ_PERIOD;
        }
        self.net_to(end);
        *now = end;
        stepper.set_clock(end);
        if pilot {
            stepper.step_between(end, between);
            if self.pilot.status().sent.is_some() {
                self.generated.set(self.generated.get() + 1);
            }
        }
        drop(drive);
        if let Some(net) = self.net.borrow_mut().as_mut() {
            net.turn();
        }
    }

    /// Un passo come `step`, con `between` dentro il giro del pilota, dopo la sua lettura
    /// dello stato condiviso e prima dei suoi invii (solo a passi: con il thread vero
    /// `between` non gira).
    fn step_between(&self, between: impl FnOnce()) {
        self.advance_between(SEND_PERIOD, true, true, between);
    }

    /// Le ore di pressione ricordate per gli arresti (solo a passi).
    fn kill_press_times(&self) -> Vec<Instant> {
        match &*self.drive.borrow() {
            Drive::Steps { pilot, .. } => pilot.kill_press_times(),
            Drive::Thread { .. } => Vec::new(),
        }
    }

    /// Il pilota va in panico al prossimo giro (solo a passi).
    fn crash_next(&self) {
        if let Drive::Steps { pilot, .. } = &mut *self.drive.borrow_mut() {
            pilot.crash_next();
        }
    }

    /// Passi finché `f` dà un valore, entro `LONG_WAIT` dell'ora del pilota.
    fn until<T>(&self, what: &str, mut f: impl FnMut() -> Option<T>) -> T {
        let deadline = self.now() + LONG_WAIT;
        loop {
            if let Some(t) = f() {
                return t;
            }
            assert!(
                self.now() < deadline,
                "{what}: {:#?}",
                brief(&self.pilot.status())
            );
            self.step();
        }
    }

    fn status_until(&self, what: &str, cond: impl Fn(&PilotStatus) -> bool) -> PilotStatus {
        self.until(what, || {
            let s = self.pilot.status();
            cond(&s).then_some(s)
        })
    }

    fn gcs_until(&self, what: &str, cond: impl Fn(&Shared) -> bool) {
        self.until(what, || self.gcs.read(&cond).then_some(()));
    }

    /// Aspetta `cond` nello stato del worker senza giri del pilota: la sua ora resta
    /// ferma, qualunque sia il tempo che il worker e il finto ci mettono.
    fn worker_until(&self, what: &str, cond: impl Fn(&Shared) -> bool) {
        assert!(
            self.worker_within(WORKER_WAIT, cond),
            "{what}: {:#?}",
            brief(&self.pilot.status())
        );
    }

    /// Come `worker_until`, entro `limit`: `false` se `cond` non arriva.
    fn worker_within(&self, limit: Duration, cond: impl Fn(&Shared) -> bool) -> bool {
        self.net_until(limit, || self.gcs.read(&cond))
    }

    /// Al più `max` passi finché `cond` vale per lo stato del pilota: un limite in ora
    /// del pilota, non in tempo vero.
    fn steps_until(
        &self,
        what: &str,
        max: u32,
        cond: impl Fn(&PilotStatus) -> bool,
    ) -> PilotStatus {
        for _ in 0..max {
            self.step();
            let s = self.pilot.status();
            if cond(&s) {
                return s;
            }
        }
        panic!("{what} dopo {max} giri: {:#?}", brief(&self.pilot.status()));
    }

    /// L'ora del pilota quando `cond` diventa vera.
    fn first(&self, what: &str, cond: impl Fn() -> bool) -> Instant {
        self.until(what, || cond().then(|| self.now()))
    }

    /// Passi per `d` di ora del pilota.
    fn run_for(&self, d: Duration) {
        let end = self.now() + d;
        while self.now() < end {
            self.step();
        }
    }

    /// Attiva il joypad appena i blocchi dell'attivazione sono tolti.
    fn activate(&self, kind: Activation) {
        if kind == Activation::Bench {
            self.pilot.send(Intent::ConfirmPropsOff(true));
        }
        self.status_until("blocchi dell'attivazione", |s| match kind {
            Activation::Flight => s.flight_blockers.is_empty(),
            Activation::Bench => s.bench_blockers.is_empty(),
        });
        let ready = self.activation(kind);
        // Al primo giro da attivato i pulsanti già premuti nascono muti: i gesti della
        // prova cominciano dopo.
        self.status_until("gesti attivi", |s| s.ticks >= ready.ticks + 3);
    }

    /// Manda l'attivazione e aspetta Pronto. Con il thread vero del lettore il segnale di
    /// vita del joypad (`LIFE_SILENCE`) va sul tempo vero: sotto carico può mancare proprio
    /// al giro dell'attivazione, che è rifiutata. Quel giro non vale, e si rifà, al più
    /// `ACTIVATION_TRIES` volte; a passi il lettore va sull'ora del pilota e il rifiuto non c'è.
    fn activation(&self, kind: Activation) -> PilotStatus {
        let thread = matches!(&*self.drive.borrow(), Drive::Thread { .. });
        let tries = if thread { ACTIVATION_TRIES } else { 1 };
        for _ in 0..tries {
            let from = self.now();
            self.pilot.send(Intent::Activate(kind, None));
            let s = self.status_until("attivazione", |s| {
                s.state == SafetyState::Ready
                    || (thread
                        && s.notices.iter().any(|(at, n)| {
                            *at >= from
                                && n.starts_with("Non si attiva")
                                && n.contains("Joypad vivo")
                        }))
            });
            if s.state == SafetyState::Ready {
                return s;
            }
        }
        panic!(
            "attivazione rifiutata {tries} volte: {:#?}",
            brief(&self.pilot.status())
        );
    }

    /// I controlli prima dell'armamento a posto.
    fn checks_pass(&self) {
        self.status_until("controlli prima dell'armamento", |s| {
            s.preflight
                .iter()
                .all(|c| !matches!(c.state, CheckState::Fail))
        });
    }

    /// Arma con «Arma / disarma» appena i controlli prima dell'armamento sono a posto, e
    /// aspetta l'HEARTBEAT armato. Prima della tenuta l'identità della scheda è confermata
    /// (aspettata senza giri): l'Arm la vuole.
    fn arm(&self) {
        self.arm_with(|rig| {
            rig.hold(
                &[PadButton::LeftShoulder, PadButton::RightShoulder],
                ARM_HOLD,
            )
        });
    }

    /// Come `arm`, con la pressione `press` al posto della tenuta di «Arma / disarma» (per
    /// esempio «Arma» della schermata di volo).
    fn arm_with(&self, press: impl Fn(&Self)) {
        self.checks_pass();
        self.worker_until("identità confermata", |s| s.link.identity_confirmed);
        press(self);
        self.status_until("scheda armata", |s| {
            s.armed == Some(true) && s.state == SafetyState::Command
        });
    }

    /// Come `arm`, con l'Arm accettato dalla scheda (un COMMAND_ACK).
    fn arm_acked(&self) {
        self.arm();
        assert!(
            self.pilot
                .status()
                .commands
                .iter()
                .any(|c| c.cmd == VehicleCommand::Arm && c.result == Some(CommandResult::Accepted)),
            "Arm senza COMMAND_ACK accettato"
        );
    }

    /// Tiene premuti `buttons` per `d` di ora del pilota, poi li lascia.
    fn hold(&self, buttons: &[PadButton], d: Duration) {
        for b in buttons {
            self.pad.set_button(*b, true);
        }
        self.run_for(d);
        for b in buttons {
            self.pad.set_button(*b, false);
        }
        self.step();
    }

    /// I COMMAND_LONG `cmd` ricevuti dal finto finora.
    fn commands(&self, cmd: MavCmd) -> Vec<COMMAND_LONG_DATA> {
        self.vehicle
            .received()
            .into_iter()
            .filter_map(|m| match m {
                MavMessage::COMMAND_LONG(c) if c.command == cmd => Some(c),
                _ => None,
            })
            .collect()
    }

    fn modes(&self, mode: f32) -> usize {
        self.commands(MavCmd::MAV_CMD_DO_SET_MODE)
            .iter()
            .filter(|c| c.param2 == mode)
            .count()
    }

    fn kills(&self) -> usize {
        self.commands(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM)
            .iter()
            .filter(|c| c.param2 == FORCE)
            .count()
    }

    fn notices(&self) -> Vec<String> {
        self.pilot
            .status()
            .notices
            .into_iter()
            .map(|(_, n)| n)
            .collect()
    }

    fn has_notice(&self, needle: &str) -> bool {
        self.notices().iter().any(|n| n.contains(needle))
    }

    /// I MANUAL_CONTROL partiti dal worker.
    fn manual_sent(&self) -> u64 {
        self.gcs.read(|s| s.manual.sent)
    }

    fn stop(self) {
        self.vehicle.stop();
    }
}

/// Lo stato in breve, per i messaggi dei test.
fn brief(s: &PilotStatus) -> (SafetyState, Option<bool>, Vec<String>, Vec<String>) {
    (
        s.state,
        s.armed,
        s.flight_blockers.clone(),
        s.notices.iter().map(|(_, n)| n.clone()).collect(),
    )
}

/// Le voci della cronologia `kind` con il loro istante.
fn kills_of(s: &PilotStatus) -> Vec<KillGesture> {
    s.timeline
        .iter()
        .filter_map(|o| match o {
            BenchObs::Kill { gesture, .. } => Some(*gesture),
            _ => None,
        })
        .collect()
}

fn no_pad_lost(s: &PilotStatus) {
    assert!(
        !kills_of(s).contains(&KillGesture::Cancelled(KillCancel::PadLost)),
        "tenuta annullata come una perdita: {:?}",
        kills_of(s)
    );
}

fn neutral(m: &ManualControl) -> bool {
    *m == ManualControl::NEUTRAL
}

/// I MANUAL_CONTROL che il worker ha preso dal runtime: partiti, o caduti perché
/// rimasti in coda oltre `SNAPSHOT_MAX_AGE` (il worker rallentato dal PC). Un giro del
/// runtime ne mette in coda uno.
fn manual_taken(s: &Shared) -> u64 {
    s.manual.sent + s.manual.dropped_stale
}

/// I MANUAL_CONTROL che il worker ha trattato, con ogni esito: anche quelli che non
/// partono (senza bersaglio, senza collegamento, del flusso di prima, rifiutati senza
/// l'identità dimostrata, l'errore d'invio). Ogni MANUAL_CONTROL messo in coda ne ha uno.
fn manual_processed(s: &Shared) -> u64 {
    let m = &s.manual;
    m.sent
        + m.dropped_stale
        + m.dropped_no_target
        + m.dropped_no_link
        + m.dropped_old_stream
        + m.refused_unconfirmed
        + m.send_errors
}

/// I conti del worker a coda vuota (`manual_base`).
#[derive(Clone, Copy)]
struct ManualBase {
    processed: u64,
    taken: u64,
    /// Le riprese e i riavvii contati: dopo uno di loro l'identità è da riconfermare.
    returns: (u32, u32),
}

/// Dopo `ticks` giri dalla base: il worker ha trattato esattamente un MANUAL_CONTROL per
/// giro, e li ha presi tutti tranne al più il primo, che dopo la fermata vuole l'identità
/// dimostrata (`refused_unconfirmed` se il worker la sta riconfermando). Nessun chiamante
/// vuole una caduta: con l'HEARTBEAT ogni `BEAT` una ripresa o un riavvio nel tratto è
/// già un fatto anomalo, e fa fallire invece di spegnere il controllo sui presi.
fn assert_one_per_tick(rig: &Rig, base: ManualBase, ticks: u64, what: &str) {
    assert!(
        rig.worker_within(WORKER_WAIT, |s| manual_processed(s)
            == base.processed + ticks),
        "{what}: {} MANUAL_CONTROL trattati dal worker in {ticks} giri",
        rig.gcs.read(manual_processed) - base.processed
    );
    let (taken, returns) = rig.gcs.read(|s| {
        (
            manual_taken(s) - base.taken,
            (s.link.resumed_after_gap, s.link.reboots),
        )
    });
    assert_eq!(
        returns, base.returns,
        "{what}: ripresa o riavvio non voluti nel tratto"
    );
    assert!(
        taken + 1 >= ticks,
        "{what}: {taken} MANUAL_CONTROL presi in {ticks} giri: {:?}",
        rig.gcs.read(|s| s.manual.clone())
    );
}

/// La base per contare i MANUAL_CONTROL di un tratto: il worker prende in ordine, quindi
/// una fermata messa in coda dopo i giri di prima, vista presa, dice che anche i loro
/// MANUAL_CONTROL sono presi e nessuno di quel tratto finisce nel conto dopo. Il primo
/// giro dopo la fermata riparte con l'identità dimostrata. Dà i conti a coda vuota.
fn manual_base(rig: &Rig) -> ManualBase {
    rig.gcs.send(Command::ManualPause);
    assert!(
        rig.worker_within(LONG_WAIT, |s| s.manual.last_sent.is_none()),
        "la fermata non è stata presa"
    );
    rig.gcs.read(|s| ManualBase {
        processed: manual_processed(s),
        taken: manual_taken(s),
        returns: (s.link.resumed_after_gap, s.link.reboots),
    })
}

/// La somma dei giri saltati (`LateTick`) registrati dopo la voce n. `seq` della
/// cronologia.
fn missed_after(s: &PilotStatus, seq: u64) -> u64 {
    let newer = usize::try_from(s.timeline_seq.saturating_sub(seq)).unwrap_or(usize::MAX);
    s.timeline
        .iter()
        .skip(s.timeline.len().saturating_sub(newer))
        .map(|o| match o {
            BenchObs::LateTick { missed, .. } => u64::from(*missed),
            _ => 0,
        })
        .sum()
}

/// La frequenza esatta, in tempo virtuale: 100 giri a `SEND_PERIOD` danno 100
/// MANUAL_CONTROL e nessun giro saltato; un giro 60 ms dopo il precedente salta i due
/// della griglia (`LateTick { missed: 2 }`) e ne manda uno solo.
#[test]
fn stream_runs_at_50_hz_while_active() {
    let rig = Rig::start(Setup::flight());
    let taken0 = manual_base(&rig);
    let s0 = rig.pilot.status();
    for _ in 0..100 {
        rig.step();
    }
    let s1 = rig.pilot.status();
    assert_eq!(s1.ticks - s0.ticks, 100);
    assert_eq!(s1.late_ticks, s0.late_ticks);
    assert_eq!(missed_after(&s1, s0.timeline_seq), 0);
    assert_one_per_tick(&rig, taken0, 100, "100 giri");
    rig.advance(Duration::from_millis(60), true, true);
    let s2 = rig.pilot.status();
    assert_eq!(s2.ticks - s1.ticks, 1);
    assert_eq!(s2.late_ticks, s1.late_ticks + 1);
    assert_eq!(missed_after(&s2, s1.timeline_seq), 2);
    assert_one_per_tick(&rig, taken0, 101, "il giro in ritardo");
    // Quelli partiti arrivano tutti al veicolo finto.
    let sent = rig.manual_sent();
    rig.net_until(LONG_WAIT, || rig.vehicle.manual_count() >= sent);
    assert_eq!(rig.vehicle.manual_count(), sent);
    for (_, m) in rig.vehicle.manual_controls() {
        assert!((0..=1000).contains(&m.z), "{m:?}");
        assert!(![m.x, m.y, m.z, m.r].contains(&i16::MAX), "{m:?}");
        assert_eq!((m.buttons, m.buttons2), (0, 0));
    }
    rig.stop();
}

/// Task 21 del joypad: lo stato pubblica gli ingressi dell'eco (l'uscita confrontata e
/// RC_CHANNELS 1-4 recenti) e gli invii del worker, così la scheda «Levette» mostra il
/// confronto e il flusso dallo stesso giro della fascia. Con l'eco giusta le due metà
/// stanno insieme: il PWM del modello della scheda per l'uscita è RC_CHANNELS.
#[test]
fn the_status_publishes_the_echo_inputs_and_the_stream() {
    let rig = Rig::start(Setup::flight());
    let s = rig.status_until("eco giusta", |s| {
        s.echo == gc_core::pilot::preflight::EchoVerdict::Ok
    });
    let sent = s.echo_sent.expect("l'uscita confrontata");
    let rc = s.echo_rc.expect("RC_CHANNELS recente");
    let board = s.board.expect("modello della scheda");
    let expected = board.pwm(&sent);
    assert!(
        expected
            .iter()
            .zip(rc)
            .all(|(e, g)| gc_core::pilot::preflight::echo_channel_ok(*e, g)),
        "{expected:?} {rc:?}"
    );
    assert!(s.manual.sent > 0, "{:?}", s.manual);
    assert!(s.manual.last_sent.is_some());
    assert!(s.manual.sent <= rig.manual_sent());
    rig.stop();
}

#[test]
fn nothing_is_sent_before_activation() {
    let rig = Rig::start(Setup::idle());
    rig.status_until("blocchi", |s| s.flight_blockers.is_empty() && s.ticks > 50);
    rig.run_for(Duration::from_secs(1));
    assert_eq!(rig.vehicle.manual_count(), 0);
    assert!(rig
        .commands(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM)
        .is_empty());
    assert!(rig.commands(MavCmd::MAV_CMD_DO_SET_MODE).is_empty());
    rig.stop();
}

/// Una perdita in volo, sull'orologio del pilota: la levetta deflessa fino alla perdita,
/// Loiter entro `LOITER_WITHIN`, il ripiego `mode` a 5 s, e per tutto il tempo fra i due
/// un MANUAL_CONTROL neutro a ogni giro, partito dal worker.
fn loss_in_flight(gps_fix: u8, fallback: f32) {
    let rig = Rig::start(Setup {
        gps_fix,
        ..Setup::flight()
    });
    rig.arm();
    rig.vehicle.set_flying(true);
    rig.pad.set_axis(PadAxis::RightY, -1.0);
    let live = rig.status_until("levetta deflessa", |s| s.sent.is_some_and(|m| m.x() > 0));
    assert!(!neutral(&live.sent.expect("flusso")));
    // Revisione 2 del task 19, m5: il ripiego annunciato si pubblica in ogni stato:
    // nessuno al comando, quello che partirà durante la perdita, nessuno dopo il ripiego.
    assert_eq!(live.planned_fallback, None, "al comando");
    let planned = if gps_fix >= 3 {
        FallbackKind::Rtl
    } else {
        FallbackKind::Land
    };
    let t0 = rig.now();
    rig.pad.set_silent(true);
    let since = rig.until("perdita", || match rig.pilot.status().state {
        SafetyState::Lost { since } => Some(since),
        _ => None,
    });
    assert!(since - t0 <= LOITER_WITHIN, "Loiter dopo {:?}", since - t0);
    let sent_at_loss = manual_base(&rig);
    let mut ticks = 0u64;
    let (at, kind) = loop {
        let s = rig.pilot.status();
        if let SafetyState::Fallback { kind, .. } = s.state {
            break (rig.now(), kind);
        }
        assert_eq!(s.planned_fallback, Some(planned), "durante la perdita");
        assert!(
            s.sent.as_ref().is_some_and(neutral),
            "levette non neutre: {:?}",
            s.sent
        );
        ticks += 1;
        rig.step();
    };
    assert_eq!(kind, planned, "il ripiego partito è quello annunciato");
    assert_eq!(rig.pilot.status().planned_fallback, None, "dopo il ripiego");
    let after = at - since;
    assert!(
        after >= Duration::from_secs(5) && after < Duration::from_secs(5) + SEND_PERIOD,
        "ripiego {kind:?} dopo {after:?}"
    );
    // Un MANUAL_CONTROL per giro, preso dal worker anche in ritardo (il PC carico).
    assert_one_per_tick(&rig, sent_at_loss, ticks, "durante la perdita");
    rig.first("ripiego ricevuto", || rig.modes(fallback) > 0);
    assert!(rig.modes(LOITER) > 0, "Loiter ricevuto");
    let loiter = rig.pilot.status().timeline.iter().any(|o| {
        matches!(
            o,
            BenchObs::CommandSent {
                cmd: VehicleCommand::SetMode(FlightMode::Loiter),
                ..
            }
        )
    });
    assert!(loiter, "Loiter fra gli invii del pilota");
    rig.stop();
}

#[test]
fn loss_in_flight_loiter_then_rtl_after_five_seconds() {
    loss_in_flight(3, RTL);
}

#[test]
fn loss_without_gps_lands_after_five_seconds() {
    loss_in_flight(0, LAND);
}

/// Revisione 2 del task 19, m5: con il collegamento giù durante la perdita il ripiego
/// annunciato non si sa più (i fatti della scheda sono vecchi): il runtime pubblica
/// `None`, e la fascia dice «—».
#[test]
fn the_planned_fallback_is_unknown_without_the_link() {
    let rig = Rig::start(Setup {
        gps_fix: 3,
        ..Setup::flight()
    });
    rig.arm();
    rig.vehicle.set_flying(true);
    rig.status_until("al comando", |s| s.state == SafetyState::Command);
    rig.pad.set_silent(true);
    rig.status_until("ripiego annunciato", |s| {
        matches!(s.state, SafetyState::Lost { .. }) && s.planned_fallback == Some(FallbackKind::Rtl)
    });
    rig.gcs.send(Command::Disconnect);
    let s = rig.status_until("ripiego ignoto", |s| s.planned_fallback.is_none());
    assert!(
        matches!(s.state, SafetyState::Lost { .. }),
        "ancora perso: {:?}",
        s.state
    );
    rig.stop();
}

#[test]
fn loss_on_the_ground_disarms() {
    let rig = Rig::start(Setup::flight());
    rig.arm();
    let seq = rig.pilot.status().timeline_seq;
    let taken0 = manual_base(&rig);
    let ticks0 = rig.pilot.status().ticks;
    rig.pad.set_silent(true);
    // A ogni giro: il flusso si ferma solo in uno stato che dice la scheda disarmata
    // dall'HEARTBEAT, e nella cronologia l'HEARTBEAT disarmato c'è già.
    let s = rig.until("flusso fermo", || {
        let s = rig.pilot.status();
        if s.sent.is_some() {
            return None;
        }
        assert_eq!(s.armed, Some(false), "fermato con la scheda non disarmata");
        Some(s)
    });
    let first = s.timeline_seq - s.timeline.len() as u64;
    let after = |f: &dyn Fn(&BenchObs) -> bool| {
        s.timeline
            .iter()
            .enumerate()
            .any(|(i, o)| first + i as u64 >= seq && f(o))
    };
    assert!(after(&|o| matches!(
        o,
        BenchObs::Vehicle { armed: false, .. }
    )));
    assert!(after(&|o| matches!(o, BenchObs::StreamStopped { .. })));
    // Nessun buco fra la perdita e la fine, sull'ora del pilota: nessun giro saltato, e
    // ogni giro prima di quello della fermata ha messo in coda un MANUAL_CONTROL che il
    // worker ha preso (anche in ritardo, il PC carico). I buchi misurati dal worker in
    // tempo vero li provano i suoi test con gli istanti dati.
    assert_eq!(missed_after(&s, seq), 0, "giri saltati");
    let ticks = s.ticks - ticks0 - 1;
    assert_one_per_tick(&rig, taken0, ticks, "buco nel flusso");
    rig.gcs_until("pausa nel worker", |s| s.manual.last_sent.is_none());
    let count = rig.manual_sent();
    rig.run_for(Duration::from_millis(200));
    assert_eq!(rig.manual_sent(), count, "il flusso continua");
    assert!(rig
        .commands(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM)
        .iter()
        .any(|c| c.param1 == 0.0 && c.param2 == 0.0));
    rig.stop();
}

#[test]
fn resume_needs_the_gesture_and_ramps() {
    let rig = Rig::start(Setup::flight());
    rig.arm();
    rig.vehicle.set_flying(true);
    rig.pad.set_silent(true);
    rig.status_until("perso", |s| matches!(s.state, SafetyState::Lost { .. }));
    rig.pad.set_silent(false);
    rig.status_until("attesa", |s| {
        matches!(s.state, SafetyState::AwaitResume { .. })
    });
    // Con la levetta fuori centro, senza il gesto: neutro a ogni giro.
    rig.pad.set_axis(PadAxis::RightY, -1.0);
    let end = rig.now() + Duration::from_millis(300);
    while rig.now() < end {
        rig.step();
        let s = rig.pilot.status();
        assert!(
            s.sent.as_ref().is_some_and(neutral),
            "levette vive senza il gesto"
        );
    }
    rig.pad.set_axis(PadAxis::RightY, 0.0);
    rig.run_for(Duration::from_millis(100));
    rig.pad.set_button(PadButton::South, true);
    let start = rig.until("rampa", || match rig.pilot.status().state {
        SafetyState::Ramp { start } => Some(start),
        _ => None,
    });
    rig.pad.set_axis(PadAxis::RightY, -1.0);
    rig.pad.set_button(PadButton::South, false);
    let full = rig.status_until("comando", |s| s.state == SafetyState::Command);
    rig.run_for(Duration::from_millis(100));
    // Il bersaglio è il valore sagomato, fermo in Comando.
    let target = full.sent.map(|m| m.x()).expect("uscita piena");
    assert_eq!(rig.pilot.status().sent.map(|m| m.x()), Some(target));
    let xs: Vec<(Instant, i16)> = rig
        .pilot
        .status()
        .timeline
        .iter()
        .filter_map(|o| match o {
            BenchObs::Sent { at, mc } if *at >= start => Some((*at, mc.x())),
            _ => None,
        })
        .collect();
    let reached = xs
        .iter()
        .find(|(_, x)| *x == target)
        .map(|(at, _)| *at - start)
        .expect("valore pieno");
    assert!(
        xs.iter().any(|(_, x)| *x > 0 && *x < target),
        "nessun valore intermedio: {xs:?}"
    );
    assert!(
        reached >= Duration::from_millis(360) && reached <= Duration::from_millis(440),
        "rampa in {reached:?}"
    );
    rig.stop();
}

#[test]
fn reader_stall_is_a_loss() {
    let rig = Rig::start(Setup::flight());
    rig.arm();
    rig.vehicle.set_flying(true);
    rig.pilot
        .slot()
        .stall_at_virtual(rig.now(), Duration::from_millis(300));
    rig.status_until("perso", |s| matches!(s.state, SafetyState::Lost { .. }));
    rig.first("Loiter", || rig.modes(LOITER) > 0);
    rig.stop();
}

#[test]
fn kill_combo_force_disarms() {
    let rig = Rig::start(Setup::flight());
    rig.arm();
    rig.hold(
        &[PadButton::Back, PadButton::Start],
        Duration::from_millis(500),
    );
    rig.run_for(Duration::from_millis(600));
    assert_eq!(rig.kills(), 0, "lasciati a 0,5 s");
    rig.hold(&[PadButton::Back, PadButton::Start], KILL_HOLD);
    let s = rig.pilot.status();
    no_pad_lost(&s);
    assert!(kills_of(&s).contains(&KillGesture::Fired), "nessuno scatto");
    rig.first("21196", || rig.kills() > 0);
    rig.status_until("disarmata", |s| s.armed == Some(false));
    rig.stop();
}

/// Il thread vero gira senza letture dello stato: in due finestre di 1 s di fila, senza
/// leggere lo stato, il veicolo riceve MANUAL_CONTROL in tutte e due. Poi, letti dopo, i
/// giri fatti e quelli saltati (`LateTick`, il PC carico) coprono tutta la griglia di
/// `SEND_PERIOD` della finestra: dopo il giro visto prima e fino a un giro finito dopo,
/// la griglia avanza di un passo per giro e per giro saltato, quindi la somma supera
/// `finestra / SEND_PERIOD − 1` qualunque sia il carico. La frequenza esatta la prova
/// `stream_runs_at_50_hz_while_active`, in tempo virtuale.
#[test]
fn runtime_runs_without_ui_reads() {
    let rig = Rig::start(Setup {
        thread: true,
        ..Setup::flight()
    });
    let s0 = rig.pilot.status();
    let t0 = Instant::now();
    let v0 = rig.vehicle.manual_count();
    // La finestra misurata, non un'attesa di sincronizzazione.
    thread::sleep(Duration::from_secs(1));
    let v1 = rig.vehicle.manual_count();
    thread::sleep(Duration::from_secs(1));
    let v2 = rig.vehicle.manual_count();
    let t1 = Instant::now();
    assert!(
        v1 > v0 && v2 > v1,
        "MANUAL_CONTROL ricevuti: {v0}, {v1}, {v2}"
    );
    // Due giri dopo la fine della finestra: il primo è finito dopo `t1`, e i suoi giri
    // saltati sono registrati prima che il secondo si conti.
    let ticks = rig.pilot.status().ticks;
    let deadline = Instant::now() + LONG_WAIT;
    let s1 = loop {
        let s = rig.pilot.status();
        if s.ticks >= ticks + 2 {
            break s;
        }
        assert!(Instant::now() < deadline, "il thread del pilota è fermo");
        thread::sleep(POLL);
    };
    let grid = (s1.ticks - s0.ticks) + missed_after(&s1, s0.timeline_seq);
    let window = t1.duration_since(t0).as_millis();
    let period = SEND_PERIOD.as_millis();
    assert!(
        u128::from(grid + 1) * period > window,
        "{grid} passi della griglia in {window} ms"
    );
    for (_, m) in rig.vehicle.manual_controls() {
        assert!((0..=1000).contains(&m.z), "{m:?}");
        assert!(![m.x, m.y, m.z, m.r].contains(&i16::MAX), "{m:?}");
        assert_eq!((m.buttons, m.buttons2), (0, 0));
    }
    rig.stop();
}

/// Con il joypad attivato e la scheda disarmata la configurazione non si salva: il motivo
/// è nello stato pubblicato prima del tentativo, e la configurazione resta quella.
#[test]
fn config_save_refused_while_the_stream_is_active() {
    let rig = Rig::start(Setup::flight());
    let s = rig.status_until("flusso", |s| s.sent.is_some());
    assert_eq!(s.armed, Some(false));
    assert_eq!(s.config_blocker(), None);
    assert_eq!(s.config_edit_blocker(), Some(ConfigError::Active));
    let c = rig.pilot.config().expect("configurazione");
    let mut changed = c.clone();
    changed.shaping.roll.expo_normal = 0.0;
    assert_eq!(rig.pilot.save_config(changed), Err(ConfigError::Active));
    let mut buttons = c.buttons.clone();
    buttons.bindings.retain(|b| b.action != Action::DriveToggle);
    assert_eq!(rig.pilot.save_buttons(buttons), Err(ConfigError::Active));
    assert_eq!(rig.pilot.config(), Some(c));
    rig.stop();
}

/// Salvare la sola forma legge la configurazione di adesso: una prova al banco registrata
/// dopo l'apertura della bozza resta nel file.
#[test]
fn save_shaping_keeps_what_was_recorded_meanwhile() {
    let rig = Rig::start(Setup::idle());
    rig.status_until("disarmata", |s| s.armed == Some(false));
    let old = rig.pilot.config().expect("configurazione");
    let mut shaping = old.shaping.clone();
    shaping.roll.expo_normal = 0.0;
    assert_eq!(record(&rig.pilot, "2026-12-02"), Ok(()));
    let passed = rig.pilot.config().expect("configurazione");
    assert!(passed.bench.is_some() && passed.bench != old.bench);
    assert_eq!(rig.pilot.save_shaping(shaping.clone()), Ok(()));
    let now = rig.pilot.config().expect("configurazione");
    assert_eq!(now.shaping, shaping);
    assert_eq!(now.bench, passed.bench);
    assert_eq!(now.buttons, passed.buttons);
    rig.stop();
}

/// Salvare la sola mappa dei pulsanti legge la configurazione di adesso (la forma e la
/// prova al banco registrate dopo l'apertura della bozza restano) e rivalida: una mappa
/// che `validate` rifiuta non si scrive, con i problemi del nucleo come motivo.
#[test]
fn save_buttons_keeps_the_rest_and_validates() {
    let rig = Rig::start(Setup::idle());
    rig.status_until("disarmata", |s| s.armed == Some(false));
    let old = rig.pilot.config().expect("configurazione");
    let mut buttons = old.buttons.clone();
    for b in &mut buttons.bindings {
        if b.action == Action::Mode(FlightMode::Loiter) {
            b.gesture = Gesture::Press(PadButton::Touchpad);
        }
    }
    assert_eq!(record(&rig.pilot, "2026-12-02"), Ok(()));
    let passed = rig.pilot.config().expect("configurazione");
    assert_eq!(rig.pilot.save_buttons(buttons.clone()), Ok(()));
    let now = rig.pilot.config().expect("configurazione");
    assert_eq!(now.buttons, buttons);
    assert_eq!((&now.bench, &now.shaping), (&passed.bench, &passed.shaping));
    let mut bad = buttons.clone();
    bad.bindings.retain(|b| b.action != Action::Kill);
    let issues = validate(&bad);
    assert!(!issues.is_empty());
    assert_eq!(
        rig.pilot.save_buttons(bad),
        Err(ConfigError::Invalid(
            issues.into_iter().map(ConfigIssue::Buttons).collect()
        ))
    );
    assert_eq!(rig.pilot.config(), Some(now));
    rig.stop();
}

/// Il motivo della prova a secco che non si accende è nello stato pubblicato: nessuno a
/// joypad pronto e scheda disarmata; dopo l'armamento il joypad è in Comando.
#[test]
fn the_status_publishes_the_dry_run_blocker() {
    let rig = Rig::start(Setup::flight());
    rig.status_until("pronto e disarmata", |s| {
        s.armed == Some(false) && s.dry_run_blocker.is_none()
    });
    rig.arm();
    rig.status_until("armata", |s| {
        s.dry_run_blocker.as_deref() == Some(DRY_RUN_NOT_IDLE)
    });
    rig.stop();
}

/// Accende la prova a secco (il joypad spento o pronto, la scheda disarmata) e aspetta tre
/// giri: un pulsante premuto dopo il motore lo vede premere.
fn dry_run_on(rig: &Rig) {
    rig.status_until("prova a secco possibile", |s| {
        s.armed == Some(false) && s.dry_run_blocker.is_none()
    });
    rig.pilot.send(Intent::DryRun(true));
    let on = rig.status_until("prova a secco", |s| s.dry_run);
    rig.status_until("gesti a secco", |s| s.ticks >= on.ticks + 3);
}

/// Spegne la prova a secco e aspetta il giro che lo pubblica.
fn dry_run_off(rig: &Rig) {
    rig.pilot.send(Intent::DryRun(false));
    rig.status_until("fuori dalla prova a secco", |s| !s.dry_run);
}

/// Un COMMAND_LONG che solo il pilota manda (`VehicleCommand::mav_cmd`): modo, armamento,
/// decollo, funzione ausiliaria. Le richieste del collegamento (AUTOPILOT_VERSION con
/// MAV_CMD_REQUEST_MESSAGE, gli intervalli dei flussi) non ci sono: il worker le rifà da sé
/// sulla sua ora, anche nella prova a secco (vista: MAV_CMD_REQUEST_MESSAGE 148).
fn is_pilot_long(m: &MavMessage) -> bool {
    matches!(m, MavMessage::COMMAND_LONG(c) if matches!(
        c.command,
        MavCmd::MAV_CMD_DO_SET_MODE
            | MavCmd::MAV_CMD_COMPONENT_ARM_DISARM
            | MavCmd::MAV_CMD_NAV_TAKEOFF
            | MavCmd::MAV_CMD_DO_AUX_FUNCTION
    ))
}

/// Quello che la scheda ha ricevuto dal pilota: i suoi COMMAND_LONG (`is_pilot_long`) e i
/// MANUAL_CONTROL, tutti (`manual_count`, senza il tetto del registro).
fn board_received(rig: &Rig) -> (usize, u64) {
    let longs = rig
        .vehicle
        .received()
        .iter()
        .filter(|m| is_pilot_long(m))
        .count();
    (longs, rig.vehicle.manual_count())
}

/// Il flusso fermo (la pausa del worker) e la scheda con tutto quello che il worker ha
/// mandato prima: il conto di partenza di una prova che vuole «niente alla scheda». Senza
/// la seconda attesa, i MANUAL_CONTROL partiti prima della pausa e ancora in viaggio verso
/// il finto (che li legge al suo giro) arrivavano dopo il conto e sembravano mandati a
/// secco: visto, «(0, 4)» contro «(0, 2)».
fn board_quiet(rig: &Rig) {
    rig.gcs_until("pausa nel worker", |s| s.manual.last_sent.is_none());
    rig.until("il finto ha ricevuto i MANUAL_CONTROL partiti", || {
        (rig.vehicle.manual_count() >= rig.manual_sent()).then_some(())
    });
}

/// Per i messaggi delle prove a secco: i comandi del worker nati dopo `before`, con il loro
/// esito, i COMMAND_LONG del pilota (`is_pilot_long`) arrivati alla scheda dopo i primi
/// `longs`, gli avvisi e lo stato.
fn commands_since(rig: &Rig, before: &PilotStatus, longs: usize) -> String {
    let s = rig.pilot.status();
    let known: Vec<_> = before.commands.iter().map(|r| r.id).collect();
    let fresh: Vec<_> = s
        .commands
        .iter()
        .filter(|r| !known.contains(&r.id))
        .map(|r| format!("{:?} tentativi {} esito {:?}", r.cmd, r.attempts, r.result))
        .collect();
    let board: Vec<_> = rig
        .vehicle
        .received()
        .into_iter()
        .filter(is_pilot_long)
        .filter_map(|m| match m {
            MavMessage::COMMAND_LONG(c) => Some((c.command, c.param1, c.param2)),
            _ => None,
        })
        .skip(longs)
        .collect();
    let all = |c: &[gc_core::link::CommandRecord]| {
        c.iter()
            .map(|r| format!("{} {:?} {:?}", r.id.0, r.cmd, r.result))
            .collect::<Vec<_>>()
    };
    format!(
        "comandi nuovi {fresh:#?}, alla scheda {board:?}, prima {:?}, dopo {:?}, stato {:#?}",
        all(&before.commands),
        all(&s.commands),
        brief(&s)
    )
}

/// Le voci dei gesti e di «Spegni i motori» nella cronologia della prova al banco.
fn gesture_obs(s: &PilotStatus) -> usize {
    s.timeline
        .iter()
        .filter(|o| matches!(o, BenchObs::Gesture { .. } | BenchObs::Kill { .. }))
        .count()
}

/// L'ultimo gesto pubblicato è `a`, riconosciuto a secco (`dry`) o no.
fn last_is(s: &PilotStatus, a: &Action, dry: bool) -> bool {
    s.last_gesture
        .as_ref()
        .is_some_and(|g| &g.action == a && g.dry == dry)
}

/// Nella prova a secco il runtime riconosce ogni gesto (avanzamento e ultimo gesto
/// pubblicati, l'ultimo segnato «a secco») e non agisce mai: alla scheda non arriva niente,
/// né i comandi né MANUAL_CONTROL, il worker non manda niente, nella cronologia della prova
/// al banco non entra niente, il supervisore e la guida restano quelli.
#[test]
fn dry_run_recognises_gestures_and_sends_nothing() {
    use PadButton::*;
    for activated in [false, true] {
        let rig = Rig::start(if activated {
            Setup::flight()
        } else {
            Setup::idle()
        });
        dry_run_on(&rig);
        board_quiet(&rig);
        let before = rig.pilot.status();
        let received = board_received(&rig);
        let worker = (rig.manual_sent(), before.commands.len());
        let short = Duration::from_millis(100);
        let gestures: [(&[PadButton], Duration, Action); 6] = [
            (&[South], RESUME_HOLD, Action::Resume),
            (&[LeftShoulder, RightShoulder], ARM_HOLD, Action::ArmDisarm),
            (&[Back, Start], KILL_HOLD, Action::Kill),
            (&[East], RESUME_HOLD, Action::Mode(FlightMode::Rtl)),
            (&[North], short, Action::Mode(FlightMode::Loiter)),
            (&[DpadDown], short, Action::DriveToggle),
        ];
        for (buttons, d, action) in gestures {
            for b in buttons {
                rig.pad.set_button(*b, true);
            }
            rig.run_for(d / 2);
            if d > short {
                assert!(
                    rig.pilot
                        .status()
                        .progress
                        .iter()
                        .any(|p| p.action == action),
                    "{action:?}: nessun avanzamento a secco"
                );
            }
            rig.run_for(d - d / 2);
            for b in buttons {
                rig.pad.set_button(*b, false);
            }
            rig.status_until("gesto riconosciuto a secco", |s| last_is(s, &action, true));
        }
        rig.run_for(Duration::from_millis(300));
        let s = rig.pilot.status();
        let why = || commands_since(&rig, &before, received.0);
        assert!(s.dry_run, "attivato: {activated}, {}", why());
        assert_eq!(
            board_received(&rig),
            received,
            "attivato: {activated}, {}",
            why()
        );
        assert_eq!(
            (rig.manual_sent(), s.commands.len()),
            worker,
            "attivato: {activated}, {}",
            why()
        );
        assert_eq!(
            gesture_obs(&s),
            gesture_obs(&before),
            "attivato: {activated}"
        );
        assert_eq!((s.state, s.drive), (before.state, before.drive));
        rig.stop();
    }
}

/// Un gesto tenuto oltre l'entrata o l'uscita della prova a secco non si completa mai
/// dall'altra parte: il motore si azzera al cambio, e i pulsanti restano muti (pubblicati
/// in `muted`) fino al rilascio. Con il joypad attivato e pronto: cominciato da attivato e
/// continuato a secco non è riconosciuto; cominciato a secco e continuato da attivato non
/// scatta (nessun arresto e nessun armamento alla scheda).
#[test]
fn a_gesture_held_across_the_dry_run_boundary_never_completes() {
    use PadButton::*;
    for (buttons, action) in [
        (&[Back, Start], Action::Kill),
        (&[LeftShoulder, RightShoulder], Action::ArmDisarm),
    ] {
        // Da attivato verso la prova a secco.
        let rig = Rig::start(Setup::flight());
        for b in buttons {
            rig.pad.set_button(*b, true);
        }
        rig.run_for(Duration::from_millis(400));
        dry_run_on(&rig);
        rig.run_for(ARM_HOLD);
        let s = rig.pilot.status();
        assert!(
            s.last_gesture.is_none(),
            "{action:?} a secco: {:?}",
            s.last_gesture
        );
        assert!(s.progress.is_empty(), "{action:?}: {:?}", s.progress);
        assert_eq!(s.muted, buttons.to_vec(), "{action:?}");
        for b in buttons {
            rig.pad.set_button(*b, false);
        }
        rig.status_until("rilasciati", |s| s.muted.is_empty());
        rig.stop();

        // Dalla prova a secco verso l'attivazione.
        let rig = Rig::start(Setup::flight());
        dry_run_on(&rig);
        board_quiet(&rig);
        let before = rig.pilot.status();
        let received = board_received(&rig);
        for b in buttons {
            rig.pad.set_button(*b, true);
        }
        rig.run_for(Duration::from_millis(400));
        dry_run_off(&rig);
        rig.run_for(ARM_HOLD);
        let s = rig.pilot.status();
        let why = || commands_since(&rig, &before, received.0);
        assert!(
            s.last_gesture.is_none(),
            "{action:?} da attivato: {:?}, {}",
            s.last_gesture,
            why()
        );
        assert_eq!(s.state, SafetyState::Ready, "{action:?}, {}", why());
        assert_eq!(s.muted, buttons.to_vec(), "{action:?}, {}", why());
        assert_eq!(board_received(&rig).0, received.0, "{action:?}, {}", why());
        assert_eq!(rig.kills(), 0);
        for b in buttons {
            rig.pad.set_button(*b, false);
        }
        rig.status_until("rilasciati", |s| s.muted.is_empty());
        rig.stop();
    }
}

/// Nel giro esatto in cui si accende la prova a secco nessun gesto si completa: il motore
/// si azzera prima del riconoscimento di quel giro. Due pressioni (Loiter e Cine / Normale)
/// rilasciate nel giro della richiesta non danno l'ultimo gesto, né una voce nella
/// cronologia, né il cambio di guida.
#[test]
fn no_gesture_completes_in_the_tick_that_enters_the_dry_run() {
    let rig = Rig::start(Setup::flight());
    rig.status_until("prova a secco possibile", |s| {
        s.armed == Some(false) && s.dry_run_blocker.is_none()
    });
    let before = rig.pilot.status();
    for b in [PadButton::North, PadButton::DpadDown] {
        rig.pad.set_button(b, true);
    }
    rig.run_for(Duration::from_millis(100));
    for b in [PadButton::North, PadButton::DpadDown] {
        rig.pad.set_button(b, false);
    }
    rig.pilot.send(Intent::DryRun(true));
    rig.step();
    let s = rig.status_until("prova a secco", |s| s.dry_run);
    assert!(s.last_gesture.is_none(), "{:?}", s.last_gesture);
    assert_eq!(gesture_obs(&s), gesture_obs(&before));
    assert_eq!(s.drive, before.drive);
    rig.stop();
}

/// Un pulsante già giù quando il joypad si attiva è muto fino al rilascio, e lo stato
/// pubblicato lo dice (`muted`): poi, rilasciato e ripremuto, il gesto vale.
#[test]
fn a_button_down_at_activation_is_published_as_muted() {
    let rig = Rig::start(Setup::idle());
    rig.pad.set_button(PadButton::North, true);
    rig.run_for(Duration::from_millis(200));
    assert!(
        rig.pilot.status().muted.is_empty(),
        "da spento nessun gesto si osserva"
    );
    rig.activate(Activation::Flight);
    assert_eq!(rig.pilot.status().muted, vec![PadButton::North]);
    rig.pad.set_button(PadButton::North, false);
    rig.status_until("rilasciato", |s| s.muted.is_empty());
    assert!(rig.pilot.status().last_gesture.is_none());
    rig.hold(&[PadButton::North], Duration::from_millis(100));
    let loiter = Action::Mode(FlightMode::Loiter);
    rig.status_until("Loiter riconosciuto", |s| last_is(s, &loiter, false));
    rig.stop();
}

#[test]
fn config_save_refused_while_armed() {
    let rig = Rig::start(Setup::flight());
    let c = rig.pilot.config().expect("configurazione");
    rig.arm();
    assert_eq!(rig.pilot.save_config(c.clone()), Err(ConfigError::Armed));
    assert_eq!(
        rig.pilot.save_shaping(c.shaping.clone()),
        Err(ConfigError::Armed)
    );
    assert_eq!(
        rig.pilot.save_buttons(c.buttons.clone()),
        Err(ConfigError::Armed)
    );
    assert_eq!(rig.pilot.reset_config(), Err(ConfigError::Armed));
    assert_eq!(record(&rig.pilot, "2026-12-02"), Err(ConfigError::Armed));
    assert_eq!(rig.pilot.config(), Some(c));
    rig.stop();
}

#[test]
fn arm_ack_lost_is_no_ack_and_the_board_is_armed() {
    let rig = Rig::start(Setup::flight());
    rig.vehicle
        .set_command_ack_lost(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, 3);
    rig.checks_pass();
    let seq = rig.pilot.status().timeline_seq;
    rig.pad.set_button(PadButton::LeftShoulder, true);
    rig.pad.set_button(PadButton::RightShoulder, true);
    rig.run_for(ARM_HOLD);
    rig.pad.set_button(PadButton::LeftShoulder, false);
    rig.pad.set_button(PadButton::RightShoulder, false);
    // A ogni giro: «armata» mai prima di un HEARTBEAT armato nella cronologia, e fra il
    // NoAck e quell'HEARTBEAT lo stato è ignoto (Arm in attesa), mai «disarmata».
    let mut no_ack = false;
    let armed = rig.until("armata dall'HEARTBEAT", || {
        let s = rig.pilot.status();
        let first = s.timeline_seq - s.timeline.len() as u64;
        let beat = s.timeline.iter().enumerate().any(|(i, o)| {
            first + i as u64 >= seq && matches!(o, BenchObs::Vehicle { armed: true, .. })
        });
        no_ack |= s
            .commands
            .iter()
            .any(|c| c.cmd == VehicleCommand::Arm && c.result == Some(CommandResult::NoAck));
        if s.armed == Some(true) {
            assert!(beat, "armata prima dell'HEARTBEAT armato");
            return Some(no_ack);
        }
        if no_ack && !beat {
            assert_eq!(s.armed, None, "dopo il NoAck lo stato è ignoto");
        }
        None
    });
    let s = rig.status_until("Arm senza risposta", |s| {
        s.commands
            .iter()
            .any(|c| c.cmd == VehicleCommand::Arm && c.result == Some(CommandResult::NoAck))
    });
    let _ = armed;
    assert_eq!(s.state, SafetyState::Command);
    assert!(rig.vehicle.copter().armed, "il finto è armato");
    let count = manual_base(&rig);
    rig.run_for(Duration::from_millis(500));
    // 25 giri, e ognuno mette in coda un MANUAL_CONTROL che il worker prende, anche
    // in ritardo (il PC carico).
    assert_one_per_tick(&rig, count, 25, "il flusso continua");
    rig.stop();
}

/// I conti degli HEARTBEAT e degli RC_CHANNELS arrivati al worker (`Arrivals`).
fn arrival_counts(rig: &Rig) -> (u64, u64) {
    rig.gcs
        .read(|s| (s.vehicle.arrivals.beat_count, s.vehicle.arrivals.echo_count))
}

/// Le voci `logged` sono esattamente gli arrivi del worker n. `k0 + 1 ..= k1`, in ordine e
/// nessun altro, con `k0` fra i conti `from` letti attorno al giro della prima lettura e
/// `k1` fra i conti `to` letti attorno al giro dell'ultima. `kept` sono gli arrivi tenuti
/// dal worker, l'ultimo con il numero `count`.
fn exactly_the_arrivals(
    logged: &[Instant],
    kept: &[Instant],
    count: u64,
    from: (u64, u64),
    to: (u64, u64),
) -> bool {
    let n = logged.len() as u64;
    let first_kept = count + 1 - kept.len() as u64;
    (to.0..=to.1).any(|k1| {
        let Some(k0) = k1.checked_sub(n) else {
            return false;
        };
        (from.0..=from.1).contains(&k0)
            && k0 + 1 >= first_kept
            && logged
                .iter()
                .zip(k0 + 1..)
                .all(|(at, k)| kept.get((k - first_kept) as usize) == Some(at))
    })
}

/// La cronologia ha una voce per ogni HEARTBEAT e per ogni RC_CHANNELS arrivato al
/// worker, in ordine, e nessun'altra: contati dal worker (`Arrivals`), non da campioni
/// presi dal test, così il conto non dipende dal tempo vero. Anche quelli arrivati
/// mentre il pilota era fermo (un giro in ritardo, il PC carico) hanno la loro voce.
#[test]
fn timeline_has_every_heartbeat_and_rc_channels() {
    let rig = Rig::start(Setup::flight());
    // Il giro di `first` legge i conti fra `from.0` e `from.1`.
    let before = arrival_counts(&rig);
    rig.step();
    let first = rig.pilot.status();
    let after_first = arrival_counts(&rig);
    // Un secondo di ora del pilota, con l'HEARTBEAT a 200 ms: più arrivi dell'uno e
    // dell'altro, e meno di `ARRIVALS_KEPT` anche con il tempo vero dieci volte più lento.
    rig.run_for(Duration::from_millis(500));
    // Un HEARTBEAT di un altro componente dello stesso sistema: nessuna voce.
    rig.vehicle.send_heartbeat_from(190);
    let middle = rig.pilot.status();
    rig.run_for(Duration::from_millis(500));
    // Il pilota fermo mentre al worker arrivano tre RC_CHANNELS e un HEARTBEAT: il giro
    // dopo li registra tutti.
    let (b, e) = arrival_counts(&rig);
    rig.worker_until("tre RC_CHANNELS e un HEARTBEAT", |s| {
        s.vehicle.arrivals.echo_count >= e + 3 && s.vehicle.arrivals.beat_count > b
    });
    let stalled = arrival_counts(&rig);
    rig.step();
    let last = rig.pilot.status();
    let after_last = arrival_counts(&rig);
    let arrivals = rig.gcs.read(|s| s.vehicle.arrivals.clone());
    let added = (last.timeline_seq - first.timeline_seq) as usize;
    let new: Vec<&BenchObs> = last
        .timeline
        .iter()
        .skip(last.timeline.len() - added)
        .collect();
    let logged_beats: Vec<Instant> = new
        .iter()
        .filter_map(|o| match o {
            BenchObs::Vehicle { at, .. } => Some(*at),
            _ => None,
        })
        .collect();
    let logged_echoes: Vec<Instant> = new
        .iter()
        .filter_map(|o| match o {
            BenchObs::Echo { at, .. } => Some(*at),
            _ => None,
        })
        .collect();
    // Segni di vita: la prova ha visto arrivare l'uno e l'altro.
    assert!(!logged_beats.is_empty() && !logged_echoes.is_empty());
    let beats: Vec<Instant> = arrivals.beats.iter().map(|a| a.at).collect();
    let echoes: Vec<Instant> = arrivals.echoes.iter().map(|a| a.at).collect();
    assert!(
        exactly_the_arrivals(
            &logged_beats,
            &beats,
            arrivals.beat_count,
            (before.0, after_first.0),
            (stalled.0, after_last.0),
        ),
        "HEARTBEAT: voci {logged_beats:?}, arrivi {beats:?} (conto {}), conti {before:?} {after_first:?} {stalled:?} {after_last:?}",
        arrivals.beat_count
    );
    assert!(
        exactly_the_arrivals(
            &logged_echoes,
            &echoes,
            arrivals.echo_count,
            (before.1, after_first.1),
            (stalled.1, after_last.1),
        ),
        "RC_CHANNELS: voci {logged_echoes:?}, arrivi {echoes:?} (conto {}), conti {before:?} {after_first:?} {stalled:?} {after_last:?}",
        arrivals.echo_count
    );
    assert!(
        new.iter().all(|o| !matches!(
            o,
            BenchObs::Vehicle { armed: true, .. } | BenchObs::Vehicle { critical: true, .. }
        )),
        "voce dell'HEARTBEAT del componente 190"
    );
    assert!(
        !rig.gcs.read(|s| s.vehicle.armed),
        "il componente 190 non è la scheda"
    );
    // `timeline_seq` cresce di uno per voce: le voci comuni ai due stati sono le stesse.
    let grown = (last.timeline_seq - middle.timeline_seq) as usize;
    let kept = last.timeline.len() - grown;
    let common = kept.min(middle.timeline.len());
    assert!(common > 0);
    assert!(last
        .timeline
        .iter()
        .take(kept)
        .skip(kept - common)
        .eq(middle.timeline.iter().skip(middle.timeline.len() - common)));
    rig.stop();
}

/// Le voci `Raw` della cronologia dopo il numero `seq`.
fn raws_after(s: &PilotStatus, seq: u64) -> usize {
    let first = s.timeline_seq - s.timeline.len() as u64;
    s.timeline
        .iter()
        .enumerate()
        .filter(|(i, o)| first + *i as u64 >= seq && matches!(o, BenchObs::Raw { .. }))
        .count()
}

#[test]
fn timeline_has_raw_and_gesture() {
    let rig = Rig::start(Setup::flight());
    let seq = rig.pilot.status().timeline_seq;
    rig.run_for(Duration::from_secs(2));
    assert_eq!(raws_after(&rig.pilot.status(), seq), 0, "joypad fermo");
    let mut seq = rig.pilot.status().timeline_seq;
    // Sull'orologio del pilota: la levetta mossa, letta e registrata entro due giri.
    let moved = |v: f32, raws: usize, seq: &mut u64| {
        rig.pad.set_axis(PadAxis::RightX, v);
        rig.step();
        rig.step();
        let s = rig.pilot.status();
        assert_eq!(raws_after(&s, *seq), raws, "levetta a {v}");
        *seq = s.timeline_seq;
    };
    moved(0.02, 0, &mut seq);
    moved(0.05, 1, &mut seq);
    // Con una calibrazione salvata di rumore 0,08: la soglia è 0,16, metà 0,08.
    let mut c = rig.pilot.config().expect("configurazione");
    c.shaping.rest_noise = Some(0.08);
    // A joypad attivato la configurazione non si salva (task 22).
    rig.pilot.send(Intent::Deactivate);
    rig.status_until("spento", |s| s.state == SafetyState::Off);
    let saved_at = rig.pilot.status().ticks;
    rig.pilot.save_config(c).expect("salvata");
    // Il giro dopo il salvataggio ricarica la configurazione (`Intent::ConfigChanged`).
    rig.status_until("un giro dopo il salvataggio", |s| s.ticks > saved_at);
    let mut seq = rig.pilot.status().timeline_seq;
    moved(0.05 + 0.07, 0, &mut seq);
    moved(0.05 + 0.1, 1, &mut seq);
    rig.pad.set_axis(PadAxis::RightX, 0.0);
    rig.activate(Activation::Flight);
    rig.arm_acked();
    let s = rig.pilot.status();
    let gesture = s
        .timeline
        .iter()
        .position(|o| {
            matches!(
                o,
                BenchObs::Gesture {
                    action: Action::ArmDisarm,
                    ..
                }
            )
        })
        .expect("voce del gesto");
    let ack = s
        .timeline
        .iter()
        .position(|o| {
            matches!(
                o,
                BenchObs::Ack {
                    cmd: VehicleCommand::Arm,
                    ..
                }
            )
        })
        .expect("risposta all'armamento");
    assert!(gesture < ack);
    rig.stop();
}

#[test]
fn timeline_has_command_sends() {
    let rig = Rig::start(Setup::flight());
    rig.vehicle
        .set_command_ack_lost(MavCmd::MAV_CMD_DO_SET_MODE, 3);
    rig.pilot.send(Intent::SetMode(FlightMode::Loiter));
    let s = rig.status_until("tentativi finiti", |s| {
        s.commands.iter().any(|c| {
            c.cmd == VehicleCommand::SetMode(FlightMode::Loiter)
                && c.result == Some(CommandResult::NoAck)
        })
    });
    let sends: Vec<Instant> = s
        .timeline
        .iter()
        .filter_map(|o| match o {
            BenchObs::CommandSent {
                at,
                cmd: VehicleCommand::SetMode(_),
            } => Some(*at),
            _ => None,
        })
        .collect();
    assert_eq!(sends.len(), 3, "{sends:?}");
    assert!(sends.windows(2).all(|w| w[0] < w[1]));
    rig.stop();
}

#[test]
fn timeline_has_late_ticks() {
    let rig = Rig::start(Setup::flight());
    let before = rig.pilot.status();
    // Il pilota fermo 100 ms oltre la sua scadenza (le letture del joypad continuano).
    rig.advance(SEND_PERIOD + Duration::from_millis(100), true, true);
    let s = rig.pilot.status();
    assert_eq!(s.late_ticks, before.late_ticks + 1);
    let missed: Vec<u32> = s
        .timeline
        .iter()
        .skip(s.timeline.len() - (s.timeline_seq - before.timeline_seq) as usize)
        .filter_map(|o| match o {
            BenchObs::LateTick { missed, .. } => Some(*missed),
            _ => None,
        })
        .collect();
    assert_eq!(missed, [5]);
    rig.stop();
}

#[test]
fn timeline_has_kill_events_and_triggers() {
    let rig = Rig::start(Setup::idle());
    rig.activate(Activation::Bench);
    rig.hold(
        &[PadButton::Back, PadButton::Start],
        Duration::from_millis(500),
    );
    rig.run_for(Duration::from_millis(100));
    rig.hold(&[PadButton::Back, PadButton::Start], KILL_HOLD);
    rig.run_for(Duration::from_millis(100));
    assert_eq!(
        kills_of(&rig.pilot.status()),
        [
            KillGesture::Started,
            KillGesture::Cancelled(KillCancel::Released),
            KillGesture::Started,
            KillGesture::Fired
        ]
    );
    rig.pad.set_button(PadButton::Back, true);
    rig.pad.set_button(PadButton::Start, true);
    rig.run_for(Duration::from_millis(500));
    rig.pad.set_silent(true);
    let s = rig.status_until("annullato dalla perdita", |s| {
        kills_of(s).last() == Some(&KillGesture::Cancelled(KillCancel::PadLost))
    });
    assert_eq!(kills_of(&s)[4], KillGesture::Started);
    rig.pad.set_button(PadButton::Back, false);
    rig.pad.set_button(PadButton::Start, false);
    rig.pad.set_silent(false);
    // La fine del flusso (joypad muto a scheda disarmata).
    let s = rig.status_until("fine del flusso", |s| {
        s.timeline
            .iter()
            .any(|o| matches!(o, BenchObs::StreamStopped { .. }))
    });
    let _ = s;
    // I comandi di prova, con il passo.
    let triggers = |s: &PilotStatus| -> Vec<(Instant, BenchStep)> {
        s.timeline
            .iter()
            .filter_map(|o| match o {
                BenchObs::Trigger { at, step } => Some((*at, *step)),
                _ => None,
            })
            .collect()
    };
    rig.status_until("joypad vivo", |s| {
        s.state == SafetyState::Ready && s.sent.is_some()
    });
    rig.pilot.send(Intent::BenchStopStream);
    rig.pilot.send(Intent::BenchMuteAll);
    let s = rig.status_until("due comandi di prova", |s| triggers(s).len() == 2);
    assert_eq!(
        triggers(&s).iter().map(|t| t.1).collect::<Vec<_>>(),
        [BenchStep::StopStream, BenchStep::MuteAll]
    );
    rig.pilot.send(Intent::BenchStallReader);
    let s = rig.status_until("stallo", |s| triggers(s).len() == 3);
    let (at, step) = triggers(&s)[2];
    assert_eq!(step, BenchStep::StallReader);
    // L'ora dell'ultima fotografia del joypad, non quella del giro (che viene dopo).
    let taken = s.snapshot.as_ref().map(|p| p.taken_at).expect("fotografia");
    assert_eq!(at, taken, "ora della fotografia");
    assert!(at < rig.now(), "ora del giro");
    rig.stop();
}

/// Una cartella temporanea per un archivio in sola lettura, con il file del joypad finto;
/// si toglie anche se la prova fallisce.
struct TempStore {
    dir: PathBuf,
    path: PathBuf,
}

impl TempStore {
    fn new(test: &str, file: &str) -> TempStore {
        let dir = std::env::temp_dir().join(format!("gc-pilot-{}-{test}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("cartella");
        let path = dir.join(format!("{FAKE_GUID}.toml"));
        std::fs::write(&path, file).expect("file");
        TempStore { dir, path }
    }
}

impl Drop for TempStore {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

#[test]
fn config_load_error_blocks_the_pad() {
    let newer_schema = gc_core::pilot::config::SCHEMA + 1;
    let newer_file = format!("schema = {newer_schema}\n");
    for (file, newer) in [("questo non è TOML [", false), (newer_file.as_str(), true)] {
        let tmp = TempStore::new(if newer { "newer" } else { "broken" }, file);
        let rig = Rig::start(Setup {
            store: PadStore::read_only(tmp.dir.clone()),
            ..Setup::idle()
        });
        let s = rig.status_until("errore della configurazione", |s| s.config_error.is_some());
        let error = s.config_error.clone().expect("errore");
        match (&error, newer) {
            (ConfigError::Unreadable { .. }, false) => {}
            (ConfigError::NewerSchema(n), true) if *n == newer_schema => {}
            other => panic!("{other:?}"),
        }
        // Le eliche confermate tolte: il rifiuto del banco viene dall'errore.
        rig.pilot.send(Intent::ConfirmPropsOff(true));
        rig.step();
        for kind in [Activation::Flight, Activation::Bench] {
            rig.pilot.send(Intent::Activate(kind, None));
        }
        let wanted = format!("Configurazione del joypad: {error}");
        let s = rig.status_until("rifiutate", |s| {
            s.notices
                .iter()
                .filter(|(_, n)| n.starts_with("Non si attiva") && n.contains(&wanted))
                .count()
                == 2
        });
        assert_eq!(s.state, SafetyState::Off);
        rig.run_for(Duration::from_millis(200));
        assert_eq!(rig.vehicle.manual_count(), 0);
        let saved = rig
            .pilot
            .save_config(passed(PadConfig::defaults(FAKE_GUID, FAKE_NAME)));
        if newer {
            assert_eq!(saved, Err(ConfigError::NewerSchema(newer_schema)));
            assert_eq!(
                rig.pilot.reset_config(),
                Err(ConfigError::NewerSchema(newer_schema))
            );
        } else {
            assert!(
                matches!(saved, Err(ConfigError::Unreadable { .. })),
                "{saved:?}"
            );
        }
        assert_eq!(std::fs::read_to_string(&tmp.path).expect("file"), file);
        rig.stop();
    }
}

#[test]
fn reset_config_restarts_from_defaults() {
    let file = "guasto = [";
    let tmp = TempStore::new("reset", file);
    let rig = Rig::start(Setup {
        store: PadStore::read_only(tmp.dir.clone()),
        params: common::without_radio_failsafe(joypad_params()),
        ..Setup::idle()
    });
    rig.status_until("errore", |s| s.config_error.is_some());
    rig.vehicle.set_armed(true);
    rig.status_until("armata", |s| s.armed == Some(true));
    assert_eq!(rig.pilot.reset_config(), Err(ConfigError::Armed));
    assert!(rig.pilot.status().config_error.is_some());
    rig.vehicle.set_armed(false);
    rig.status_until("disarmata", |s| s.armed == Some(false));
    assert_eq!(rig.pilot.reset_config(), Ok(None));
    let s = rig.status_until("valori predefiniti", |s| s.config_error.is_none());
    assert_eq!(s.bench_valid, Some(false));
    assert_eq!(
        rig.pilot.config(),
        Some(PadConfig::defaults(FAKE_GUID, FAKE_NAME))
    );
    assert_eq!(std::fs::read_to_string(&tmp.path).expect("file"), file);
    rig.stop();
}

#[test]
fn record_bench_pass_needs_the_sdl_mapping() {
    let rig = Rig::start(Setup::idle());
    let before = rig.pilot.config();
    rig.pad.set_mapping("");
    rig.pilot.send(Intent::ConfirmPropsOff(true));
    rig.status_until("frase della mappa vuota", |s| {
        s.bench_blockers.iter().any(|b| b == NO_SDL_MAPPING)
    });
    rig.pilot.send(Intent::Activate(Activation::Bench, None));
    rig.status_until("rifiutata", |s| {
        s.notices
            .iter()
            .any(|(_, n)| n.starts_with("Non si attiva") && n.contains(NO_SDL_MAPPING))
    });
    assert_eq!(rig.pilot.status().state, SafetyState::Off);
    assert_eq!(
        record(&rig.pilot, "2026-12-02"),
        Err(ConfigError::NoSdlMapping)
    );
    assert_eq!(rig.pilot.config(), before, "niente salvato");
    rig.stop();
}

#[test]
fn record_bench_pass_needs_a_real_date() {
    let rig = Rig::start(Setup::idle());
    rig.status_until("disarmata", |s| s.armed == Some(false));
    let bad = record(&rig.pilot, "01/12/2026");
    assert!(
        matches!(&bad, Err(ConfigError::Invalid(v)) if v.iter().any(|i| matches!(i, ConfigIssue::BadDate { .. }))),
        "{bad:?}"
    );
    assert_eq!(record(&rig.pilot, "2026-12-01"), Ok(()));
    let bad = rig.pilot.confirm_pi_wifi("01/12/2026");
    assert!(
        matches!(&bad, Err(ConfigError::Invalid(v)) if v.iter().any(|i| matches!(i, ConfigIssue::BadDate { .. }))),
        "{bad:?}"
    );
    assert_eq!(rig.pilot.confirm_pi_wifi("2026-12-01"), Ok(()));
    rig.stop();
}

/// C-1 della revisione del task 25: la prova si salva solo per il joypad, la configurazione,
/// la scheda e la revisione fissati all'avvio. Un gesto o un asse cambiati e salvati dopo i
/// nove passi, un altro joypad, un'altra scheda o un'altra revisione: niente salvato.
#[test]
fn a_pass_is_saved_only_for_what_was_tested() {
    let rig = Rig::start(Setup::idle());
    let s = rig.status_until("disarmata", |s| s.armed == Some(false));
    let tested = rig.pilot.bench_identity(&s).expect("identità della prova");
    let refused = |rig: &Rig, tested: &BenchIdentity| {
        let before = rig.pilot.config();
        assert_eq!(
            rig.pilot.record_bench_pass(facts("2026-12-03"), tested),
            Err(ConfigError::NotRecordable(BENCH_CHANGED))
        );
        assert_eq!(rig.pilot.config(), before, "niente salvato");
    };
    // Un altro joypad, un'altra scheda, un'altra revisione.
    let mut other = tested.clone();
    other.guid = "03000000de280000ff11000001000000".into();
    refused(&rig, &other);
    let mut other = tested.clone();
    other.board.system = other.board.system.wrapping_add(1);
    refused(&rig, &other);
    let mut other = tested.clone();
    other.safety_revision += 1;
    refused(&rig, &other);
    // Il gesto di «Spegni i motori» cambiato e salvato.
    let c = rig.pilot.config().expect("configurazione");
    let mut buttons = c.buttons.clone();
    for b in &mut buttons.bindings {
        if b.action == Action::Kill {
            b.gesture = Gesture::Combo(PadButton::LeftStick, PadButton::RightStick);
        }
    }
    assert_eq!(rig.pilot.save_buttons(buttons), Ok(()));
    refused(&rig, &tested);
    // L'asse del rollio invertito e salvato, dopo una prova fissata con il gesto nuovo.
    let s = rig.pilot.status();
    let tested = rig.pilot.bench_identity(&s).expect("identità della prova");
    let mut shaping = rig.pilot.config().expect("configurazione").shaping;
    shaping.map.roll.invert = !shaping.map.roll.invert;
    assert_eq!(rig.pilot.save_shaping(shaping), Ok(()));
    refused(&rig, &tested);
    // Niente cambiato: si salva.
    let s = rig.pilot.status();
    let tested = rig.pilot.bench_identity(&s).expect("identità della prova");
    assert_eq!(
        rig.pilot.record_bench_pass(facts("2026-12-03"), &tested),
        Ok(())
    );
    rig.stop();
}

/// n-1 della ri-revisione 2 del task 25: la prova salvata si toglie dal file quando un passo
/// superato torna in dubbio dopo il salvataggio; solo quella con l'impronta provata.
#[test]
fn a_saved_pass_is_withdrawn_only_for_what_was_tested() {
    let rig = Rig::start(Setup::idle());
    let s = rig.status_until("disarmata", |s| s.armed == Some(false));
    let tested = rig.pilot.bench_identity(&s).expect("identità della prova");
    assert_eq!(
        rig.pilot.record_bench_pass(facts("2026-12-03"), &tested),
        Ok(())
    );
    // Un'altra impronta: la prova nel file non è di questa corsa e resta.
    let mut other = tested.clone();
    other.fingerprint ^= 1;
    assert_eq!(rig.pilot.withdraw_bench_pass(&other), Ok(false));
    assert!(rig.pilot.config().is_some_and(|c| c.bench.is_some()));
    // Quella provata: tolta, e il runtime dice che non vale più.
    assert_eq!(rig.pilot.withdraw_bench_pass(&tested), Ok(true));
    assert!(rig.pilot.config().is_some_and(|c| c.bench.is_none()));
    rig.status_until("prova non valida", |s| s.bench_valid == Some(false));
    assert_eq!(rig.pilot.withdraw_bench_pass(&tested), Ok(false));
    rig.stop();
}

/// La prova superata si registra a joypad attivato per il banco: la configurazione cambia
/// solo nella prova, non in quello che il runtime applica, e il joypad resta attivato senza
/// l'avviso «attiva di nuovo il joypad» (baco della 0.4.5).
#[test]
fn recording_a_pass_keeps_the_bench_activation() {
    let rig = Rig::start(Setup {
        activate: Some(Activation::Bench),
        ..Setup::idle()
    });
    let s = rig.pilot.status();
    let tested = rig.pilot.bench_identity(&s).expect("identità della prova");
    assert_eq!(
        rig.pilot.record_bench_pass(facts("2026-12-10"), &tested),
        Ok(())
    );
    let s = rig.status_until("due giri dopo il salvataggio", |n| n.ticks > s.ticks + 2);
    assert_eq!(s.activation, Some(Activation::Bench));
    assert!(
        !s.notices
            .iter()
            .any(|(_, n)| n.contains("attiva di nuovo il joypad")),
        "{:?}",
        s.notices
    );
    rig.stop();
}

/// Un runtime sull'archivio su disco di `tmp`, con la prova appena registrata per quello che
/// c'è adesso, e l'identità provata.
fn recorded_on_disk(tmp: &TempStore) -> (Rig, BenchIdentity) {
    std::fs::remove_file(&tmp.path).expect("file tolto");
    let rig = Rig::start(Setup {
        store: PadStore::on_disk(tmp.dir.clone()),
        ..Setup::idle()
    });
    let s = rig.status_until("disarmata", |s| s.armed == Some(false));
    let tested = rig.pilot.bench_identity(&s).expect("identità della prova");
    assert_eq!(
        rig.pilot.record_bench_pass(facts("2026-12-03"), &tested),
        Ok(())
    );
    rig.status_until("prova valida", |s| s.bench_valid == Some(true));
    (rig, tested)
}

/// Il runtime dice che la prova non vale perché è stata smentita.
fn disproved(s: &PilotStatus) -> bool {
    s.bench_valid == Some(false) && s.bench_invalid.as_deref() == Some(BENCH_WITHDRAWN)
}

/// n3-1 della ri-revisione 3 del task 25: una prova smentita non vale più anche quando il
/// file è cambiato da fuori e nel file non c'è più (`Ok(false)`: il runtime tiene in memoria
/// la configurazione con la prova). Una prova nuova salvata per la stessa coppia vale di
/// nuovo.
#[test]
fn a_disproved_pass_is_void_even_if_the_file_changed_outside() {
    let tmp = TempStore::new("disproved-outside", "");
    let (rig, tested) = recorded_on_disk(&tmp);
    let mut outside = rig.pilot.config().expect("configurazione");
    outside.bench = None;
    PadStore::on_disk(tmp.dir.clone())
        .save(&outside)
        .expect("salvata da fuori");
    assert_eq!(rig.pilot.withdraw_bench_pass(&tested), Ok(false));
    rig.status_until("prova smentita", disproved);
    assert_eq!(
        rig.pilot.record_bench_pass(facts("2026-12-04"), &tested),
        Ok(())
    );
    rig.status_until("prova nuova valida", |s| s.bench_valid == Some(true));
    rig.stop();
}

/// n3-1 della ri-revisione 3 del task 25: una prova smentita non vale più anche quando il
/// file non si riesce a scrivere (`Err`) e la dice ancora superata. Su Windows un file aperto
/// senza la condivisione per la cancellazione non si sostituisce. n4-3 della ri-revisione 4:
/// finché il file la tiene, «Volo» lo dice (`BENCH_WITHDRAWN_IN_FILE`); una rimozione
/// riuscita dopo lo sblocco la toglie dal file e il perché non lo dice più.
#[cfg(windows)]
#[test]
fn a_disproved_pass_is_void_even_if_the_file_cannot_be_written() {
    use std::os::windows::fs::OpenOptionsExt;
    /// Condivisione in sola lettura (`FILE_SHARE_READ`): niente sostituzione.
    const SOLO_LETTURA: u32 = 1;
    let tmp = TempStore::new("disproved-locked", "");
    let (rig, tested) = recorded_on_disk(&tmp);
    let held = std::fs::OpenOptions::new()
        .read(true)
        .share_mode(SOLO_LETTURA)
        .open(&tmp.path)
        .expect("apertura");
    let r = rig.pilot.withdraw_bench_pass(&tested);
    assert!(matches!(r, Err(ConfigError::Io(_))), "{r:?}");
    rig.status_until("prova smentita e ancora nel file", |s| {
        s.bench_valid == Some(false) && s.bench_invalid.as_deref() == Some(BENCH_WITHDRAWN_IN_FILE)
    });
    drop(held);
    let left = PadStore::on_disk(tmp.dir.clone())
        .load(FAKE_GUID, FAKE_NAME)
        .expect("file");
    assert!(left.bench.is_some(), "il file tiene la prova");
    // Il file sbloccato: la rimozione ritentata riesce.
    assert_eq!(rig.pilot.withdraw_bench_pass(&tested), Ok(true));
    let left = PadStore::on_disk(tmp.dir.clone())
        .load(FAKE_GUID, FAKE_NAME)
        .expect("file");
    assert!(left.bench.is_none(), "la prova è tolta dal file");
    rig.status_until("prova non valida, non più nel file", |s| {
        s.bench_valid == Some(false) && s.bench_invalid.as_deref() != Some(BENCH_WITHDRAWN_IN_FILE)
    });
    rig.stop();
}

/// m-4 della ri-revisione del task 25: l'identità della prova non rilegge il file della
/// configurazione a ogni fotogramma. Vale la configurazione che il runtime ricarica (a ogni
/// salvataggio di G-Controller): un file cambiato da fuori non si guarda finché G-Controller
/// non salva, e allora sì.
#[test]
fn the_bench_identity_follows_the_saved_config_without_rereading() {
    let tmp = TempStore::new("identity", "");
    std::fs::remove_file(&tmp.path).expect("file tolto");
    PadStore::on_disk(tmp.dir.clone())
        .save(&passed(PadConfig::defaults(FAKE_GUID, FAKE_NAME)))
        .expect("salvata");
    let rig = Rig::start(Setup {
        store: PadStore::on_disk(tmp.dir.clone()),
        ..Setup::idle()
    });
    let s = rig.status_until("disarmata", |s| s.armed == Some(false));
    let first = rig.pilot.bench_identity(&s).expect("identità della prova");
    // Il file cambiato da fuori: il rollio invertito.
    let mut outside = rig.pilot.config().expect("configurazione");
    outside.shaping.map.roll.invert = !outside.shaping.map.roll.invert;
    PadStore::on_disk(tmp.dir.clone())
        .save(&outside)
        .expect("salvata da fuori");
    assert_eq!(rig.pilot.bench_identity(&s), Ok(first.clone()));
    // Salvata da G-Controller: l'impronta nuova.
    let mut shaping = outside.shaping.clone();
    shaping.map.pitch.invert = !shaping.map.pitch.invert;
    assert_eq!(rig.pilot.save_shaping(shaping), Ok(()));
    let now = rig.pilot.bench_identity(&s).expect("identità della prova");
    assert_ne!(now.fingerprint, first.fingerprint);
    rig.stop();
}

/// Revisione B del task 18, m-11: la prova al banco non si registra con la SITL (parametri
/// `SIM_*`), e nemmeno prima che i parametri siano tutti letti.
#[test]
fn record_bench_pass_is_refused_with_the_sitl() {
    let mut params = joypad_params();
    params.push(("SIM_SPEEDUP".into(), 1.0));
    let rig = Rig::start(Setup {
        params,
        ..Setup::idle()
    });
    let s = rig.status_until("disarmata", |s| s.armed == Some(false));
    assert_eq!(s.board_is_sitl, Some(true));
    let before = rig.pilot.config();
    assert!(
        matches!(
            record(&rig.pilot, "2026-12-02"),
            Err(ConfigError::NotRecordable(why)) if why.contains("SITL")
        ),
        "registrata con la SITL"
    );
    // Uno scaricamento nuovo che resta incompleto: finché non è completo non si sa.
    rig.vehicle.drop_every_nth_param(3);
    rig.vehicle.ignore_param_reads(true);
    rig.gcs.send(Command::RequestParams);
    let s = rig.status_until("scaricamento", |s| s.board_is_sitl.is_none());
    assert_eq!(s.board_is_sitl, None);
    assert!(matches!(
        record(&rig.pilot, "2026-12-02"),
        Err(ConfigError::NotRecordable(_))
    ));
    assert_eq!(rig.pilot.config(), before, "niente salvato");
    rig.stop();
}

/// Revisione del task 19, I6: il joypad finto si attiva solo con il collegamento al
/// simulatore e lo spegne un collegamento che non lo è; con lui, o con il simulatore, la
/// prova al banco non si registra.
#[test]
fn the_fake_pad_needs_the_simulator_and_never_records_a_pass() {
    let refused = |rig: &Rig, want: &str| {
        let got = record(&rig.pilot, "2026-12-02");
        assert!(
            matches!(&got, Err(ConfigError::NotRecordable(why)) if *why == want),
            "{want}: {got:?}, {:?}",
            rig.gcs.read(|s| (
                s.params.state().clone(),
                s.link.resumed_after_gap,
                s.link.reboots
            ))
        );
    };
    // Il joypad finto con un collegamento vero: bloccato al banco e in volo.
    let rig = Rig::start(Setup {
        fake_pad: true,
        ..Setup::idle()
    });
    // Con i parametri letti: prima il rifiuto sarebbe quello della SITL non ancora nota.
    let s = rig.status_until("blocco del joypad finto", |s| {
        s.armed == Some(false)
            && s.board_is_sitl.is_some()
            && s.flight_blockers.iter().any(|b| b == FAKE_PAD_SIM_ONLY)
    });
    assert!(!s.on_simulator);
    assert!(s.bench_blockers.iter().any(|b| b == FAKE_PAD_SIM_ONLY));
    refused(&rig, FAKE_PAD_PASS);
    rig.stop();
    // Con il simulatore si attiva; un collegamento che non lo è lo spegne subito.
    let rig = Rig::start(Setup {
        fake_pad: true,
        simulator: true,
        ..Setup::flight()
    });
    let s = rig.status_until("attivato sul simulatore", |s| {
        s.activation.is_some() && s.board_is_sitl.is_some()
    });
    assert!(s.on_simulator);
    assert!(!s.flight_blockers.iter().any(|b| b == FAKE_PAD_SIM_ONLY));
    refused(&rig, FAKE_PAD_PASS);
    rig.gcs.send(Command::Connect(Endpoint::Udp {
        listen: rig.listen(),
    }));
    let s = rig.status_until("spento", |s| s.activation.is_none());
    assert_eq!(s.state, SafetyState::Off);
    assert!(rig.has_notice(FAKE_PAD_SIM_ONLY));
    rig.stop();
    // Il joypad vero sul simulatore: la prova non si registra lo stesso.
    let rig = Rig::start(Setup {
        simulator: true,
        ..Setup::idle()
    });
    rig.status_until("sul simulatore", |s| {
        s.on_simulator && s.armed == Some(false) && s.board_is_sitl.is_some()
    });
    refused(&rig, SIMULATOR_PASS);
    rig.stop();
}

#[test]
fn changed_mapping_voids_the_pass() {
    let rig = Rig::start(Setup::idle());
    rig.status_until("prova valida", |s| s.bench_valid == Some(true));
    rig.pad.set_mapping(OTHER_MAPPING);
    // La mappa nuova si legge al passo dopo: la prova decade al giro stesso.
    rig.step();
    let s = rig.pilot.status();
    assert_eq!(s.bench_valid, Some(false));
    // La prova è consigliata, non obbligatoria: decaduta non blocca il volo.
    assert!(
        !s.flight_blockers
            .iter()
            .any(|b| b.contains("Prova al banco")),
        "{:?}",
        s.flight_blockers
    );
    rig.activate(Activation::Flight);
    rig.pad.set_mapping(FAKE_MAPPING);
    rig.status_until("prova di nuovo valida", |s| s.bench_valid == Some(true));
    rig.stop();
}

/// La mappa cambia con la scheda disarmata: il joypad si disattiva e dal giro della
/// disattivazione il runtime non genera più MANUAL_CONTROL. Dopo partono solo quelli già
/// nella coda del worker a quel giro: la coda è una sola e in ordine (`Gcs::send`), e la
/// pausa del flusso (`ManualPause`) del giro della disattivazione viene dopo di loro.
#[test]
fn remap_while_disarmed_deactivates() {
    let rig = Rig::start(Setup::flight());
    // Il flusso è partito nel worker: da qui `last_sent` torna vuoto solo con la pausa (in
    // questa prova niente collegamenti nuovi, cambi di scheda o silenzi). Prima del primo
    // invio è vuoto anche senza pausa: sotto carico la prova lo prendeva per la pausa e
    // contava come «dopo» i messaggi ancora in coda.
    rig.worker_until("flusso partito nel worker", |s| {
        s.manual.last_sent.is_some()
    });
    rig.pad.set_mapping(OTHER_MAPPING);
    // Entro due giri dalla mappa nuova letta.
    let s = rig.steps_until("disattivato", 2, |s| s.activation.is_none());
    assert_eq!(s.sent, None, "MANUAL_CONTROL al giro della disattivazione");
    assert_eq!(s.state, SafetyState::Off);
    assert!(rig.has_notice(MAPPING_CHANGED));
    let generated = rig.generated.get();
    let (sent_then, handled_then) = rig.gcs.read(|s| (s.manual.sent, manual_handled(s)));
    // Quelli in coda a quel giro: generati e non ancora presi dal worker. Di più presi
    // che generati vorrebbe dire MANUAL_CONTROL partiti fuori dai giri che li danno.
    let queued = generated
        .checked_sub(handled_then)
        .unwrap_or_else(|| panic!("il worker ne ha presi {handled_then}, generati {generated}"));
    rig.worker_until("pausa nel worker", |s| s.manual.last_sent.is_none());
    let (sent_drained, handled_drained) = rig.gcs.read(|s| (s.manual.sent, manual_handled(s)));
    assert!(
        sent_drained - sent_then <= queued,
        "partiti dopo la disattivazione {} oltre i {queued} in coda",
        sent_drained - sent_then
    );
    let end = rig.now() + Duration::from_millis(300);
    while rig.now() < end {
        rig.step();
        assert_eq!(
            rig.pilot.status().sent,
            None,
            "MANUAL_CONTROL generato dopo"
        );
    }
    assert_eq!(
        rig.generated.get(),
        generated,
        "MANUAL_CONTROL generato dopo"
    );
    let (sent_after, handled_after) = rig.gcs.read(|s| (s.manual.sent, manual_handled(s)));
    assert_eq!(sent_after, sent_drained, "MANUAL_CONTROL dopo");
    assert_eq!(
        handled_after, handled_drained,
        "MANUAL_CONTROL in coda dopo"
    );
    rig.stop();
}

/// I MANUAL_CONTROL che il worker ha preso dalla coda: partiti o caduti con il loro motivo
/// (fuori dai silenzi della prova al banco, che non si contano).
fn manual_handled(s: &Shared) -> u64 {
    let m = &s.manual;
    m.sent
        + m.dropped_no_target
        + m.dropped_no_link
        + m.dropped_stale
        + m.dropped_old_stream
        + m.refused_unconfirmed
        + m.send_errors
}

#[test]
fn overrides_cleared_by_pilot_input_is_a_pad_loss() {
    let rig = Rig::start(Setup::flight());
    rig.arm();
    rig.vehicle.set_flying(true);
    rig.vehicle.set_board_param("RC_OPTIONS", 33.0 + 16384.0);
    let s = rig.status_until("avviso", |s| {
        s.notices
            .iter()
            .any(|(_, n)| n.contains("RC overrides cleared by pilot input"))
    });
    let seen = rig.now();
    let since = match s.state {
        SafetyState::Lost { since } => since,
        other => panic!("{other:?}"),
    };
    assert_eq!(since, seen, "perdita al giro del testo");
    rig.first("Loiter", || rig.modes(LOITER) > 0);
    rig.hold(&[PadButton::South], RESUME_HOLD);
    let s = rig.pilot.status();
    assert!(
        !matches!(s.state, SafetyState::Ramp { .. } | SafetyState::Command),
        "{:?}",
        s.state
    );
    // Revisione A del task 18, C2: il joypad vivo dà ancora «Spegni i motori», che la
    // scheda prende come COMMAND_LONG.
    rig.hold(&[PadButton::Back, PadButton::Start], KILL_HOLD);
    no_pad_lost(&rig.pilot.status());
    rig.first("21196", || rig.kills() > 0);
    rig.status_until("disarmata", |s| s.armed == Some(false));
    rig.stop();
}

/// I disarmi normali (param1 0, param2 0) ricevuti dal finto.
fn plain_disarms(rig: &Rig) -> usize {
    rig.commands(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM)
        .iter()
        .filter(|c| c.param1 == 0.0 && c.param2 == 0.0)
        .count()
}

/// Gli Arm (param1 1) ricevuti dal finto.
fn arms(rig: &Rig) -> usize {
    rig.commands(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM)
        .iter()
        .filter(|c| c.param1 == 1.0)
        .count()
}

/// Decisione del proprietario (07/12/2026): il disarmo si deve sempre poter dare. Con gli
/// override scartati dalla scheda il gesto «Arma / disarma» a scheda armata manda il
/// disarmo normale (un COMMAND_LONG, che la scheda prende), mai quello forzato; a scheda
/// disarmata non arma.
#[test]
fn disarm_gesture_passes_while_overrides_are_cleared() {
    let rig = Rig::start(Setup::flight());
    rig.arm();
    // In volo la scheda rifiuta il disarmo normale: resta armata, e ogni disarmo che
    // arriva al finto si vede.
    rig.vehicle.set_flying(true);
    rig.vehicle.set_board_param("RC_OPTIONS", 33.0 + 16384.0);
    rig.status_until("override scartati", |s| {
        s.notices
            .iter()
            .any(|(_, n)| n.contains("RC overrides cleared by pilot input"))
    });
    // m2-3 della ri-revisione: lo stato pubblica i blocchi che il supervisore riceve, con
    // il motivo degli override scartati (il figurino della Schermata di volo li legge).
    rig.status_until("blocco dell'armamento pubblicato", |s| {
        s.arm_blockers
            .iter()
            .any(|b| b.starts_with("La scheda scarta MANUAL_CONTROL"))
    });
    rig.first("disarmo dell'ingresso nella perdita", || {
        plain_disarms(&rig) > 0
    });
    let before = plain_disarms(&rig);
    let kills = rig.kills();
    rig.hold(
        &[PadButton::LeftShoulder, PadButton::RightShoulder],
        ARM_HOLD,
    );
    rig.first("disarmo del gesto", || plain_disarms(&rig) > before);
    assert!(
        !rig.has_notice("Arma / disarma: la scheda scarta"),
        "{:?}",
        rig.notices()
    );
    assert_eq!(rig.kills(), kills, "disarmo forzato");
    assert!(rig.vehicle.copter().armed, "in volo il disarmo è rifiutato");

    // A terra la scheda disarma; il gesto dopo non arma.
    rig.vehicle.set_flying(false);
    let before = plain_disarms(&rig);
    rig.hold(
        &[PadButton::LeftShoulder, PadButton::RightShoulder],
        ARM_HOLD,
    );
    rig.first("disarmo del gesto a terra", || plain_disarms(&rig) > before);
    rig.status_until("disarmata", |s| s.armed == Some(false));
    let armed_before = arms(&rig);
    rig.hold(
        &[PadButton::LeftShoulder, PadButton::RightShoulder],
        ARM_HOLD,
    );
    rig.run_for(Duration::from_millis(500));
    assert!(rig.has_notice("Arma / disarma: la scheda scarta"));
    assert_eq!(arms(&rig), armed_before, "Arm con gli override scartati");
    assert_eq!(rig.kills(), kills, "disarmo forzato");
    rig.stop();
}

/// Il joypad attivato che manca per un giro dalla fotografia e dall'elenco (un buco del
/// Bluetooth) non è una mappa cambiata (decisione 29): a scheda disarmata il joypad resta
/// attivato, senza «rifai la prova al banco». Il lettore tiene l'identità del joypad
/// scollegato nella fotografia (`Reader::info`), con la sua mappa di SDL: il confronto
/// della decisione 29 la trova uguale.
#[test]
fn a_pad_missing_for_a_tick_at_disarm_is_not_a_mapping_change() {
    let rig = Rig::start(Setup::flight());
    assert_eq!(rig.pilot.status().state, SafetyState::Ready);
    rig.pad.set_connected(false);
    rig.step();
    let s = rig.pilot.status();
    assert_ne!(s.health, PadHealth::Alive, "il joypad non manca");
    assert!(
        s.snapshot
            .as_ref()
            .is_some_and(|p| p.disconnected_at.is_some()),
        "nessuno scollegamento nella fotografia"
    );
    rig.pad.set_connected(true);
    rig.run_for(Duration::from_millis(500));
    let s = rig.pilot.status();
    assert!(!rig.has_notice(MAPPING_CHANGED), "{:?}", rig.notices());
    assert!(s.activation.is_some(), "{:#?}", brief(&s));
    assert!(!s.mapping_changed);
    rig.stop();
}

/// La mappa cambia con la scheda armata: perdita, levette neutre a ogni giro, e la ripresa
/// solo con la mappa di prima.
#[test]
fn remap_while_armed_is_a_pad_loss() {
    let rig = Rig::start(Setup::flight());
    rig.arm();
    rig.vehicle.set_flying(true);
    rig.pad.set_axis(PadAxis::RightY, -1.0);
    rig.status_until("levetta deflessa", |s| s.sent.is_some_and(|m| m.x() > 0));
    let t0 = rig.now();
    rig.pad.set_mapping(OTHER_MAPPING);
    let since = rig.until("perdita", || match rig.pilot.status().state {
        SafetyState::Lost { since } => Some(since),
        _ => None,
    });
    assert!(since - t0 <= LOITER_WITHIN, "Loiter dopo {:?}", since - t0);
    assert!(rig.pilot.status().mapping_changed);
    let sent_before = manual_base(&rig);
    let mut ticks = 0u64;
    rig.pad.set_button(PadButton::South, true);
    let end = rig.now() + Duration::from_millis(1500);
    while rig.now() < end {
        rig.step();
        ticks += 1;
        let s = rig.pilot.status();
        assert!(s.sent.as_ref().is_some_and(neutral), "levette non neutre");
        assert!(matches!(
            s.state,
            SafetyState::Lost { .. } | SafetyState::Fallback { .. }
        ));
    }
    rig.pad.set_button(PadButton::South, false);
    // Un MANUAL_CONTROL per giro, preso dal worker anche in ritardo (il PC carico).
    assert_one_per_tick(&rig, sent_before, ticks, "flusso fermo");
    rig.pad.set_axis(PadAxis::RightY, 0.0);
    rig.pad.set_mapping(FAKE_MAPPING);
    rig.status_until("mappa tornata", |s| !s.mapping_changed);
    rig.hold(&[PadButton::South], RESUME_HOLD);
    rig.status_until("ripresa", |s| {
        matches!(s.state, SafetyState::Ramp { .. } | SafetyState::Command)
    });
    rig.stop();
    // Lo stesso con l'armamento ignoto: HEARTBEAT più vecchio di 1,5 s.
    let rig = Rig::start(Setup::flight());
    rig.arm();
    rig.vehicle.set_flying(true);
    rig.vehicle.set_heartbeat_period(Duration::from_secs(60));
    rig.status_until("armamento ignoto", |s| s.armed.is_none());
    let t0 = rig.now();
    rig.pad.set_mapping(OTHER_MAPPING);
    let since = rig.until("perdita", || match rig.pilot.status().state {
        SafetyState::Lost { since } => Some(since),
        _ => None,
    });
    assert!(since - t0 <= LOITER_WITHIN, "Loiter dopo {:?}", since - t0);
    assert!(rig.pilot.status().mapping_changed);
    rig.first("Loiter", || rig.modes(LOITER) > 0);
    rig.stop();
}

/// Un «Spegni i motori» dallo schermo senza risposta (tutte le risposte perse). Il
/// gancio del finto si rimette a ogni chiamata: prima di tornare si aspetta che tutti i
/// tentativi siano arrivati al finto (`received` li registra dopo aver tolto la risposta
/// persa), così un tentativo in ritardo sotto carico non consuma il gancio della chiamata
/// dopo e il suo arresto non ha una risposta.
fn unanswered_kill(rig: &Rig) -> gc_core::link::KillUnconfirmed {
    let attempts = || {
        rig.vehicle
            .received()
            .iter()
            .filter(|m| {
                matches!(m, MavMessage::COMMAND_LONG(c)
                    if c.command == MavCmd::MAV_CMD_COMPONENT_ARM_DISARM)
            })
            .count()
    };
    let sent = attempts();
    rig.vehicle.set_command_ack_lost(
        MavCmd::MAV_CMD_COMPONENT_ARM_DISARM,
        u32::from(gc_core::pilot::COMMAND_ATTEMPTS),
    );
    let before = rig.pilot.status().kill_unconfirmed.map(|k| k.id);
    rig.pilot.send(Intent::Kill);
    let mark = rig
        .status_until("segno", |s| {
            s.kill_unconfirmed
                .is_some_and(|k| Some(k.id) != before && k.cause == KillCause::NoAnswer)
        })
        .kill_unconfirmed
        .expect("segno");
    assert!(
        rig.net_until(WORKER_WAIT, || attempts()
            >= sent + usize::from(gc_core::pilot::COMMAND_ATTEMPTS)),
        "tentativi arrivati al finto"
    );
    mark
}

/// Il cancello dell'orologio del registro di debug di `the_debug_log_never_delays_a_kill`:
/// finché è chiuso, scrivere una riga resta appeso.
static CLOCK_GATE: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

fn gated_clock() -> String {
    // Più a lungo dell'attesa della prova: un comando che aspetta la scrittura la fa fallire.
    let end = Instant::now() + LONG_WAIT * 3;
    while !CLOCK_GATE.load(std::sync::atomic::Ordering::SeqCst) && Instant::now() < end {
        thread::sleep(POLL);
    }
    "00:00:00.000".to_string()
}

/// «Spegni i motori» parte verso la scheda prima di ogni scrittura del registro di
/// debug: con la scrittura appesa il comando arriva lo stesso, e il registro lo dice dopo.
#[test]
fn the_debug_log_never_delays_a_kill() {
    use std::sync::atomic::Ordering;
    let dir = std::env::temp_dir().join(format!("gc-core-kill-log-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("cartella");
    let path = dir.join("debug.log");
    CLOCK_GATE.store(false, Ordering::SeqCst);
    let rig = Rig::start(Setup::flight());
    rig.pilot
        .set_debug_log(Some(gc_core::sim::DebugLog::create(&path, gated_clock)));
    let pilot = rig.pilot.clone();
    let sender = thread::spawn(move || pilot.send(Intent::Kill));
    rig.first("21196 arrivato", || rig.kills() >= 1);
    assert!(
        !CLOCK_GATE.load(Ordering::SeqCst),
        "il comando è arrivato solo a scrittura sbloccata"
    );
    CLOCK_GATE.store(true, Ordering::SeqCst);
    sender.join().expect("l'invio");
    let text = std::fs::read_to_string(&path).expect("registro");
    assert!(
        text.contains("intento mandato dallo schermo: Kill"),
        "{text}"
    );
    rig.stop();
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn kill_unconfirmed_reaches_the_status_and_the_notices() {
    let rig = Rig::start(Setup::flight());
    rig.vehicle
        .set_command_ack_lost(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, 3);
    rig.pilot.send(Intent::Kill);
    // Il segno pubblicato dal worker è nello stato al giro dopo la sua lettura.
    let mark = rig.until("nessun segno", || rig.gcs.read(|s| s.kill_unconfirmed));
    rig.step();
    let s = rig.pilot.status();
    assert_eq!(s.kill_unconfirmed, Some(mark), "al giro dopo");
    assert_eq!(mark.cause, KillCause::NoAnswer);
    assert!(mark.text().contains("la scheda non ha risposto"));
    rig.run_for(Duration::from_millis(500));
    let n = rig
        .notices()
        .iter()
        .filter(|n| n.as_str() == mark.text())
        .count();
    assert_eq!(n, 1, "fra gli avvisi una volta");
    rig.stop();
}

#[test]
fn kill_unconfirmed_stays_until_cleared() {
    let rig = Rig::start(Setup {
        exclusive: true,
        ..Setup::flight()
    });
    let mark = unanswered_kill(&rig);
    let until = rig.now() + Duration::from_secs(30);
    let mut reconnected = false;
    while rig.now() < until {
        let s = rig.pilot.status();
        assert_eq!(s.kill_unconfirmed.map(|k| k.id), Some(mark.id), "perso");
        if !reconnected && rig.now() + Duration::from_secs(20) < until {
            rig.gcs.send(Command::Disconnect);
            rig.gcs.send(Command::Connect(Endpoint::Udp {
                listen: rig.listen(),
            }));
            reconnected = true;
        }
        rig.step();
    }
    rig.gcs_until("collegata", |s| s.link.state == LinkState::Connected);
    // Un arresto senza collegamento non lo toglie (ne prende il posto, senza strada).
    rig.gcs.send(Command::Disconnect);
    rig.pilot.send(Intent::Kill);
    let s = rig.status_until("arresto senza strada", |s| {
        s.kill_unconfirmed.is_some_and(|k| k.id != mark.id)
    });
    assert_eq!(
        s.kill_unconfirmed.map(|k| k.cause),
        Some(KillCause::LinkLost)
    );
    rig.gcs.send(Command::Connect(Endpoint::Udp {
        listen: rig.listen(),
    }));
    rig.gcs_until("collegata e confermata", |s| {
        s.link.state == LinkState::Connected && s.link.identity_confirmed
    });
    // Un arresto nuovo accettato lo toglie.
    rig.vehicle
        .set_command_ack_lost(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, 0);
    rig.pilot.send(Intent::Kill);
    rig.status_until("tolto", |s| s.kill_unconfirmed.is_none());
    // La presa visione lo toglie.
    let again = unanswered_kill(&rig);
    rig.pilot.acknowledge_kill(again.id);
    rig.status_until("presa visione", |s| s.kill_unconfirmed.is_none());
    rig.stop();
}

#[test]
fn the_band_acknowledges_the_kill_mark() {
    let rig = Rig::start(Setup::flight());
    let first = unanswered_kill(&rig);
    rig.pilot.acknowledge_kill(first.id);
    rig.status_until("fascia sparita", |s| s.kill_unconfirmed.is_none());
    let older = unanswered_kill(&rig);
    let newer = unanswered_kill(&rig);
    assert_ne!(older.id, newer.id);
    rig.pilot.acknowledge_kill(older.id);
    rig.run_for(Duration::from_millis(200));
    assert_eq!(
        rig.pilot.status().kill_unconfirmed.map(|k| k.id),
        Some(newer.id),
        "la fascia resta con il segno nuovo"
    );
    rig.stop();
}

#[test]
fn a_refused_kill_is_shown() {
    let rig = Rig::start(Setup::flight());
    rig.vehicle
        .deny_command(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, true);
    rig.pilot.send(Intent::Kill);
    let s = rig.status_until("rifiutato", |s| s.kill_unconfirmed.is_some());
    let k = s.kill_unconfirmed.expect("segno");
    assert_eq!(k.cause, KillCause::Refused);
    assert_eq!(k.text(), "Arresto non confermato: la scheda l'ha rifiutato");
    rig.run_for(Duration::from_millis(1500));
    let s = rig.pilot.status();
    assert_eq!(
        s.kill_unconfirmed,
        Some(k),
        "anche con l'HEARTBEAT che dice lo stato"
    );
    assert_eq!(s.kill_follow_up, None);
    rig.stop();
}

/// Un «Spegni i motori» premuto con il collegamento appena caduto (le risposte perse):
/// la scheda torna con `end_drop` o `back_without_steps`.
fn lost_kill(rig: &Rig) -> gc_core::link::KillUnconfirmed {
    drop_short(rig);
    rig.pilot.send(Intent::Kill);
    rig.status_until("segno", |s| s.kill_unconfirmed.is_some())
        .kill_unconfirmed
        .expect("segno")
}

/// Il collegamento cade da adesso, finché la prova non lo riapre (`end_drop`): così la
/// scheda non torna mentre il pilota fa ancora i passi della prova (una tenuta), quanti
/// che siano.
fn drop_short(rig: &Rig) {
    let resumes = rig.gcs.read(|s| s.link.resumed_after_gap);
    let at = rig.net_now();
    rig.vehicle.drop_link(LONG_WAIT * 6);
    *rig.dropped.borrow_mut() = Some((resumes, at));
}

/// Riapre il collegamento caduto con `drop_short`, dopo almeno `SHORT_DROP` di caduta
/// sull'ora del worker (aspettati senza giri del pilota, la cui ora non si muove): più
/// della ripresa (2 s), che toglie la conferma dell'identità.
fn end_drop(rig: &Rig) {
    let (_, at) = rig.dropped.borrow().expect("una caduta prima");
    rig.net_to(at + SHORT_DROP);
    rig.vehicle.end_pause();
}

/// Riapre il collegamento (`end_drop`) e aspetta, senza giri del pilota, il ritorno
/// della scheda: la ripresa contata, un HEARTBEAT dopo la caduta e l'identità confermata
/// di nuovo. Il ritorno va sull'ora del worker e del finto (l'HEARTBEAT, la versione);
/// l'ora del pilota resta ferma, così il seguito dell'arresto non dipende da quanto ci
/// mettono.
fn back_without_steps(rig: &Rig) {
    end_drop(rig);
    let (resumes, at) = rig.dropped.borrow().expect("una caduta prima");
    rig.worker_until("la scheda torna", |s| {
        s.link.state == LinkState::Connected
            && s.link.resumed_after_gap > resumes
            && s.link.identity_confirmed
            && s.vehicle.heartbeat_at.is_some_and(|t| t > at + SHORT_DROP)
    });
}

/// Armata, in volo, con l'HEARTBEAT fitto.
fn flying(s: Setup) -> Rig {
    let rig = Rig::start(s);
    rig.arm();
    rig.vehicle.set_flying(true);
    rig
}

#[test]
fn a_lost_kill_is_resent_to_the_same_armed_board() {
    let rig = flying(Setup::flight());
    let mark = lost_kill(&rig);
    back_without_steps(&rig);
    // Il giro del rinvio: il seguito dice `Resent`, e in quel giro l'identità della stessa
    // scheda era già confermata di nuovo (il rinvio la vuole, e il worker la tiene finché
    // la scheda non tace di nuovo). Ogni «non rimandato» è un difetto.
    let resent = rig.until("rinvio", || match rig.pilot.status().kill_follow_up {
        Some((id, KillFollowUp::Resent(r))) if id == mark.id => Some(r),
        Some((_, KillFollowUp::NotResent(why))) => panic!("non rimandato: {why}"),
        _ => None,
    });
    assert!(
        rig.gcs.read(|s| s.link.identity_confirmed),
        "rimandato prima della conferma dell'identità"
    );
    assert_ne!(resent, mark.id);
    rig.first("quarto 21196", || rig.kills() >= 4);
    let last = rig
        .commands(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM)
        .last()
        .cloned()
        .expect("rinvio");
    assert_eq!(
        (last.param2, last.confirmation),
        (FORCE, 0),
        "comando nuovo"
    );
    rig.status_until("disarmata", |s| s.armed == Some(false));
    rig.stop();
}

#[test]
fn a_lost_kill_is_not_resent_to_another_board() {
    let rig = flying(Setup::flight());
    let mark = lost_kill(&rig);
    rig.vehicle.set_uid(UID + 1);
    end_drop(&rig);
    let s = rig.status_until("scheda cambiata", |s| {
        s.kill_follow_up
            .is_some_and(|(id, f)| id == mark.id && matches!(f, KillFollowUp::NotResent(_)))
    });
    assert!(
        s.kill_follow_up
            .is_some_and(|(_, f)| f.text().contains("la scheda è cambiata")),
        "{:?}",
        s.kill_follow_up
    );
    assert_eq!(rig.kills(), 3, "nessun rinvio");
    assert_eq!(
        s.kill_unconfirmed.map(|k| (k.id, k.cause)),
        Some((mark.id, mark.cause))
    );
    assert!(rig.has_notice("La scheda è cambiata"));
    rig.run_for(Duration::from_secs(1));
    assert_eq!(rig.kills(), 3);
    rig.stop();
}

#[test]
fn a_lost_kill_is_not_resent_after_a_disarmed_heartbeat() {
    // A terra: senza MANUAL_CONTROL la scheda va nel failsafe radio e disarma.
    let rig = Rig::start(Setup::flight());
    rig.arm();
    let mark = lost_kill(&rig);
    end_drop(&rig);
    let s = rig.status_until("seguito", |s| s.kill_follow_up.is_some());
    assert_eq!(
        s.kill_follow_up,
        Some((mark.id, KillFollowUp::MotorsOff { after_return: true }))
    );
    assert!(rig.has_notice("Motori spenti dopo il ritorno della scheda"));
    assert_eq!(
        s.kill_unconfirmed.map(|k| k.id),
        Some(mark.id),
        "il segno resta"
    );
    rig.run_for(Duration::from_millis(500));
    assert_eq!(rig.kills(), 3, "nessun rinvio");
    rig.stop();
}

#[test]
fn a_stale_or_superseded_kill_is_not_resent() {
    // La scheda, ancora armata in volo, torna presto ma tace la versione: heartbeat sì,
    // identità da confermare. Il ritorno conta solo con l'identità confermata: nessun
    // rinvio prima, nemmeno oltre i 5 s dalla pressione sull'ora del pilota. La conferma
    // arriva dopo i 5,2 s, e l'età del ritorno si misura a quel giro: vecchio. Il ritorno
    // e la versione si aspettano senza giri; i 5,2 s sono ora del pilota, rapida in tempo
    // vero, così i tentativi della versione del worker non si esauriscono.
    let rig = flying(Setup::flight());
    // Senza il failsafe della radio: senza MANUAL_CONTROL per `RC_FS_TIMEOUT` (1 s) la
    // scheda in volo atterrerebbe e si disarmerebbe dentro la caduta e l'attesa della
    // versione. La prova è sul seguito dell'arresto
    // con la scheda armata al ritorno, non sul failsafe.
    rig.vehicle.set_board_param("FS_THR_ENABLE", 0.0);
    let pressed = rig.now();
    lost_kill(&rig);
    let (resumes, at) = rig.dropped.borrow().expect("una caduta prima");
    rig.vehicle.answer_version(false);
    end_drop(&rig);
    rig.worker_until("la scheda torna con l'identità da confermare", |s| {
        s.link.state == LinkState::Connected
            && s.link.resumed_after_gap > resumes
            && !s.link.identity_confirmed
            && s.vehicle.heartbeat_at.is_some_and(|t| t > at + SHORT_DROP)
    });
    let stale = pressed + Duration::from_millis(5200);
    let mut steps = 0;
    while steps < 5 || rig.now() < stale {
        rig.step();
        steps += 1;
        let s = rig.pilot.status();
        assert_eq!(
            s.kill_follow_up, None,
            "nessun rinvio con l'identità da confermare"
        );
        assert!(
            !rig.gcs.read(|s| s.link.identity_confirmed),
            "la scheda tace la versione"
        );
    }
    rig.vehicle.answer_version(true);
    rig.worker_until("identità confermata", |s| s.link.identity_confirmed);
    let s = rig.status_until("vecchio", |s| s.kill_follow_up.is_some());
    assert!(
        s.kill_follow_up
            .map(|(_, f)| f.text())
            .unwrap_or_default()
            .contains("5 s"),
        "{:?}",
        s.kill_follow_up
    );
    assert!(s.kill_unconfirmed.is_some(), "resta non confermato");
    assert_eq!(rig.kills(), 3);
    rig.stop();

    // Un'azione del pilota («Arma / disarma») dopo la pressione: non si rimanda.
    let rig = flying(Setup::flight());
    drop_short(&rig);
    rig.pilot.send(Intent::Kill);
    rig.hold(
        &[PadButton::LeftShoulder, PadButton::RightShoulder],
        ARM_HOLD,
    );
    back_without_steps(&rig);
    let s = rig.status_until("superato", |s| s.kill_follow_up.is_some());
    let text = s.kill_follow_up.map(|(_, f)| f.text()).unwrap_or_default();
    assert!(text.contains("un altro comando"), "{text}");
    assert_eq!(rig.kills(), 3);
    rig.stop();
}

/// Revisione 2 del task 18, m-b: anche un modo scelto dal joypad dopo la pressione
/// toglie il rinvio (come uno scelto dallo schermo).
#[test]
fn a_pad_mode_after_the_kill_press_cancels_the_resend() {
    let rig = flying(Setup::flight());
    drop_short(&rig);
    rig.pilot.send(Intent::Kill);
    rig.hold(&[PadButton::North], Duration::from_millis(100));
    back_without_steps(&rig);
    let s = rig.status_until("superato", |s| s.kill_follow_up.is_some());
    let text = s.kill_follow_up.map(|(_, f)| f.text()).unwrap_or_default();
    assert!(text.contains("un altro comando"), "{text}");
    assert_eq!(rig.kills(), 3);
    rig.stop();
}

/// Revisione 2 del task 18, m-d: un arresto premuto sullo schermo si ricorda all'ora della
/// pressione, non a quella del giro che lo vede (qui fermo per 2 s).
#[test]
fn a_screen_kill_is_timed_at_the_press() {
    let rig = Rig::start(Setup::idle());
    rig.step();
    let pressed = rig.now();
    rig.pilot.send(Intent::Kill);
    rig.advance(Duration::from_secs(2), false, false);
    rig.step();
    assert_eq!(rig.kill_press_times(), vec![pressed]);
    rig.stop();
}

/// n-2 della ri-revisione 2 del task 25: il primo invio di un comando entra nella cronologia
/// all'istante dell'ordine (qui la pressione, con il pilota fermo per 2 s), non a quello del
/// giro che lo vede; la risposta all'ora del suo arrivo, come gli HEARTBEAT, anche lei prima
/// del giro (prova al banco del 09/12: una risposta segnata al giro sembrava arrivata dopo
/// l'HEARTBEAT disarmato e il passo era scartato).
#[test]
fn the_first_send_is_timed_at_the_order() {
    let rig = Rig::start(Setup::flight());
    rig.step();
    let pressed = rig.now();
    rig.pilot.send(Intent::Kill);
    rig.advance(Duration::from_secs(2), false, false);
    let s = rig.status_until("risposta allo spegnimento", |s| {
        s.timeline.iter().any(|o| {
            matches!(
                o,
                BenchObs::Ack {
                    cmd: VehicleCommand::ForceDisarm,
                    ..
                }
            )
        })
    });
    let at = |sent: bool| {
        s.timeline.iter().find_map(|o| match o {
            BenchObs::CommandSent {
                at,
                cmd: VehicleCommand::ForceDisarm,
            } if sent => Some(*at),
            BenchObs::Ack {
                at,
                cmd: VehicleCommand::ForceDisarm,
                ..
            } if !sent => Some(*at),
            _ => None,
        })
    };
    assert_eq!(
        at(true),
        Some(pressed),
        "primo invio all'ora della pressione"
    );
    assert!(
        at(false).is_some_and(|a| a >= pressed && a < pressed + Duration::from_secs(2)),
        "risposta all'arrivo, prima del giro: {:?}",
        at(false)
    );
    rig.stop();
}

/// I3-1 della ri-revisione 3 del task 25: il gesto di disarmo del pilota e il primo invio del
/// disarmo che il supervisore manda per lui entrano nella cronologia con lo stesso istante
/// (il giro che vede il gesto): il giudice conta il gesto allo stesso istante del primo
/// invio come causa del pilota (`judge_counts_the_gesture_at_the_instant_of_the_first_send`).
#[test]
fn a_disarm_gesture_and_its_first_send_have_the_same_instant() {
    let rig = Rig::start(Setup::flight());
    rig.arm();
    rig.hold(
        &[PadButton::LeftShoulder, PadButton::RightShoulder],
        ARM_HOLD,
    );
    let s = rig.status_until("disarmo inviato", |s| {
        s.timeline.iter().any(|o| {
            matches!(
                o,
                BenchObs::CommandSent {
                    cmd: VehicleCommand::Disarm,
                    ..
                }
            )
        })
    });
    let gesture = s.timeline.iter().rev().find_map(|o| match o {
        BenchObs::Gesture {
            at,
            action: Action::ArmDisarm,
        } => Some(*at),
        _ => None,
    });
    let sent = s.timeline.iter().find_map(|o| match o {
        BenchObs::CommandSent {
            at,
            cmd: VehicleCommand::Disarm,
        } => Some(*at),
        _ => None,
    });
    assert!(sent.is_some(), "primo invio del disarmo");
    assert_eq!(gesture, sent, "gesto e primo invio allo stesso istante");
    rig.stop();
}

#[test]
fn the_gate_waits_for_the_board_identity() {
    let rig = Rig::start(Setup {
        version: false,
        ..Setup::idle()
    });
    let s = rig.status_until("cancello letto", |s| {
        s.gate.iter().any(|g| g.id == IDENTITY_ITEM) && s.ticks > 25
    });
    assert!(s.gate.iter().any(|g| g.id == IDENTITY_ITEM && !g.ok));
    rig.pilot.send(Intent::Activate(Activation::Flight, None));
    rig.status_until("rifiutata", |s| {
        s.notices
            .iter()
            .any(|(_, n)| n.starts_with("Non si attiva") && n.contains(IDENTITY_ITEM))
    });
    rig.run_for(Duration::from_millis(200));
    assert_eq!(rig.vehicle.manual_count(), 0);
    rig.vehicle.answer_version(true);
    rig.status_until("identità confermata", |s| {
        s.gate.iter().any(|g| g.id == IDENTITY_ITEM && g.ok)
    });
    rig.activate(Activation::Flight);
    rig.stop();
}

/// La scheda torna dopo una caduta breve e non risponde più alla versione: l'identità
/// resta da confermare.
fn unconfirmed_after_drop(rig: &Rig) {
    rig.vehicle.answer_version(false);
    rig.vehicle.drop_link(SHORT_DROP);
    rig.gcs_until("identità da confermare", |s| !s.link.identity_confirmed);
    rig.gcs_until("ritorno", |s| {
        s.link.state == LinkState::Connected
            && s.vehicle.heartbeat_at.is_some_and(|t| {
                rig.net_now().saturating_duration_since(t) < Duration::from_millis(500)
            })
    });
}

#[test]
fn a_refused_arm_shows_the_reason() {
    let rig = Rig::start(Setup::flight());
    unconfirmed_after_drop(&rig);
    // Con l'identità da riconfermare le levette sono neutre (il cancello a ogni giro), ma
    // l'Arm parte dal gesto e lo ferma il worker, con il motivo.
    rig.status_until("levette neutre", |s| {
        s.neutral_hold
            .as_deref()
            .is_some_and(|h| h.contains(IDENTITY_ITEM))
    });
    rig.checks_pass();
    let arms = rig.commands(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM).len();
    rig.hold(
        &[PadButton::LeftShoulder, PadButton::RightShoulder],
        ARM_HOLD,
    );
    let s = rig.status_until("Arm rifiutato", |s| {
        s.commands.iter().any(|c| {
            c.cmd == VehicleCommand::Arm
                && c.result == Some(CommandResult::Refused(Refusal::BoardUnconfirmed))
        })
    });
    let reason = Refusal::BoardUnconfirmed.reason();
    assert!(
        s.notices.iter().any(|(_, n)| n.contains(reason)),
        "{:?}",
        s.notices
    );
    assert_eq!(
        rig.commands(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM).len(),
        arms
    );
    // Revisione A del task 18, m7: un modo dallo schermo fermato da G-Controller ha il suo
    // avviso, come l'Arm.
    rig.pilot.send(Intent::SetMode(FlightMode::Loiter));
    rig.status_until("modo rifiutato", |s| {
        s.notices
            .iter()
            .any(|(_, n)| n.starts_with("Modo Loiter rifiutato da G-Controller"))
    });
    rig.stop();
}

#[test]
fn every_deliberate_stop_sends_manual_pause() {
    let rig = Rig::start(Setup::flight());
    // Disattivazione: il worker dimentica l'ultimo invio (ManualPause).
    rig.status_until("flusso", |s| s.sent.is_some());
    rig.gcs_until("inviato", |s| s.manual.last_sent.is_some());
    rig.pilot.send(Intent::Deactivate);
    rig.status_until("spento", |s| s.state == SafetyState::Off);
    rig.gcs_until("pausa", |s| s.manual.last_sent.is_none());
    rig.activate(Activation::Flight);
    // Fine della perdita (revisione B, m-7): perso in volo, poi la scheda atterra e
    // disarma, il joypad muto: il flusso si ferma con la pausa.
    rig.arm();
    rig.vehicle.set_flying(true);
    rig.pad.set_silent(true);
    rig.status_until("perso", |s| matches!(s.state, SafetyState::Lost { .. }));
    rig.vehicle.set_flying(false);
    rig.vehicle.set_armed(false);
    rig.status_until("fine della perdita", |s| {
        s.state == SafetyState::Ready && s.sent.is_none()
    });
    rig.gcs_until("pausa dopo la perdita", |s| s.manual.last_sent.is_none());
    rig.pad.set_silent(false);
    rig.status_until("di nuovo vivo", |s| s.sent.is_some());
    // Con l'identità da confermare dopo una ripresa del collegamento il flusso fermato
    // (joypad muto a scheda disarmata) e ripartito non parte.
    unconfirmed_after_drop(&rig);
    let refused = rig.gcs.read(|s| s.manual.refused_unconfirmed);
    rig.pad.set_silent(true);
    rig.status_until("fermo", |s| s.sent.is_none());
    rig.gcs_until("pausa", |s| s.manual.last_sent.is_none());
    rig.pad.set_silent(false);
    rig.status_until("ripartito", |s| s.sent.is_some());
    rig.gcs_until("rifiutato", |s| s.manual.refused_unconfirmed > refused);
    // Contati dal worker: il finto può ricevere tardi quelli partiti prima della fermata.
    let sent = rig.manual_sent();
    rig.run_for(Duration::from_millis(300));
    assert_eq!(rig.manual_sent(), sent, "il flusso ripartito non passa");
    assert!(
        rig.pilot.status().stream_blocked.is_some(),
        "detto al pilota"
    );
    rig.stop();
}

#[test]
fn a_value_in_doubt_offers_a_reread() {
    let rig = Rig::start(Setup::idle());
    // La scrittura e le sue riletture restano senza risposta: il valore della scheda è
    // incerto, e torna noto solo con uno scaricamento nuovo.
    rig.vehicle.ignore_param_sets(true);
    rig.vehicle.ignore_param_reads(true);
    rig.gcs.send(Command::SetParam {
        name: "FLTMODE_CH".into(),
        value: 1.0,
    });
    rig.worker_until("scrittura chiusa senza risposta", fltmode_uncertain);
    let s = rig.steps_until("in dubbio", 3, |s| s.reread_params);
    let item = s
        .gate
        .iter()
        .find(|g| g.id == "FLTMODE_CH")
        .expect("voce")
        .text();
    assert!(item.contains("in dubbio"), "{item}");
    assert!(!item.contains("non letto"), "{item}");
    rig.vehicle.ignore_param_sets(false);
    rig.vehicle.ignore_param_reads(false);
    rig.pilot.reread_params();
    rig.worker_until("rilettura finita", fltmode_reread);
    let s = rig.steps_until("riletto", 3, |s| !s.reread_params);
    assert!(s.gate.iter().any(|g| g.id == "FLTMODE_CH" && g.ok));
    rig.stop();
}

#[test]
fn a_panic_in_the_pilot_thread_stops_the_stream() {
    let rig = Rig::start(Setup::flight());
    rig.status_until("flusso", |s| s.sent.is_some());
    rig.crash_next();
    rig.step();
    let s = rig.pilot.status();
    assert!(s.fault.is_some());
    assert_eq!(s.sent, None);
    assert_eq!((s.state, s.activation), (SafetyState::Off, None));
    rig.run_for(Duration::from_millis(100));
    let count = rig.manual_sent();
    rig.run_for(Duration::from_millis(300));
    assert_eq!(rig.manual_sent(), count, "il flusso continua");
    assert_eq!(
        rig.pilot
            .save_config(PadConfig::defaults(FAKE_GUID, FAKE_NAME)),
        Err(ConfigError::PilotStopped)
    );
    rig.stop();
}

/// Revisione A del task 18, C1: con il thread fermo da un panico, «Spegni i motori» e i
/// modi dallo schermo arrivano lo stesso alla scheda, e il segno di un arresto non
/// confermato nato dopo il panico arriva allo stato.
#[test]
fn kill_and_modes_from_the_screen_work_after_a_panic() {
    let rig = Rig::start(Setup::flight());
    rig.arm();
    rig.crash_next();
    rig.step();
    assert!(rig.pilot.status().fault.is_some());
    rig.pilot.send(Intent::SetMode(FlightMode::Loiter));
    rig.first("Loiter dopo il panico", || rig.modes(LOITER) > 0);
    rig.vehicle
        .set_command_ack_lost(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, 3);
    rig.pilot.send(Intent::Kill);
    rig.first("21196 dopo il panico", || rig.kills() > 0);
    let s = rig.status_until("segno dopo il panico", |s| s.kill_unconfirmed.is_some());
    assert_eq!(
        s.kill_unconfirmed.map(|k| k.cause),
        Some(KillCause::NoAnswer)
    );
    assert!(s
        .commands
        .iter()
        .any(|c| c.cmd == VehicleCommand::ForceDisarm));
    rig.stop();
}

/// Revisione A del task 18, C3: la scheda che si rivela un'altra spegne il joypad, a
/// scheda disarmata e armata; nessun MANUAL_CONTROL dopo che il cambio è noto, e la scheda
/// nuova passa di nuovo dal cancello.
#[test]
fn a_board_change_switches_the_pad_off() {
    for armed in [false, true] {
        let rig = Rig::start(Setup::flight());
        if armed {
            rig.arm();
        }
        let changes = rig.gcs.read(|s| s.link.board_changes);
        rig.vehicle.set_uid(UID + 1);
        rig.vehicle.drop_link(SHORT_DROP);
        rig.gcs_until("cambio contato", |s| s.link.board_changes > changes);
        let s = rig.status_until("cambio di scheda", |s| s.activation.is_none());
        assert_eq!(s.state, SafetyState::Off, "armata: {armed}");
        assert!(rig.has_notice("La scheda è cambiata"));
        assert!(s.sent.is_none());
        rig.gcs_until("pausa", |s| s.manual.last_sent.is_none());
        let count = rig.manual_sent();
        rig.run_for(Duration::from_millis(500));
        assert_eq!(rig.manual_sent(), count, "MANUAL_CONTROL dopo il cambio");
        // La scheda nuova passa di nuovo dal cancello: l'attivazione si rifà.
        rig.activate(Activation::Flight);
        rig.stop();
    }
}

/// La corsa della 0.2.1, forzata: un giro del pilota legge la scheda di prima, la scheda
/// cambia prima dei suoi invii, e il suo MANUAL_CONTROL entra in coda dopo il cambio. È
/// del flusso dell'attivazione di prima: cade (uno solo, con il suo motivo) e non arriva
/// alla scheda nuova, né arriva altro finché un'attivazione nuova non fa ripartire il
/// flusso dal cancello dell'identità.
#[test]
fn a_frame_queued_after_a_board_change_by_a_tick_that_missed_it_never_leaves() {
    let rig = Rig::start(Setup::flight());
    rig.status_until("levette in invio", |s| s.sent.is_some());
    let changes = rig.gcs.read(|s| s.link.board_changes);
    let mut at_change = None;
    rig.step_between(|| {
        rig.vehicle.set_uid(UID + 1);
        rig.vehicle.drop_link(SHORT_DROP);
        assert!(
            rig.worker_within(LONG_WAIT, |s| s.link.board_changes > changes),
            "cambio contato"
        );
        at_change = Some(rig.gcs.read(|s| s.manual.clone()));
    });
    let at_change = at_change.expect("il gancio è girato");
    assert!(
        rig.worker_within(LONG_WAIT, |s| {
            s.manual.dropped_old_stream > at_change.dropped_old_stream
        }),
        "il MANUAL_CONTROL del giro non è arrivato al worker"
    );
    let s = rig.status_until("joypad spento", |s| s.activation.is_none());
    assert_eq!(s.state, SafetyState::Off);
    rig.run_for(Duration::from_millis(500));
    let after = rig.gcs.read(|s| s.manual.clone());
    assert_eq!(
        after.sent, at_change.sent,
        "MANUAL_CONTROL alla scheda nuova"
    );
    assert_eq!(
        after.dropped_old_stream,
        at_change.dropped_old_stream + 1,
        "un solo messaggio del flusso di prima"
    );
    // Il flusso riparte solo dall'attivazione nuova, con l'identità della scheda nuova.
    rig.activate(Activation::Flight);
    rig.gcs_until("il flusso ripartito", |s| s.manual.sent > at_change.sent);
    rig.stop();
}

/// La scrittura di FLTMODE_CH che la scheda ignora si è chiusa senza risposta: il valore
/// è incerto nel worker (le scritture e le riletture vanno sulla sua ora).
fn fltmode_uncertain(s: &Shared) -> bool {
    !s.params.pending().any(|n| n == "FLTMODE_CH") && s.params.unsettled("FLTMODE_CH")
}

/// La rilettura è finita nel worker: scaricamento completo, FLTMODE_CH letto senza dubbi
/// (la scheda ha ignorato la scrittura: 0) e nessuna sua scrittura aperta, identità
/// confermata.
fn fltmode_reread(s: &Shared) -> bool {
    matches!(s.params.state(), Download::Complete)
        && !s.params.pending().any(|n| n == "FLTMODE_CH")
        && s.params.settled("FLTMODE_CH") == Some(0.0)
        && s.link.identity_confirmed
}

/// Revisione A del task 18, C4: un valore del cancello cambiato dopo l'attivazione. In
/// dubbio (una scrittura senza risposta) le levette restano neutre; letto sbagliato
/// (`ARMING_RUDDER` 2) il joypad si disattiva, e nessun MANUAL_CONTROL dopo.
#[test]
fn the_gate_is_checked_while_activated() {
    let rig = Rig::start(Setup::flight());
    rig.pad.set_axis(PadAxis::RightY, -1.0);
    rig.status_until("levette vive", |s| s.sent.is_some_and(|m| m.x() > 0));
    // Una scrittura che la scheda non applica e non conferma, né rilegge: il valore è in
    // dubbio, prima con la scrittura aperta, poi incerto.
    rig.vehicle.ignore_param_sets(true);
    rig.vehicle.ignore_param_reads(true);
    rig.gcs.send(Command::SetParam {
        name: "FLTMODE_CH".into(),
        value: 1.0,
    });
    let s = rig.status_until("levette neutre", |s| s.neutral_hold.is_some());
    assert!(s.sent.as_ref().is_some_and(neutral), "{:?}", s.sent);
    assert_eq!(s.activation, Some(Activation::Flight));
    rig.worker_until("scrittura chiusa senza risposta", fltmode_uncertain);
    let s = rig.steps_until("incerto", 3, |s| s.reread_params);
    assert!(s.sent.as_ref().is_some_and(neutral), "{:?}", s.sent);
    assert_eq!(s.activation, Some(Activation::Flight));
    rig.vehicle.ignore_param_sets(false);
    rig.vehicle.ignore_param_reads(false);
    rig.pilot.reread_params();
    // La rilettura passa dai tempi veri del worker: si aspetta senza giri che sia finita,
    // con FLTMODE_CH letto senza dubbi e nessuna scrittura aperta; poi il pilota la vede
    // al giro dopo (un limite in giri, non in tempo vero).
    rig.worker_until("rilettura finita", fltmode_reread);
    rig.steps_until("levette di nuovo vive", 3, |s| {
        s.neutral_hold.is_none() && s.sent.is_some_and(|m| m.x() > 0)
    });
    rig.vehicle.set_board_param("ARMING_RUDDER", 2.0);
    rig.pilot.reread_params();
    rig.worker_until("ARMING_RUDDER riletto", |s| {
        matches!(s.params.state(), Download::Complete)
            && s.params.settled("ARMING_RUDDER") == Some(2.0)
    });
    let s = rig.steps_until("disattivato", 3, |s| s.activation.is_none());
    assert!(
        rig.has_notice("Il cancello della scheda non è più superato: ARMING_RUDDER"),
        "{:?}",
        brief(&s)
    );
    rig.gcs_until("pausa", |s| s.manual.last_sent.is_none());
    let count = rig.manual_sent();
    rig.run_for(Duration::from_millis(300));
    assert_eq!(rig.manual_sent(), count, "MANUAL_CONTROL dopo");
    rig.stop();
}

/// Revisione A del task 18, I1: in Pronto una scheda armata da fuori (un'altra stazione)
/// con la levetta della salita su: levette neutre, e il comando solo con il gesto.
#[test]
fn a_foreign_arm_waits_for_the_resume_gesture() {
    let rig = Rig::start(Setup::flight());
    rig.pad.set_axis(PadAxis::LeftY, -1.0);
    rig.status_until("salita", |s| s.sent.is_some_and(|m| m.z() > 500));
    rig.vehicle.set_armed(true);
    let s = rig.status_until("attesa ripresa", |s| {
        matches!(s.state, SafetyState::AwaitResume { .. })
    });
    assert!(s.sent.as_ref().is_some_and(neutral), "{:?}", s.sent);
    assert!(rig.has_notice("senza un Arm di G-Controller"));
    rig.stop();
}

/// Revisione del task 20, I2: il runtime pubblica perché «Attiva» e «Disattiva» non
/// valgono e quello che l'attivazione fa con la scheda armata, con gli stessi controlli
/// dell'intento; la scheda «Volo» li mostra e basta.
#[test]
fn the_reasons_and_the_effect_of_the_buttons_are_published() {
    let rig = Rig::start(Setup::idle());
    // Il pilota parte con lo stato pronto (`Rig::start`): il blocco lo dà la conferma
    // delle eliche tolte per le calibrazioni, e la sua revoca lo toglie.
    rig.gcs.send(Command::Calib(CalRequest::PropsRemoved(true)));
    let s = rig.status_until("un blocco", |s| !s.flight_blockers.is_empty());
    // Il motivo è quello del blocco reciproco con le calibrazioni, lo stesso tipo che
    // le pagine delle calibrazioni leggono (`calib::Interlock`).
    assert!(
        s.flight_blockers
            .iter()
            .any(|b| b == gc_core::calib::CALIB_BUSY_WHY),
        "{:?}",
        s.flight_blockers
    );
    assert_eq!(s.activate_blocker, s.flight_blockers.first().cloned());
    assert_eq!(s.deactivate_blocker.as_deref(), Some(NOT_ACTIVE));
    rig.gcs
        .send(Command::Calib(CalRequest::PropsRemoved(false)));
    let s = rig.status_until("nessun blocco", |s| s.flight_blockers.is_empty());
    assert_eq!((s.activate_blocker, s.activate_effect), (None, None));
    // La scheda armata da un'altra parte: l'attivazione chiede il disarmo, e lo dice prima.
    rig.vehicle.set_armed(true);
    let s = rig.status_until("effetto", |s| s.activate_effect.is_some());
    assert_eq!(s.activate_blocker, None);
    rig.vehicle.set_armed(false);
    rig.status_until("senza effetto", |s| {
        s.armed == Some(false) && s.activate_effect.is_none()
    });
    rig.activate(Activation::Flight);
    let s = rig.pilot.status();
    assert_eq!(s.activate_blocker.as_deref(), Some(ALREADY_ACTIVE));
    assert_eq!(s.deactivate_blocker, None);
    rig.crash_next();
    rig.step();
    let s = rig.pilot.status();
    assert_eq!(s.activate_blocker.as_deref(), Some(PILOT_STOPPED));
    assert_eq!(s.deactivate_blocker.as_deref(), Some(PILOT_STOPPED));
    rig.stop();
}

/// Task 25: il runtime pubblica anche perché «Attiva per la prova» non vale, con gli
/// stessi controlli dell'intento `Activate(Bench)`.
#[test]
fn the_bench_activation_reasons_are_published() {
    let rig = Rig::start(Setup::idle());
    let s = rig.status_until("un blocco del banco", |s| !s.bench_blockers.is_empty());
    assert_eq!(s.bench_activate_blocker, s.bench_blockers.first().cloned());
    rig.crash_next();
    rig.step();
    let s = rig.pilot.status();
    assert_eq!(s.bench_activate_blocker.as_deref(), Some(PILOT_STOPPED));
    assert_eq!(s.bench_activate_effect, None);
    rig.stop();
}

/// Revisione A del task 18, I2: con le eliche confermate tolte cade l'Arm del joypad, e un
/// modo del joypad passa.
#[test]
fn calibration_drops_only_what_starts_the_motors() {
    let rig = Rig::start(Setup::flight());
    rig.gcs.send(Command::Calib(CalRequest::PropsRemoved(true)));
    rig.gcs_until("eliche tolte", |s| s.calib.props_removed);
    rig.hold(
        &[PadButton::LeftShoulder, PadButton::RightShoulder],
        ARM_HOLD,
    );
    assert!(rig.has_notice("Arma / disarma: non durante una calibrazione"));
    rig.hold(&[PadButton::North], Duration::from_millis(100));
    let s = rig.status_until("Loiter dal joypad", |s| {
        s.commands
            .iter()
            .any(|c| c.cmd == VehicleCommand::SetMode(FlightMode::Loiter))
    });
    assert!(s.commands.iter().all(|c| c.cmd != VehicleCommand::Arm));
    rig.stop();
}

/// Revisione A del task 18, I3: un flusso che il worker non fa arrivare alla scheda (un
/// Collega con la risposta della versione in ritardo) è detto al pilota, e la fascia si
/// toglie quando torna a passare.
#[test]
fn a_stream_that_does_not_reach_the_board_is_told() {
    let rig = Rig::start(Setup {
        exclusive: true,
        ..Setup::flight()
    });
    rig.gcs_until("inviato", |s| s.manual.last_sent.is_some());
    rig.vehicle.answer_version(false);
    rig.gcs.send(Command::Disconnect);
    rig.gcs.send(Command::Connect(Endpoint::Udp {
        listen: rig.listen(),
    }));
    let s = rig.status_until("flusso fermo nel worker", |s| s.stream_blocked.is_some());
    assert!(s
        .stream_blocked
        .as_deref()
        .is_some_and(|t| t.starts_with("Il flusso del joypad non arriva alla scheda")));
    assert!(rig.has_notice("Il flusso del joypad non arriva alla scheda"));
    rig.vehicle.answer_version(true);
    rig.status_until("di nuovo passa", |s| s.stream_blocked.is_none());
    assert!(rig.has_notice("Il flusso del joypad arriva di nuovo alla scheda"));
    rig.stop();
}

/// Revisione A del task 18, m1: scelto un altro joypad, la fotografia di quello di prima
/// non vale: joypad assente e levette neutre, anche prima che il lettore lo legga.
#[test]
fn a_snapshot_of_another_pad_is_no_pad() {
    let rig = Rig::start(Setup::idle());
    rig.status_until("vivo", |s| s.health == PadHealth::Alive);
    rig.pilot
        .select_pad(Some("0123456789abcdef0123456789abcdef".into()));
    // Un giro del pilota senza letture: la fotografia è ancora del joypad di prima.
    rig.advance(SEND_PERIOD, false, true);
    let s = rig.pilot.status();
    assert_eq!(s.health, PadHealth::Absent);
    assert!(s.snapshot.is_none());
    rig.stop();
}

/// Revisione A del task 18, m2: una pressione breve fatta mentre il pilota era fermo oltre
/// `LIFE_SILENCE` non scatta dopo; la stessa senza buco sì.
#[test]
fn a_press_during_a_stall_does_not_fire_late() {
    let rig = Rig::start(Setup::flight());
    let loiters = |rig: &Rig| {
        rig.pilot
            .status()
            .commands
            .iter()
            .filter(|c| c.cmd == VehicleCommand::SetMode(FlightMode::Loiter))
            .count()
    };
    // Nel buco: pressione e rilascio letti dal joypad, il pilota fermo.
    rig.pad.set_button(PadButton::North, true);
    rig.advance(Duration::from_millis(100), true, false);
    rig.pad.set_button(PadButton::North, false);
    rig.advance(LIFE_SILENCE, true, false);
    rig.step();
    rig.run_for(Duration::from_millis(200));
    assert_eq!(loiters(&rig), 0, "Loiter scattato dopo il buco");
    // Senza buco la stessa pressione scatta.
    rig.hold(&[PadButton::North], Duration::from_millis(100));
    rig.status_until("Loiter", |_| loiters(&rig) == 1);
    rig.stop();
}

/// Task 32 del piano del volo: «Arma» della schermata di volo è l'Arm del supervisore,
/// dallo stesso cancello del gesto: con il joypad spento non c'è (il motivo pubblicato
/// prima del clic), con i controlli passati arma e il pilota resta in comando, senza la
/// procedura di una scheda armata da altri; poi «Decolla» manda Guided e NAV_TAKEOFF alla
/// quota, e il finto sale in Guided.
#[test]
fn the_screen_arms_and_takes_off_in_guided() {
    let idle = Rig::start(Setup::idle());
    let s = idle.status_until("motivi dello schermo", |s| s.ticks > 2);
    assert_eq!(s.screen_arm_blocker.as_deref(), Some(SCREEN_NOT_FLYING));
    assert_eq!(s.screen_takeoff_blocker.as_deref(), Some(SCREEN_NOT_FLYING));
    idle.stop();
    let rig = Rig::start(Setup::flight());
    rig.checks_pass();
    let s = rig.status_until("«Arma» acceso", |s| s.screen_arm_blocker.is_none());
    assert_eq!(
        s.screen_takeoff_blocker.as_deref(),
        Some(SCREEN_TAKEOFF_ARM_FIRST)
    );
    rig.arm_with(|rig| rig.pilot.send(Intent::Arm));
    assert!(!rig.has_notice("senza un Arm di G-Controller"));
    rig.status_until("«Decolla» acceso", |s| s.screen_takeoff_blocker.is_none());
    rig.pilot.send(Intent::GuidedTakeoff { alt_dm: 20 });
    let s = rig.status_until("decollo accettato", |s| {
        s.commands.iter().any(|c| {
            c.cmd
                == VehicleCommand::Takeoff {
                    alt_m: 2.0,
                    after_guided: true,
                }
                && c.result == Some(CommandResult::Accepted)
        })
    });
    assert!(s
        .commands
        .iter()
        .any(|c| c.cmd == VehicleCommand::Guided && c.result == Some(CommandResult::Accepted)));
    let copter = rig.vehicle.copter();
    assert!(copter.flying && copter.mode == 4, "{copter:?}");
    rig.stop();
}

/// Ri-revisione del task 32, N1: un comando diretto (la fascia degli allarmi, la pagina,
/// la maniglia) mandato mentre il giro del pilota calcola il decollo dallo schermo, dopo la
/// lettura dei messaggi e prima degli invii, arriva al worker prima del NAV_TAKEOFF dello
/// stesso giro. Il worker non lo manda: nessun NAV_TAKEOFF arriva alla scheda finta, che
/// in Loiter decollerebbe, e l'esito dice perché il decollo è annullato.
fn a_direct_command_in_the_takeoff_tick_cancels_it(direct: Intent, after: Interruption) {
    let rig = Rig::start(Setup::flight());
    rig.arm_with(|rig| rig.pilot.send(Intent::Arm));
    rig.status_until("«Decolla» acceso", |s| s.screen_takeoff_blocker.is_none());
    rig.pilot.send(Intent::GuidedTakeoff { alt_dm: 20 });
    rig.step();
    rig.worker_until("Guided accettato e HEARTBEAT in Guided", |s| {
        s.vehicle.custom_mode == Some(GUIDED_MODE)
            && s.commands.iter().any(|c| {
                c.cmd == VehicleCommand::Guided && c.result == Some(CommandResult::Accepted)
            })
    });
    rig.step_between(|| rig.pilot.send(direct));
    let takeoff = |s: &Shared| {
        s.commands
            .iter()
            .find(|c| matches!(c.cmd, VehicleCommand::Takeoff { .. }))
            .and_then(|c| c.result)
    };
    rig.worker_until("decollo chiuso", |s| takeoff(s).is_some());
    rig.run_for(Duration::from_millis(500));
    let nav_takeoffs = rig
        .vehicle
        .received()
        .iter()
        .filter(|m| {
            matches!(m, MavMessage::COMMAND_LONG(c) if c.command == MavCmd::MAV_CMD_NAV_TAKEOFF)
        })
        .count();
    assert_eq!(nav_takeoffs, 0, "{direct:?}: NAV_TAKEOFF alla scheda");
    assert_eq!(
        rig.gcs.read(takeoff),
        Some(CommandResult::Refused(Refusal::TakeoffAfter(after))),
        "{direct:?}"
    );
    assert!(!rig.vehicle.copter().flying, "{direct:?}");
    rig.stop();
}

#[test]
fn a_loiter_from_the_banner_in_the_takeoff_tick_cancels_it() {
    a_direct_command_in_the_takeoff_tick_cancels_it(
        Intent::SetMode(FlightMode::Loiter),
        Interruption::Mode,
    );
}

#[test]
fn a_land_in_the_takeoff_tick_cancels_it() {
    a_direct_command_in_the_takeoff_tick_cancels_it(
        Intent::SetMode(FlightMode::Land),
        Interruption::Land,
    );
}

#[test]
fn a_disarm_in_the_takeoff_tick_cancels_it() {
    a_direct_command_in_the_takeoff_tick_cancels_it(Intent::Disarm, Interruption::Disarm);
}

#[test]
fn a_kill_in_the_takeoff_tick_cancels_it() {
    a_direct_command_in_the_takeoff_tick_cancels_it(Intent::Kill, Interruption::Kill);
}

/// Task 32, giro 3 (M2): un comando diretto (la fascia, la pagina, la maniglia) premuto
/// dopo «Decolla» vince sempre. Letto nello stesso giro dell'intento (`in_tick` falso)
/// l'intento cade; arrivato fra la lettura e gli invii del giro che manderebbe il Guided
/// (`in_tick` vero) il Guided non parte. In tutti e due i casi nessun Guided arriva alla
/// scheda dopo il comando del pilota, nessun NAV_TAKEOFF, e l'avviso dice perché il
/// decollo è annullato. `mode`: il modo in cui il finto deve restare (con il disarmo,
/// `None`: il finto è disarmato).
fn a_direct_command_after_decolla_wins(direct: Intent, in_tick: bool, mode: Option<u32>) {
    let rig = Rig::start(Setup::flight());
    rig.arm_with(|rig| rig.pilot.send(Intent::Arm));
    rig.status_until("«Decolla» acceso", |s| s.screen_takeoff_blocker.is_none());
    rig.pilot.send(Intent::GuidedTakeoff { alt_dm: 20 });
    if in_tick {
        rig.step_between(|| rig.pilot.send(direct));
    } else {
        rig.pilot.send(direct);
        rig.step();
    }
    rig.run_for(Duration::from_millis(500));
    let guided = rig.gcs.read(|s| {
        s.commands
            .iter()
            .filter(|c| c.cmd == VehicleCommand::Guided)
            .count()
    });
    assert_eq!(guided, 0, "{direct:?}: Guided dopo il comando del pilota");
    let nav_takeoffs = rig
        .vehicle
        .received()
        .iter()
        .filter(|m| {
            matches!(m, MavMessage::COMMAND_LONG(c) if c.command == MavCmd::MAV_CMD_NAV_TAKEOFF)
        })
        .count();
    assert_eq!(nav_takeoffs, 0, "{direct:?}: NAV_TAKEOFF alla scheda");
    let copter = rig.vehicle.copter();
    assert!(!copter.flying, "{direct:?}: {copter:?}");
    match mode {
        Some(m) => assert_eq!(copter.mode, m, "{direct:?}: {copter:?}"),
        None => assert!(!copter.armed, "{direct:?}: {copter:?}"),
    }
    assert!(
        rig.has_notice(SCREEN_TAKEOFF_OVERRIDDEN),
        "{direct:?}: {:?}",
        rig.notices()
    );
    rig.stop();
}

/// Task 32, giro 3 (M2): un comando diretto letto dopo che il Guided del decollo è partito
/// e accettato, con l'HEARTBEAT in Guided, fa cadere il decollo con l'avviso. Un modo
/// porta la scheda fuori da Guided (`mode`, il modo del finto dopo); dopo il disarmo la
/// scheda resta in Guided, e l'avviso lo dice con che cosa fare (`tail`), senza consigliare
/// «Atterra», spento con la scheda disarmata (giro 4, m2 e m5).
fn a_direct_command_after_the_guided_says_where_the_board_stays(
    direct: Intent,
    tail: Option<&str>,
    mode: u32,
) {
    let rig = Rig::start(Setup::flight());
    rig.arm_with(|rig| rig.pilot.send(Intent::Arm));
    rig.status_until("«Decolla» acceso", |s| s.screen_takeoff_blocker.is_none());
    rig.pilot.send(Intent::GuidedTakeoff { alt_dm: 20 });
    rig.step();
    rig.worker_until("Guided accettato e HEARTBEAT in Guided", |s| {
        s.vehicle.custom_mode == Some(GUIDED_MODE)
            && s.commands.iter().any(|c| {
                c.cmd == VehicleCommand::Guided && c.result == Some(CommandResult::Accepted)
            })
    });
    rig.pilot.send(direct);
    rig.step();
    let notice = rig
        .notices()
        .into_iter()
        .find(|n| n.contains(SCREEN_TAKEOFF_OVERRIDDEN));
    let notice = notice.unwrap_or_else(|| panic!("{direct:?}: {:?}", rig.notices()));
    for t in [
        SCREEN_STAYS_GUIDED,
        SCREEN_STAYS_GUIDED_DISARMED,
        SCREEN_MAY_BE_GUIDED_DISARMED,
    ] {
        assert_eq!(notice.contains(t), tail == Some(t), "{notice}");
    }
    rig.run_for(Duration::from_millis(500));
    let copter = rig.vehicle.copter();
    assert!(!copter.flying, "{direct:?}");
    assert_eq!(copter.mode, mode, "{direct:?}: {copter:?}");
    rig.stop();
}

#[test]
fn a_disarm_after_the_guided_says_it_stays_guided() {
    a_direct_command_after_the_guided_says_where_the_board_stays(
        Intent::Disarm,
        Some(SCREEN_STAYS_GUIDED_DISARMED),
        GUIDED_MODE,
    );
}

#[test]
fn a_loiter_after_the_guided_leaves_guided() {
    a_direct_command_after_the_guided_says_where_the_board_stays(
        Intent::SetMode(FlightMode::Loiter),
        None,
        5,
    );
}

/// Task 32, giro 4 (m3): «Disarma» dopo un Guided partito ma senza risposta, con
/// l'HEARTBEAT non ancora in Guided (il collegamento caduto per un attimo): il worker chiude
/// il Guided aperto e non lo ripete dopo il disarmo, e l'avviso dice che la scheda può
/// essere in Guided, perché il primo invio può esserle arrivato.
#[test]
fn a_disarm_after_an_unanswered_guided_closes_it() {
    let rig = Rig::start(Setup::flight());
    rig.arm_with(|rig| rig.pilot.send(Intent::Arm));
    rig.status_until("«Decolla» acceso", |s| s.screen_takeoff_blocker.is_none());
    let modes_before = rig
        .vehicle
        .received()
        .iter()
        .filter(|m| is_mode_command(m))
        .count();
    rig.vehicle.drop_link(Duration::from_millis(300));
    rig.pilot.send(Intent::GuidedTakeoff { alt_dm: 20 });
    rig.step();
    rig.worker_until("Guided partito", |s| {
        s.commands
            .iter()
            .any(|c| c.cmd == VehicleCommand::Guided && c.attempts == 1 && c.result.is_none())
    });
    rig.pilot.send(Intent::Disarm);
    rig.step();
    let notice = rig
        .notices()
        .into_iter()
        .find(|n| n.contains(SCREEN_TAKEOFF_OVERRIDDEN));
    let notice = notice.unwrap_or_else(|| panic!("{:?}", rig.notices()));
    assert!(notice.contains(SCREEN_MAY_BE_GUIDED_DISARMED), "{notice}");
    assert!(!notice.contains("Atterra"), "{notice}");
    rig.run_for(Duration::from_millis(1500));
    let guided = rig.gcs.read(|s| {
        s.commands
            .iter()
            .find(|c| c.cmd == VehicleCommand::Guided)
            .map(|c| (c.attempts, c.result))
    });
    assert_eq!(guided, Some((1, Some(CommandResult::Superseded))));
    let modes = rig
        .vehicle
        .received()
        .iter()
        .filter(|m| is_mode_command(m))
        .count();
    // Solo il primo invio, perso nel collegamento caduto (il finto lo registra lo stesso).
    assert_eq!(
        modes,
        modes_before + 1,
        "DO_SET_MODE alla scheda dopo il disarmo"
    );
    let copter = rig.vehicle.copter();
    assert!(!copter.armed && copter.mode != GUIDED_MODE, "{copter:?}");
    rig.stop();
}

/// Un DO_SET_MODE arrivato al finto.
fn is_mode_command(m: &MavMessage) -> bool {
    matches!(m, MavMessage::COMMAND_LONG(c) if c.command == MavCmd::MAV_CMD_DO_SET_MODE)
}

/// Task 32, giro 3: un comando diretto premuto dopo «Arma» vince sempre. Letto nello
/// stesso giro dell'intento (`in_tick` falso) l'intento cade; arrivato fra la lettura e gli
/// invii del giro che manderebbe l'Arm (`in_tick` vero) l'Arm non parte. Nessun Arm arriva
/// alla scheda dopo il comando del pilota, il finto resta disarmato e l'avviso dice
/// perché.
fn a_direct_command_after_arma_wins(direct: Intent, in_tick: bool) {
    let rig = Rig::start(Setup::flight());
    rig.checks_pass();
    rig.worker_until("identità confermata", |s| s.link.identity_confirmed);
    rig.status_until("«Arma» acceso", |s| s.screen_arm_blocker.is_none());
    rig.pilot.send(Intent::Arm);
    if in_tick {
        rig.step_between(|| rig.pilot.send(direct));
    } else {
        rig.pilot.send(direct);
        rig.step();
    }
    rig.run_for(Duration::from_millis(500));
    let arms = rig.gcs.read(|s| {
        s.commands
            .iter()
            .filter(|c| c.cmd == VehicleCommand::Arm)
            .count()
    });
    assert_eq!(arms, 0, "{direct:?}: Arm dopo il comando del pilota");
    assert!(!rig.vehicle.copter().armed, "{direct:?}");
    assert!(
        rig.has_notice(ARM_OVERRIDDEN),
        "{direct:?}: {:?}",
        rig.notices()
    );
    rig.stop();
}

#[test]
fn a_disarm_read_with_arma_wins() {
    a_direct_command_after_arma_wins(Intent::Disarm, false);
}

#[test]
fn a_kill_read_with_arma_wins() {
    a_direct_command_after_arma_wins(Intent::Kill, false);
}

#[test]
fn a_disarm_in_the_arm_tick_wins() {
    a_direct_command_after_arma_wins(Intent::Disarm, true);
}

#[test]
fn a_kill_in_the_arm_tick_wins() {
    a_direct_command_after_arma_wins(Intent::Kill, true);
}

/// Task 32, giri 3 e 4 (m4): il gesto «Arma / disarma» ha la stessa finestra di «Arma».
/// Si tiene il gesto fino al giro che lo completa, e solo in quel giro arriva «Disarma»:
/// letto dal giro (`in_tick` falso) il gesto cade al passo 5; arrivato fra la lettura e gli
/// invii (`in_tick` vero) l'Arm del gesto non parte agli invii e non resta in attesa
/// (`Supervisor::forget_arm`). L'Arm non arriva mai alla scheda dopo il disarmo.
fn a_disarm_on_the_arm_gesture_tick_wins(in_tick: bool) {
    let rig = Rig::start(Setup::flight());
    rig.checks_pass();
    rig.worker_until("identità confermata", |s| s.link.identity_confirmed);
    rig.status_until("«Arma» acceso", |s| s.screen_arm_blocker.is_none());
    for b in [PadButton::LeftShoulder, PadButton::RightShoulder] {
        rig.pad.set_button(b, true);
    }
    // Il giro che completa la tenuta: quello prima ha ancora più di un giro da tenere.
    let hold = hold_time(&Action::ArmDisarm);
    let last = (0..2 * ARM_HOLD.as_millis() / SEND_PERIOD.as_millis()).find(|_| {
        let left = rig
            .pilot
            .status()
            .progress
            .iter()
            .find(|p| p.action == Action::ArmDisarm)
            .map(|p| hold.mul_f32(1.0 - p.fraction));
        let found = left.is_some_and(|l| l < SEND_PERIOD + READ_PERIOD / 2);
        if !found {
            rig.step();
        }
        found
    });
    assert!(
        last.is_some(),
        "tenuta senza fine: {:?}",
        rig.pilot.status().progress
    );
    if in_tick {
        rig.step_between(|| rig.pilot.send(Intent::Disarm));
    } else {
        rig.pilot.send(Intent::Disarm);
        rig.step();
    }
    let s = rig.pilot.status();
    assert!(
        s.last_gesture
            .as_ref()
            .is_some_and(|g| g.action == Action::ArmDisarm && g.at == rig.now()),
        "il gesto non è scattato in questo giro: {:?}",
        s.last_gesture
    );
    for b in [PadButton::LeftShoulder, PadButton::RightShoulder] {
        rig.pad.set_button(b, false);
    }
    rig.run_for(Duration::from_millis(500));
    let arms = rig.gcs.read(|s| {
        s.commands
            .iter()
            .filter(|c| c.cmd == VehicleCommand::Arm)
            .count()
    });
    assert_eq!(arms, 0, "Arm del gesto dopo il disarmo");
    assert!(!rig.vehicle.copter().armed);
    assert!(rig.has_notice(ARM_OVERRIDDEN), "{:?}", rig.notices());
    let s = rig.pilot.status();
    assert_ne!(
        s.screen_arm_blocker.as_deref(),
        Some(SCREEN_ARM_PENDING),
        "l'Arm trattenuto resta in attesa"
    );
    rig.stop();
}

#[test]
fn a_disarm_read_on_the_arm_gesture_tick_drops_the_gesture() {
    a_disarm_on_the_arm_gesture_tick_wins(false);
}

#[test]
fn a_disarm_in_the_arm_gesture_tick_holds_the_arm() {
    a_disarm_on_the_arm_gesture_tick_wins(true);
}

/// Task 32, giro 4 (m1): «Arma fuori centro» della prova al banco letto prima di un
/// comando diretto nello stesso giro cade come «Arma»: nessun Arm alla scheda dopo il
/// disarmo, e l'avviso dice perché.
#[test]
fn a_disarm_read_with_the_bench_arm_off_centre_wins() {
    let rig = Rig::start(Setup::idle());
    rig.worker_until("identità confermata", |s| s.link.identity_confirmed);
    rig.activate(Activation::Bench);
    rig.checks_pass();
    rig.pad.set_axis(PadAxis::RightY, -1.0);
    // L'eco della scheda vuole l'uscita ferma per `ECHO_STABLE`.
    rig.run_for(ECHO_STABLE + Duration::from_millis(300));
    rig.pilot.send(Intent::BenchArmOffCentre);
    rig.pilot.send(Intent::Disarm);
    rig.step();
    rig.run_for(Duration::from_millis(500));
    let arms = rig.gcs.read(|s| {
        s.commands
            .iter()
            .filter(|c| c.cmd == VehicleCommand::Arm)
            .count()
    });
    assert_eq!(arms, 0, "Arm fuori centro dopo il disarmo");
    assert!(!rig.vehicle.copter().armed);
    assert!(rig.has_notice(ARM_OVERRIDDEN), "{:?}", rig.notices());
    rig.stop();
}

/// Come si misura il tremolio fra due MANUAL_CONTROL.
#[derive(Debug, Clone, Copy)]
enum Spread {
    /// Lo scarto più grande, asse per asse, in unità.
    Units(u16),
    /// Lo scarto più grande, canale per canale, nel PWM del modello della scheda.
    Pwm(u16),
}

impl Spread {
    fn target(self) -> u16 {
        match self {
            Spread::Units(n) | Spread::Pwm(n) => n,
        }
    }

    /// Lo scarto fra `a` e `b` nella misura di `self`, con il modello della scheda del
    /// pilota.
    fn of(self, rig: &Rig, a: ManualControl, b: ManualControl) -> u16 {
        let pairs: Vec<(i32, i32)> = match self {
            Spread::Units(_) => [a.x(), a.y(), a.z(), a.r()]
                .into_iter()
                .zip([b.x(), b.y(), b.z(), b.r()])
                .map(|(p, q)| (i32::from(p), i32::from(q)))
                .collect(),
            Spread::Pwm(_) => {
                let m = rig.pilot.status().board.expect("modello della scheda");
                m.pwm(&a)
                    .into_iter()
                    .zip(m.pwm(&b))
                    .map(|(p, q)| (i32::from(p), i32::from(q)))
                    .collect()
            }
        };
        pairs
            .into_iter()
            .map(|(p, q)| p.abs_diff(q))
            .max()
            .map_or(0, |d| u16::try_from(d).expect("scarto"))
    }
}

/// Il MANUAL_CONTROL mandato con `axis` a `v`, dopo due giri.
fn sent_with(rig: &Rig, axis: PadAxis, v: f32) -> ManualControl {
    rig.pad.set_axis(axis, v);
    rig.step();
    rig.step();
    rig.pilot.status().sent.expect("il flusso è attivo")
}

/// Due posizioni di `axis` che danno uscite lontane esattamente lo scarto `s`: si cercano
/// con passi piccoli dell'asse, misurando l'uscita vera.
fn trembling_pair(rig: &Rig, axis: PadAxis, s: Spread) -> (f32, f32) {
    const FROM: f32 = 0.5;
    const STEP: f32 = 0.000_2;
    let base = sent_with(rig, axis, FROM);
    for k in 1..400u16 {
        let v = FROM + f32::from(k) * STEP;
        let d = s.of(rig, base, sent_with(rig, axis, v));
        assert!(d <= s.target(), "passo troppo largo: {d} invece di {s:?}");
        if d == s.target() {
            return (FROM, v);
        }
    }
    panic!("nessuna posizione a {s:?}");
}

/// Prova al banco, passo 2, con un joypad vero: una levetta in fondo e l'altra che trema
/// dello scarto `s` a ogni giro (il registro della sessione vera: x 41↔42 con y 1000). Dopo
/// `ECHO_STABLE` e qualcosa, «Prova l'armamento»; il tremolio continua.
fn bench_arm_with_a_trembling_stick(s: Spread) -> Rig {
    let rig = Rig::start(Setup::idle());
    rig.worker_until("identità confermata", |s| s.link.identity_confirmed);
    rig.activate(Activation::Bench);
    rig.checks_pass();
    rig.pad.set_axis(PadAxis::RightY, -1.0);
    let (a, b) = trembling_pair(&rig, PadAxis::LeftX, s);
    let mut seen: Vec<ManualControl> = Vec::new();
    let mut tremble = |n: usize| {
        for k in 0..n {
            rig.pad
                .set_axis(PadAxis::LeftX, if k % 2 == 0 { a } else { b });
            rig.step();
            seen.extend(rig.pilot.status().sent);
        }
    };
    let ticks = (ECHO_STABLE + Duration::from_millis(300)).as_millis() / SEND_PERIOD.as_millis();
    tremble(usize::try_from(ticks).expect("giri"));
    rig.pilot.send(Intent::BenchArmOffCentre);
    tremble(25);
    // Il tremolio c'è davvero, dello scarto chiesto da un giro all'altro.
    assert!(
        seen.windows(2)
            .all(|w| s.of(&rig, w[0], w[1]) == s.target()),
        "{seen:?}"
    );
    rig
}

fn arms_sent(rig: &Rig) -> usize {
    rig.gcs.read(|s| {
        s.commands
            .iter()
            .filter(|c| c.cmd == VehicleCommand::Arm)
            .count()
    })
}

/// Un tremolio di un'unità resta «uscita ferma» (al più 1 µs, `ECHO_STILL_US`): l'eco si
/// verifica e «Arma fuori centro» manda l'Arm.
#[test]
fn a_stick_trembling_by_one_unit_still_lets_the_bench_arm_off_centre_go() {
    let rig = bench_arm_with_a_trembling_stick(Spread::Units(1));
    assert_eq!(arms_sent(&rig), 1, "{:?}", rig.notices());
    assert!(!rig.has_notice(BENCH_ARM_REFUSED), "{:?}", rig.notices());
    rig.stop();
}

/// Il bordo: un tremolio di esattamente `ECHO_STILL_US` nel PWM resta «uscita ferma» e
/// «Arma fuori centro» manda l'Arm.
#[test]
fn a_stick_trembling_by_one_microsecond_still_lets_the_bench_arm_off_centre_go() {
    let rig = bench_arm_with_a_trembling_stick(Spread::Pwm(ECHO_STILL_US));
    assert_eq!(arms_sent(&rig), 1, "{:?}", rig.notices());
    assert!(!rig.has_notice(BENCH_ARM_REFUSED), "{:?}", rig.notices());
    rig.stop();
}

/// Il joypad attivato al banco, i controlli a posto, la levetta destra in fondo e ferma,
/// finché l'eco è verificata.
fn bench_with_the_echo_verified() -> Rig {
    let rig = Rig::start(Setup::idle());
    rig.worker_until("identità confermata", |s| s.link.identity_confirmed);
    rig.activate(Activation::Bench);
    rig.checks_pass();
    rig.pad.set_axis(PadAxis::RightY, -1.0);
    rig.status_until("eco verificata", |s| s.echo == EchoVerdict::Ok);
    rig
}

/// Dopo una fermata del flusso l'attesa dell'eco riparte da zero: l'uscita uguale a quella
/// di prima non porta con sé il tempo già fermo.
#[test]
fn a_stopped_and_resumed_stream_restarts_the_echo_wait() {
    let rig = bench_with_the_echo_verified();
    // Il joypad muto a scheda disarmata ferma il flusso; vivo, riparte.
    rig.pad.set_silent(true);
    rig.status_until("flusso fermo", |s| s.sent.is_none());
    rig.pad.set_silent(false);
    rig.status_until("flusso ripartito", |s| s.sent.is_some());
    let resumed = rig.now();
    loop {
        rig.step();
        let s = rig.pilot.status();
        if rig.now() >= resumed + ECHO_STABLE - SEND_PERIOD {
            break;
        }
        assert!(
            matches!(&s.echo, EchoVerdict::Unknown(why) if why.contains("uscita ferma da")),
            "{:?} a {:?} dalla ripresa",
            s.echo,
            rig.now() - resumed
        );
    }
    rig.status_until("eco di nuovo verificata", |s| s.echo == EchoVerdict::Ok);
    rig.stop();
}

/// Un modello della scheda cambiato a finestra aperta (RC2_MAX scritto) fa ripartire
/// l'attesa: già nel giro che legge il modello nuovo l'eco non si confronta («uscita ferma
/// da 0 ms»), e per tutta l'attesa non dà né «Ok» né un «Mismatch» per i parametri di prima
/// (dopo, la scrittura di un parametro spegne il joypad e ferma il flusso: l'eco resta da
/// verificare).
#[test]
fn a_changed_board_model_restarts_the_echo_wait() {
    let rig = bench_with_the_echo_verified();
    let before = rig.pilot.status().board.expect("modello");
    rig.gcs.send(Command::SetParam {
        name: "RC2_MAX".into(),
        value: (before.pitch.max - 10) as f32,
    });
    let mut s = rig.status_until("modello nuovo", |s| s.board.is_some_and(|b| b != before));
    assert!(
        matches!(&s.echo, EchoVerdict::Unknown(why) if why.contains("uscita ferma da 0 ms")),
        "{:?} nel giro del modello nuovo",
        s.echo
    );
    let changed = rig.now();
    while rig.now() < changed + ECHO_STABLE - SEND_PERIOD {
        assert!(
            matches!(&s.echo, EchoVerdict::Unknown(_)),
            "{:?} a {:?} dal modello nuovo",
            s.echo,
            rig.now() - changed
        );
        rig.step();
        s = rig.pilot.status();
    }
    rig.stop();
}

/// Un tremolio di 2 µs nel PWM, oltre `ECHO_STILL_US`, è un'uscita che si muove: l'eco
/// resta da verificare e «Arma fuori centro» è rifiutato con il motivo dell'eco.
#[test]
fn a_stick_trembling_by_two_microseconds_keeps_the_bench_arm_off_centre_refused() {
    let rig = bench_arm_with_a_trembling_stick(Spread::Pwm(ECHO_STILL_US + 1));
    assert_eq!(arms_sent(&rig), 0);
    assert!(
        rig.notices()
            .iter()
            .any(|n| n.starts_with(BENCH_ARM_REFUSED)
                && n.contains("Eco della scheda")
                && n.contains("uscita ferma da")),
        "{:?}",
        rig.notices()
    );
    rig.stop();
}

#[test]
fn a_loiter_read_with_decolla_wins() {
    a_direct_command_after_decolla_wins(Intent::SetMode(FlightMode::Loiter), false, Some(5));
}

#[test]
fn a_disarm_read_with_decolla_wins() {
    a_direct_command_after_decolla_wins(Intent::Disarm, false, None);
}

#[test]
fn a_loiter_in_the_guided_tick_wins() {
    a_direct_command_after_decolla_wins(Intent::SetMode(FlightMode::Loiter), true, Some(5));
}

#[test]
fn a_land_in_the_guided_tick_wins() {
    a_direct_command_after_decolla_wins(Intent::SetMode(FlightMode::Land), true, Some(9));
}

/// Revisione del task 32, I1: «Arma» e «Decolla» premuti mentre il pilota è fermo non
/// partono in ritardo, come le pressioni del joypad: l'intento più vecchio di
/// `LIFE_SILENCE` cade, e cade anche quello arrivato durante il buco, per quanto giovane,
/// con l'avviso. Senza buco partono.
#[test]
fn a_screen_intent_during_a_stall_does_not_fire_late() {
    let rig = Rig::start(Setup::flight());
    rig.checks_pass();
    rig.status_until("«Arma» acceso", |s| s.screen_arm_blocker.is_none());
    let sent = |rig: &Rig, cmd: fn(&VehicleCommand) -> bool| {
        rig.pilot
            .status()
            .commands
            .iter()
            .filter(|c| cmd(&c.cmd))
            .count()
    };
    let arms = |c: &VehicleCommand| *c == VehicleCommand::Arm;
    // Premuto, poi il pilota fermo oltre `LIFE_SILENCE`.
    rig.pilot.send(Intent::Arm);
    rig.advance(LIFE_SILENCE + SEND_PERIOD, true, false);
    rig.step();
    rig.run_for(Duration::from_millis(200));
    assert_eq!(sent(&rig, arms), 0, "Arm partito dopo il buco");
    assert!(
        rig.has_notice(&format!("Arma {INTENT_LATE}")),
        "{:?}",
        rig.notices()
    );
    // Premuto alla fine del buco: giovane, ma il giro dopo il buco non lo prende.
    rig.advance(LIFE_SILENCE + SEND_PERIOD, true, false);
    rig.pilot.send(Intent::Arm);
    rig.step();
    rig.run_for(Duration::from_millis(200));
    assert_eq!(sent(&rig, arms), 0, "Arm partito nel giro del buco");
    // Senza buco arma; poi lo stesso per «Decolla»: nessun Guided.
    rig.arm_with(|rig| rig.pilot.send(Intent::Arm));
    rig.status_until("«Decolla» acceso", |s| s.screen_takeoff_blocker.is_none());
    let guided = |c: &VehicleCommand| *c == VehicleCommand::Guided;
    rig.pilot.send(Intent::GuidedTakeoff { alt_dm: 20 });
    rig.advance(LIFE_SILENCE + SEND_PERIOD, true, false);
    rig.step();
    rig.run_for(Duration::from_millis(200));
    assert_eq!(sent(&rig, guided), 0, "Guided partito dopo il buco");
    assert!(
        rig.has_notice(&format!("Decolla {INTENT_LATE}")),
        "{:?}",
        rig.notices()
    );
    rig.stop();
}

/// Task 32: durante una calibrazione «Arma» dello schermo cade come il gesto, con il
/// motivo pubblicato e l'avviso, e nessun Arm parte.
#[test]
fn the_screen_arm_waits_for_the_calibrations() {
    let rig = Rig::start(Setup::flight());
    rig.checks_pass();
    rig.gcs.send(Command::Calib(CalRequest::PropsRemoved(true)));
    rig.status_until("motivo della calibrazione", |s| {
        s.screen_arm_blocker.as_deref() == Some(SCREEN_CALIBRATING)
    });
    rig.pilot.send(Intent::Arm);
    rig.status_until("avviso", |_| {
        rig.has_notice("Arma rifiutato: calibrazione in corso")
    });
    assert!(rig
        .pilot
        .status()
        .commands
        .iter()
        .all(|c| c.cmd != VehicleCommand::Arm));
    rig.stop();
}

/// Task 36: il runtime pubblica i modi del selettore «Modo» della schermata di volo, gli
/// stessi della mappa dei pulsanti in uso senza Land (nell'ordine di `FlightMode::ALL`), e perché il
/// selettore adesso non varrebbe: spento con il joypad non attivato per il volo, acceso
/// attivato. Una mappa salvata senza un modo lo toglie anche dal selettore.
#[test]
fn the_screen_modes_are_the_joypad_modes() {
    let rig = Rig::start(Setup::idle());
    rig.status_until("disarmata", |s| s.armed == Some(false));
    let cfg = rig.pilot.config().expect("configurazione");
    // Land no (task 36, m2): c'è «Atterra».
    let bound: Vec<FlightMode> = FlightMode::ALL
        .into_iter()
        .filter(|m| {
            *m != FlightMode::Land
                && cfg
                    .buttons
                    .bindings
                    .iter()
                    .any(|b| b.action == Action::Mode(*m))
        })
        .collect();
    assert!(cfg
        .buttons
        .bindings
        .iter()
        .any(|b| b.action == Action::Mode(FlightMode::Land)));
    assert!(!bound.is_empty());
    let s = rig.status_until("i modi del joypad", |s| !s.screen_modes.is_empty());
    assert_eq!(s.screen_modes, bound);
    assert_eq!(s.screen_mode_blocker.as_deref(), Some(SCREEN_NOT_FLYING));
    let mut buttons = cfg.buttons.clone();
    buttons
        .bindings
        .retain(|b| b.action != Action::Mode(FlightMode::Brake));
    assert_eq!(rig.pilot.save_buttons(buttons), Ok(()));
    let s = rig.status_until("senza Brake", |s| {
        !s.screen_modes.contains(&FlightMode::Brake)
    });
    let rest: Vec<FlightMode> = bound
        .into_iter()
        .filter(|m| *m != FlightMode::Brake)
        .collect();
    assert_eq!(s.screen_modes, rest);
    rig.activate(Activation::Flight);
    let s = rig.status_until("selettore acceso", |s| s.screen_mode_blocker.is_none());
    assert_eq!(s.screen_modes, rest);
    rig.stop();
}

/// Task 36: un modo scelto dallo schermo dopo «Decolla» passa dalla maniglia come la fascia
/// e vince come lei: letto con l'intento cade il decollo, arrivato fra la lettura e gli
/// invii il Guided non parte; nessun NAV_TAKEOFF, la scheda resta a terra in AltHold.
#[test]
fn a_screen_mode_read_with_decolla_wins() {
    a_direct_command_after_decolla_wins(Intent::ScreenMode(FlightMode::AltHold), false, Some(2));
}

#[test]
fn a_screen_mode_in_the_guided_tick_wins() {
    a_direct_command_after_decolla_wins(Intent::ScreenMode(FlightMode::AltHold), true, Some(2));
}

/// Task 36: scelto fra il Guided accettato e il NAV_TAKEOFF, il decollo non parte.
#[test]
fn a_screen_mode_in_the_takeoff_tick_cancels_it() {
    a_direct_command_in_the_takeoff_tick_cancels_it(
        Intent::ScreenMode(FlightMode::AltHold),
        Interruption::Mode,
    );
}

/// Task 36: un modo scelto dallo schermo dopo «Arma» vince come il disarmo: nessun Arm
/// alla scheda dopo di lui.
#[test]
fn a_screen_mode_read_with_arma_wins() {
    a_direct_command_after_arma_wins(Intent::ScreenMode(FlightMode::AltHold), false);
}

#[test]
fn a_screen_mode_in_the_arm_tick_wins() {
    a_direct_command_after_arma_wins(Intent::ScreenMode(FlightMode::AltHold), true);
}

/// Task 36: il modo dallo schermo non arma e non disarma mai, e non è mai un disarmo
/// forzato: alla scheda arriva solo DO_SET_MODE, e l'armamento resta com'era.
#[test]
fn a_screen_mode_never_arms_or_disarms() {
    let rig = Rig::start(Setup::flight());
    rig.status_until("disarmata", |s| s.armed == Some(false));
    let before = rig.vehicle.received().len();
    rig.pilot.send(Intent::ScreenMode(FlightMode::AltHold));
    rig.worker_until("modo accettato", |s| {
        s.commands.iter().any(|c| {
            c.cmd == VehicleCommand::SetMode(FlightMode::AltHold)
                && c.result == Some(CommandResult::Accepted)
        })
    });
    rig.run_for(Duration::from_millis(300));
    let sent: Vec<MavCmd> = rig.vehicle.received()[before..]
        .iter()
        .filter_map(|m| match m {
            MavMessage::COMMAND_LONG(c) if is_pilot_long(m) => Some(c.command),
            _ => None,
        })
        .collect();
    assert_eq!(sent, [MavCmd::MAV_CMD_DO_SET_MODE], "{sent:?}");
    let copter = rig.vehicle.copter();
    assert!(!copter.armed, "{copter:?}");
    assert_eq!(copter.mode, 2, "{copter:?}");
    rig.arm_with(|rig| rig.pilot.send(Intent::Arm));
    rig.pilot.send(Intent::ScreenMode(FlightMode::Loiter));
    rig.run_for(Duration::from_millis(500));
    let copter = rig.vehicle.copter();
    assert!(copter.armed, "{copter:?}");
    assert!(rig.gcs.read(|s| s
        .commands
        .iter()
        .all(|c| c.cmd != VehicleCommand::ForceDisarm && c.cmd != VehicleCommand::Disarm)));
    rig.stop();
}

/// Task 36, giro 1 (m1): il selettore «Modo» è controllato anche all'invio, sotto il
/// lucchetto dei comandi diretti con lo stato dell'ultimo giro. Joypad non attivato: niente
/// alla scheda, l'avviso dice perché. Joypad perso in volo: dal giro che lo dice perso il
/// modo dello schermo non parte più, e il ripiego resta quello del supervisore.
#[test]
fn a_screen_mode_is_refused_where_the_selector_is_off() {
    let rig = Rig::start(Setup::idle());
    rig.status_until("disarmata", |s| s.armed == Some(false));
    rig.step();
    let before = rig
        .vehicle
        .received()
        .iter()
        .filter(|m| is_mode_command(m))
        .count();
    rig.pilot.send(Intent::ScreenMode(FlightMode::AltHold));
    rig.step();
    rig.run_for(Duration::from_millis(300));
    let after = rig
        .vehicle
        .received()
        .iter()
        .filter(|m| is_mode_command(m))
        .count();
    assert_eq!(after, before, "un modo con il joypad spento");
    assert!(
        rig.has_notice(&format!("Modo AltHold non mandato: {SCREEN_NOT_FLYING}")),
        "{:?}",
        rig.notices()
    );
    rig.stop();

    let rig = Rig::start(Setup::flight());
    rig.arm();
    rig.vehicle.set_flying(true);
    rig.pad.set_silent(true);
    rig.until("perdita", || {
        matches!(rig.pilot.status().state, SafetyState::Lost { .. }).then_some(())
    });
    let before = rig.gcs.read(|s| {
        s.commands
            .iter()
            .filter(|c| c.cmd == VehicleCommand::SetMode(FlightMode::AltHold))
            .count()
    });
    rig.pilot.send(Intent::ScreenMode(FlightMode::AltHold));
    rig.run_for(Duration::from_millis(300));
    let after = rig.gcs.read(|s| {
        s.commands
            .iter()
            .filter(|c| c.cmd == VehicleCommand::SetMode(FlightMode::AltHold))
            .count()
    });
    assert_eq!(after, before, "un modo dello schermo con il joypad perso");
    assert!(
        rig.has_notice("Modo AltHold non mandato"),
        "{:?}",
        rig.notices()
    );
    rig.stop();
}

/// Task 36, giro 1 (I3): un modo accettato e mostrato dall'HEARTBEAT resta confermato anche
/// quando la scheda cambia modo da sola: la pagina non torna a dire «in attesa».
#[test]
fn a_confirmed_mode_stays_confirmed_when_the_board_changes() {
    let rig = Rig::start(Setup::flight());
    rig.status_until("disarmata", |s| s.armed == Some(false));
    rig.pilot.send(Intent::ScreenMode(FlightMode::AltHold));
    let s = rig.status_until("AltHold confermato", |s| s.mode_confirmed.is_some());
    let id = s
        .commands
        .iter()
        .rev()
        .find(|c| c.cmd == VehicleCommand::SetMode(FlightMode::AltHold))
        .map(|c| c.id);
    assert_eq!(s.mode_confirmed, id);
    rig.vehicle.set_mode(6);
    rig.worker_until("HEARTBEAT in RTL", |g| g.vehicle.custom_mode == Some(6));
    rig.run_for(Duration::from_millis(300));
    assert_eq!(rig.pilot.status().mode_confirmed, id);
    rig.stop();
}

/// Task 36, giro 1 (I1): il clic sul modo che la scheda ha già è un comando come gli altri
/// (la pagina lo manda sempre, `volo::actions::a_mode_is_one_guarded_click`): letto con
/// «Decolla» lo annulla, e nessun NAV_TAKEOFF arriva alla scheda.
#[test]
fn a_click_on_the_current_mode_cancels_decolla() {
    let rig = Rig::start(Setup::flight());
    rig.arm_with(|rig| rig.pilot.send(Intent::Arm));
    rig.status_until("«Decolla» acceso", |s| s.screen_takeoff_blocker.is_none());
    let mode = rig.vehicle.copter().mode;
    let current = FlightMode::from_number(mode).expect("un modo del pilota");
    rig.pilot.send(Intent::GuidedTakeoff { alt_dm: 20 });
    rig.pilot.send(Intent::ScreenMode(current));
    rig.step();
    rig.run_for(Duration::from_millis(500));
    let nav_takeoffs = rig
        .vehicle
        .received()
        .iter()
        .filter(|m| {
            matches!(m, MavMessage::COMMAND_LONG(c) if c.command == MavCmd::MAV_CMD_NAV_TAKEOFF)
        })
        .count();
    assert_eq!(nav_takeoffs, 0, "NAV_TAKEOFF dopo il clic sul modo attuale");
    let copter = rig.vehicle.copter();
    assert!(!copter.flying && copter.mode == mode, "{copter:?}");
    assert!(
        rig.has_notice(SCREEN_TAKEOFF_OVERRIDDEN),
        "{:?}",
        rig.notices()
    );
    rig.stop();
}

/// Task 36, giro 2 (R5): Loiter accettato e lasciato dalla scheda (RTL) prima di un suo
/// HEARTBEAT: il primo HEARTBEAT dopo l'ACK chiude l'attesa anche se dice RTL.
#[test]
fn a_mode_left_before_its_heartbeat_is_still_confirmed() {
    let rig = Rig::start(Setup::flight());
    rig.status_until("disarmata", |s| s.armed == Some(false));
    // Gli HEARTBEAT lontani: il prossimo è quello già in programma, poi uno ogni 30 s.
    rig.vehicle.set_heartbeat_period(Duration::from_secs(30));
    let seen = rig.gcs.read(|g| g.vehicle.heartbeat_at);
    rig.worker_until("l'HEARTBEAT in programma", |g| {
        g.vehicle.heartbeat_at != seen
    });
    rig.pilot.send(Intent::ScreenMode(FlightMode::Loiter));
    rig.worker_until("Loiter accettato", |g| {
        g.commands.iter().any(|c| {
            c.cmd == VehicleCommand::SetMode(FlightMode::Loiter)
                && c.result == Some(CommandResult::Accepted)
        })
    });
    rig.run_for(Duration::from_millis(200));
    rig.vehicle.set_mode(6);
    assert_eq!(
        rig.pilot.status().mode_confirmed,
        None,
        "nessun HEARTBEAT ancora"
    );
    rig.vehicle.set_heartbeat_period(Duration::from_secs(1));
    rig.worker_until("HEARTBEAT in RTL", |g| g.vehicle.custom_mode == Some(6));
    let s = rig.status_until("confermato", |s| s.mode_confirmed.is_some());
    let id = s
        .commands
        .iter()
        .rev()
        .find(|c| c.cmd == VehicleCommand::SetMode(FlightMode::Loiter))
        .map(|c| c.id);
    assert_eq!(s.mode_confirmed, id);
    rig.stop();
}

/// Task 36, giro 2 (R7): un modo del selettore mandato nel giro che porta il joypad in
/// Perso (fra la decisione del supervisore e i suoi invii) va al worker prima del Loiter
/// del ripiego, che lo segue sul filo e vince; subito dopo quel giro, prima del giro dopo,
/// il selettore non manda più.
#[test]
fn a_screen_mode_in_the_loss_tick_is_overtaken_by_the_fallback() {
    let rig = Rig::start(Setup::flight());
    rig.arm();
    rig.vehicle.set_flying(true);
    rig.pad.set_silent(true);
    let mut ticks = 0;
    while !matches!(rig.pilot.status().state, SafetyState::Lost { .. }) {
        rig.step_between(|| rig.pilot.send(Intent::ScreenMode(FlightMode::AltHold)));
        ticks += 1;
        assert!(ticks < 200, "nessuna perdita");
    }
    // Subito dopo il giro della perdita, prima di un altro giro: non parte.
    rig.pilot.send(Intent::ScreenMode(FlightMode::AltHold));
    rig.run_for(Duration::from_millis(500));
    assert!(
        rig.has_notice("Modo AltHold non mandato"),
        "{:?}",
        rig.notices()
    );
    rig.until("il Loiter del ripiego alla scheda", || {
        (rig.vehicle.copter().mode == 5).then_some(())
    });
    let modes: Vec<f32> = rig
        .vehicle
        .received()
        .iter()
        .filter_map(|m| match m {
            MavMessage::COMMAND_LONG(c) if c.command == MavCmd::MAV_CMD_DO_SET_MODE => {
                Some(c.param2)
            }
            _ => None,
        })
        .collect();
    let last_alt_hold = modes.iter().rposition(|m| *m == 2.0);
    let first_loiter = modes.iter().position(|m| *m == 5.0);
    assert!(
        last_alt_hold.is_some() && first_loiter.is_some() && last_alt_hold < first_loiter,
        "{modes:?}"
    );
    assert_eq!(rig.vehicle.copter().mode, 5, "{:?}", rig.vehicle.copter());
    rig.stop();
}
