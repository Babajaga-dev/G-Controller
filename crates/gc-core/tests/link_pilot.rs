//! Il collegamento al servizio del pilota: MANUAL_CONTROL, comandi al veicolo
//! con risposta e silenzi della prova al banco.
//!
//! La scheda è il test, sul capo "scheda" di una coppia in memoria. Il capo
//! della GCS registra ogni invio del worker con l'istante, preso nel thread del
//! worker mentre manda: l'ordine e le ore sono quelli veri dell'uscita.
//!
//! Sul tempo di parete si provano solo limiti inferiori: il carico ritarda il
//! worker, e da fuori un ritardo non si distingue da un errore. I tempi esatti
//! (un tentativo ogni 400 ms, `NoAck` a 1,2 s, fine del silenzio a 3 s) li
//! provano i test di `link::piloting` con istanti virtuali. Le prove che
//! dipendono da una risposta arrivata in tempo si ripetono se il carico le
//! rende mute (vedi `until_valid`).

use std::io;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{mpsc, Arc, Mutex, MutexGuard, PoisonError};
use std::thread;
use std::time::{Duration, Instant};

use gc_core::link::{
    Command, CommandRecord, Gcs, LinkState, ManualStats, Mute, Shared, SilenceEnd,
};
use gc_core::pilot::{
    CommandId, CommandResult, FlightMode, ManualControl, Refusal, VehicleCommand, BENCH_MUTE_MAX,
    COMMAND_ATTEMPTS, COMMAND_RETRY,
};
use gc_core::transport::{memory_pair, Endpoint, Frame, Transport};
use mavlink::dialects::ardupilotmega::{
    MavAutopilot, MavCmd, MavMessage, MavModeFlag, MavResult, MavState, MavType, ATTITUDE_DATA,
    AUTOPILOT_VERSION_DATA, COMMAND_ACK_DATA, COMMAND_LONG_DATA, HEARTBEAT_DATA,
    HOME_POSITION_DATA, MANUAL_CONTROL_DATA,
};
use mavlink::MavHeader;

mod common;
use common::{free_udp_addr, until_valid, wait_for, LONG_WAIT};

/// Il sistema della scheda di prova.
const BOARD: u8 = 7;

/// Il periodo dell'heartbeat della scheda di prova: corto, così il
/// collegamento resta `Connected` anche se il test si allunga.
const BOARD_BEAT: Duration = Duration::from_millis(200);

fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(PoisonError::into_inner)
}

/// Un invio del worker: l'istante, preso nel worker durante l'invio,
/// l'intestazione e il messaggio.
type Sent = (Instant, MavHeader, MavMessage);

/// Il capo della GCS: passa tutto al capo vero e registra ogni invio.
struct Recording {
    inner: Arc<dyn Transport>,
    log: Arc<Mutex<Vec<Sent>>>,
}

impl Transport for Recording {
    fn recv_frame(&self) -> io::Result<Frame> {
        self.inner.recv_frame()
    }

    fn send(&self, h: &MavHeader, m: &MavMessage) -> io::Result<()> {
        lock(&self.log).push((Instant::now(), *h, m.clone()));
        self.inner.send(h, m)
    }

    fn close(&self) -> bool {
        self.inner.close()
    }
}

/// La scheda di prova, sistema 7 componente 1, sull'altro capo. Con
/// l'heartbeat acceso lo manda ogni 200 ms, armata o no secondo `armed`,
/// finché la scheda cade.
struct Board {
    end: Arc<dyn Transport>,
    /// Si tiene durante l'invio: il thread dell'heartbeat e il test non si
    /// scavalcano.
    sequence: Arc<Mutex<u8>>,
    log: Arc<Mutex<Vec<Sent>>>,
    armed: Arc<AtomicBool>,
    alive: Arc<AtomicBool>,
}

impl Drop for Board {
    fn drop(&mut self) {
        self.alive.store(false, Ordering::Relaxed);
    }
}

impl Board {
    /// La GCS sul capo che registra e la scheda dall'altra parte, muta.
    fn silent() -> (Gcs, Board) {
        let (gcs_end, end) = memory_pair();
        let log = Arc::new(Mutex::new(Vec::new()));
        let recording = Recording {
            inner: gcs_end,
            log: log.clone(),
        };
        let gcs = Gcs::start_with(Arc::new(recording), Box::new(|| {}));
        let board = Board {
            end,
            sequence: Arc::new(Mutex::new(0)),
            log,
            armed: Arc::new(AtomicBool::new(false)),
            alive: Arc::new(AtomicBool::new(true)),
        };
        (gcs, board)
    }

    /// La GCS collegata alla scheda, che manda l'heartbeat disarmata.
    fn connect() -> (Gcs, Board) {
        let (gcs, board) = Board::silent();
        let (end, sequence) = (board.end.clone(), board.sequence.clone());
        let (armed, alive) = (board.armed.clone(), board.alive.clone());
        // Finisce quando la scheda cade o smette; gli invii a una GCS già
        // chiusa si ignorano. Lo stato d'armamento si legge sotto il lock
        // della sequenza: `set_armed` cambia e manda sotto lo stesso lock, e
        // un heartbeat col valore di prima non arriva dopo il suo.
        thread::spawn(move || {
            while alive.load(Ordering::Relaxed) {
                {
                    let mut sequence = lock(&sequence);
                    let beat = heartbeat(armed.load(Ordering::Relaxed));
                    let _ = send_locked(&*end, &mut sequence, &beat);
                }
                thread::sleep(BOARD_BEAT);
            }
        });
        assert!(wait_for(&gcs, LONG_WAIT, |s| {
            s.link.state == LinkState::Connected
        }));
        assert_eq!(gcs.read(|s| s.link.target), Some((BOARD, 1)));
        // L'identità dimostrata (la versione, poi un heartbeat): senza, il
        // worker non comincia il flusso MANUAL_CONTROL e rifiuta i comandi che
        // possono far partire i motori, e un riavvio si conta come un'altra
        // scheda.
        board.send(&MavMessage::AUTOPILOT_VERSION(AUTOPILOT_VERSION_DATA {
            uid: 7,
            ..AUTOPILOT_VERSION_DATA::DEFAULT
        }));
        assert!(wait_for(&gcs, LONG_WAIT, |s| s.link.identity_confirmed));
        (gcs, board)
    }

    fn send(&self, m: &MavMessage) {
        send_locked(&*self.end, &mut lock(&self.sequence), m).unwrap();
    }

    /// La scheda smette di mandare l'heartbeat.
    fn stop_heartbeat(&self) {
        self.alive.store(false, Ordering::Relaxed);
    }

    /// Arma o disarma la scheda e aspetta che la GCS lo veda.
    fn set_armed(&self, gcs: &Gcs, armed: bool) {
        {
            let mut sequence = lock(&self.sequence);
            self.armed.store(armed, Ordering::Relaxed);
            send_locked(&*self.end, &mut sequence, &heartbeat(armed)).unwrap();
        }
        assert!(wait_for(gcs, LONG_WAIT, |s| s.vehicle.armed == armed));
    }

    /// La risposta della scheda a un comando, per la GCS 255/190.
    fn ack(&self, command: MavCmd, result: MavResult) {
        self.send(&MavMessage::COMMAND_ACK(COMMAND_ACK_DATA {
            command,
            result,
            target_system: 255,
            target_component: 190,
            ..COMMAND_ACK_DATA::DEFAULT
        }));
    }

    fn log(&self) -> Vec<Sent> {
        lock(&self.log).clone()
    }

    fn manual_controls(&self) -> Vec<(Instant, MavHeader, MANUAL_CONTROL_DATA)> {
        self.log()
            .into_iter()
            .filter_map(|(at, h, m)| match m {
                MavMessage::MANUAL_CONTROL(d) => Some((at, h, d)),
                _ => None,
            })
            .collect()
    }

    /// I COMMAND_LONG `command` mandati, in ordine.
    fn commands(&self, command: MavCmd) -> Vec<(Instant, COMMAND_LONG_DATA)> {
        self.log()
            .into_iter()
            .filter_map(|(at, _, m)| match m {
                MavMessage::COMMAND_LONG(d) if d.command == command => Some((at, d)),
                _ => None,
            })
            .collect()
    }

    /// Gli istanti degli heartbeat della GCS.
    fn gcs_heartbeats(&self) -> Vec<Instant> {
        self.log()
            .into_iter()
            .filter_map(|(at, _, m)| match m {
                MavMessage::HEARTBEAT(hb) if hb.mavtype == MavType::MAV_TYPE_GCS => Some(at),
                _ => None,
            })
            .collect()
    }

    /// Aspetta che siano partiti almeno `n` COMMAND_LONG `command`.
    fn wait_commands(&self, command: MavCmd, n: usize) {
        let deadline = Instant::now() + LONG_WAIT;
        while self.commands(command).len() < n {
            assert!(Instant::now() < deadline, "meno di {n} {command:?}");
            thread::sleep(Duration::from_millis(1));
        }
    }
}

/// Manda `m` dalla scheda con il numero `sequence`, già preso sotto il lock.
fn send_locked(end: &dyn Transport, sequence: &mut u8, m: &MavMessage) -> io::Result<()> {
    let h = MavHeader {
        system_id: u32::from(BOARD),
        component_id: 1,
        sequence: *sequence,
    };
    *sequence = sequence.wrapping_add(1);
    end.send(&h, m)
}

fn heartbeat(armed: bool) -> MavMessage {
    let mut base_mode = MavModeFlag::MAV_MODE_FLAG_CUSTOM_MODE_ENABLED;
    if armed {
        base_mode |= MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED;
    }
    MavMessage::HEARTBEAT(HEARTBEAT_DATA {
        custom_mode: 2,
        mavtype: MavType::MAV_TYPE_QUADROTOR,
        autopilot: MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA,
        base_mode,
        system_status: MavState::MAV_STATE_STANDBY,
        mavlink_version: 3,
    })
}

fn attitude(time_boot_ms: u32) -> MavMessage {
    MavMessage::ATTITUDE(ATTITUDE_DATA {
        time_boot_ms,
        ..ATTITUDE_DATA::DEFAULT
    })
}

fn record(s: &Shared, id: CommandId) -> Option<CommandRecord> {
    s.commands.iter().rev().find(|r| r.id == id).cloned()
}

/// Il record di `id` appena ha un esito, entro `LONG_WAIT`, con un istante
/// che viene dopo la chiusura: quello della lettura che la mostra.
fn closed_record(gcs: &Gcs, id: CommandId) -> (CommandRecord, Instant) {
    let deadline = Instant::now() + LONG_WAIT;
    loop {
        if let Some(r) = gcs.read(|s| record(s, id)).filter(|r| r.result.is_some()) {
            return (r, Instant::now());
        }
        assert!(Instant::now() < deadline, "{id:?} senza esito");
        thread::sleep(Duration::from_millis(2));
    }
}

/// `mc` nella generazione del flusso di adesso, come la porta il runtime del pilota.
fn manual(gcs: &Gcs, mc: ManualControl) -> Command {
    let stream = gcs.read(|s| s.link.manual_stream);
    Command::Manual { mc, stream }
}

/// Manda `mc` finché arriva l'esito atteso (`done` sui conti di prima e di
/// dopo). Un ordine fermo in coda oltre `SNAPSHOT_MAX_AGE`, perché il carico ha
/// rallentato il worker, cade e si conta in `dropped_stale`: allora si
/// rimanda. Ogni ordine si aspetta fino al suo esito, e ne parte o ne cade uno
/// per volta: i conti restano esatti.
fn manual_until(gcs: &Gcs, mc: ManualControl, done: impl Fn(&ManualStats, &ManualStats) -> bool) {
    let deadline = Instant::now() + LONG_WAIT;
    loop {
        let before = gcs.read(|s| s.manual.clone());
        // Anche se ogni ordine cade vecchio prima della prima lettura.
        assert!(
            Instant::now() < deadline,
            "MANUAL_CONTROL senza esito: {before:?}"
        );
        gcs.send(manual(gcs, mc));
        loop {
            let after = gcs.read(|s| s.manual.clone());
            if done(&before, &after) {
                return;
            }
            if after.dropped_stale > before.dropped_stale {
                break;
            }
            assert!(
                Instant::now() < deadline,
                "MANUAL_CONTROL senza esito: {after:?}"
            );
            thread::sleep(Duration::from_millis(1));
        }
    }
}

/// Un MANUAL_CONTROL al centro che parte davvero (vedi `manual_until`).
fn manual_sent(gcs: &Gcs) {
    manual_until(gcs, ManualControl::NEUTRAL, |before, after| {
        after.sent > before.sent
    });
}

fn confirmations(sends: &[(Instant, COMMAND_LONG_DATA)]) -> Vec<u8> {
    sends.iter().map(|(_, c)| c.confirmation).collect()
}

#[test]
fn manual_control_is_sent_with_target_and_stamped() {
    let (gcs, board) = Board::connect();
    let before = Instant::now();
    manual_until(&gcs, ManualControl::new(120, -340, 650, 70), |_, after| {
        after.sent == 1
    });

    // Il conto si pubblica dopo l'invio: il messaggio è già registrato.
    let sent = board.manual_controls();
    assert_eq!(sent.len(), 1);
    let (at, h, mc) = &sent[0];
    assert_eq!((h.system_id, h.component_id), (255, 190));
    assert_eq!(mc.target, BOARD);
    assert_eq!((mc.x, mc.y, mc.z, mc.r), (120, -340, 650, 70));
    assert_eq!((mc.buttons, mc.buttons2, mc.enabled_extensions), (0, 0, 0));
    // L'ora segnata è quella dell'invio vero: dopo il comando e dopo l'uscita
    // del messaggio.
    let stats = gcs.read(|s| s.manual.clone());
    let last = stats.last_sent.expect("ora dell'invio");
    assert!(before <= *at && *at <= last, "{before:?} {at:?} {last:?}");
    assert_eq!((stats.dropped_no_target, stats.gaps_over_100ms), (0, 0));
}

#[test]
fn manual_control_without_target_is_dropped_and_counted() {
    // Il collegamento è aperto, ma la scheda non si è ancora vista.
    let (gcs, board) = Board::silent();
    assert_eq!(
        gcs.read(|s| s.link.state.clone()),
        LinkState::WaitingForVehicle
    );
    manual_until(&gcs, ManualControl::NEUTRAL, |_, after| {
        after.dropped_no_target == 1
    });
    // Il conto si pubblica dopo la decisione: un invio sarebbe già registrato.
    assert!(board.manual_controls().is_empty());
    let stats = gcs.read(|s| s.manual.clone());
    assert_eq!((stats.sent, stats.last_sent), (0, None));

    // Nessun collegamento: il conto si vede lo stesso, anche se nessun giro
    // del worker pubblica.
    let gcs = Gcs::start(Box::new(|| {}));
    manual_until(&gcs, ManualControl::NEUTRAL, |_, after| {
        after.dropped_no_target == 1
    });
    assert_eq!(gcs.read(|s| s.manual.sent), 0);
}

#[test]
fn gap_over_100_ms_is_recorded() {
    const GAP: Duration = Duration::from_millis(150);
    let (gcs, _board) = Board::connect();
    manual_sent(&gcs);
    // Il primo invio è già partito: il secondo comando, mandato 150 ms dopo,
    // parte almeno 150 ms dopo di lui (la pausa fa parte della prova).
    thread::sleep(GAP);
    let second = Instant::now();
    manual_sent(&gcs);
    let stats = gcs.read(|s| s.manual.clone());
    let read = Instant::now();
    assert_eq!(stats.gaps_over_100ms, 1);
    // Il buco resta fra i peggiori per 10 s dal secondo invio, che viene dopo
    // `second`: una lettura più tarda può non vederlo più.
    if read < second + Duration::from_secs(10) {
        assert!(
            stats.worst_gap.is_some_and(|g| g >= GAP),
            "buco peggiore {:?}",
            stats.worst_gap
        );
    }
}

#[test]
fn manual_pause_resets_the_gap_clock() {
    let (gcs, _board) = Board::connect();
    manual_sent(&gcs);
    gcs.send(Command::ManualPause);
    assert!(wait_for(&gcs, LONG_WAIT, |s| {
        s.manual.sent == 1 && s.manual.last_sent.is_none()
    }));
    // Il flusso resta fermo apposta per 2 s (la pausa fa parte della prova):
    // la ripresa non è un buco.
    thread::sleep(Duration::from_secs(2));
    manual_sent(&gcs);
    let stats = gcs.read(|s| s.manual.clone());
    assert_eq!(stats.gaps_over_100ms, 0);
    assert_eq!(stats.worst_gap, None);
}

#[test]
fn vehicle_command_retries_then_no_ack() {
    let (gcs, board) = Board::connect();
    let id = CommandId(1);
    let start = Instant::now();
    gcs.send(Command::Vehicle {
        id,
        cmd: VehicleCommand::SetMode(FlightMode::Loiter),
    });
    let (record, closed) = closed_record(&gcs, id);
    assert_eq!(record.result, Some(CommandResult::NoAck));
    assert_eq!(record.attempts, COMMAND_ATTEMPTS);

    // Il record si pubblica dopo l'ultimo invio: sono tutti registrati.
    let sends = board.commands(MavCmd::MAV_CMD_DO_SET_MODE);
    assert_eq!(confirmations(&sends), [0, 1, 2]);
    for (_, c) in &sends {
        assert_eq!((c.target_system, c.target_component), (BOARD, 1));
        assert_eq!((c.param1, c.param2), (1.0, 5.0));
    }
    // Mai prima del tempo. Il worker conta i 400 ms da dopo l'invio, che
    // viene dopo l'istante registrato: ogni tentativo parte almeno 400 ms dopo
    // il precedente, e l'esito si vede almeno 400 ms dopo l'ultimo. Che non
    // arrivino in ritardo (400 ms esatti, `NoAck` a 1,2 s) lo provano i test
    // di `link::piloting` con istanti virtuali.
    assert!(sends[0].0 >= start);
    for pair in sends.windows(2) {
        let interval = pair[1].0 - pair[0].0;
        assert!(interval >= COMMAND_RETRY, "tentativi a {interval:?}");
    }
    let last = sends[sends.len() - 1].0;
    assert!(
        closed - last >= COMMAND_RETRY,
        "NoAck dopo {:?}",
        closed - last
    );
}

/// Una prova di `vehicle_command_rejected_is_not_retried`.
fn rejected_once() -> Result<(), String> {
    let (gcs, board) = Board::connect();
    let id = CommandId(2);
    let arm = MavCmd::MAV_CMD_COMPONENT_ARM_DISARM;
    let start = Instant::now();
    gcs.send(Command::Vehicle {
        id,
        cmd: VehicleCommand::Arm,
    });
    board.wait_commands(arm, 1);
    board.ack(arm, MavResult::MAV_RESULT_FAILED);
    let (record, closed) = closed_record(&gcs, id);
    // Il secondo tentativo non parte prima di 400 ms dal primo invio, che
    // viene dopo `start`: con l'esito visto prima, il rifiuto è arrivato prima
    // di lui. Visto dopo, il carico ha ritardato la risposta e la prova non
    // dice niente.
    if closed - start >= COMMAND_RETRY {
        return Err(format!("esito visto dopo {:?}", closed - start));
    }
    assert_eq!(
        record.result,
        Some(CommandResult::Rejected(MavResult::MAV_RESULT_FAILED))
    );
    assert_eq!(record.attempts, 1);
    assert_eq!(confirmations(&board.commands(arm)), [0]);
    Ok(())
}

#[test]
fn vehicle_command_rejected_is_not_retried() {
    until_valid(rejected_once);
}

/// Una prova di `ack_on_second_attempt_is_accepted`.
fn accepted_on_the_second_attempt() -> Result<(), String> {
    let (gcs, board) = Board::connect();
    let id = CommandId(3);
    let mode = MavCmd::MAV_CMD_DO_SET_MODE;
    let start = Instant::now();
    gcs.send(Command::Vehicle {
        id,
        cmd: VehicleCommand::SetMode(FlightMode::AltHold),
    });
    // La scheda non risponde al primo tentativo, e accetta il secondo.
    board.wait_commands(mode, 2);
    board.ack(mode, MavResult::MAV_RESULT_ACCEPTED);
    let (record, closed) = closed_record(&gcs, id);
    // Il terzo tentativo non parte prima di 800 ms dal primo invio: visto
    // prima, l'esito è arrivato prima di lui (vedi `rejected_once`).
    if closed - start >= 2 * COMMAND_RETRY {
        return Err(format!("esito visto dopo {:?}", closed - start));
    }
    assert_eq!(record.result, Some(CommandResult::Accepted));
    assert_eq!(record.attempts, 2);
    assert_eq!(confirmations(&board.commands(mode)), [0, 1]);
    Ok(())
}

#[test]
fn ack_on_second_attempt_is_accepted() {
    until_valid(accepted_on_the_second_attempt);
}

/// Una prova di `newer_command_of_same_kind_supersedes`.
fn superseded_by_a_newer_mode() -> Result<(), String> {
    let (gcs, board) = Board::connect();
    let (arm, loiter, rtl) = (CommandId(10), CommandId(11), CommandId(12));
    gcs.send(Command::Vehicle {
        id: arm,
        cmd: VehicleCommand::Arm,
    });
    gcs.send(Command::Vehicle {
        id: loiter,
        cmd: VehicleCommand::SetMode(FlightMode::Loiter),
    });
    gcs.send(Command::Vehicle {
        id: rtl,
        cmd: VehicleCommand::SetMode(FlightMode::Rtl),
    });
    // Senza risposta, tutti chiudono, al più dopo tutti i tentativi: poi il
    // registro degli invii è completo.
    let records = [loiter, rtl, arm].map(|id| closed_record(&gcs, id).0);
    let sends = board.commands(MavCmd::MAV_CMD_DO_SET_MODE);
    let first_rtl = sends
        .iter()
        .position(|(_, c)| c.param2 == 6.0)
        .expect("RTL mandato");
    // Il Loiter, in coda prima, parte prima.
    assert!(first_rtl > 0, "nessun Loiter prima del RTL");
    // Il Loiter chiude da solo al più presto 400 ms dopo il suo ultimo invio:
    // un RTL partito prima l'ha trovato aperto. Partito dopo, il carico ha
    // ritardato il RTL e la prova non dice niente.
    let last_loiter = sends[first_rtl - 1].0;
    if sends[first_rtl].0 - last_loiter >= COMMAND_RETRY {
        return Err(format!(
            "RTL partito {:?} dopo l'ultimo Loiter",
            sends[first_rtl].0 - last_loiter
        ));
    }
    let [old, new, other] = records;
    assert_eq!(old.result, Some(CommandResult::Superseded));
    // Il RTL fa tutti i suoi tentativi; un altro `MavCmd` non è toccato.
    for r in [new, other] {
        assert_eq!(r.result, Some(CommandResult::NoAck), "{:?}", r.id);
        assert_eq!(r.attempts, COMMAND_ATTEMPTS, "{:?}", r.id);
    }
    // Nessun Loiter dopo il primo RTL.
    let modes: Vec<f32> = sends.iter().map(|(_, c)| c.param2).collect();
    assert!(modes[..first_rtl].iter().all(|m| *m == 5.0), "{modes:?}");
    assert_eq!(modes[first_rtl..], [6.0; 3], "{modes:?}");
    assert_eq!(usize::from(old.attempts), first_rtl);
    Ok(())
}

#[test]
fn newer_command_of_same_kind_supersedes() {
    until_valid(superseded_by_a_newer_mode);
}

#[test]
fn command_without_link_is_not_sent() {
    // Nessun collegamento: nessun giro del worker pubblica, l'esito si vede lo
    // stesso.
    let gcs = Gcs::start(Box::new(|| {}));
    gcs.send(Command::Vehicle {
        id: CommandId(1),
        cmd: VehicleCommand::Arm,
    });
    let (r, _) = closed_record(&gcs, CommandId(1));
    assert_eq!((r.result, r.attempts), (Some(CommandResult::NotSent), 0));

    // Collegamento aperto, ma la scheda non si è ancora vista.
    let (gcs, board) = Board::silent();
    gcs.send(Command::Vehicle {
        id: CommandId(2),
        cmd: VehicleCommand::Disarm,
    });
    let (r, _) = closed_record(&gcs, CommandId(2));
    assert_eq!((r.result, r.attempts), (Some(CommandResult::NotSent), 0));
    assert!(board
        .commands(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM)
        .is_empty());
}

/// Una prova di `bench_mute_manual_only_keeps_heartbeat`.
fn manual_only_mute() -> Result<(), String> {
    let (gcs, board) = Board::connect();
    // Armata: il silenzio non finisce per un heartbeat disarmato.
    board.set_armed(&gcs, true);
    // Un invio prima del silenzio: senza l'azzeramento alla fine, la ripresa
    // conterebbe un buco di più di 3 s.
    manual_sent(&gcs);

    let start = Instant::now();
    gcs.send(Command::BenchMute(Mute::ManualOnly));
    assert!(wait_for(&gcs, LONG_WAIT, |s| {
        s.mute == Some(Mute::ManualOnly)
    }));
    let muted = Instant::now();
    // Il pilota continua a mandare per 1 s, a 50 Hz (le pause fanno parte
    // della prova).
    while muted.elapsed() < Duration::from_secs(1) {
        gcs.send(manual(&gcs, ManualControl::NEUTRAL));
        thread::sleep(Duration::from_millis(20));
    }
    // Un heartbeat della GCS partito dopo l'inizio del silenzio e prima di una
    // lettura che lo mostra ancora in corso: è partito durante il silenzio,
    // perché la fine si pubblica subito, prima del giro dopo del worker. Se il
    // carico non lascia vedere niente del genere prima della fine, la prova
    // non dice niente.
    loop {
        let read = Instant::now();
        let mute = gcs.read(|s| s.mute);
        let heard = board
            .gcs_heartbeats()
            .iter()
            .any(|h| *h > muted && *h < read);
        if mute.is_none() {
            return Err("silenzio finito prima di vedere un heartbeat della GCS".into());
        }
        if heard {
            break;
        }
        thread::sleep(Duration::from_millis(5));
    }
    // Finisce da solo, non prima di 3 s dal comando.
    let deadline = Instant::now() + LONG_WAIT;
    while gcs.read(|s| s.mute.is_some()) {
        assert!(Instant::now() < deadline, "il silenzio non finisce");
        thread::sleep(Duration::from_millis(5));
    }
    let ended = Instant::now();
    assert!(
        ended - start >= BENCH_MUTE_MAX,
        "finito dopo {:?}",
        ended - start
    );
    // Durante il silenzio nessun MANUAL_CONTROL: dopo il primo, solo quelli
    // usciti a silenzio finito, che finisce almeno 3 s dopo `start`.
    let late = board.manual_controls();
    assert!(
        late[1..]
            .iter()
            .all(|(at, _, _)| *at - start >= BENCH_MUTE_MAX),
        "MANUAL_CONTROL durante il silenzio"
    );
    // La ripresa dopo il silenzio non conta come buco.
    manual_sent(&gcs);
    assert_eq!(gcs.read(|s| s.manual.gaps_over_100ms), 0);
    Ok(())
}

#[test]
fn bench_mute_manual_only_keeps_heartbeat() {
    until_valid(manual_only_mute);
}

/// Una prova di `bench_mute_all_silences_heartbeat_too`.
fn mute_all() -> Result<(), String> {
    const QUIET: Duration = Duration::from_millis(1200);
    let (gcs, board) = Board::connect();
    board.set_armed(&gcs, true);
    let start = Instant::now();
    gcs.send(Command::BenchMute(Mute::All));
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.mute == Some(Mute::All)));
    let muted = Instant::now();
    // Anche MANUAL_CONTROL e i comandi restano a terra: il comando non parte.
    gcs.send(manual(&gcs, ManualControl::NEUTRAL));
    gcs.send(Command::Vehicle {
        id: CommandId(1),
        cmd: VehicleCommand::Disarm,
    });
    let (r, _) = closed_record(&gcs, CommandId(1));
    let refused = CommandResult::Refused(Refusal::BenchSilence);
    assert_eq!((r.result, r.attempts), (Some(refused), 0));
    // Nessun pacchetto per 1,2 s (la pausa fa parte della prova), poi la scheda
    // si disarma: il worker, che intanto riceve, chiude il silenzio.
    thread::sleep(QUIET.saturating_sub(muted.elapsed()));
    let disarmed = Instant::now();
    board.set_armed(&gcs, false);
    let deadline = Instant::now() + LONG_WAIT;
    while gcs.read(|s| s.mute.is_some()) {
        assert!(Instant::now() < deadline, "il silenzio non finisce");
        thread::sleep(Duration::from_millis(5));
    }
    let ended = Instant::now();
    // Il silenzio non finisce da solo prima di 3 s dal comando: visto finito
    // prima, l'ha chiuso l'heartbeat disarmato. Visto dopo, la prova non dice
    // niente.
    if ended - start >= BENCH_MUTE_MAX {
        return Err(format!("fine vista dopo {:?}", ended - start));
    }
    // Il silenzio è cominciato prima di `muted` e finisce dopo `disarmed`:
    // niente è partito fra i due.
    let during: Vec<&'static str> = board
        .log()
        .iter()
        .filter(|(at, _, _)| *at > muted && *at < disarmed)
        .map(|(_, _, m)| mavlink::Message::message_name(m))
        .collect();
    assert!(during.is_empty(), "inviati durante il silenzio: {during:?}");
    assert!(disarmed - muted >= QUIET);
    // L'heartbeat della GCS riparte.
    let deadline = Instant::now() + LONG_WAIT;
    while !board.gcs_heartbeats().iter().any(|h| *h > disarmed) {
        assert!(
            Instant::now() < deadline,
            "l'heartbeat della GCS non riparte"
        );
        thread::sleep(Duration::from_millis(5));
    }
    Ok(())
}

#[test]
fn bench_mute_all_silences_heartbeat_too() {
    until_valid(mute_all);
}

#[test]
fn reboot_clears_home() {
    // `Board::connect` dimostra l'identità: il riavvio si conta come tale.
    let (gcs, board) = Board::connect();
    board.send(&MavMessage::HOME_POSITION(HOME_POSITION_DATA {
        latitude: 455_000_000,
        longitude: 91_000_000,
        ..HOME_POSITION_DATA::DEFAULT
    }));
    board.send(&attitude(5000));
    board.send(&attitude(5100));
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.vehicle.home.is_some()));
    // L'orologio della scheda torna indietro due volte di fila: è ripartita.
    board.send(&attitude(20));
    board.send(&attitude(120));
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.link.reboots == 1));
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.vehicle.home.is_none()));

    // Anche l'azzeramento la toglie.
    board.send(&MavMessage::HOME_POSITION(HOME_POSITION_DATA::DEFAULT));
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.vehicle.home.is_some()));
    gcs.send(Command::Disconnect);
    assert!(wait_for(&gcs, LONG_WAIT, |s| {
        s.link.state == LinkState::Disconnected && s.vehicle.home.is_none()
    }));
}

#[test]
fn a_copy_of_gcs_drives_the_same_worker() {
    let (gcs, _board) = Board::connect();
    let pilot = gcs.clone();
    manual_sent(&pilot);
    assert_eq!(gcs.read(|s| s.manual.sent), 1);
    // Il worker resta finché c'è una copia.
    drop(gcs);
    manual_sent(&pilot);
    assert_eq!(pilot.read(|s| s.manual.sent), 2);
}

#[test]
fn send_from_a_copy_inside_a_read_returns() {
    // Come un pulsante premuto mentre l'interfaccia disegna, con il pilota che
    // tiene una copia: la `read` di una e il `send` dell'altra sono dello
    // stesso thread, e lo stato si mostra alla fine della `read`. Con un
    // registro dei lettori per copia, il `send` aspetterebbe la `read` che lo
    // contiene, per sempre.
    let gcs = Gcs::start(Box::new(|| {}));
    gcs.send(Command::Connect(Endpoint::Udp {
        listen: free_udp_addr(),
    }));
    let pilot = gcs.clone();
    let (done_tx, done_rx) = mpsc::channel();
    thread::spawn(move || {
        gcs.read(|_| pilot.send(Command::Disconnect));
        let _ = done_tx.send(gcs.read(|s| s.link.state.clone()));
    });
    assert_eq!(
        done_rx.recv_timeout(LONG_WAIT),
        Ok(LinkState::Disconnected),
        "send dentro read non è tornato"
    );
}

#[test]
fn manual_control_keeps_flowing_while_lost() {
    // La scheda tace: per la GCS è `Lost`, ma può essere armata e ricevere
    // ancora. MANUAL_CONTROL continua a partire.
    let (gcs, board) = Board::connect();
    board.stop_heartbeat();
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.link.state == LinkState::Lost));
    manual_sent(&gcs);
    let sent = board.manual_controls();
    assert_eq!(sent.len(), 1);
    assert_eq!(sent[0].2.target, BOARD);
    let stats = gcs.read(|s| s.manual.clone());
    assert_eq!((stats.dropped_no_target, stats.dropped_no_link), (0, 0));
}

/// Una prova di `kill_goes_out_and_interrupts_mute_all`.
fn kill_during_mute_all() -> Result<(), String> {
    let (gcs, board) = Board::connect();
    board.set_armed(&gcs, true);
    gcs.send(Command::BenchMute(Mute::All));
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.mute == Some(Mute::All)));
    gcs.send(Command::Vehicle {
        id: CommandId(1),
        cmd: VehicleCommand::ForceDisarm,
    });
    let arm = MavCmd::MAV_CMD_COMPONENT_ARM_DISARM;
    board.wait_commands(arm, 1);
    assert_eq!(board.commands(arm)[0].1.param2, 21196.0);
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.mute.is_none()));
    // Il silenzio finisce da solo dopo 3 s: se il carico ha ritardato il
    // comando fin lì, la prova non dice niente.
    match gcs.read(|s| s.silence_end) {
        Some(SilenceEnd::Timeout) => Err("silenzio finito prima del comando".into()),
        end => {
            assert_eq!(end, Some(SilenceEnd::Kill));
            Ok(())
        }
    }
}

#[test]
fn kill_goes_out_and_interrupts_mute_all() {
    until_valid(kill_during_mute_all);
}
