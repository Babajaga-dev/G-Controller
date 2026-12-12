use std::collections::BTreeSet;
use std::io;
use std::net::{SocketAddr, TcpListener, TcpStream, UdpSocket};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{mpsc, Arc, Mutex, MutexGuard, OnceLock, PoisonError};
use std::thread;
use std::time::{Duration, Instant};

use gc_core::flight::geo::LatLon;
use gc_core::flight::session::LastFix;
use gc_core::link::{BoardUid, Command, Gcs, LinkState, Reader, Shared, TCP_SINGLE_CLIENT_HINT};
use gc_core::params::{Download, WriteError, WriteOutcome};
use gc_core::pilot::ManualControl;
use gc_core::sim::FakeVehicle;
use gc_core::transport::{self, memory_pair, Endpoint, Frame, LinkError, Transport};
use mavlink::dialects::ardupilotmega::{
    EkfStatusFlags, GpsFixType, MavAutopilot, MavCmd, MavMessage, MavModeFlag, MavParamType,
    MavResult, MavState, MavType, ATTITUDE_DATA, AUTOPILOT_VERSION_DATA, BATTERY_STATUS_DATA,
    COMMAND_ACK_DATA, EKF_STATUS_REPORT_DATA, GLOBAL_POSITION_INT_DATA, GPS_RAW_INT_DATA,
    HEARTBEAT_DATA, HOME_POSITION_DATA, PARAM_VALUE_DATA, STATUSTEXT_DATA, SYSTEM_TIME_DATA,
};
use mavlink::types::CharArray;
use mavlink::{MavHeader, MavlinkVersion};

/// I flussi chiesti con un comando di intervallo ciascuno.
const FLOWS: usize = gc_core::streams::STREAMS.len();

mod common;
use common::{
    count, first_seen, first_seen_within, first_value, first_value_within, free_udp_addr,
    listening_gcs, open_udp, quick_reboot, sent_until, set_capacity, until_valid, until_valid_in,
    up_to_heartbeat_after, wait_for, without_radio_failsafe, ShortReboot, FAST_BEAT, HELD_PAUSE,
    LONG_WAIT, LOST_AFTER,
};
use gc_core::sim::with_board_streams_at_0;

fn no_update() -> Box<dyn Fn() + Send + Sync> {
    Box::new(|| {})
}

fn heartbeat(mavtype: MavType, autopilot: MavAutopilot) -> MavMessage {
    MavMessage::HEARTBEAT(HEARTBEAT_DATA {
        custom_mode: 0,
        mavtype,
        autopilot,
        base_mode: MavModeFlag::MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
        system_status: MavState::MAV_STATE_STANDBY,
        mavlink_version: 3,
    })
}

fn ardupilot_heartbeat() -> MavMessage {
    heartbeat(
        MavType::MAV_TYPE_QUADROTOR,
        MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA,
    )
}

fn header(system_id: u32, component_id: u8, sequence: u8) -> MavHeader {
    MavHeader {
        system_id,
        component_id,
        sequence,
    }
}

fn state(gcs: &Gcs) -> LinkState {
    gcs.read(|s| s.link.state.clone())
}

fn is(state: LinkState) -> impl Fn(&Shared) -> bool {
    move |s| s.link.state == state
}

#[test]
fn endpoint_address_strings() {
    let udp = Endpoint::Udp {
        listen: "0.0.0.0:14550".parse().unwrap(),
    };
    let tcp = Endpoint::Tcp {
        remote: "192.168.100.204:5760".parse().unwrap(),
    };
    assert_eq!(udp.address(), "udpin:0.0.0.0:14550");
    assert_eq!(tcp.address(), "tcpout:192.168.100.204:5760");
}

#[test]
fn connects_and_tracks_target() {
    let (gcs_end, vehicle) = memory_pair();
    let start = Instant::now();
    let gcs = Gcs::start_with(gcs_end, no_update());

    // Non diventano il bersaglio: un'altra GCS, un autopilota diverso da
    // ArduPilot, un componente diverso da 1.
    let other_gcs = heartbeat(MavType::MAV_TYPE_GCS, MavAutopilot::MAV_AUTOPILOT_INVALID);
    let px4 = heartbeat(MavType::MAV_TYPE_QUADROTOR, MavAutopilot::MAV_AUTOPILOT_PX4);
    vehicle.send(&header(200, 190, 0), &other_gcs).unwrap();
    vehicle.send(&header(3, 1, 0), &px4).unwrap();
    vehicle
        .send(&header(2, 2, 0), &ardupilot_heartbeat())
        .unwrap();
    vehicle
        .send(&header(1, 1, 0), &ardupilot_heartbeat())
        .unwrap();

    assert!(wait_for(&gcs, LONG_WAIT, is(LinkState::Connected)));
    assert_eq!(gcs.read(|s| s.link.target), Some((1, 1)));

    // L'heartbeat della GCS: il primo all'apertura, poi uno ogni secondo,
    // mai prima. Il terzo parte quindi almeno 2 s dopo l'apertura, che viene
    // dopo `start`, e arriva dopo: il ritardo di chi riceve allunga, non
    // accorcia. Il limite è esatto, senza margine: il worker confronta istanti
    // (`now >= next_heartbeat`, con `next_heartbeat` = invio di prima + 1 s), e
    // la risoluzione del timer (circa 15,6 ms su Windows) ritarda solo il tick
    // in cui il confronto si fa, non lo anticipa mai.
    let closer = vehicle.clone();
    let mut gcs_heartbeats = Vec::new();
    let deadline = Instant::now() + LONG_WAIT;
    thread::spawn(move || {
        thread::sleep(deadline.saturating_duration_since(Instant::now()));
        closer.close();
    });
    while let Ok((h, m)) = vehicle.recv() {
        if let MavMessage::HEARTBEAT(hb) = m {
            if hb.mavtype == MavType::MAV_TYPE_GCS {
                gcs_heartbeats.push((start.elapsed(), h, hb));
                if gcs_heartbeats.len() == 3 {
                    break;
                }
            }
        }
    }
    assert_eq!(gcs_heartbeats.len(), 3, "heartbeat della GCS");
    let (_, h, hb) = &gcs_heartbeats[0];
    assert_eq!((h.system_id, h.component_id), (255, 190));
    assert_eq!(hb.autopilot, MavAutopilot::MAV_AUTOPILOT_INVALID);
    assert_eq!(hb.system_status, MavState::MAV_STATE_ACTIVE);
    let third_at = gcs_heartbeats[2].0;
    assert!(
        third_at >= Duration::from_secs(2),
        "terzo heartbeat a {third_at:?}"
    );
}

#[test]
fn battery_expires_when_the_board_goes_silent() {
    let (gcs_end, vehicle) = memory_pair();
    let gcs = Gcs::start_with(gcs_end, no_update());
    let mut voltages = [u16::MAX; 10];
    voltages[0] = 11_820;
    vehicle
        .send(&header(1, 1, 0), &ardupilot_heartbeat())
        .unwrap();
    let sent = Instant::now();
    vehicle
        .send(
            &header(1, 1, 1),
            &MavMessage::BATTERY_STATUS(BATTERY_STATUS_DATA {
                voltages,
                current_battery: 31,
                ..BATTERY_STATUS_DATA::DEFAULT
            }),
        )
        .unwrap();
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.vehicle.battery.is_some()));

    // Nessun messaggio dopo: il valore vale fino a 6 s dalla conferma, poi
    // sparisce da solo. La sparizione si vede, al più, in ritardo: vista prima
    // dei 6 s dall'invio vorrebbe dire sparita prima.
    let gone = first_seen(&gcs, |s| s.vehicle.battery.is_none()).expect("batteria ancora visibile");
    assert!(
        gone - sent >= Duration::from_secs(6),
        "sparita dopo {:?}",
        gone - sent
    );
}

#[test]
fn lost_after_three_seconds_then_back() {
    let (gcs_end, vehicle) = memory_pair();
    let gcs = Gcs::start_with(gcs_end, no_update());

    // Tre heartbeat a un secondo l'uno dall'altro: la scheda è viva.
    let mut last_sent = Instant::now();
    for seq in 0..3 {
        if seq > 0 {
            thread::sleep(Duration::from_secs(1));
        }
        last_sent = Instant::now();
        vehicle
            .send(&header(1, 1, seq), &ardupilot_heartbeat())
            .unwrap();
    }
    assert!(wait_for(&gcs, LONG_WAIT, is(LinkState::Connected)));

    // Poi più niente: Lost dopo 3 s dall'ultimo heartbeat, non prima. Lost si
    // vede, al più, in ritardo.
    let lost = first_seen(&gcs, is(LinkState::Lost)).expect("mai Lost");
    assert!(
        lost - last_sent >= Duration::from_secs(3),
        "Lost dopo {:?}",
        lost - last_sent
    );

    vehicle
        .send(&header(1, 1, 3), &ardupilot_heartbeat())
        .unwrap();
    assert!(wait_for(&gcs, LONG_WAIT, is(LinkState::Connected)));
}

#[test]
fn counts_lost_packets() {
    let (gcs_end, vehicle) = memory_pair();
    let gcs = Gcs::start_with(gcs_end, no_update());

    // 100 sequenze, 10 non arrivano; poi un segno (sequenza 100): quando la
    // GCS l'ha letto, ha letto anche tutto il resto. Le perdite si leggono
    // con il segno, nella stessa lettura. Il conto delle frequenze, che
    // dipende dal momento della lettura, lo provano i test di `link` con
    // istanti virtuali.
    for seq in 0u8..=99 {
        if seq % 10 == 5 {
            continue;
        }
        vehicle
            .send(&header(1, 1, seq), &ardupilot_heartbeat())
            .unwrap();
    }
    vehicle
        .send(&header(1, 1, 100), &mark("segno: perdite"))
        .unwrap();
    let read = mark_read("segno: perdite");
    let (_, loss) =
        first_value(&gcs, |s| read(s).then_some(s.link.loss_percent)).expect("il segno non arriva");
    // 10 mancanti su 101 attesi.
    assert!((9.0..=11.0).contains(&loss), "loss_percent = {loss}");
}

#[test]
fn udp_port_in_use_is_reported() {
    let busy = UdpSocket::bind("127.0.0.1:0").unwrap();
    let listen = busy.local_addr().unwrap();
    let gcs = Gcs::start(no_update());

    gcs.send(Command::Connect(Endpoint::Udp { listen }));

    assert!(wait_for(&gcs, LONG_WAIT, |s| matches!(
        s.link.state,
        LinkState::Failed(_)
    )));
    let error = LinkError::PortInUse(listen.port());
    assert_eq!(state(&gcs), LinkState::Failed(error.clone()));
    assert!(error.to_string().contains("usata da un altro programma"));
}

#[test]
fn empty_udp_datagram_does_not_close_the_link() {
    // Un host qualunque della rete manda un datagramma vuoto alla porta della
    // GCS, prima che arrivi la scheda e poi con la scheda collegata.
    // Prima della scheda, dopo il datagramma vuoto lo stesso host manda un
    // messaggio vero: la GCS risponde all'ultimo messaggio letto, e quando
    // l'host riceve il suo heartbeat la GCS ha letto anche il vuoto.
    let (gcs, listen) = listening_gcs();
    let lan = UdpSocket::bind("127.0.0.1:0").unwrap();
    lan.set_read_timeout(Some(LONG_WAIT)).unwrap();
    let mut marker = Vec::new();
    mavlink::write_versioned_msg(
        &mut marker,
        MavlinkVersion::V2,
        header(200, 1, 0),
        &MavMessage::SYSTEM_TIME(SYSTEM_TIME_DATA::DEFAULT),
    )
    .unwrap();
    lan.send_to(&[], listen).unwrap();
    lan.send_to(&marker, listen).unwrap();
    let mut buf = [0u8; 300];
    let (_, from) = lan.recv_from(&mut buf).expect("la GCS non risponde");
    assert_eq!(from.port(), listen.port());
    assert_eq!(state(&gcs), LinkState::WaitingForVehicle);

    // Con la scheda seguita, l'host è un altro indirizzo: i suoi due
    // datagrammi si scartano e si contano, e il collegamento resta. Lo stato
    // `Connected` si vede prima che il trasporto abbia fissato la scheda: si
    // aspetta la versione del firmware, risposta a una richiesta che la GCS
    // manda dopo averla fissata.
    let vehicle = FakeVehicle::spawn_udp(listen);
    assert!(wait_for(&gcs, LONG_WAIT, |s| {
        s.link.state == LinkState::Connected && s.vehicle.firmware.is_some()
    }));
    let before = gcs.read(|s| s.link.ignored_datagrams);
    lan.send_to(&[], listen).unwrap();
    lan.send_to(&marker, listen).unwrap();
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.link.ignored_datagrams >= before + 2));
    assert_eq!(state(&gcs), LinkState::Connected);
    vehicle.stop();
}

#[test]
fn state_after_send_is_never_older_than_the_last_command() {
    let gcs = Gcs::start(no_update());
    let listen = free_udp_addr();
    for i in 0..1000 {
        let connect = i % 2 == 0;
        gcs.send(if connect {
            Command::Connect(Endpoint::Udp { listen })
        } else {
            Command::Disconnect
        });
        // Il worker può essere ancora dentro uno dei comandi di prima: quello
        // che pubblica non deve coprire lo stato dell'ultimo comando.
        for _ in 0..10 {
            let s = state(&gcs);
            let current = if connect {
                s != LinkState::Disconnected
            } else {
                s == LinkState::Disconnected
            };
            assert!(current, "comando {i} (Connect: {connect}): stato {s:?}");
        }
    }
}

#[test]
fn state_of_a_send_inside_read_is_shown_when_the_read_ends() {
    let gcs = Gcs::start(no_update());
    let listen = free_udp_addr();
    for i in 0..1000 {
        let connect = i % 2 == 0;
        // Come un pulsante premuto mentre l'interfaccia disegna: dentro la
        // `read` il lock è preso, lo stato si mostra quando la `read` finisce.
        gcs.read(|_| {
            gcs.send(if connect {
                Command::Connect(Endpoint::Udp { listen })
            } else {
                Command::Disconnect
            })
        });
        let s = state(&gcs);
        let current = if connect {
            s != LinkState::Disconnected
        } else {
            s == LinkState::Disconnected
        };
        assert!(current, "comando {i} (Connect: {connect}): stato {s:?}");
    }
}

/// Un indirizzo locale che non risponde, senza bisogno della rete: un listener
/// che non accetta, con la coda delle connessioni piena. Un `connect` in più
/// resta senza risposta (Linux scarta il SYN; Windows risponde con un reset e
/// riprova per circa 2 s) finché la coda è piena.
struct Unresponsive {
    addr: SocketAddr,
    listener: TcpListener,
    _queued: Vec<TcpStream>,
}

impl Unresponsive {
    /// Svuota la coda: il prossimo SYN di un `connect` ancora in corso trova
    /// posto e il `connect` riesce. Tutta, perché Windows torna a rispondere
    /// solo quando la coda è scesa ben sotto il limite (misurato: con 10 posti
    /// liberi su 128 no, con 32 sì); il SYN lo ripete a 0,5, 1 e 1,5 s.
    fn drain(&self) {
        self.listener.set_nonblocking(true).unwrap();
        loop {
            match self.listener.accept() {
                Ok(_) => {}
                Err(e) if e.kind() == io::ErrorKind::WouldBlock => return,
                Err(e) => panic!("svuotando la coda di {}: {e}", self.addr),
            }
        }
    }
}

fn unresponsive_tcp() -> Unresponsive {
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let addr = listener.local_addr().unwrap();
    let mut queued = Vec::new();
    loop {
        match TcpStream::connect_timeout(&addr, Duration::from_millis(100)) {
            Ok(stream) => queued.push(stream),
            Err(e) if e.kind() == io::ErrorKind::TimedOut => {
                return Unresponsive {
                    addr,
                    listener,
                    _queued: queued,
                };
            }
            Err(e) => panic!("riempiendo la coda di {addr}: {e}"),
        }
        assert!(queued.len() < 10_000, "la coda di {addr} non si riempie");
    }
}

fn logged_not_connected(s: &Shared) -> bool {
    s.write_log
        .iter()
        .any(|(n, r)| n == "BATT_CAPACITY" && *r == Err(WriteError::NotConnected))
}

/// Una GCS che tiene gli stati del collegamento nell'ordine in cui il worker
/// li pubblica, senza ripetere quello di prima. Li legge `on_update`, che il
/// worker chiama sul suo thread alla fine di un giro in cui ha pubblicato, al
/// più 30 volte al secondo: può mancare uno stato sostituito prima della
/// chiamata dopo. Lost dopo un tentativo TCP fallito non manca: resta almeno
/// fino al giro in cui parte il tentativo dopo, 2 s più tardi, e alla fine di
/// quel giro la chiamata è dovuta. La chiamata legge con un `Reader`, che non
/// tiene il `Gcs`: il `Gcs` cade sempre sul thread del test, mai su quello
/// del worker.
fn recording_gcs() -> (Gcs, Arc<Mutex<Vec<LinkState>>>) {
    let states = Arc::new(Mutex::new(Vec::new()));
    let reader: Arc<OnceLock<Reader>> = Arc::new(OnceLock::new());
    let on_update = {
        let (states, reader) = (states.clone(), reader.clone());
        Box::new(move || {
            // Le chiamate prima che il lettore ci sia non registrano niente.
            let Some(reader) = reader.get() else {
                return;
            };
            let now = reader.read(|s| s.link.state.clone());
            let mut states = lock(&states);
            if states.last() != Some(&now) {
                states.push(now);
            }
        })
    };
    let gcs = Gcs::start(on_update);
    let _ = reader.set(gcs.reader());
    (gcs, states)
}

/// Una prova di `tcp_connect_does_not_block_reader`: `Ok` se il primo
/// tentativo era in corso quando la lettura è tornata e quando il worker ha
/// risposto. `Err`, con il motivo, se il primo tentativo è finito da solo,
/// senza risposta, prima della lettura o prima che il test svuotasse la coda
/// (con il thread del test fermo oltre l'ultimo SYN ripetuto): la prova non
/// dice niente.
fn read_during_a_tcp_attempt() -> Result<(), String> {
    let silent = unresponsive_tcp();
    let (gcs, states) = recording_gcs();
    gcs.send(Command::Connect(Endpoint::Tcp {
        remote: silent.addr,
    }));
    gcs.send(set_capacity(5000.0));
    // La voce del registro la scrive solo il worker.
    assert!(
        wait_for(&gcs, LONG_WAIT, logged_not_connected),
        "il worker non risponde"
    );
    let read = state(&gcs);
    if read != LinkState::Connecting {
        return Err(format!(
            "lettura {read:?}: il primo tentativo era già finito"
        ));
    }
    // Il primo tentativo può riuscire solo da qui in poi. Se riesce (da
    // Connecting a WaitingForVehicle senza Lost in mezzo: un tentativo nuovo
    // passa da Lost), era in corso quando la lettura e il worker hanno
    // risposto.
    silent.drain();
    // Il primo stato registrato dopo Connecting; gli stati si aggiungono
    // soltanto, e non cambia più.
    let outcome = || {
        lock(&states)
            .iter()
            .find(|s| !matches!(s, LinkState::Disconnected | LinkState::Connecting))
            .cloned()
    };
    assert!(
        wait_until(LONG_WAIT, || outcome().is_some()),
        "nessun esito del tentativo: {:?}",
        lock(&states)
    );
    match outcome() {
        Some(LinkState::WaitingForVehicle) => Ok(()),
        Some(LinkState::Lost) => Err(format!(
            "il primo tentativo è finito prima che la coda si svuotasse: {:?}",
            lock(&states)
        )),
        other => panic!("esito del tentativo: {other:?}"),
    }
}

#[test]
fn tcp_connect_does_not_block_reader() {
    // Un tentativo verso la coda piena non può riuscire finché il test non la
    // svuota: se riesce dopo, la lettura (e la risposta del worker a una
    // scrittura) sono venute mentre era in corso, senza misurare durate. Un
    // tentativo che finisce da solo prima (dura circa 2 s) non prova niente, e
    // la prova si ripete. Una lettura che aspettasse il tentativo tornerebbe
    // sempre dopo la sua fine, con la coda ancora piena: nessuna prova
    // riuscirebbe. Il test deve svuotare la coda prima dell'ultimo SYN
    // ripetuto da Windows (1,5 s): con 24 cicli a vuoto su 22 processori
    // logici e altre compilazioni, circa 6 prove su 10 arrivano tardi
    // (misurato: 2 serie su 20 con 5 prove tutte mute). Da qui le 20 prove.
    until_valid_in(20, read_during_a_tcp_attempt);
}

#[test]
fn tcp_attempt_without_answer_ends_in_lost_with_the_reason() {
    let silent = unresponsive_tcp();
    let gcs = Gcs::start(no_update());
    let start = Instant::now();
    gcs.send(Command::Connect(Endpoint::Tcp {
        remote: silent.addr,
    }));
    // `connect` si arrende dopo circa 2 s: collegamento perso, con il motivo,
    // e nuovi tentativi. Non prima: l'indirizzo non rispondeva davvero (vedi
    // `first_seen`: lo si vede in ritardo, mai in anticipo).
    let reason = LinkError::Unreachable(silent.addr.to_string()).to_string();
    let lost = first_seen(&gcs, |s| {
        s.link.state == LinkState::Lost && s.link.hint.as_deref() == Some(reason.as_str())
    })
    .expect("il tentativo non finisce");
    assert!(
        lost - start >= Duration::from_millis(1900),
        "senza risposta solo per {:?}",
        lost - start
    );
}

#[test]
fn disconnect_does_not_wait_for_tcp_attempts() {
    let silent = unresponsive_tcp();
    let gcs = Gcs::start(no_update());
    // Dieci Connect di fila verso l'indirizzo che non risponde: ognuno lascia
    // il tentativo di prima (circa 2 s l'uno). Poi Disconnect e una scrittura,
    // la cui voce del registro la scrive solo il worker. Un worker fermo
    // dentro ogni tentativo ci arriverebbe dopo almeno 18 s, ben oltre
    // l'attesa: la prova non dipende dal carico del sistema.
    for _ in 0..10 {
        gcs.send(Command::Connect(Endpoint::Tcp {
            remote: silent.addr,
        }));
    }
    let last_connect = Instant::now();
    gcs.send(Command::Disconnect);
    gcs.send(set_capacity(5000.0));
    assert!(
        wait_for(&gcs, LONG_WAIT, |s| {
            s.link.state == LinkState::Disconnected && logged_not_connected(s)
        }),
        "il worker aspetta i tentativi: {:?}",
        state(&gcs)
    );

    // I tentativi lasciati finiscono circa 2 s dopo l'ultimo Connect: i loro
    // esiti si scartano. Una pausa che fa parte della prova: si guarda dopo.
    thread::sleep(Duration::from_secs(3).saturating_sub(last_connect.elapsed()));
    let after = gcs.read(|s| (s.link.state.clone(), s.link.hint.clone()));
    assert_eq!(after, (LinkState::Disconnected, None));
}

#[test]
fn tcp_send_gives_up_when_the_peer_does_not_read() {
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let remote = listener.local_addr().unwrap();
    let t = transport::open(&Endpoint::Tcp { remote }).unwrap();
    // La scheda accetta e non legge: i buffer si riempiono.
    let _peer = accept_within(&listener, LONG_WAIT);
    let (done_tx, done_rx) = mpsc::channel();
    thread::spawn(move || {
        let text = MavMessage::STATUSTEXT(STATUSTEXT_DATA {
            text: CharArray::from("x".repeat(50).as_str()),
            ..STATUSTEXT_DATA::DEFAULT
        });
        loop {
            let started = Instant::now();
            if let Err(e) = t.send(&header(255, 190, 0), &text) {
                let _ = done_tx.send((e.kind(), started.elapsed()));
                return;
            }
        }
    });
    // Senza un limite all'invio resterebbe fermo per sempre.
    let (kind, blocked) = done_rx
        .recv_timeout(Duration::from_secs(20))
        .expect("invio ancora fermo dopo 20 s");
    assert!(
        matches!(kind, io::ErrorKind::TimedOut | io::ErrorKind::WouldBlock),
        "{kind:?}"
    );
    // Il limite è 1 s: anche con il sistema carico, ben sotto i 20 s di sopra.
    assert!(
        blocked < Duration::from_secs(5),
        "invio fermo per {blocked:?}"
    );
}

/// Accetta un client entro `timeout`, senza restare fermi se non arriva.
fn accept_within(listener: &TcpListener, timeout: Duration) -> TcpStream {
    listener.set_nonblocking(true).unwrap();
    let deadline = Instant::now() + timeout;
    loop {
        match listener.accept() {
            Ok((stream, _)) => {
                stream.set_nonblocking(false).unwrap();
                return stream;
            }
            Err(_) if Instant::now() < deadline => thread::sleep(Duration::from_millis(10)),
            Err(e) => panic!("nessun client: {e}"),
        }
    }
}

/// La scheda `system` dall'altra parte del TCP manda un heartbeat ArduPilot.
fn board_heartbeat(peer: &mut TcpStream, system: u32, sequence: u8) {
    board_send(peer, system, sequence, &ardupilot_heartbeat());
}

/// La scheda `system` dall'altra parte del TCP manda `m`.
fn board_send(peer: &mut TcpStream, system: u32, sequence: u8, m: &MavMessage) {
    mavlink::write_versioned_msg(peer, MavlinkVersion::V2, header(system, 1, sequence), m).unwrap();
}

/// La GCS collegata in TCP alla scheda 1, che manda l'heartbeat e poi `then`,
/// e chiude il socket (un riavvio) quando la GCS è collegata e `seen` è vera:
/// restano il listener, che riceverà il nuovo tentativo, e la GCS in Lost.
fn tcp_board_that_closes(
    then: &[MavMessage],
    seen: impl Fn(&Shared) -> bool,
) -> (Gcs, TcpListener) {
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let remote = listener.local_addr().unwrap();
    let gcs = Gcs::start(no_update());
    gcs.send(Command::Connect(Endpoint::Tcp { remote }));

    let mut peer = accept_within(&listener, LONG_WAIT);
    board_heartbeat(&mut peer, 1, 0);
    for (sequence, m) in (1..).zip(then) {
        board_send(&mut peer, 1, sequence, m);
    }
    assert!(wait_for(&gcs, LONG_WAIT, |s| {
        s.link.state == LinkState::Connected && seen(s)
    }));
    drop(peer);
    assert!(wait_for(&gcs, LONG_WAIT, is(LinkState::Lost)));
    (gcs, listener)
}

#[test]
fn tcp_reconnects_after_peer_close() {
    let (gcs, listener) = tcp_board_that_closes(&[], |_| true);

    // Senza altri comandi la GCS riprova e torna collegata. La riapertura non
    // è un heartbeat tornato dopo un buco: il collegamento è nuovo.
    let mut peer = accept_within(&listener, LONG_WAIT);
    board_heartbeat(&mut peer, 1, 0);
    assert!(wait_for(&gcs, LONG_WAIT, is(LinkState::Connected)));
    let (resumed, loss) = gcs.read(|s| (s.link.resumed_after_gap, s.link.loss_percent));
    assert_eq!((resumed, loss), (0, 0.0));
}

#[test]
fn tcp_reopen_recognises_a_different_board() {
    // La scheda 1 manda la sua versione, un testo e un parametro suo: niente
    // che scada da solo, così quello che si vede dopo la riapertura dice
    // davvero che la scheda 2 non l'ha ereditato.
    let board1 = [
        MavMessage::AUTOPILOT_VERSION(AUTOPILOT_VERSION_DATA {
            flight_sw_version: 0x0407_00FF,
            uid: 1,
            ..AUTOPILOT_VERSION_DATA::DEFAULT
        }),
        mark("testo della scheda 1"),
        MavMessage::PARAM_VALUE(PARAM_VALUE_DATA {
            param_value: 7.0,
            param_count: 1,
            param_index: 0,
            param_id: CharArray::from("BOARD1_ONLY"),
            param_type: MavParamType::MAV_PARAM_TYPE_REAL32,
        }),
    ];
    let board1_text = mark_read("testo della scheda 1");
    let (gcs, listener) = tcp_board_that_closes(&board1, |s| {
        s.vehicle.firmware.is_some() && board1_text(s) && s.params.get("BOARD1_ONLY").is_some()
    });

    // Allo stesso indirizzo ora risponde un'altra scheda, il sistema 2.
    let mut peer = accept_within(&listener, LONG_WAIT);
    board_heartbeat(&mut peer, 2, 0);
    // Lo scaricamento riparte per la scheda nuova.
    assert!(
        wait_for(&gcs, LONG_WAIT, |s| {
            s.link.state == LinkState::Connected
                && matches!(s.params.state(), Download::Running { .. })
        }),
        "la scheda nuova non è riconosciuta: {:?}",
        gcs.read(|s| (s.link.state.clone(), s.link.target))
    );
    // Niente della scheda 1 passa per la scheda 2: né la sua versione, né i
    // suoi testi, né i suoi parametri. La scheda 2 non risponde alla
    // richiesta della versione.
    gcs.read(|s| {
        assert_eq!(s.link.target, Some((2, 1)));
        assert_eq!(s.link.board_changes, 1);
        assert_eq!(s.vehicle.firmware, None, "versione della scheda 1");
        assert!(!board1_text(s), "testo della scheda 1");
        assert!(
            s.params.get("BOARD1_ONLY").is_none(),
            "parametro della scheda 1"
        );
    });
}

#[test]
fn tcp_disconnect_stops_retrying() {
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let remote = listener.local_addr().unwrap();
    let gcs = Gcs::start(no_update());
    gcs.send(Command::Connect(Endpoint::Tcp { remote }));

    // La scheda chiude subito ogni collegamento: la GCS riprova.
    drop(accept_within(&listener, LONG_WAIT));
    assert!(wait_for(&gcs, LONG_WAIT, is(LinkState::Lost)));
    drop(accept_within(&listener, LONG_WAIT));

    gcs.send(Command::Disconnect);
    // Una pausa che fa parte della prova: più dei 2 s fra un tentativo e
    // l'altro, e nessun tentativo arriva.
    thread::sleep(Duration::from_secs(3));
    assert!(
        listener.accept().is_err(),
        "nuovo tentativo dopo Disconnect"
    );
    assert_eq!(state(&gcs), LinkState::Disconnected);
}

#[test]
fn sequence_restart_after_gap_is_not_loss() {
    // Un buco di più di 2 s, e la sequenza riparte da 0: non è una perdita.
    // Che il buco resti sotto i 3 s di Lost lo dice un limite misurato dal
    // test: una prova in cui non lo esclude non dice niente e si ripete (vedi
    // `until_valid`).
    until_valid(sequence_restart_after_gap);
}

/// Una prova di `sequence_restart_after_gap_is_not_loss`; `Err` con il motivo
/// se non dice niente.
fn sequence_restart_after_gap() -> Result<(), String> {
    let (gcs_end, vehicle) = memory_pair();
    let gcs = Gcs::start_with(gcs_end, no_update());
    for seq in 100..=110 {
        vehicle
            .send(&header(1, 1, seq), &ardupilot_heartbeat())
            .unwrap();
    }
    assert!(wait_for(&gcs, LONG_WAIT, is(LinkState::Connected)));
    // L'ultimo heartbeat prima del buco, con un segno dopo: quando la GCS ha
    // letto il segno ha letto anche lui, dopo `sent` e prima di `read`.
    let sent = Instant::now();
    vehicle
        .send(&header(1, 1, 111), &ardupilot_heartbeat())
        .unwrap();
    vehicle
        .send(&header(1, 1, 112), &mark("segno: prima del buco"))
        .unwrap();
    assert!(wait_for(
        &gcs,
        LONG_WAIT,
        mark_read("segno: prima del buco")
    ));
    let read = Instant::now();
    // Il buco che la GCS vede supera 2,1 s: il ritardo del test lo allunga
    // soltanto (la pausa fa parte della prova).
    thread::sleep(Duration::from_millis(2100).saturating_sub(read.elapsed()));
    for seq in 0..3 {
        vehicle
            .send(&header(1, 1, seq), &ardupilot_heartbeat())
            .unwrap();
    }
    // Ogni tick prima di trattare l'heartbeat tornato ha visto meno silenzio
    // di `sent.elapsed()`, e dopo la scheda tace: letto tutto entro 3 s da
    // `sent`, Lost è escluso.
    let deadline = sent + LOST_AFTER;
    let left = || deadline.saturating_duration_since(Instant::now());
    let resumed = wait_for(&gcs, left(), |s| s.link.resumed_after_gap == 1);
    let (state, loss) = gcs.read(|s| (s.link.state.clone(), s.link.loss_percent));
    let last = sent.elapsed();
    if last > LOST_AFTER {
        return Err(format!(
            "ultima lettura {last:?} dopo l'heartbeat di prima: Lost possibile; \
             ripresa {resumed}, {state:?}, perdite {loss}"
        ));
    }
    assert!(resumed, "ripresa non contata");
    assert_eq!(state, LinkState::Connected);
    assert_eq!(loss, 0.0);
    Ok(())
}

#[test]
fn send_inside_read_returns() {
    let gcs = Arc::new(Gcs::start(no_update()));
    let (done_tx, done_rx) = mpsc::channel();
    let ui = gcs.clone();
    // Come l'interfaccia: un pulsante premuto mentre disegna dentro `read`.
    thread::spawn(move || {
        ui.read(|_| {
            ui.send(Command::Connect(Endpoint::Udp {
                listen: free_udp_addr(),
            }));
            ui.send(Command::Disconnect);
        });
        let _ = done_tx.send(());
    });
    assert!(
        done_rx.recv_timeout(LONG_WAIT).is_ok(),
        "send dentro read non è tornato"
    );
    assert!(wait_for(&gcs, LONG_WAIT, is(LinkState::Disconnected)));
}

#[test]
fn reconnect_same_udp_port() {
    let (gcs, listen) = listening_gcs();

    // Lo stesso indirizzo una seconda volta: la porta è ancora nostra, non "occupata".
    let opened = |s: &Shared| {
        matches!(
            s.link.state,
            LinkState::WaitingForVehicle | LinkState::Failed(_)
        )
    };
    gcs.send(Command::Connect(Endpoint::Udp { listen }));
    assert!(wait_for(&gcs, LONG_WAIT, opened));
    assert_eq!(state(&gcs), LinkState::WaitingForVehicle);

    // Scollega e ricollega subito.
    gcs.send(Command::Disconnect);
    gcs.send(Command::Connect(Endpoint::Udp { listen }));
    assert!(wait_for(&gcs, LONG_WAIT, opened));
    assert_eq!(state(&gcs), LinkState::WaitingForVehicle);

    // Il socket riaperto riceve davvero.
    let vehicle = FakeVehicle::spawn_udp(listen);
    assert!(wait_for(&gcs, LONG_WAIT, is(LinkState::Connected)));
    vehicle.stop();
}

#[test]
fn tcp_silent_peer_gives_hint() {
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let remote = listener.local_addr().unwrap();
    let gcs = Gcs::start(no_update());

    let sent = Instant::now();
    gcs.send(Command::Connect(Endpoint::Tcp { remote }));
    let _peer = accept_within(&listener, LONG_WAIT);
    assert!(wait_for(&gcs, LONG_WAIT, is(LinkState::WaitingForVehicle)));

    // Il suggerimento dopo 5 s dall'apertura, non prima: si vede, al più, in
    // ritardo, e l'apertura viene dopo il comando.
    let hinted = first_seen(&gcs, |s| {
        s.link.hint.as_deref() == Some(TCP_SINGLE_CLIENT_HINT)
    })
    .expect("nessun suggerimento");
    assert!(
        hinted - sent >= Duration::from_secs(5),
        "suggerimento dopo {:?}",
        hinted - sent
    );
    assert_eq!(state(&gcs), LinkState::WaitingForVehicle);
    assert_eq!(
        TCP_SINGLE_CLIENT_HINT,
        "Nessuna risposta: la porta TCP 5760 accetta un solo client, chiudi Mission Planner o gli script"
    );
}

/// UDP non ha timeout di lettura: senza il risveglio di `close` il thread che
/// riceve resterebbe fermo per sempre. Che la porta si liberi, entro
/// `LONG_WAIT`, prova che è stato svegliato; quanto in fretta non si misura.
#[test]
fn disconnect_wakes_udp_reader() {
    let (gcs, listen) = listening_gcs();
    // Non arriva niente: il thread che riceve è fermo in attesa (la pausa fa
    // parte della prova).
    thread::sleep(Duration::from_millis(300));

    let start = Instant::now();
    gcs.send(Command::Disconnect);
    assert!(wait_for(&gcs, LONG_WAIT, is(LinkState::Disconnected)));
    // La porta si libera solo quando il worker ha svegliato e atteso il thread
    // che riceve. Senza il risveglio non si libererebbe mai: qui non arriva
    // nessun datagramma.
    while UdpSocket::bind(listen).is_err() {
        assert!(
            start.elapsed() < LONG_WAIT,
            "porta {listen} ancora occupata"
        );
        thread::sleep(Duration::from_millis(2));
    }
}

/// TCP tiene il suo timeout di lettura di 100 ms: a ogni scadenza il thread
/// che riceve guarda se c'è stato `close` (su Windows `close` non sveglia una
/// lettura in attesa, vedi `TcpTransport`). Che il worker, che lo aspetta,
/// arrivi al comando dopo entro `LONG_WAIT` prova che la lettura ha visto
/// `close` e si è fermata: senza quel controllo, con la scheda aperta e muta,
/// non tornerebbe mai. Quanto in fretta non si misura.
#[test]
fn tcp_disconnect_stops_reader() {
    let first = TcpListener::bind("127.0.0.1:0").unwrap();
    let second = TcpListener::bind("127.0.0.1:0").unwrap();
    let gcs = Gcs::start(no_update());
    gcs.send(Command::Connect(Endpoint::Tcp {
        remote: first.local_addr().unwrap(),
    }));
    // La scheda accetta e poi tace senza chiudere, come una irraggiungibile.
    let _silent = accept_within(&first, LONG_WAIT);
    assert!(wait_for(&gcs, LONG_WAIT, is(LinkState::WaitingForVehicle)));
    // Il thread che riceve è fermo nella lettura (la pausa fa parte della
    // prova).
    thread::sleep(Duration::from_millis(300));

    gcs.send(Command::Disconnect);
    assert!(wait_for(&gcs, LONG_WAIT, is(LinkState::Disconnected)));
    // Il comando dopo passa solo quando il worker ha chiuso davvero il primo
    // collegamento, thread che riceve compreso: con una lettura che non si
    // sveglia non passerebbe mai.
    gcs.send(Command::Connect(Endpoint::Tcp {
        remote: second.local_addr().unwrap(),
    }));
    let _next = accept_within(&second, LONG_WAIT);
    assert!(wait_for(&gcs, LONG_WAIT, is(LinkState::WaitingForVehicle)));
}

#[test]
fn on_update_at_most_30_per_second() {
    let calls = Arc::new(AtomicUsize::new(0));
    let counter = calls.clone();
    let start = Instant::now();
    let gcs = Gcs::start(Box::new(move || {
        counter.fetch_add(1, Ordering::Relaxed);
    }));

    // Ogni comando cambia lo stato condiviso, centinaia di volte al secondo,
    // per almeno 1 s e finché le chiamate non sono almeno 10.
    let deadline = start + LONG_WAIT;
    while start.elapsed() < Duration::from_secs(1)
        || (calls.load(Ordering::Relaxed) < 10 && Instant::now() < deadline)
    {
        gcs.send(Command::Disconnect);
        thread::sleep(Duration::from_millis(1));
    }

    let n = calls.load(Ordering::Relaxed);
    let max = (start.elapsed().as_secs_f64() * 30.0).floor() as usize + 1;
    assert!((10..=max).contains(&n), "{n} chiamate, massimo {max}");
}

#[test]
fn fake_vehicle_over_udp_connects_and_pauses() {
    let (gcs, listen) = listening_gcs();

    let vehicle = FakeVehicle::spawn_udp(listen);
    assert!(wait_for(&gcs, LONG_WAIT, is(LinkState::Connected)));
    assert_eq!(gcs.read(|s| s.link.target), Some((1, 1)));

    // Come un riavvio della scheda: niente heartbeat finché la GCS non è in
    // Lost, poi la ripresa.
    vehicle.pause_heartbeat(HELD_PAUSE);
    assert!(wait_for(&gcs, LONG_WAIT, is(LinkState::Lost)));
    vehicle.end_pause();
    assert!(wait_for(&gcs, LONG_WAIT, is(LinkState::Connected)));
    vehicle.stop();
}

/// Un COMMAND_LONG `cmd`.
fn is_command(cmd: MavCmd) -> impl Fn(&MavMessage) -> bool {
    move |m| matches!(m, MavMessage::COMMAND_LONG(c) if c.command == cmd)
}

fn legacy_count(vehicle: &FakeVehicle) -> usize {
    count(&vehicle.received(), is_legacy_request)
}

fn command_long_count(vehicle: &FakeVehicle, cmd: MavCmd) -> usize {
    count(&vehicle.received(), is_command(cmd))
}

fn wait_until(timeout: Duration, cond: impl Fn() -> bool) -> bool {
    wait_value(timeout, || cond().then_some(())).is_some()
}

/// Il primo valore di `f`, riprovando fino a `timeout`.
fn wait_value<T>(timeout: Duration, f: impl Fn() -> Option<T>) -> Option<T> {
    let deadline = Instant::now() + timeout;
    loop {
        if let Some(value) = f() {
            return Some(value);
        }
        if Instant::now() >= deadline {
            return None;
        }
        thread::sleep(Duration::from_millis(10));
    }
}

/// Quanti heartbeat della GCS, dopo un suo messaggio, servono perché la
/// scheda abbia ricevuto tutto quello che la GCS ha mandato fino a 2 s dopo
/// quel messaggio (l'attesa dell'ACK prima del ripiego), con qualunque
/// carico. La GCS manda al più un heartbeat al secondo, e mai prima di un
/// secondo dopo il precedente: il terzo dopo il messaggio parte almeno 2 s
/// dopo di lui. Nello stesso giro del worker l'heartbeat parte prima del
/// ripiego; il quarto parte in un giro dopo. La scheda riceve nell'ordine di
/// invio.
const HEARTBEATS_PAST_ACK_WAIT: usize = 4;

/// L'attesa dell'ACK dei comandi di intervallo prima del ripiego (`ACK_WAIT`
/// nel collegamento).
const ACK_WAIT: Duration = Duration::from_secs(2);

fn connected_to_fake() -> (Gcs, FakeVehicle) {
    let (gcs, listen) = listening_gcs();
    let vehicle = FakeVehicle::spawn_udp(listen);
    assert!(wait_for(&gcs, LONG_WAIT, is(LinkState::Connected)));
    (gcs, vehicle)
}

#[test]
fn requests_streams_on_connect() {
    // Con gli ACK il ripiego non serve e non parte. Un ACK trattato dopo i 2 s
    // di attesa, per il carico, lo fa partire a ragione: una prova in cui non
    // si esclude non dice niente e si ripete (vedi `until_valid`).
    until_valid(streams_requested_without_fallback);
}

/// Una prova di `requests_streams_on_connect`; `Err` con il motivo se non
/// dice niente.
fn streams_requested_without_fallback() -> Result<(), String> {
    let (gcs, listen) = listening_gcs();
    // La GCS chiede i flussi quando legge il primo heartbeat del finto, che
    // parte dopo `spawned`: l'attesa dell'ACK scade almeno 2 s dopo.
    let spawned = Instant::now();
    let vehicle = FakeVehicle::spawn_udp(listen);
    assert!(wait_for(&gcs, LONG_WAIT, is(LinkState::Connected)));
    // Il finto manda ATTITUDE solo dopo l'ACK accettato del suo intervallo, e
    // la GCS legge nell'ordine: quando mostra ATTITUDE ha trattato quell'ACK.
    let acked = first_seen(&gcs, |s| s.vehicle.attitude.is_some()).expect("nessun ATTITUDE");
    let acked = acked - spawned;
    if acked >= ACK_WAIT {
        return Err(format!(
            "ACK visto {acked:?} dopo l'avvio: forse trattato dopo la scadenza"
        ));
    }
    // Il ripiego, se partisse, partirebbe entro 2 s dalla richiesta della
    // versione, l'ultima del giro (vedi `HEARTBEATS_PAST_ACK_WAIT`).
    let version = is_command(MavCmd::MAV_CMD_REQUEST_MESSAGE);
    let sent = wait_value(LONG_WAIT, || {
        up_to_heartbeat_after(&vehicle.received(), &version, HEARTBEATS_PAST_ACK_WAIT)
            .map(<[MavMessage]>::to_vec)
    })
    .expect("gli heartbeat della GCS non arrivano");
    // Un buco di heartbeat oltre 2 s, dal carico, fa chiedere di nuovo i
    // flussi, con un'altra attesa dell'ACK che la prova non misura.
    let intervals = count(&sent, is_command(MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL));
    let versions = count(&sent, &version);
    if (intervals, versions) != (FLOWS, 1) {
        return Err(format!(
            "flussi chiesti più volte: intervalli {intervals}, versioni {versions}"
        ));
    }
    let request = sent.iter().find_map(|m| match m {
        MavMessage::COMMAND_LONG(c) if version(m) => Some(c),
        _ => None,
    });
    assert_eq!(request.map(|c| c.param1), Some(148.0));
    assert_eq!(count(&sent, is_legacy_request), 0, "ripiego partito");
    vehicle.stop();
    Ok(())
}

#[test]
fn falls_back_to_legacy_streams() {
    // Senza ACK il ripiego parte, una volta, non prima di 2 s. Un heartbeat
    // tornato dopo più di 2 s (il carico) fa chiedere di nuovo i flussi, e un
    // secondo ripiego è giusto: una prova in cui può essere successo non dice
    // niente e si ripete (vedi `until_valid`).
    until_valid(legacy_fallback);
}

/// Una prova di `falls_back_to_legacy_streams`; `Err` con il motivo se non
/// dice niente.
fn legacy_fallback() -> Result<(), String> {
    let (gcs, listen) = listening_gcs();
    // Senza ACK già per i primi comandi di intervallo.
    let spawned = Instant::now();
    let vehicle = FakeVehicle::with_setup(listen, Vec::new(), |v| v.set_ack(false));
    assert!(wait_for(&gcs, LONG_WAIT, is(LinkState::Connected)));
    // Il ripiego parte 2 s dopo le richieste, che vengono dopo l'avvio del
    // finto: visto prima dei 2 s dall'avvio vorrebbe dire partito prima.
    let deadline = Instant::now() + LONG_WAIT;
    while legacy_count(&vehicle) == 0 {
        assert!(Instant::now() < deadline, "nessun ripiego");
        thread::sleep(Duration::from_millis(5));
    }
    assert!(
        spawned.elapsed() >= Duration::from_secs(2),
        "ripiego dopo {:?}",
        spawned.elapsed()
    );
    // Una volta: fino a 2 s dopo il ripiego, un secondo arriverebbe prima
    // (vedi `HEARTBEATS_PAST_ACK_WAIT`). Poi un heartbeat della GCS in più,
    // perché il conto delle riprese pubblicato copra la finestra (vedi
    // `sent_and_resumed`).
    let sent = wait_value(LONG_WAIT, || {
        up_to_heartbeat_after(
            &vehicle.received(),
            is_legacy_request,
            HEARTBEATS_PAST_ACK_WAIT,
        )
        .map(<[MavMessage]>::to_vec)
    })
    .expect("gli heartbeat della GCS non arrivano");
    let beats = count(&sent, is_heartbeat);
    assert!(
        wait_until(LONG_WAIT, || count(&vehicle.received(), is_heartbeat)
            > beats),
        "gli heartbeat della GCS non arrivano"
    );
    let resumed = gcs.read(|s| s.link.resumed_after_gap);
    if resumed != 0 {
        return Err(format!("riprese dopo un buco {resumed}"));
    }
    assert_eq!(count(&sent, is_legacy_request), 1, "ripiego ripetuto");
    vehicle.stop();
    Ok(())
}

#[test]
fn requests_again_after_short_gap() {
    // Un riavvio breve, sotto la soglia di Lost (3 s): la scheda ha perso gli
    // intervalli e il suo orologio riparte da 0. Le due strade: l'heartbeat che
    // torna dopo più di 2 s fa chiedere di nuovo i flussi; la scheda li manda
    // con il `time_boot_ms` tornato indietro, che conferma il riavvio e li fa
    // chiedere ancora (tre volte gli intervalli di tutti i flussi, 3 richieste
    // della versione).
    // Una prova in cui la GCS può essere passata da Lost non dice niente (vedi
    // `ShortReboot`) e si ripete.
    until_valid(short_gap_requests_again);
}

/// Una prova di `requests_again_after_short_gap`; `Err` con il motivo se non
/// dice niente. Dalla pausa in poi ogni condizione si aspetta al più fino alla
/// scadenza del riavvio (`ShortReboot::remaining`): dopo, la prova non direbbe
/// più niente.
fn short_gap_requests_again() -> Result<(), String> {
    // Il failsafe radio spento: `ShortReboot` arma il finto senza flusso.
    let (gcs, listen) = listening_gcs();
    let vehicle = FakeVehicle::with_params(listen, without_radio_failsafe(Vec::new()));
    assert!(wait_for(&gcs, LONG_WAIT, is(LinkState::Connected)));
    let intervals = || command_long_count(&vehicle, MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL);
    let versions = || command_long_count(&vehicle, MavCmd::MAV_CMD_REQUEST_MESSAGE);
    // La partenza, contata fino in fondo: un heartbeat tornato dopo più di
    // 2 s (il carico) fa chiedere i flussi una volta in più, a ragione.
    assert!(wait_until(LONG_WAIT, || intervals() >= FLOWS && versions() >= 1));
    let (start, _) = sent_and_resumed(&gcs, &vehicle, Instant::now());
    let start = (
        count(&start, is_command(MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL)),
        count(&start, is_command(MavCmd::MAV_CMD_REQUEST_MESSAGE)),
    );
    if start != (FLOWS, 1) {
        return Err(format!("partenza con intervalli e versioni {start:?}"));
    }
    let reboot = ShortReboot::start(&gcs, &vehicle)?;
    // Dalla pausa alla conferma del riavvio: quando si vede l'heartbeat
    // tornato già trattato, e se si vede Lost. Conta solo una lettura finita
    // prima della scadenza.
    let (mut resumed, mut lost, mut counts) = (None, false, (0, 0));
    loop {
        let (link_state, seen) = gcs.read(|s| {
            let counts = (s.link.resumed_after_gap, s.link.reboots);
            (s.link.state.clone(), counts)
        });
        if reboot.remaining().is_zero() {
            break;
        }
        lost |= link_state == LinkState::Lost;
        counts = seen;
        if counts.0 >= 1 {
            resumed.get_or_insert_with(Instant::now);
        }
        if counts.1 >= 1 {
            break;
        }
        thread::sleep(Duration::from_millis(10));
    }
    let resumed = resumed.ok_or(format!("ripresa non vista entro la scadenza: {counts:?}"))?;
    reboot.resumed_in_time(resumed)?;
    // Prima della scadenza, con la ripresa vista in tempo, Lost non può venire
    // dal carico: se si è visto, la GCS ci è passata davvero.
    assert!(!lost, "non doveva passare da Lost");
    let requested_at = wait_value(reboot.remaining(), || {
        (intervals() >= 3 * FLOWS && versions() >= 3).then(Instant::now)
    });
    let last_state = state(&gcs);
    reboot.without_lost(resumed, Instant::now()).map_err(|e| {
        format!(
            "{e}; ripresa e riavvii {counts:?}, intervalli {}, versioni {}",
            intervals(),
            versions()
        )
    })?;
    let requested_at = requested_at
        .unwrap_or_else(|| panic!("intervalli {}, versioni {}", intervals(), versions()));
    assert_eq!(
        last_state,
        LinkState::Connected,
        "non doveva passare da Lost"
    );
    // Contate fino in fondo: un altro buco di heartbeat (il carico) farebbe
    // chiedere un giro in più, e conta come una ripresa in più.
    let (sent, resumed_after) = sent_and_resumed(&gcs, &vehicle, requested_at);
    if counts.0 != 1 || resumed_after != 1 {
        return Err(format!(
            "riprese dopo un buco {} e {resumed_after}",
            counts.0
        ));
    }
    assert_eq!(counts.1, 1, "riavvii");
    assert_eq!(
        (
            count(&sent, is_command(MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL)),
            count(&sent, is_command(MavCmd::MAV_CMD_REQUEST_MESSAGE))
        ),
        (3 * FLOWS, 3),
        "intervalli e versioni"
    );
    vehicle.stop();
    Ok(())
}

/// Tutto quello che la GCS ha mandato fino a `until` (`sent_until`), con le
/// riprese dopo un buco che la GCS ha contato fino ad allora. Il worker
/// pubblica il conto alla fine di un giro del tick, dopo aver mandato
/// l'heartbeat di quel giro: quando il finto ha un heartbeat della GCS in più
/// del segno, il giro del segno ha già pubblicato, e il conto letto dopo
/// copre tutto quello che c'è prima del segno.
fn sent_and_resumed(gcs: &Gcs, vehicle: &FakeVehicle, until: Instant) -> (Vec<MavMessage>, u32) {
    let sent = sent_until(vehicle, until);
    let beats = count(&sent, is_heartbeat);
    assert!(
        wait_until(LONG_WAIT, || count(&vehicle.received(), is_heartbeat)
            > beats),
        "gli heartbeat della GCS non arrivano"
    );
    (sent, gcs.read(|s| s.link.resumed_after_gap))
}

fn is_heartbeat(m: &MavMessage) -> bool {
    matches!(m, MavMessage::HEARTBEAT(_))
}

#[test]
fn udp_recv_waits_without_timeout() {
    let (_, t) = open_udp();
    let (done_tx, done_rx) = mpsc::channel();
    let reader = t.clone();
    thread::spawn(move || {
        let _ = done_tx.send(reader.recv().map(|_| ()));
    });

    // Non arriva niente: `recv` aspetta. Con un timeout tornerebbe da sola, e
    // su Windows un datagramma che arriva mentre il timeout scade va perso.
    // La finestra fa parte della prova.
    let early = done_rx.recv_timeout(Duration::from_millis(300));
    assert!(early.is_err(), "recv è tornata da sola: {early:?}");

    // `close` la sveglia, con un errore: senza, resterebbe ferma per sempre.
    t.close();
    let woken = done_rx.recv_timeout(LONG_WAIT);
    assert!(matches!(woken, Ok(Err(_))), "dopo close: {woken:?}");
}

/// UDP non ha timeout di lettura: una `recv` che aspettasse non tornerebbe
/// mai. Che entrambe tornino con un errore, entro `LONG_WAIT`, prova che dopo
/// `close` nessuna aspetta; quanto in fretta non si misura.
#[test]
fn udp_recv_after_close_returns_an_error() {
    let (_, t) = open_udp();
    let (done_tx, done_rx) = mpsc::channel();
    let reader = t.clone();
    thread::spawn(move || {
        // La prima `recv` è già in attesa: il datagramma di risveglio la
        // sveglia e si consuma. La seconda non ha più niente da leggere, ma non
        // deve aspettare.
        let _ = done_tx.send([reader.recv().is_err(), reader.recv().is_err()]);
    });
    // La prima `recv` è in attesa (la pausa fa parte della prova).
    thread::sleep(Duration::from_millis(100));
    t.close();
    let done = done_rx.recv_timeout(LONG_WAIT);
    assert_eq!(done, Ok([true, true]), "recv dopo close");
}

/// Un trasporto che `close` non riesce a svegliare, come un udpin legato
/// all'indirizzo di una rete sparita: `recv` resta ferma finché il test non
/// lascia cadere il capo che la tiene. Tiene un socket vero sulla sua porta,
/// come il trasporto UDP.
struct Unwakeable {
    stuck: crossbeam_channel::Receiver<()>,
    _socket: UdpSocket,
}

/// Un `Unwakeable` sulla sua porta e il capo che ne libera la `recv`.
fn unwakeable() -> (Arc<Unwakeable>, SocketAddr, crossbeam_channel::Sender<()>) {
    let (release, stuck) = crossbeam_channel::bounded(0);
    let socket = UdpSocket::bind("127.0.0.1:0").unwrap();
    let listen = socket.local_addr().unwrap();
    let t = Unwakeable {
        stuck,
        _socket: socket,
    };
    (Arc::new(t), listen, release)
}

impl Transport for Unwakeable {
    fn recv_frame(&self) -> io::Result<Frame> {
        let _ = self.stuck.recv();
        Err(io::ErrorKind::NotConnected.into())
    }

    fn send(&self, _: &MavHeader, _: &MavMessage) -> io::Result<()> {
        Ok(())
    }

    fn close(&self) -> bool {
        false
    }
}

#[test]
fn disconnect_does_not_wait_for_a_reader_that_cannot_be_woken() {
    let (t, _, release) = unwakeable();
    let gcs = Gcs::start_with(t, no_update());
    // Il thread che riceve è fermo in `recv` (la pausa fa parte della prova).
    thread::sleep(Duration::from_millis(100));

    gcs.send(Command::Disconnect);
    gcs.send(Command::Connect(Endpoint::Udp {
        listen: free_udp_addr(),
    }));
    // Il worker non aspetta il thread che non si sveglia: arriva al comando
    // dopo (WaitingForVehicle, o Failed se un altro test si è preso la porta:
    // in tutti e due i casi il comando è stato eseguito). Se lo aspettasse non
    // ci arriverebbe mai.
    assert!(
        wait_for(&gcs, LONG_WAIT, |s| matches!(
            s.link.state,
            LinkState::WaitingForVehicle | LinkState::Failed(_)
        )),
        "il worker aspetta ancora: {:?}",
        state(&gcs)
    );
    // Il thread lasciato andare finisce qui.
    drop(release);
}

#[test]
fn reconnect_while_a_reader_is_detached_reports_port_in_use() {
    let (t, listen, release) = unwakeable();
    let gcs = Gcs::start_with(t, no_update());
    // Il thread che riceve è fermo in `recv` (la pausa fa parte della prova).
    thread::sleep(Duration::from_millis(100));

    // Il thread lasciato andare tiene ancora il socket: ricollegarsi sulla
    // stessa porta dà subito un errore chiaro, senza restare fermi.
    gcs.send(Command::Disconnect);
    gcs.send(Command::Connect(Endpoint::Udp { listen }));
    assert!(
        wait_for(
            &gcs,
            LONG_WAIT,
            is(LinkState::Failed(LinkError::PortInUse(listen.port())))
        ),
        "dopo il ricollegamento: {:?}",
        state(&gcs)
    );

    // Quando il thread finisce, la porta si libera.
    drop(release);
    let deadline = Instant::now() + LONG_WAIT;
    while UdpSocket::bind(listen).is_err() {
        assert!(Instant::now() < deadline, "porta {listen} ancora occupata");
        thread::sleep(Duration::from_millis(5));
    }
}

/// Nessuna perdita in una raffica di 5000 datagrammi: guardia di regressione
/// del trasporto UDP (lettura, buffer, conto delle sequenze). Non vede un
/// timeout di lettura reintrodotto: in una raffica il thread che riceve non
/// resta mai fermo abbastanza da farlo scadere (provato con 1, 15 e 100 ms).
/// Che la lettura non abbia un timeout lo guarda
/// `udp_recv_waits_without_timeout`.
#[test]
fn udp_burst_arrives_without_loss() {
    let (gcs, listen) = listening_gcs();
    // La scheda è il test stesso: 5000 heartbeat ArduPilot con le sequenze
    // consecutive, in raffiche strette di 100. Ogni raffica finisce con un
    // segno (un testo unico), e la dopo parte quando la GCS l'ha letto: così
    // il buffer del socket non trabocca anche se il thread che riceve resta
    // fermo per un po' (con il sistema carico, 5000 di fila traboccano).
    // Nessuna sequenza deve mancare.
    let board = UdpSocket::bind("127.0.0.1:0").unwrap();
    let frame = |sequence: u32, m: &MavMessage| {
        let mut bytes = Vec::new();
        let h = header(1, 1, sequence as u8);
        mavlink::write_versioned_msg(&mut bytes, MavlinkVersion::V2, h, m).unwrap();
        bytes
    };
    let heartbeat = ardupilot_heartbeat();
    let mut sequence = 0;
    let mut worst = 0.0f32;
    for burst in 1..=50u16 {
        for _ in 0..100 {
            board.send_to(&frame(sequence, &heartbeat), listen).unwrap();
            sequence += 1;
        }
        let label = format!("segno: raffica {burst}");
        board
            .send_to(&frame(sequence, &mark(&label)), listen)
            .unwrap();
        sequence += 1;
        // Il veicolo che mostra il segno esce con il conto delle perdite fatto
        // nello stesso giro, che copre la raffica.
        let read = mark_read(&label);
        let deadline = Instant::now() + LONG_WAIT;
        loop {
            let (loss, done) = gcs.read(|s| (s.link.loss_percent, read(s)));
            worst = worst.max(loss);
            if done {
                break;
            }
            assert!(Instant::now() < deadline, "il segno {burst} non arriva");
            thread::sleep(Duration::from_millis(1));
        }
    }
    assert_eq!(worst, 0.0, "pacchetti persi");
    assert_eq!(state(&gcs), LinkState::Connected);
}

/// Il capo "scheda" di una coppia in memoria: registra quello che manda la
/// GCS e risponde a PARAM_REQUEST_LIST con un solo parametro, così ogni
/// scaricamento si chiude subito e le richieste dell'elenco si contano. Alla
/// richiesta della versione risponde con il suo UID, come una scheda vera:
/// la GCS ne conferma l'identità.
struct MemoryBoard {
    end: Arc<dyn Transport>,
    /// Si tiene durante l'invio: i due thread che mandano non si scavalcano.
    sequence: Arc<Mutex<u8>>,
    from_gcs: Arc<Mutex<Vec<MavMessage>>>,
    /// Si chiude quando il thread che riceve finisce.
    done: mpsc::Receiver<()>,
}

impl MemoryBoard {
    /// La GCS collegata alla scheda e con il primo scaricamento finito, da una
    /// partenza pulita: un intervallo per flusso, una richiesta dell'elenco, nessuna
    /// ripresa dopo un buco. Il carico può far ripetere qualcosa, a ragione
    /// (un heartbeat tornato dopo più di 2 s chiede di nuovo i flussi, 1,5 s
    /// senza valori ripetono la richiesta dell'elenco): allora il
    /// collegamento si rifà, al più 5 volte.
    fn connect() -> (Gcs, MemoryBoard) {
        let mut why = Vec::new();
        for _ in 0..5 {
            match Self::try_connect() {
                Ok(connected) => return connected,
                Err(e) => why.push(e),
            }
        }
        panic!("nessuna partenza pulita su 5: {why:?}");
    }

    fn try_connect() -> Result<(Gcs, MemoryBoard), String> {
        let (gcs_end, end) = memory_pair();
        let gcs = Gcs::start_with(gcs_end, no_update());
        let (finished, done) = mpsc::channel();
        let board = MemoryBoard {
            end,
            sequence: Arc::new(Mutex::new(0)),
            from_gcs: Arc::new(Mutex::new(Vec::new())),
            done,
        };
        let (end, sequence, from_gcs) = (
            board.end.clone(),
            board.sequence.clone(),
            board.from_gcs.clone(),
        );
        thread::spawn(move || {
            let _finished = finished;
            // Finisce quando la GCS chiude il suo capo, dopo aver letto tutto
            // quello che ha mandato prima: il canale in memoria lo consegna.
            // Si registra prima di rispondere: chi conta dopo una risposta
            // trova la richiesta. La risposta può non partire più, se la GCS
            // ha già chiuso.
            while let Ok((_, m)) = end.recv() {
                let list = is_param_list(&m);
                let version = is_command(MavCmd::MAV_CMD_REQUEST_MESSAGE)(&m);
                lock(&from_gcs).push(m);
                if list {
                    let _ = send_from_board(&*end, &sequence, &one_param());
                }
                if version {
                    let _ = send_from_board(&*end, &sequence, &memory_board_version());
                }
            }
        });
        // Un heartbeat ogni 500 ms finché la GCS non è collegata e non ha
        // scaricato: con un solo heartbeat, una GCS ferma oltre 3 s dal
        // carico passerebbe a Lost e non tornerebbe più.
        let ready = |s: &Shared| {
            s.link.state == LinkState::Connected && *s.params.state() == Download::Complete
        };
        let deadline = Instant::now() + LONG_WAIT;
        loop {
            board.send(&ardupilot_heartbeat());
            if wait_for(&gcs, Duration::from_millis(500), ready) {
                break;
            }
            assert!(
                Instant::now() < deadline,
                "la GCS non si collega alla scheda"
            );
        }
        // Un segno dopo l'ultimo heartbeat: quando la GCS lo mostra, ogni
        // ripresa è contata. Le richieste dell'elenco e degli intervalli la
        // scheda le ha già registrate (vengono prima della risposta che ha
        // chiuso lo scaricamento).
        board.send(&mark(CONNECTED_MARK));
        assert!(wait_for(&gcs, LONG_WAIT, mark_read(CONNECTED_MARK)));
        let resumed = gcs.read(|s| s.link.resumed_after_gap);
        let (lists, intervals) = (board.param_lists(), board.intervals());
        if (resumed, lists, intervals) == (0, 1, FLOWS) {
            Ok((gcs, board))
        } else {
            Err(format!(
                "riprese {resumed}, elenchi {lists}, intervalli {intervals}"
            ))
        }
    }

    fn send(&self, m: &MavMessage) {
        send_from_board(&*self.end, &self.sequence, m).unwrap();
    }

    /// I messaggi ricevuti dalla GCS finora, nell'ordine di invio.
    fn sent(&self) -> Vec<MavMessage> {
        lock(&self.from_gcs).clone()
    }

    /// Manda un heartbeat e un ATTITUDE ogni 500 ms (le pause fanno parte
    /// della prova) finché `f`, sui messaggi ricevuti dalla GCS, non dà un
    /// valore; al più per `LONG_WAIT`. L'orologio dell'ATTITUDE va avanti con
    /// il tempo vero, uguale per tutte le chiamate: i flussi arrivano, e la
    /// sorveglianza dei flussi non ha niente da chiedere.
    fn alive_until<T>(&self, f: impl Fn(&[MavMessage]) -> Option<T>) -> Option<T> {
        static POWER_ON: OnceLock<Instant> = OnceLock::new();
        let power_on = *POWER_ON.get_or_init(Instant::now);
        let deadline = Instant::now() + LONG_WAIT;
        loop {
            if let Some(value) = f(&self.sent()) {
                return Some(value);
            }
            if Instant::now() >= deadline {
                return None;
            }
            thread::sleep(Duration::from_millis(500));
            self.send(&ardupilot_heartbeat());
            let clock = 60_000 + power_on.elapsed().as_millis();
            self.send(&attitude(u32::try_from(clock).unwrap_or(u32::MAX)));
        }
    }

    /// Chiude il collegamento dalla GCS (`Disconnect`) e aspetta che il thread
    /// della scheda finisca: allora ha ricevuto tutti i messaggi della GCS,
    /// che restituisce. Con il carico, nessun messaggio resta per strada.
    fn close(self, gcs: &Gcs) -> Vec<MavMessage> {
        gcs.send(Command::Disconnect);
        assert_eq!(
            self.done.recv_timeout(LONG_WAIT),
            Err(mpsc::RecvTimeoutError::Disconnected),
            "la scheda non vede la chiusura"
        );
        self.sent()
    }

    /// Un messaggio da un altro sistema o componente sullo stesso collegamento.
    fn send_as(&self, system_id: u32, component_id: u8, m: &MavMessage) {
        self.end
            .send(&header(system_id, component_id, 0), m)
            .unwrap();
    }

    /// Come dopo un riavvio: la sequenza riparte da 0.
    fn restart_sequence(&self) {
        *lock(&self.sequence) = 0;
    }

    fn param_lists(&self) -> usize {
        count(&self.sent(), is_param_list)
    }

    fn intervals(&self) -> usize {
        count(
            &self.sent(),
            is_command(MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL),
        )
    }
}

fn send_from_board(end: &dyn Transport, sequence: &Mutex<u8>, m: &MavMessage) -> io::Result<()> {
    let mut sequence = lock(sequence);
    end.send(&header(1, 1, *sequence), m)?;
    *sequence = sequence.wrapping_add(1);
    Ok(())
}

fn is_param_list(m: &MavMessage) -> bool {
    matches!(m, MavMessage::PARAM_REQUEST_LIST(_))
}

fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(PoisonError::into_inner)
}

fn memory_board_version() -> MavMessage {
    MavMessage::AUTOPILOT_VERSION(AUTOPILOT_VERSION_DATA {
        flight_sw_version: 0x0407_00FF,
        uid: MEMORY_BOARD_UID,
        ..AUTOPILOT_VERSION_DATA::DEFAULT
    })
}

fn one_param() -> MavMessage {
    MavMessage::PARAM_VALUE(PARAM_VALUE_DATA {
        param_value: 1.0,
        param_count: 1,
        param_index: 0,
        param_id: CharArray::from("FRAME_CLASS"),
        param_type: MavParamType::MAV_PARAM_TYPE_REAL32,
    })
}

/// Il segno di `MemoryBoard::connect`.
const CONNECTED_MARK: &str = "segno: collegata";

/// L'UID della scheda in memoria (`MemoryBoard`).
const MEMORY_BOARD_UID: u64 = 0x4242;

/// ATTITUDE con l'orologio della scheda.
fn attitude(time_boot_ms: u32) -> MavMessage {
    MavMessage::ATTITUDE(ATTITUDE_DATA {
        time_boot_ms,
        ..ATTITUDE_DATA::DEFAULT
    })
}

/// Un segno per sapere quando la GCS ha letto tutto quello che la scheda ha
/// mandato prima: un STATUSTEXT con il testo `label`, unico nel test. Un
/// testo non scade come la telemetria: resta finché il veicolo non riparte
/// (un riavvio, un ritorno dopo Lost, un'altra scheda), anche se il test
/// resta fermo a lungo prima di guardarlo.
fn mark(label: &str) -> MavMessage {
    MavMessage::STATUSTEXT(STATUSTEXT_DATA {
        text: CharArray::from(label),
        ..STATUSTEXT_DATA::DEFAULT
    })
}

/// La GCS ha letto il segno `label` (vedi `mark`).
fn mark_read(label: &str) -> impl Fn(&Shared) -> bool + '_ {
    move |s| s.vehicle.texts.iter().any(|t| t.text == label)
}

fn interval_ack(result: MavResult) -> MavMessage {
    MavMessage::COMMAND_ACK(COMMAND_ACK_DATA {
        command: MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL,
        result,
        ..COMMAND_ACK_DATA::DEFAULT
    })
}

#[allow(deprecated)]
fn is_legacy_request(m: &MavMessage) -> bool {
    matches!(m, MavMessage::REQUEST_DATA_STREAM(_))
}

#[test]
fn fallback_ignores_acks_not_accepted_or_not_from_the_target() {
    // Conferme che non valgono: il ripiego parte, una volta sola. Conferme
    // trattate dopo i 2 s di attesa, per il carico, non lo fermerebbero
    // comunque: una prova in cui non si esclude non dice niente e si ripete
    // (vedi `until_valid`).
    until_valid(acks_that_do_not_confirm);
}

/// Una prova di `fallback_ignores_acks_not_accepted_or_not_from_the_target`;
/// `Err` con il motivo se non dice niente.
fn acks_that_do_not_confirm() -> Result<(), String> {
    // La GCS chiede i flussi quando legge l'heartbeat che la scheda manda
    // dopo `connecting`: l'attesa dell'ACK scade almeno 2 s dopo.
    let connecting = Instant::now();
    let (gcs, board) = MemoryBoard::connect();
    // Nessuno di questi conferma i comandi di intervallo: un rifiuto dalla
    // scheda, una conferma da un altro sistema e una da un altro componente.
    // Poi un segno: quando la GCS lo mostra, li ha trattati.
    board.send(&interval_ack(MavResult::MAV_RESULT_UNSUPPORTED));
    board.send_as(2, 1, &interval_ack(MavResult::MAV_RESULT_ACCEPTED));
    board.send_as(1, 2, &interval_ack(MavResult::MAV_RESULT_ACCEPTED));
    board.send(&mark("segno: conferme"));
    let handled = first_seen(&gcs, mark_read("segno: conferme")).expect("il segno non arriva");
    let handled = handled - connecting;
    if handled >= ACK_WAIT {
        return Err(format!(
            "conferme viste {handled:?} dopo il collegamento: forse trattate dopo la scadenza"
        ));
    }
    // La scheda resta viva fino al ripiego, e poi finché non ha ricevuto
    // quello che la GCS manda fino a 2 s dopo di lui (vedi
    // `HEARTBEATS_PAST_ACK_WAIT`): un secondo ripiego arriverebbe prima.
    board
        .alive_until(|sent| sent.iter().any(is_legacy_request).then_some(()))
        .expect("nessun ripiego");
    let sent = board
        .alive_until(|sent| {
            up_to_heartbeat_after(sent, is_legacy_request, HEARTBEATS_PAST_ACK_WAIT)
                .map(<[MavMessage]>::to_vec)
        })
        .expect("gli heartbeat della GCS non arrivano");
    let (link_state, silent) = gcs.read(|s| (s.link.state.clone(), s.link.heartbeat_age));
    // Un buco di heartbeat oltre 2 s (il test fermo dal carico) fa chiedere
    // di nuovo i flussi, e il ripiego che segue è giusto.
    let intervals = count(&sent, is_command(MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL));
    if intervals != FLOWS {
        return Err(format!("flussi chiesti più volte: intervalli {intervals}"));
    }
    // Lost arriva solo dopo più di 3 s senza heartbeat, e da Lost l'età
    // pubblicata resta oltre 3 s. La scheda ne manda uno ogni 500 ms: un
    // silenzio così lungo viene solo dal test fermo dal carico.
    if link_state != LinkState::Connected && silent.is_some_and(|a| a > LOST_AFTER) {
        return Err(format!(
            "{link_state:?} dopo {silent:?} senza heartbeat della scheda"
        ));
    }
    assert_eq!(link_state, LinkState::Connected);
    assert_eq!(count(&sent, is_legacy_request), 1, "ripiego ripetuto");
    Ok(())
}

/// Una prova di `single_lost_heartbeat_is_not_a_reboot`. `Err`, con il
/// motivo: la GCS può essere passata da Lost (il sistema carico ha fermato il
/// test o la GCS), e la prova non dice niente.
fn heartbeat_gap_without_lost() -> Result<(), String> {
    let (gcs, board) = MemoryBoard::connect();
    // L'heartbeat da cui si conta il buco, con un segno dopo: quando la GCS ha
    // letto il segno ha letto anche lui.
    let sent = Instant::now();
    board.send(&ardupilot_heartbeat());
    board.send(&attitude(1000));
    board.send(&mark("segno: prima del buco"));
    assert!(wait_for(
        &gcs,
        LONG_WAIT,
        mark_read("segno: prima del buco")
    ));
    let read = Instant::now();
    // Più di 2 s senza heartbeat, mentre ATTITUDE continua e il suo orologio
    // cresce (le pause fanno parte della prova). La GCS ha letto l'heartbeat
    // prima di `read` e legge il prossimo dopo l'invio qui sotto: il buco
    // supera 2,1 s, e il ritardo del test lo allunga soltanto.
    let mut time_boot_ms = 1100;
    while read.elapsed() < Duration::from_millis(2100) {
        board.send(&attitude(time_boot_ms));
        time_boot_ms += 100;
        thread::sleep(Duration::from_millis(100));
    }
    board.send(&ardupilot_heartbeat());
    // La GCS ha letto l'heartbeat di prima dopo `sent`, e quello tornato dopo
    // di lui: fino a 3 s da `sent` nessun tick può aver visto più di 3 s di
    // silenzio, né prima né dopo la ripresa (dopo, la scheda tace). Tutto si
    // legge entro allora; una lettura più tardi non esclude Lost.
    let deadline = sent + Duration::from_secs(3);
    let left = || deadline.saturating_duration_since(Instant::now());
    let resumed = wait_for(&gcs, left(), |s| s.link.resumed_after_gap == 1);
    // L'heartbeat tornato fa solo chiedere di nuovo i flussi.
    let requested = wait_until(left(), || board.intervals() == 2 * FLOWS);
    let (state, reboots, download) = gcs.read(|s| {
        (
            s.link.state.clone(),
            s.link.reboots,
            s.params.state().clone(),
        )
    });
    let lists = board.param_lists();
    let last = sent.elapsed();
    if last > Duration::from_secs(3) {
        return Err(format!(
            "ultima lettura {last:?} dopo l'heartbeat di prima: Lost possibile; \
             ripresa {resumed}, intervalli {}, {state:?}, riavvii {reboots}, \
             {download:?}, elenchi {lists}",
            board.intervals()
        ));
    }
    assert!(resumed, "ripresa non contata");
    assert!(requested, "intervalli {}", board.intervals());
    assert_eq!(state, LinkState::Connected);
    assert_eq!(reboots, 0);
    assert_eq!(download, Download::Complete, "parametri da riscaricare");
    assert_eq!(lists, 1, "nuovo scaricamento");
    Ok(())
}

#[test]
fn single_lost_heartbeat_is_not_a_reboot() {
    // Un buco di heartbeat fra 2 e 3 s, mentre la scheda manda il resto. Che
    // la GCS non sia passata da Lost lo dice un limite superiore misurato dal
    // test, che il carico può solo far crescere: una prova in cui non lo
    // esclude non dice niente e si ripete (vedi `until_valid`).
    until_valid(heartbeat_gap_without_lost);
}

#[test]
fn single_late_attitude_is_not_a_reboot() {
    let (gcs, board) = MemoryBoard::connect();
    // Un pacchetto arrivato in ritardo: l'orologio torna indietro una volta sola.
    for time_boot_ms in [1000, 1100, 1050, 1200] {
        board.send(&attitude(time_boot_ms));
    }
    board.send(&mark("segno: ultimo ATTITUDE"));
    assert!(wait_for(
        &gcs,
        LONG_WAIT,
        mark_read("segno: ultimo ATTITUDE")
    ));
    assert_eq!(gcs.read(|s| s.link.reboots), 0);
    // Un riavvio confermato chiederebbe di nuovo parametri e flussi mentre la
    // GCS tratta gli ATTITUDE, prima di mostrare l'ultimo. Chiuso il
    // collegamento, la scheda ha ricevuto tutto quello che la GCS ha mandato.
    let sent = board.close(&gcs);
    assert_eq!(count(&sent, is_param_list), 1, "nuovo scaricamento");
    assert_eq!(
        count(&sent, is_command(MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL)),
        FLOWS,
        "flussi chiesti di nuovo"
    );
}

#[test]
fn reboot_forgets_the_home() {
    // La casa è della scheda di prima del riavvio: dopo, finché non ne arriva
    // una nuova, non c'è. Più di 3 s fra l'ultimo heartbeat e la conferma del
    // riavvio possono far passare la GCS da Lost, che azzera il veicolo per
    // un'altra strada: una prova in cui può essere successo non dice niente e
    // si ripete (vedi `until_valid`).
    until_valid(reboot_drops_the_home);
}

/// HOME_POSITION di prova, con la posizione in gradi × 10⁷.
fn home_position(latitude: i32, longitude: i32) -> MavMessage {
    MavMessage::HOME_POSITION(HOME_POSITION_DATA {
        latitude,
        longitude,
        altitude: 123_000,
        ..HOME_POSITION_DATA::DEFAULT
    })
}

/// Una prova di `reboot_forgets_the_home`; `Err` con il motivo se non dice
/// niente.
fn reboot_drops_the_home() -> Result<(), String> {
    let (gcs, board) = MemoryBoard::connect();
    board.send(&attitude(5000));
    board.send(&attitude(5100));
    board.send(&home_position(455_000_000, 91_000_000));
    // La casa vale 24 s senza conferme: l'attesa è più corta.
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.vehicle.home.is_some()));
    // Riavvio senza buco di heartbeat: sequenza e orologio da 0, confermato
    // dal secondo valore indietro.
    board.restart_sequence();
    let beat = Instant::now();
    board.send(&ardupilot_heartbeat());
    board.send(&attitude(20));
    board.send(&attitude(120));
    let deadline = beat + LOST_AFTER;
    let left = || deadline.saturating_duration_since(Instant::now());
    let confirmed = wait_for(&gcs, left(), |s| s.link.reboots == 1);
    // Il riavvio azzera il veicolo nello stesso giro in cui si conta: nessuna
    // casa è arrivata dopo.
    let (state, home) = gcs.read(|s| (s.link.state.clone(), s.vehicle.home));
    let last = beat.elapsed();
    if last > LOST_AFTER {
        return Err(format!(
            "ultima lettura {last:?} dopo l'ultimo heartbeat: Lost possibile; {state:?}"
        ));
    }
    assert!(confirmed, "riavvio non confermato");
    assert_eq!(home, None, "la casa di prima del riavvio è rimasta");
    // Una nuova HOME_POSITION la rimette.
    board.send(&home_position(455_000_100, 91_000_100));
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.vehicle.home.is_some_and(
        |h| (h.lat_e7, h.lon_e7) == (455_000_100, 91_000_100)
    )));
    Ok(())
}

/// Il riavvio toglie anche il GPS buono del pilota (`Vehicle::gps_good`), che
/// vuole la casa.
#[test]
fn reboot_forgets_the_home_for_the_gps_check() {
    let (gcs, board) = MemoryBoard::connect();
    board.send(&MavMessage::HOME_POSITION(HOME_POSITION_DATA {
        latitude: 455_000_000,
        longitude: 91_000_000,
        altitude: 123_000,
        ..HOME_POSITION_DATA::DEFAULT
    }));
    board.send(&MavMessage::GPS_RAW_INT(GPS_RAW_INT_DATA {
        fix_type: GpsFixType::GPS_FIX_TYPE_3D_FIX,
        ..GPS_RAW_INT_DATA::DEFAULT
    }));
    board.send(&attitude(5000));
    board.send(&attitude(5100));
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.vehicle.gps_good()));
    // Riavvio senza buco di heartbeat: orologio da 0, confermato da due valori.
    board.restart_sequence();
    board.send(&ardupilot_heartbeat());
    board.send(&attitude(20));
    board.send(&attitude(120));
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.link.reboots == 1));
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.vehicle.home.is_none()));
    assert!(!gcs.read(|s| s.vehicle.gps_good()));
    // Una nuova HOME_POSITION la rimette. Il fix si manda di nuovo: la prova non
    // dipende dal fatto che i dati del GPS non scadano.
    board.send(&MavMessage::GPS_RAW_INT(GPS_RAW_INT_DATA {
        fix_type: GpsFixType::GPS_FIX_TYPE_3D_FIX,
        ..GPS_RAW_INT_DATA::DEFAULT
    }));
    board.send(&MavMessage::HOME_POSITION(HOME_POSITION_DATA::DEFAULT));
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.vehicle.gps_good()));
}

#[test]
fn reboot_while_lost_forgets_the_home() {
    let (gcs, board) = MemoryBoard::connect();
    board.send(&MavMessage::HOME_POSITION(HOME_POSITION_DATA::DEFAULT));
    board.send(&attitude(5000));
    board.send(&attitude(5100));
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.vehicle.home.is_some()));
    // L'identità dimostrata prima del silenzio (la risposta della versione e un
    // heartbeat dopo): senza, il riavvio dopo si conta come un'altra scheda.
    board.send(&ardupilot_heartbeat());
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.link.identity_confirmed));
    // Nessun HEARTBEAT: il collegamento passa a Lost, e un riavvio rivelato dai
    // soli ATTITUDE (orologio indietro due volte) avviene in quello stato. Un
    // orologio indietro non dice chi è: il riavvio si tiene, pubblicato, finché
    // la versione non dice che è la stessa scheda.
    assert!(wait_for(&gcs, LONG_WAIT, is(LinkState::Lost)));
    board.send(&attitude(20));
    board.send(&attitude(120));
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.link.reboot_unconfirmed));
    assert_eq!(gcs.read(|s| s.link.reboots), 0);
    // La scheda torna: la versione chiesta al rientro (la scheda scritta
    // risponde da sola) conferma la stessa, e il riavvio si conta.
    board.send(&ardupilot_heartbeat());
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.link.reboots == 1));
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.vehicle.home.is_none()));
    assert_eq!(gcs.read(|s| s.link.board_changes), 0);
}

/// Il veicolo finto collegato, con l'identità dimostrata e l'orologio della
/// scheda oltre 3 s: dopo un riavvio i primi valori restano più di
/// `REORDER_MARGIN_MS` (1 s) sotto quelli di prima.
fn fake_with_clock() -> (Gcs, FakeVehicle) {
    let (gcs, vehicle) = connected_to_fake();
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.link.identity_confirmed
        && s.vehicle.baro[0].is_some_and(|b| b.at_ms >= 3000)));
    (gcs, vehicle)
}

#[test]
fn a_reboot_longer_than_lost_is_counted_once() {
    // Il riavvio vero del Pi: silenzio oltre 3 s, Lost, e la scheda torna con
    // l'orologio da capo. Il riavvio si riconosce e si conta una volta.
    let (gcs, vehicle) = fake_with_clock();
    vehicle.pause_heartbeat(HELD_PAUSE);
    assert!(wait_for(&gcs, LONG_WAIT, is(LinkState::Lost)));
    vehicle.end_pause();
    assert!(
        wait_for(&gcs, LONG_WAIT, |s| s.link.reboots >= 1),
        "riavvio non riconosciuto: {:?}",
        gcs.read(|s| (s.link.state.clone(), s.link.reboots))
    );
    // Più tardi, con l'orologio nuovo che va avanti, sempre uno.
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.link.identity_confirmed
        && s.vehicle.baro[0].is_some_and(|b| b.at_ms >= 1000)));
    assert_eq!(gcs.read(|s| (s.link.reboots, s.link.board_changes)), (1, 0));
    vehicle.stop();
}

#[test]
fn a_link_loss_longer_than_lost_is_not_a_reboot() {
    // Il collegamento cade oltre 3 s con la scheda che va avanti: al ritorno
    // l'orologio della scheda è andato avanti, e non è un riavvio.
    let (gcs, vehicle) = fake_with_clock();
    vehicle.drop_link(HELD_PAUSE);
    assert!(wait_for(&gcs, LONG_WAIT, is(LinkState::Lost)));
    let before = gcs
        .read(|s| s.vehicle.baro[0].map(|b| b.at_ms))
        .unwrap_or(0);
    vehicle.end_pause();
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.link.state
        == LinkState::Connected
        && s.link.identity_confirmed
        && s.vehicle.baro[0].is_some_and(|b| b.at_ms >= before + 3000)));
    assert_eq!(gcs.read(|s| (s.link.reboots, s.link.board_changes)), (0, 0));
    vehicle.stop();
}

#[test]
fn time_boot_ms_backwards_is_a_reboot() {
    // Il riavvio fa riscaricare i parametri e chiedere di nuovo i flussi, una
    // volta. Uno scaricamento che resta 1,5 s senza valori (il carico) ripete
    // la richiesta dell'elenco, a ragione; più di 3 s fra l'ultimo heartbeat
    // e l'ultima lettura possono far passare la GCS da Lost. Una prova in cui
    // può essere successo non dice niente e si ripete (vedi `until_valid`).
    until_valid(backwards_clock_reboot);
}

/// Il silenzio dopo cui lo scaricamento chiede di nuovo l'elenco (`SILENCE`
/// nei parametri).
const LIST_RETRY: Duration = Duration::from_millis(1500);

/// Una prova di `time_boot_ms_backwards_is_a_reboot`; `Err` con il motivo se
/// non dice niente.
fn backwards_clock_reboot() -> Result<(), String> {
    let (gcs, board) = MemoryBoard::connect();
    board.send(&attitude(5000));
    board.send(&attitude(5100));
    // La scheda riparte senza un buco di heartbeat: sequenza e orologio da 0.
    // Il primo valore indietro è solo un candidato; il secondo di fila
    // conferma il riavvio.
    board.restart_sequence();
    // L'ultimo heartbeat della scheda: dopo tace, e Lost arriva 3 s dopo che
    // la GCS l'ha letto, non prima di `beat`.
    let beat = Instant::now();
    board.send(&ardupilot_heartbeat());
    board.send(&attitude(20));
    board.send(&mark("segno: candidato"));
    assert!(wait_for(&gcs, LONG_WAIT, mark_read("segno: candidato")));
    // Il segno è letto, e con lui l'heartbeat: se è arrivato più di 2 s dopo
    // quello di prima (il carico), la GCS chiede i flussi una volta in più, a
    // ragione.
    let (reboots, resumed) = gcs.read(|s| (s.link.reboots, s.link.resumed_after_gap));
    if resumed != 0 {
        return Err(format!("riprese dopo un buco {resumed}"));
    }
    assert_eq!(reboots, 0, "riavvio da un valore solo");
    // La richiesta dell'elenco del secondo scaricamento parte dopo questo
    // invio.
    let confirming = Instant::now();
    board.send(&attitude(120));
    // Fino a 3 s da `beat` nessun tick può aver visto 3 s di silenzio: dopo,
    // la GCS può essere passata da Lost, e da Lost un riavvio non chiede
    // niente e lo scaricamento diventa vecchio. Ogni attesa finisce allora e
    // dà un valore; le verifiche vengono dopo il controllo del tempo.
    let deadline = beat + LOST_AFTER;
    let left = || deadline.saturating_duration_since(Instant::now());
    let confirmed = wait_for(&gcs, left(), |s| s.link.reboots == 1);
    // Parametri riscaricati e flussi chiesti di nuovo.
    let requested = wait_until(left(), || {
        board.param_lists() >= 2 && board.intervals() >= 2 * FLOWS
    });
    let completed = first_seen_within(&gcs, left(), |s| *s.params.state() == Download::Complete);
    // La sequenza ripartita da 0 non è una perdita.
    let (state, reboots, loss, download) = gcs.read(|s| {
        (
            s.link.state.clone(),
            s.link.reboots,
            s.link.loss_percent,
            s.params.state().clone(),
        )
    });
    let last = beat.elapsed();
    if last > LOST_AFTER {
        return Err(format!(
            "ultima lettura {last:?} dopo l'ultimo heartbeat: Lost possibile; \
             {state:?}, riavvii {reboots}, elenchi {}, intervalli {}, {download:?}",
            board.param_lists(),
            board.intervals()
        ));
    }
    assert!(confirmed, "riavvio non confermato: riavvii {reboots}");
    assert!(
        requested,
        "elenchi {}, intervalli {}",
        board.param_lists(),
        board.intervals()
    );
    let completed = completed.expect("il secondo scaricamento non finisce");
    let sent = board.close(&gcs);
    let lists = count(&sent, is_param_list);
    let took = completed - confirming;
    if lists != 2 && took >= LIST_RETRY {
        return Err(format!(
            "{lists} richieste dell'elenco, scaricamento finito {took:?} dopo il riavvio"
        ));
    }
    assert_eq!(
        (
            lists,
            count(&sent, is_command(MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL))
        ),
        (2, 2 * FLOWS),
        "elenchi e intervalli"
    );
    assert_eq!(state, LinkState::Connected);
    assert_eq!(loss, 0.0);
    Ok(())
}

/// HEARTBEAT della scheda armata.
fn armed_heartbeat() -> MavMessage {
    MavMessage::HEARTBEAT(HEARTBEAT_DATA {
        custom_mode: 0,
        mavtype: MavType::MAV_TYPE_QUADROTOR,
        autopilot: MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA,
        base_mode: MavModeFlag::MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
            | MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED,
        system_status: MavState::MAV_STATE_ACTIVE,
        mavlink_version: 3,
    })
}

/// EKF_STATUS_REPORT che garantisce la posizione orizzontale.
fn ekf_with_position() -> MavMessage {
    MavMessage::EKF_STATUS_REPORT(EKF_STATUS_REPORT_DATA {
        flags: EkfStatusFlags::EKF_POS_HORIZ_ABS,
        ..EKF_STATUS_REPORT_DATA::DEFAULT
    })
}

/// GLOBAL_POSITION_INT `i` passi da 3 m (270 × 10⁻⁷ gradi di latitudine) a
/// nord della casa del banco, con l'orologio della scheda a 5,1 s (come
/// l'ultimo ATTITUDE di `armed_with_track`, mandato subito prima).
fn position_step(i: i32) -> MavMessage {
    MavMessage::GLOBAL_POSITION_INT(GLOBAL_POSITION_INT_DATA {
        time_boot_ms: 5100,
        lat: 454_384_000 + 270 * i,
        lon: 109_916_000,
        ..GLOBAL_POSITION_INT_DATA::DEFAULT
    })
}

/// Il punto di `position_step(i)`.
fn step_point(i: i32) -> LatLon {
    LatLon::from_e7(454_384_000 + 270 * i, 109_916_000).expect("punto di prova valido")
}

/// La sessione di volo com'è nel core: armamenti, inizio del tempo da
/// armato, tratti della traccia, ultima posizione nota.
type SessionView = (u32, Option<Instant>, Vec<Vec<LatLon>>, Option<LastFix>);

fn session_view(s: &Shared) -> SessionView {
    let session = &s.vehicle.session;
    let segments = session.track.segments().into_iter().map(<[LatLon]>::to_vec);
    (
        session.arm_events,
        session.armed_since,
        segments.collect(),
        session.last_fix,
    )
}

/// La GCS collegata alla scheda in memoria, con l'UID confermato a un
/// heartbeat (un ritorno o un riavvio è della stessa scheda), armata dopo
/// l'heartbeat disarmato del collegamento, con l'orologio della scheda a
/// 5,1 s, la casa e una traccia di `points` punti; con un istante in cui la
/// GCS aveva già letto tutto, quindi dopo l'arrivo dell'orologio a 5,1 s: un
/// orologio della scheda contato da 5,1 s a partire da lì non è mai avanti
/// sullo scarto più basso della sessione (vedi `same_boot_attitude`). `Err`
/// se nel frattempo la GCS può essere passata da Lost (il carico): la prova
/// non direbbe niente.
fn armed_with_track(points: i32) -> Result<(Gcs, MemoryBoard, Instant), String> {
    let (gcs, board) = MemoryBoard::connect();
    assert!(wait_for(&gcs, LONG_WAIT, |s| s
        .link
        .board
        .is_some_and(|b| matches!(b.uid, BoardUid::Known { .. }))));
    let beat = Instant::now();
    board.send(&armed_heartbeat());
    board.send(&attitude(5000));
    board.send(&attitude(5100));
    board.send(&home_position(454_384_000, 109_916_000));
    board.send(&ekf_with_position());
    for i in 0..points {
        board.send(&position_step(i));
    }
    let expected = usize::try_from(points).expect("punti");
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.vehicle.session.track.len()
        == expected
        && s.vehicle.home.is_some()));
    let clock = Instant::now();
    let (resumed, changes) = gcs.read(|s| (s.link.resumed_after_gap, s.link.board_changes));
    let last = beat.elapsed();
    if (resumed, changes) != (0, 0) || last > LOST_AFTER {
        return Err(format!(
            "riprese {resumed}, cambi di scheda {changes}, ultima lettura {last:?} dopo l'heartbeat"
        ));
    }
    Ok((gcs, board, clock))
}

/// ATTITUDE con l'orologio della scheda andato avanti, da 5,1 s, quanto
/// l'orologio monotono da `clock` (vedi `armed_with_track`): lo stesso avvio.
/// `clock` viene dopo l'arrivo del campione a 5,1 s, quindi lo scarto di
/// questo campione non scende mai sotto quello più basso della sessione: la
/// prova può solo aspettare (un ritardo del carico), mai dire «un altro
/// avvio».
fn same_boot_attitude(clock: Instant) -> MavMessage {
    let ran = u32::try_from(clock.elapsed().as_millis()).expect("durata in ms");
    attitude(5100 + ran)
}

#[test]
fn a_link_return_keeps_the_session() {
    // Un ritorno del collegamento non è un nuovo armamento e non cancella
    // traccia e tempo (spec §2.5).
    until_valid(|| {
        let (gcs, board, clock) = armed_with_track(5)?;
        let before = gcs.read(session_view);
        assert_eq!(before.0, 1);
        assert!(before.1.is_some());
        assert_eq!(
            before.2,
            [(0..5).map(step_point).collect::<Vec<_>>()],
            "traccia prima del silenzio"
        );
        assert_eq!(before.3.map(|f| f.at), Some(step_point(4)));
        // Più di 3 s di silenzio: Lost. Poi la stessa scheda torna, armata.
        assert!(wait_for(&gcs, LONG_WAIT, is(LinkState::Lost)));
        assert_eq!(gcs.read(session_view), before, "sessione durante Lost");
        board.send(&armed_heartbeat());
        assert!(wait_for(&gcs, LONG_WAIT, is(LinkState::Connected)));
        board.send(&mark("segno: tornata"));
        assert!(wait_for(&gcs, LONG_WAIT, mark_read("segno: tornata")));
        assert_eq!(gcs.read(|s| s.link.board_changes), 0);
        // Dopo il silenzio, senza un orologio della scheda, l'avvio potrebbe
        // essere un altro: il tempo da armato non è noto («—»).
        let returned = gcs.read(session_view);
        assert_eq!(returned, (before.0, None, before.2.clone(), before.3));
        // L'orologio della scheda andato avanti quanto il tempo passato prova
        // lo stesso avvio: il tempo continua dal primo armamento. Si manda
        // finché non si vede: un campione arrivato tardi (il carico) aspetta
        // quello dopo.
        let proven = wait_value(LONG_WAIT, || {
            board.send(&same_boot_attitude(clock));
            wait_for(&gcs, Duration::from_millis(200), |s| {
                s.vehicle.session.armed_since.is_some()
            })
            .then_some(())
        });
        if proven.is_none() {
            return Err("lo stesso avvio non si prova entro l'attesa (il carico)".into());
        }
        assert_eq!(gcs.read(session_view), before, "sessione dopo il ritorno");
        Ok(())
    });
}

#[test]
fn a_reboot_ends_the_timer_and_keeps_the_track_visible() {
    // Più di 3 s fra l'ultimo heartbeat e la conferma del riavvio possono far
    // passare la GCS da Lost, che azzera il veicolo per un'altra strada: una
    // prova in cui può essere successo non dice niente e si ripete.
    until_valid(reboot_keeps_the_track);
}

/// Una prova di `a_reboot_ends_the_timer_and_keeps_the_track_visible`; `Err`
/// con il motivo se non dice niente.
fn reboot_keeps_the_track() -> Result<(), String> {
    let (gcs, board, _) = armed_with_track(5)?;
    let before = gcs.read(session_view);
    // Riavvio senza buco di heartbeat: sequenza e orologio da 0, confermato
    // dal secondo valore indietro.
    board.restart_sequence();
    let beat = Instant::now();
    board.send(&armed_heartbeat());
    board.send(&attitude(20));
    board.send(&attitude(120));
    let deadline = beat + LOST_AFTER;
    let left = || deadline.saturating_duration_since(Instant::now());
    let confirmed = wait_for(&gcs, left(), |s| s.link.reboots == 1);
    let (after, home, changes) =
        gcs.read(|s| (session_view(s), s.vehicle.home, s.link.board_changes));
    let last = beat.elapsed();
    if last > LOST_AFTER {
        return Err(format!(
            "ultima lettura {last:?} dopo l'ultimo heartbeat: Lost possibile"
        ));
    }
    assert!(confirmed, "riavvio non confermato");
    assert_eq!(changes, 0);
    assert_eq!(home, None, "la casa di prima del riavvio è rimasta");
    // Il tempo da armato non continua; armamenti, traccia e ultima posizione
    // nota restano.
    assert_eq!(after, (before.0, None, before.2.clone(), before.3));
    // Un punto nuovo, a 3 m dall'ultimo, comincia un tratto nuovo.
    board.send(&armed_heartbeat());
    board.send(&ekf_with_position());
    board.send(&position_step(5));
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.vehicle.session.track.len() == 6));
    let segments = gcs.read(session_view).2;
    assert_eq!(
        segments,
        [
            (0..5).map(step_point).collect::<Vec<_>>(),
            vec![step_point(5)]
        ]
    );
    Ok(())
}

/// AUTOPILOT_VERSION di un'altra scheda: un UID diverso da quello della
/// scheda in memoria.
fn other_board_version() -> MavMessage {
    MavMessage::AUTOPILOT_VERSION(AUTOPILOT_VERSION_DATA {
        flight_sw_version: 0x0407_00FF,
        uid: MEMORY_BOARD_UID + 1,
        ..AUTOPILOT_VERSION_DATA::DEFAULT
    })
}

#[test]
fn a_new_board_inherits_nothing() {
    until_valid(|| {
        let (gcs, board, _) = armed_with_track(5)?;
        assert_eq!(gcs.read(session_view).0, 1);
        board.send(&other_board_version());
        assert!(wait_for(&gcs, LONG_WAIT, |s| s.link.board_changes >= 1));
        assert_eq!(gcs.read(session_view), (0, None, Vec::new(), None));
        Ok(())
    });
}

// La sorveglianza dei flussi chiesti, con il worker vero e il finto.

/// L'orologio della scheda (`time_boot_ms` di SCALED_PRESSURE) dell'ultima
/// lettura pubblicata; `None` senza.
fn board_clock(s: &Shared) -> Option<u64> {
    s.vehicle.baro[0].map(|b| b.at_ms)
}

/// Il finto collegato, con l'heartbeat a `FAST_BEAT`, l'identità confermata e
/// l'orologio della scheda oltre 30 s (`power_on_earlier`): i valori dopo un
/// riavvio restano molto sotto quelli di prima.
fn watched_fake(params: Vec<(String, f32)>) -> (Gcs, FakeVehicle) {
    let (gcs, listen) = listening_gcs();
    let vehicle = FakeVehicle::with_setup(listen, params, |f| f.set_heartbeat_period(FAST_BEAT));
    vehicle.power_on_earlier(Duration::from_secs(30));
    assert!(wait_for(&gcs, LONG_WAIT, |s| {
        s.link.state == LinkState::Connected
            && s.link.identity_confirmed
            && board_clock(s).is_some_and(|t| t >= 30_000)
    }));
    (gcs, vehicle)
}

/// Un riavvio di 1,5 s senza ripresa dell'heartbeat (`quick_reboot`) e con i
/// flussi della scheda a 0 (i valori di fabbrica di Copter): dopo il riavvio
/// arrivano solo heartbeat. I flussi si chiedono di nuovo, la telemetria torna
/// e il riavvio si conta una volta. Vista fallire senza la sorveglianza:
/// nessun riavvio visto, la telemetria non torna.
#[test]
fn a_short_reboot_with_the_board_streams_at_0_is_seen_once() {
    until_valid(short_reboot_without_board_streams);
}

/// Una prova di `a_short_reboot_with_the_board_streams_at_0_is_seen_once`;
/// `Err` se il carico ha allungato il buco fino alla ripresa (o a Lost).
fn short_reboot_without_board_streams() -> Result<(), String> {
    let (gcs, vehicle) = watched_fake(with_board_streams_at_0(Vec::new()));
    quick_reboot(&gcs, &vehicle)?;
    // La telemetria del nuovo avvio, con la scheda riconfermata.
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.link.identity_confirmed
        && board_clock(s).is_some_and(|t| t < 20_000)));
    let (reboots, changes, gaps, silent) = gcs.read(|s| {
        let l = &s.link;
        (
            l.reboots,
            l.board_changes,
            l.resumed_after_gap,
            l.streams_silent,
        )
    });
    if gaps > 0 {
        return Err(format!("{gaps} riprese dopo il riavvio"));
    }
    assert_eq!((reboots, changes, silent), (1, 0, false));
    vehicle.stop();
    Ok(())
}

/// Un riavvio corto con gli heartbeat in BOOT durante l'avvio (come
/// `AP_Vehicle::scheduler_delay_callback` di master: il gancio
/// `boot_heartbeats` del finto) e i flussi della scheda a 0: il BOOT apre un
/// episodio e la sorveglianza aspetta; all'uscita i flussi si chiedono, la
/// telemetria torna e il riavvio si conta una volta, con la richiesta del
/// riavvio riconosciuto e nessun'altra.
#[test]
fn a_short_reboot_with_boot_heartbeats_asks_the_streams_at_the_boot_end() {
    until_valid(short_reboot_with_boot_heartbeats);
}

/// Una prova di `a_short_reboot_with_boot_heartbeats_asks_the_streams_at_the_boot_end`;
/// `Err` se il carico ha allungato il buco fino alla ripresa (o a Lost).
fn short_reboot_with_boot_heartbeats() -> Result<(), String> {
    let (gcs, vehicle) = watched_fake(with_board_streams_at_0(Vec::new()));
    vehicle.boot_heartbeats(true);
    let intervals = || command_long_count(&vehicle, MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL);
    let asked = intervals();
    let gaps = gcs.read(|s| s.link.resumed_after_gap);
    vehicle.pause_heartbeat(Duration::from_millis(2500));
    let boot = MavState::MAV_STATE_BOOT as u8;
    let booting = wait_for(&gcs, LONG_WAIT, |s| {
        s.vehicle.system_status == Some(boot) || s.link.resumed_after_gap > gaps
    });
    // La telemetria del nuovo avvio, con la scheda riconfermata.
    let back = wait_for(&gcs, LONG_WAIT, |s| {
        s.link.identity_confirmed && board_clock(s).is_some_and(|t| t < 20_000)
    });
    let (reboots, changes, resumed, silent, state) = gcs.read(|s| {
        let l = &s.link;
        (
            l.reboots,
            l.board_changes,
            l.resumed_after_gap,
            l.streams_silent,
            l.state.clone(),
        )
    });
    if resumed > gaps || state == LinkState::Lost {
        return Err(format!(
            "buco oltre la ripresa: {resumed} riprese, {state:?}"
        ));
    }
    assert!(booting, "heartbeat in BOOT non visto");
    assert!(back, "telemetria non tornata");
    assert_eq!((reboots, changes, silent), (1, 0, false));
    // All'uscita dal BOOT e al riavvio riconosciuto.
    assert!(wait_until(LONG_WAIT, || intervals() >= asked + 2 * FLOWS));
    assert_eq!(intervals() - asked, 2 * FLOWS);
    vehicle.stop();
    Ok(())
}

/// I flussi muti senza riavvio, con la scheda armata e il flusso del pilota
/// attivo per tutto il tempo: intervalli dimenticati (un'altra stazione) →
/// chiesti di nuovo, nessun riavvio contato; poi una scheda che accetta le
/// richieste e non manda → tre tentativi e «la scheda non manda i messaggi
/// richiesti». Il flusso del pilota non cade mai. Vista fallire senza la
/// sorveglianza: nessuna richiesta, la telemetria non torna.
#[test]
fn silent_streams_are_asked_again_without_cutting_the_pilot_stream() {
    until_valid(silent_streams_with_the_pilot_stream);
}

/// Una prova di `silent_streams_are_asked_again_without_cutting_the_pilot_stream`;
/// `Err` se il carico ha fatto passare la GCS da una ripresa.
fn silent_streams_with_the_pilot_stream() -> Result<(), String> {
    let (gcs, vehicle) = watched_fake(without_radio_failsafe(Vec::new()));
    vehicle.set_armed(true);
    assert!(wait_for(&gcs, LONG_WAIT, |s| s.vehicle.armed));
    let stream = gcs.read(|s| s.link.manual_stream);
    // I MANUAL_CONTROL presi dal worker: mandati, o scartati perché rimasti
    // in coda troppo (il PC carico). Nessun'altra strada.
    let taken = |s: &Shared| s.manual.sent + s.manual.dropped_stale;
    let taken_before = gcs.read(taken);
    let stop = Arc::new(AtomicBool::new(false));
    let commands = Arc::new(AtomicUsize::new(0));
    let pilot = {
        let (gcs, stop, commands) = (gcs.clone(), stop.clone(), commands.clone());
        thread::spawn(move || {
            while !stop.load(Ordering::Relaxed) {
                gcs.send(Command::Manual {
                    mc: ManualControl::NEUTRAL,
                    stream,
                });
                commands.fetch_add(1, Ordering::Relaxed);
                thread::sleep(Duration::from_millis(50));
            }
        })
    };
    let intervals = || command_long_count(&vehicle, MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL);
    // Intervalli dimenticati: chiesti di nuovo, la telemetria torna con
    // l'orologio di prima.
    let clock = gcs.read(board_clock).unwrap_or(0);
    let asked = intervals();
    vehicle.forget_streams();
    assert!(wait_until(LONG_WAIT, || intervals() >= asked + FLOWS));
    assert!(wait_for(&gcs, LONG_WAIT, |s| board_clock(s)
        .is_some_and(|t| t > clock + 3000)));
    // Una scheda che accetta e non manda.
    vehicle.ignore_stream_requests(true);
    let asked = intervals();
    vehicle.forget_streams();
    assert!(
        wait_for(&gcs, 3 * LONG_WAIT, |s| s.link.streams_silent),
        "{:?}",
        gcs.read(|s| s.link.clone())
    );
    // Dopo l'ultimo tentativo non parte più niente (il primo tentativo lento
    // è a 30 s): due heartbeat della GCS dopo «non manda», cioè almeno un
    // secondo di giri del worker.
    let seen = vehicle.received().len();
    assert!(wait_until(LONG_WAIT, || {
        let received = vehicle.received();
        received
            .get(seen..)
            .and_then(|after| up_to_heartbeat_after(after, |_| true, 2))
            .is_some()
    }));
    let sent = intervals() - asked;
    stop.store(true, Ordering::Relaxed);
    let _ = pilot.join();
    let commands = u64::try_from(commands.load(Ordering::Relaxed)).unwrap_or(u64::MAX);
    let all_taken = wait_for(&gcs, LONG_WAIT, |s| taken(s) >= taken_before + commands);
    let (link, manual, armed) = gcs.read(|s| (s.link.clone(), s.manual.clone(), s.vehicle.armed));
    if link.resumed_after_gap > 0 {
        return Err(format!(
            "{} riprese: la prova non dice niente",
            link.resumed_after_gap
        ));
    }
    assert_eq!(sent, 3 * FLOWS, "tre tentativi");
    assert_eq!((link.reboots, link.board_changes), (0, 0));
    assert!(armed, "la scheda resta armata");
    assert_eq!(link.manual_stream, stream);
    assert_eq!(
        (manual.refused_unconfirmed, manual.dropped_old_stream),
        (0, 0),
        "{manual:?}"
    );
    // Ogni comando del pilota preso, nessuno caduto per altre strade.
    assert!(all_taken, "{manual:?}");
    assert_eq!(gcs.read(taken) - taken_before, commands, "{manual:?}");
    assert!(commands > 0);
    vehicle.stop();
    Ok(())
}

// Parametri scritti che aspettano il riavvio (`Shared::reboot_due`).

/// Il tetto dello scaricamento dei mille parametri del finto, comunque vada
/// avanti (come `DOWNLOAD_CAP` delle prove dei parametri: circa 9 volte il
/// più lungo misurato).
const REBOOT_DUE_READY: Duration = Duration::from_secs(60);

/// Il finto con i parametri di base, collegato, con lo scaricamento finito,
/// l'identità confermata e l'orologio della scheda oltre 3 s: dopo un
/// riavvio i primi valori restano sotto quelli di prima.
fn fake_with_params() -> (Gcs, FakeVehicle) {
    let (gcs, listen) = listening_gcs();
    let vehicle = FakeVehicle::with_params(listen, gc_core::sim::baseline_params());
    assert!(
        wait_for(&gcs, REBOOT_DUE_READY, |s| {
            s.link.state == LinkState::Connected
                && *s.params.state() == Download::Complete
                && s.link.identity_confirmed
                && board_clock(s).is_some_and(|t| t >= 3000)
        }),
        "il finto non è pronto: {:?}",
        gcs.read(|s| (s.link.state.clone(), s.params.state().clone()))
    );
    (gcs, vehicle)
}

/// Manda la scrittura di `name` e ne aspetta l'esito nel registro. Un rifiuto
/// per l'heartbeat vecchio (`NoFreshHeartbeat`, il carico) non dice niente
/// sulla scrittura: si rimanda, al più 5 volte.
fn write_outcome(gcs: &Gcs, name: &str, value: f32) -> Result<WriteOutcome, WriteError> {
    for _ in 0..5 {
        let before = gcs.read(|s| s.write_count);
        gcs.send(Command::SetParam {
            name: name.into(),
            value,
        });
        let (_, result) = first_value_within(gcs, Duration::from_secs(30), |s| {
            let new = usize::try_from(s.write_count - before).unwrap_or(usize::MAX);
            s.write_log
                .iter()
                .rev()
                .take(new)
                .find(|(n, _)| n == name)
                .map(|(_, r)| *r)
        })
        .expect("la scrittura non ha esito");
        if result != Err(WriteError::NoFreshHeartbeat) {
            return result;
        }
    }
    panic!("scrittura di {name} rifiutata 5 volte per l'heartbeat vecchio");
}

/// `FRAME_CLASS` scritto e confermato dal finto, già in `reboot_due`; `Err`
/// se il carico ha chiuso la scrittura in un altro modo (Lost).
fn frame_class_confirmed(gcs: &Gcs) -> Result<(), String> {
    match write_outcome(gcs, "FRAME_CLASS", 1.0) {
        Ok(WriteOutcome::Confirmed(_)) => {
            let due = gcs.read(|s| s.reboot_due.clone());
            assert_eq!(due, BTreeSet::from(["FRAME_CLASS".to_string()]));
            Ok(())
        }
        other => Err(format!("FRAME_CLASS non confermato: {other:?}")),
    }
}

#[test]
fn confirmed_reboot_param_is_due() {
    until_valid(|| {
        let (gcs, vehicle) = fake_with_params();
        assert!(gcs.read(|s| s.reboot_due.is_empty()));
        frame_class_confirmed(&gcs)?;
        // BATT_LOW_VOLT non chiede il riavvio: confermato, non entra.
        match write_outcome(&gcs, "BATT_LOW_VOLT", 10.5) {
            Ok(WriteOutcome::Confirmed(_)) => {}
            other => return Err(format!("BATT_LOW_VOLT non confermato: {other:?}")),
        }
        let due = gcs.read(|s| s.reboot_due.clone());
        assert_eq!(due, BTreeSet::from(["FRAME_CLASS".to_string()]));
        vehicle.stop();
        Ok(())
    });
}

#[test]
fn confirmed_orientation_without_metadata_flag_is_due() {
    // AHRS_ORIENTATION vale dal prossimo avvio, ma i metadati non hanno il flag:
    // `MetaDb::needs_reboot` lo conosce da un elenco a parte.
    until_valid(|| {
        let (gcs, vehicle) = fake_with_params();
        match write_outcome(&gcs, "AHRS_ORIENTATION", 2.0) {
            Ok(WriteOutcome::Confirmed(_)) => {}
            other => return Err(format!("AHRS_ORIENTATION non confermato: {other:?}")),
        }
        let due = gcs.read(|s| s.reboot_due.clone());
        assert_eq!(due, BTreeSet::from(["AHRS_ORIENTATION".to_string()]));
        vehicle.stop();
        Ok(())
    });
}

#[test]
fn refused_write_is_not_due() {
    until_valid(|| {
        let (gcs, vehicle) = fake_with_params();
        vehicle.ignore_param_sets(true);
        let result = write_outcome(&gcs, "FRAME_CLASS", 1.0);
        // La scheda non ha detto di avere il valore nuovo: non entra.
        assert!(gcs.read(|s| s.reboot_due.is_empty()), "{result:?}");
        if result != Ok(WriteOutcome::Timeout) {
            return Err(format!("esito diverso dalla scadenza: {result:?}"));
        }
        vehicle.stop();
        Ok(())
    });
}

#[test]
fn board_reboot_clears_reboot_due() {
    until_valid(|| {
        let (gcs, vehicle) = fake_with_params();
        frame_class_confirmed(&gcs)?;
        vehicle.reboot_board();
        assert!(
            wait_for(&gcs, Duration::from_secs(30), |s| s.link.reboots >= 1
                && s.link.identity_confirmed),
            "riavvio non riconosciuto: {:?}",
            gcs.read(|s| (s.link.state.clone(), s.link.reboots))
        );
        let (reboots, changes, due) =
            gcs.read(|s| (s.link.reboots, s.link.board_changes, s.reboot_due.clone()));
        assert!(due.is_empty(), "{due:?}");
        // Il riavvio riconosciuto della stessa scheda; con la versione in
        // ritardo per il carico si conta come un'altra, e la prova non dice
        // niente.
        if (reboots, changes) != (1, 0) {
            return Err(format!("riavvii {reboots}, cambi di scheda {changes}"));
        }
        vehicle.stop();
        Ok(())
    });
}

#[test]
fn reconnect_without_reboot_keeps_reboot_due() {
    until_valid(|| {
        let (gcs, vehicle) = fake_with_params();
        frame_class_confirmed(&gcs)?;
        let before = gcs.read(board_clock).unwrap_or(0);
        vehicle.drop_link(Duration::from_millis(3500));
        // Il collegamento torna con l'orologio della scheda andato avanti oltre
        // il buco, e la scheda riconfermata.
        assert!(
            wait_for(&gcs, Duration::from_secs(30), |s| s.link.state
                == LinkState::Connected
                && s.link.identity_confirmed
                && board_clock(s).is_some_and(|t| t >= before + 5500)),
            "il collegamento non torna: {:?}",
            gcs.read(|s| s.link.state.clone())
        );
        let (reboots, changes, due) =
            gcs.read(|s| (s.link.reboots, s.link.board_changes, s.reboot_due.clone()));
        // Con la versione in ritardo per il carico la scheda si conta come
        // un'altra, e l'insieme si svuota a ragione: la prova non dice niente.
        if (reboots, changes) != (0, 0) {
            return Err(format!("riavvii {reboots}, cambi di scheda {changes}"));
        }
        assert_eq!(due, BTreeSet::from(["FRAME_CLASS".to_string()]));
        vehicle.stop();
        Ok(())
    });
}
