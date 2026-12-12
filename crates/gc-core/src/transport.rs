//! Trasporto MAVLink: il trait usato dal worker, UDP su un socket proprio, TCP
//! con la libreria `mavlink` e una coppia in memoria per i test.

use std::fmt;
use std::io::{self, Read};
use std::net::{IpAddr, Ipv4Addr, Ipv6Addr, SocketAddr, TcpStream, UdpSocket};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::time::Duration;

use crossbeam_channel::{select_biased, Receiver, Sender};
use mavlink::dialects::ardupilotmega::MavMessage;
use mavlink::error::{MessageReadError, MessageWriteError};
use mavlink::{
    Connectable, Connection, MAVLinkMessageRaw, MAVLinkV2MessageRaw, MavConnection, MavHeader,
    MavlinkReader, MavlinkVersion, Message, TcpConfig,
};

/// TCP: attesa massima di una lettura (vedi `TcpTransport`).
const TCP_READ_TIMEOUT: Duration = Duration::from_millis(100);

/// TCP: attesa massima di un invio. Una scheda che non legge riempie i buffer:
/// da lì ogni invio ferma il worker al più per questo tempo, poi dà errore.
const TCP_WRITE_TIMEOUT: Duration = Duration::from_secs(1);

/// Attesa massima di `connect` in TCP.
const CONNECT_TIMEOUT: Duration = Duration::from_secs(2);

/// L'id di MAG_CAL_REPORT, che il trasporto passa grezzo (vedi `Frame`).
const MAG_CAL_REPORT_ID: u32 = 192;

/// Un messaggio ricevuto. MAG_CAL_REPORT (192) arriva grezzo, con il payload
/// com'è sul filo (dopo il controllo del CRC): il crate `mavlink` 0.21 non
/// conosce le rotazioni 41-43 di `rotations.h`, che il calibratore della
/// bussola può proporre, e con un valore ignoto in un campo enum scarta tutto
/// il messaggio (`ParserError::InvalidEnum`). Il worker lo legge con
/// `calib::mag::decode_mag_cal_report`. Gli altri messaggi arrivano
/// decodificati.
#[derive(Debug, Clone, PartialEq)]
#[expect(
    clippy::large_enum_variant,
    reason = "il messaggio decodificato viaggia per valore come prima di `Frame`, senza un'allocazione per messaggio; il rapporto grezzo è il caso raro"
)]
pub enum Frame {
    Message(MavHeader, MavMessage),
    MagCalReport(MavHeader, Vec<u8>),
}

/// Il frame di `raw`: MAG_CAL_REPORT grezzo, gli altri decodificati; `None`
/// per un messaggio che il dialetto non sa decodificare, che si salta.
fn frame_of(raw: &MAVLinkMessageRaw) -> Option<Frame> {
    let h = MavHeader {
        system_id: raw.system_id(),
        component_id: raw.component_id(),
        sequence: raw.sequence(),
    };
    if raw.message_id() == MAG_CAL_REPORT_ID {
        return Some(Frame::MagCalReport(h, raw.payload().to_vec()));
    }
    <MavMessage as Message>::parse(raw.version(), raw.message_id(), raw.payload())
        .ok()
        .map(|m| Frame::Message(h, m))
}

/// Un canale MAVLink.
///
/// `recv_frame` aspetta il prossimo messaggio senza limite di tempo, ed è
/// l'unico metodo di ricezione da implementare: chi avvolge un altro
/// trasporto lo delega a lui, altrimenti un MAG_CAL_REPORT grezzo passerebbe
/// da `recv` e, con una rotazione che il crate non conosce, sparirebbe.
/// `close`, da un altro thread, chiude il canale e sveglia la ricezione in
/// attesa: da lì non aspetta più, restituisce al più i messaggi già arrivati
/// e poi un errore.
pub trait Transport: Send + Sync {
    fn recv_frame(&self) -> io::Result<Frame>;

    /// Il prossimo messaggio decodificato (veicolo finto, test): un
    /// MAG_CAL_REPORT che il crate non sa decodificare si scarta.
    fn recv(&self) -> io::Result<(MavHeader, MavMessage)> {
        loop {
            if let Some(m) = decoded(self.recv_frame()?) {
                return Ok(m);
            }
        }
    }

    /// Gancio dei test: il prossimo frame già arrivato, senza aspettare (il
    /// worker e il veicolo finto a passi); `None` se non c'è niente. Dopo
    /// `close` un errore, come `recv_frame`. Solo il trasporto in memoria ne
    /// ha uno: gli altri non danno niente senza aspettare.
    #[cfg(feature = "test-hooks")]
    fn try_recv_frame(&self) -> Option<io::Result<Frame>> {
        None
    }

    /// Gancio dei test: come `recv`, senza aspettare (vedi `try_recv_frame`).
    #[cfg(feature = "test-hooks")]
    fn try_recv(&self) -> Option<io::Result<(MavHeader, MavMessage)>> {
        loop {
            match self.try_recv_frame()? {
                Ok(frame) => {
                    if let Some(m) = decoded(frame) {
                        return Some(Ok(m));
                    }
                }
                Err(e) => return Some(Err(e)),
            }
        }
    }

    fn send(&self, h: &MavHeader, m: &MavMessage) -> io::Result<()>;
    /// `false` se il risveglio non è partito (UDP: l'invio al socket stesso è
    /// fallito, per esempio perché l'indirizzo d'ascolto non c'è più): allora
    /// una `recv` già in attesa torna solo al prossimo datagramma o errore.
    fn close(&self) -> bool;

    /// La scheda seguita (sistema, componente), o `None` quando non ce n'è una.
    /// In UDP l'indirizzo da cui arriva il primo messaggio della scheda diventa
    /// l'unico ascoltato e l'unico a cui si manda, finché la scheda non cambia
    /// o non torna `None` (vedi `Route`). Gli altri trasporti hanno un
    /// solo interlocutore: non fanno niente.
    fn follow(&self, _target: Option<(u8, u8)>) {}

    /// Quanti datagrammi arrivati da un indirizzo diverso da quello della
    /// scheda sono stati ignorati da quando il trasporto è aperto (solo UDP).
    fn ignored(&self) -> u64 {
        0
    }

    /// L'indirizzo locale del socket, per UDP; `None` per gli altri trasporti.
    fn local_addr(&self) -> Option<SocketAddr> {
        None
    }

    /// L'IP della scheda all'altro capo: in TCP quello a cui ci si è collegati, in UDP
    /// quello fissato dalla scheda seguita (`Route::pinned`). `None` finché non si sa.
    /// Serve al video della telecamera della scheda (G-Controller, schermata di volo).
    fn board_ip(&self) -> Option<IpAddr> {
        None
    }
}

/// Il messaggio decodificato di `frame`; `None` per un MAG_CAL_REPORT che il
/// crate non sa decodificare.
fn decoded(frame: Frame) -> Option<(MavHeader, MavMessage)> {
    match frame {
        Frame::Message(h, m) => Some((h, m)),
        Frame::MagCalReport(h, payload) => {
            <MavMessage as Message>::parse(MavlinkVersion::V2, MAG_CAL_REPORT_ID, &payload)
                .ok()
                .map(|m| (h, m))
        }
    }
}

/// L'errore di `recv` dopo `close`.
fn closed() -> io::Error {
    io::ErrorKind::NotConnected.into()
}

fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(PoisonError::into_inner)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Endpoint {
    Udp { listen: SocketAddr },
    Tcp { remote: SocketAddr },
}

impl Endpoint {
    /// Indirizzo nel formato della libreria `mavlink`.
    pub fn address(&self) -> String {
        match self {
            Endpoint::Udp { listen } => format!("udpin:{listen}"),
            Endpoint::Tcp { remote } => format!("tcpout:{remote}"),
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum LinkError {
    PortInUse(u16),
    Unreachable(String),
    Other(String),
}

impl fmt::Display for LinkError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            LinkError::PortInUse(port) => write!(
                f,
                "La porta {port} è usata da un altro programma: chiudilo o usa TCP"
            ),
            LinkError::Unreachable(address) => write!(
                f,
                "Impossibile collegarsi a {address}: controlla l'indirizzo e che la scheda sia accesa"
            ),
            LinkError::Other(message) => write!(f, "Errore di collegamento: {message}"),
        }
    }
}

impl std::error::Error for LinkError {}

/// Apre il collegamento. In TCP può restare fermo fino a 2 s (indirizzo che non
/// risponde): il worker la chiama in un thread a parte.
pub fn open(endpoint: &Endpoint) -> Result<Arc<dyn Transport>, LinkError> {
    let opened = match endpoint {
        Endpoint::Udp { listen } => udp(*listen, None),
        Endpoint::Tcp { remote } => tcp(*remote),
    };
    opened.map_err(|e| open_error(endpoint, e))
}

/// Apre l'ascolto UDP del simulatore su `listen`, che sente solo il veicolo finto
/// partito da G-Controller (`fake`, l'indirizzo del suo socket): un altro mittente,
/// anche in loopback sulla stessa porta (un MAVProxy, una SITL, un inoltro), si scarta
/// sempre, anche dopo una perdita.
pub fn open_simulator(
    listen: SocketAddr,
    fake: SocketAddr,
) -> Result<Arc<dyn Transport>, LinkError> {
    let opened = udp_transport(listen, None).map(|t| {
        lock(&t.route).only = Some(fake);
        Arc::new(t) as Arc<dyn Transport>
    });
    opened.map_err(|e| open_error(&Endpoint::Udp { listen }, e))
}

fn open_error(endpoint: &Endpoint, e: io::Error) -> LinkError {
    use io::ErrorKind::*;
    match (endpoint, e.kind()) {
        (Endpoint::Udp { listen }, AddrInUse) => LinkError::PortInUse(listen.port()),
        (
            Endpoint::Tcp { remote },
            TimedOut | ConnectionRefused | ConnectionReset | ConnectionAborted | HostUnreachable
            | NetworkUnreachable,
        ) => LinkError::Unreachable(remote.to_string()),
        _ => LinkError::Other(e.to_string()),
    }
}

/// Legge il prossimo frame con `read`, che dà i messaggi grezzi col CRC
/// controllato, saltando quelli che il dialetto non sa decodificare (tranne
/// MAG_CAL_REPORT, che passa grezzo: vedi `Frame`).
fn next_frame(
    mut read: impl FnMut() -> Result<MAVLinkMessageRaw, MessageReadError>,
) -> io::Result<Frame> {
    loop {
        match read() {
            Ok(raw) => {
                if let Some(frame) = frame_of(&raw) {
                    return Ok(frame);
                }
            }
            Err(MessageReadError::Parse(_)) => {}
            Err(MessageReadError::Io(e)) => return Err(e),
        }
    }
}

/// Sistema e componente del mittente di un frame.
fn sender_of(frame: &Frame) -> Option<(u8, u8)> {
    let (Frame::Message(h, _) | Frame::MagCalReport(h, _)) = frame;
    u8::try_from(h.system_id)
        .ok()
        .map(|system| (system, h.component_id))
}

/// UDP su `bind`. Le risposte vanno a chi ha mandato l'ultimo messaggio
/// MAVLink letto (vedi `Route`); prima del primo, a `peer` (se c'è).
pub(crate) fn udp(bind: SocketAddr, peer: Option<SocketAddr>) -> io::Result<Arc<dyn Transport>> {
    Ok(Arc::new(udp_transport(bind, peer)?))
}

fn udp_transport(bind: SocketAddr, peer: Option<SocketAddr>) -> io::Result<UdpTransport> {
    let socket = UdpSocket::bind(bind)?;
    let route = Arc::new(Mutex::new(Route {
        peer,
        ..Route::default()
    }));
    let closed = Arc::new(AtomicBool::new(false));
    let datagrams = Datagrams {
        socket: socket.try_clone()?,
        route: route.clone(),
        closed: closed.clone(),
    };
    Ok(UdpTransport {
        wake_to: wake_address(socket.local_addr()?),
        socket,
        reader: Mutex::new(MavlinkReader::new(datagrams)),
        route,
        closed,
    })
}

/// Da chi si ascolta e a chi si manda, in UDP.
///
/// Senza scheda seguita (`follow` a `None`) si ascolta chiunque e si risponde
/// all'indirizzo dell'ultimo messaggio MAVLink letto: un datagramma che non è
/// MAVLink non sposta le risposte. Con una scheda seguita, il primo messaggio
/// con il suo sistema e componente fissa il suo indirizzo (`pinned`): da lì i
/// datagrammi da ogni altro indirizzo si scartano prima di decodificarli, e si
/// contano (`ignored`). La stessa scheda ripartita dallo stesso indirizzo
/// resta ascoltata; da un indirizzo nuovo (per esempio un'altra porta
/// d'uscita dopo un riavvio del Pi) si ascolta solo dopo che il worker,
/// passato a `Lost`, ha liberato l'indirizzo con `follow(None)`.
#[derive(Default)]
struct Route {
    /// Il solo indirizzo ascoltato, per sempre: il veicolo finto del simulatore
    /// (`open_simulator`).
    only: Option<SocketAddr>,
    follow: Option<(u8, u8)>,
    pinned: Option<SocketAddr>,
    /// A chi mandare.
    peer: Option<SocketAddr>,
    /// Da dove viene l'ultimo datagramma passato al decodificatore.
    last_from: Option<SocketAddr>,
    ignored: u64,
}

impl Route {
    /// Un messaggio letto, con il sistema e componente del mittente.
    fn on_message(&mut self, sender: Option<(u8, u8)>) {
        let Some(from) = self.last_from else {
            return;
        };
        self.peer = Some(from);
        if self.pinned.is_none() && self.follow.is_some() && sender == self.follow {
            self.pinned = Some(from);
        }
    }
}

/// L'indirizzo locale del socket, con 127.0.0.1 (o ::1) al posto di 0.0.0.0
/// (o ::); il resto, come lo `scope_id` di IPv6, resta com'è.
fn wake_address(local: SocketAddr) -> SocketAddr {
    let mut wake = local;
    match local.ip() {
        IpAddr::V4(ip) if ip.is_unspecified() => wake.set_ip(IpAddr::V4(Ipv4Addr::LOCALHOST)),
        IpAddr::V6(ip) if ip.is_unspecified() => wake.set_ip(IpAddr::V6(Ipv6Addr::LOCALHOST)),
        _ => {}
    }
    wake
}

/// UDP senza limite all'attesa. Su Windows un datagramma che arriva mentre
/// scade il timeout di `recv_from` (`SO_RCVTIMEO`) viene scartato dal sistema:
/// misurato, lo 0,05-0,1 % dei pacchetti, fino al 27 % se chi trasmette sullo
/// stesso PC è ritmato a sua volta da un timeout. Per questo la lettura non ha
/// timeout e `close` la sveglia con un datagramma mandato al socket stesso.
struct UdpTransport {
    socket: UdpSocket,
    reader: Mutex<MavlinkReader<Datagrams>>,
    route: Arc<Mutex<Route>>,
    closed: Arc<AtomicBool>,
    /// Dove `close` manda il datagramma di risveglio.
    wake_to: SocketAddr,
}

impl Transport for UdpTransport {
    fn recv_frame(&self) -> io::Result<Frame> {
        let mut reader = lock(&self.reader);
        let frame = next_frame(|| reader.read_raw_message::<MavMessage>(MavlinkVersion::V2))?;
        // Un datagramma porta messaggi interi: quello letto viene
        // dall'ultimo datagramma letto.
        lock(&self.route).on_message(sender_of(&frame));
        Ok(frame)
    }

    fn send(&self, h: &MavHeader, m: &MavMessage) -> io::Result<()> {
        // In ascolto, prima del primo messaggio non c'è ancora a chi mandare.
        let Some(peer) = lock(&self.route).peer else {
            return Ok(());
        };
        let mut frame = MAVLinkV2MessageRaw::new();
        frame.serialize_message(*h, m);
        self.socket.send_to(frame.raw_bytes(), peer).map(drop)
    }

    fn local_addr(&self) -> Option<SocketAddr> {
        self.socket.local_addr().ok()
    }

    fn close(&self) -> bool {
        self.closed.store(true, Ordering::Release);
        // Il contenuto non conta: non è MAVLink e `Datagrams` lo scarta.
        self.socket.send_to(&[0], self.wake_to).is_ok()
    }

    fn follow(&self, target: Option<(u8, u8)>) {
        let mut route = lock(&self.route);
        if route.follow != target {
            route.follow = target;
            route.pinned = None;
        }
    }

    fn ignored(&self) -> u64 {
        lock(&self.route).ignored
    }

    fn board_ip(&self) -> Option<IpAddr> {
        lock(&self.route).pinned.map(|a| a.ip())
    }
}

/// I datagrammi del socket uno dopo l'altro, come un flusso di byte per il
/// decodificatore di `mavlink` (come fa la libreria in UDP), senza quelli che
/// `Route` scarta.
struct Datagrams {
    socket: UdpSocket,
    route: Arc<Mutex<Route>>,
    closed: Arc<AtomicBool>,
}

impl Read for Datagrams {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        loop {
            // Dopo `close` non si aspetta più: il datagramma di risveglio
            // sveglia una sola lettura.
            if self.closed.load(Ordering::Acquire) {
                return Err(closed());
            }
            let received = self.socket.recv_from(buf);
            // E si scarta quello che arriva, a partire dal datagramma di
            // risveglio.
            if self.closed.load(Ordering::Acquire) {
                return Err(closed());
            }
            match received {
                Ok((n, from)) => {
                    let mut route = lock(&self.route);
                    if route.pinned.is_some_and(|p| p != from)
                        || route.only.is_some_and(|o| o != from)
                    {
                        route.ignored += 1;
                    } else if n > 0 {
                        // Per il decodificatore 0 byte vorrebbero dire fine
                        // del flusso: un datagramma vuoto si salta.
                        route.last_from = Some(from);
                        return Ok(n);
                    }
                }
                // Windows: dopo un invio verso una porta chiusa, il socket UDP
                // segnala ConnectionReset alla ricezione dopo, ma resta valido.
                Err(e) if e.kind() == io::ErrorKind::ConnectionReset => {}
                Err(e) => return Err(e),
            }
        }
    }
}

fn tcp(remote: SocketAddr) -> io::Result<Arc<dyn Transport>> {
    // Il `connect` della libreria non ha limite (circa 20 s su Windows).
    let stream = TcpStream::connect_timeout(&remote, CONNECT_TIMEOUT)?;
    stream.set_read_timeout(Some(TCP_READ_TIMEOUT))?;
    stream.set_write_timeout(Some(TCP_WRITE_TIMEOUT))?;
    let mut conn = TcpConfig::from_stream(stream)?.connect::<MavMessage>()?;
    conn.set_protocol_version(MavlinkVersion::V2);
    Ok(Arc::new(TcpTransport {
        conn,
        closed: AtomicBool::new(false),
        remote,
    }))
}

/// TCP con la libreria `mavlink`. A differenza di UDP la lettura ha un timeout
/// di 100 ms e a ogni scadenza `recv` controlla se c'è stato `close`: su Windows
/// `shutdown` su un duplicato del socket non sveglia una lettura in attesa
/// finché l'altro capo non chiude (misurato: nessun risveglio in 2 s con il
/// capo remoto aperto e muto, 2 ms se il capo remoto chiude appena vede la
/// fine del flusso). Con una scheda irraggiungibile, il caso più comune per
/// scollegarsi, la lettura resterebbe ferma. TCP non perde dati allo scadere
/// del timeout.
struct TcpTransport {
    conn: Connection<MavMessage>,
    closed: AtomicBool,
    remote: SocketAddr,
}

impl Transport for TcpTransport {
    fn recv_frame(&self) -> io::Result<Frame> {
        loop {
            if self.closed.load(Ordering::Acquire) {
                return Err(closed());
            }
            match next_frame(|| self.conn.recv_raw()) {
                Err(e)
                    if matches!(
                        e.kind(),
                        io::ErrorKind::TimedOut | io::ErrorKind::WouldBlock
                    ) => {}
                received => return received,
            }
        }
    }

    fn send(&self, h: &MavHeader, m: &MavMessage) -> io::Result<()> {
        match self.conn.send(h, m) {
            Ok(_) => Ok(()),
            Err(MessageWriteError::Io(e)) => Err(e),
            Err(e) => Err(io::Error::other(e.to_string())),
        }
    }

    fn close(&self) -> bool {
        self.closed.store(true, Ordering::Release);
        true
    }

    fn board_ip(&self) -> Option<IpAddr> {
        Some(self.remote.ip())
    }
}

/// Due capi collegati in memoria, solo per i test: quello che manda uno lo
/// riceve l'altro, con l'intestazione così com'è.
pub fn memory_pair() -> (Arc<dyn Transport>, Arc<dyn Transport>) {
    let (a, b, _) = memory_pair_raw();
    (a, b)
}

/// Come `memory_pair`, con in più un mittente che consegna frame al primo
/// capo: un test ci manda un MAG_CAL_REPORT grezzo (`Frame::MagCalReport`),
/// come arriva da UDP o TCP, anche con una rotazione che il crate non
/// conosce.
pub fn memory_pair_raw() -> (Arc<dyn Transport>, Arc<dyn Transport>, Sender<Frame>) {
    let (a_tx, b_rx) = crossbeam_channel::unbounded();
    let (b_tx, a_rx) = crossbeam_channel::unbounded();
    let raw = b_tx.clone();
    (
        Arc::new(MemoryTransport::new(a_tx, a_rx)),
        Arc::new(MemoryTransport::new(b_tx, b_rx)),
        raw,
    )
}

struct MemoryTransport {
    tx: Sender<Frame>,
    rx: Receiver<Frame>,
    /// `close` lo lascia cadere: da lì `closed` è sempre pronto.
    open: Mutex<Option<Sender<()>>>,
    closed: Receiver<()>,
}

impl MemoryTransport {
    fn new(tx: Sender<Frame>, rx: Receiver<Frame>) -> Self {
        let (open, closed) = crossbeam_channel::bounded(0);
        MemoryTransport {
            tx,
            rx,
            open: Mutex::new(Some(open)),
            closed,
        }
    }
}

impl Transport for MemoryTransport {
    fn recv_frame(&self) -> io::Result<Frame> {
        select_biased! {
            recv(self.closed) -> _ => Err(closed()),
            recv(self.rx) -> m => m.map_err(|_| io::ErrorKind::UnexpectedEof.into()),
        }
    }

    #[cfg(feature = "test-hooks")]
    fn try_recv_frame(&self) -> Option<io::Result<Frame>> {
        use crossbeam_channel::TryRecvError;
        if self.closed.try_recv() == Err(TryRecvError::Disconnected) {
            return Some(Err(closed()));
        }
        match self.rx.try_recv() {
            Ok(f) => Some(Ok(f)),
            Err(TryRecvError::Empty) => None,
            Err(TryRecvError::Disconnected) => Some(Err(io::ErrorKind::UnexpectedEof.into())),
        }
    }

    fn send(&self, h: &MavHeader, m: &MavMessage) -> io::Result<()> {
        self.tx
            .send(Frame::Message(*h, m.clone()))
            .map_err(|_| io::ErrorKind::BrokenPipe.into())
    }

    fn close(&self) -> bool {
        lock(&self.open).take();
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mavlink::dialects::ardupilotmega::HEARTBEAT_DATA;
    use std::net::SocketAddrV6;
    use std::time::Instant;

    /// L'attesa massima di qualcosa che arriva in un attimo.
    const LONG_WAIT: Duration = Duration::from_secs(10);

    fn frame(system_id: u32, component_id: u8, sequence: u8) -> Vec<u8> {
        let mut out = Vec::new();
        let header = MavHeader {
            system_id,
            component_id,
            sequence,
        };
        let m = MavMessage::HEARTBEAT(HEARTBEAT_DATA::DEFAULT);
        mavlink::write_versioned_msg(&mut out, MavlinkVersion::V2, header, &m).unwrap();
        out
    }

    /// Il prossimo messaggio, letto in un thread a parte: chi lo aspetta non
    /// resta fermo per sempre se non arriva.
    fn next(t: &Arc<UdpTransport>) -> Receiver<io::Result<(MavHeader, MavMessage)>> {
        let (tx, rx) = crossbeam_channel::bounded(1);
        let t = t.clone();
        std::thread::spawn(move || {
            let _ = tx.send(t.recv());
        });
        rx
    }

    /// Sistema, componente e sequenza del messaggio letto.
    fn got(rx: &Receiver<io::Result<(MavHeader, MavMessage)>>) -> (u32, u8, u8) {
        let (h, _) = rx.recv_timeout(LONG_WAIT).expect("niente letto").unwrap();
        (h.system_id, h.component_id, h.sequence)
    }

    fn peer(t: &UdpTransport) -> Option<SocketAddr> {
        lock(&t.route).peer
    }

    #[test]
    fn udp_listens_only_to_the_followed_board_once_it_is_heard() {
        let t = Arc::new(udp_transport("127.0.0.1:0".parse().unwrap(), None).unwrap());
        let to = t.socket.local_addr().unwrap();
        let board = UdpSocket::bind("127.0.0.1:0").unwrap();
        let other = UdpSocket::bind("127.0.0.1:0").unwrap();
        let send = |s: &UdpSocket, bytes: &[u8]| s.send_to(bytes, to).unwrap();

        // Un datagramma che non è MAVLink non decide a chi rispondere.
        send(&other, b"non MAVLink");
        send(&board, &frame(1, 1, 0));
        assert_eq!(got(&next(&t)), (1, 1, 0));
        assert_eq!(peer(&t), board.local_addr().ok());
        // Senza una scheda seguita si ascolta chiunque.
        send(&other, &frame(2, 1, 1));
        assert_eq!(got(&next(&t)), (2, 1, 1));
        assert_eq!(peer(&t), other.local_addr().ok());

        // Seguita la (1, 1): fino al suo primo messaggio non si fissa niente, e l'IP
        // della scheda non si sa.
        assert_eq!(t.board_ip(), None);
        t.follow(Some((1, 1)));
        send(&other, &frame(2, 1, 2));
        assert_eq!(got(&next(&t)), (2, 1, 2));
        assert_eq!(t.board_ip(), None);
        send(&board, &frame(1, 1, 3));
        assert_eq!(got(&next(&t)), (1, 1, 3));
        assert_eq!(peer(&t), board.local_addr().ok());
        assert_eq!(t.board_ip(), board.local_addr().ok().map(|a| a.ip()));

        // Da lì ogni altro indirizzo si scarta e si conta, anche con il
        // sistema della scheda o un datagramma vuoto.
        let pending = next(&t);
        send(&other, &frame(1, 1, 4));
        send(&other, &[]);
        let deadline = Instant::now() + LONG_WAIT;
        while t.ignored() < 2 {
            assert!(Instant::now() < deadline, "datagrammi non scartati");
            std::thread::sleep(Duration::from_millis(5));
        }
        // La scheda dallo stesso indirizzo, anche ripartita, resta ascoltata.
        send(&board, &frame(1, 1, 0));
        assert_eq!(got(&pending), (1, 1, 0));
        assert_eq!(t.ignored(), 2);
        assert_eq!(peer(&t), board.local_addr().ok());
        // Seguire di nuovo la stessa scheda non sposta l'indirizzo fissato.
        t.follow(Some((1, 1)));
        assert!(lock(&t.route).pinned.is_some());

        // Liberata (il worker è passato a Lost): di nuovo chiunque, e nessun IP fissato.
        t.follow(None);
        assert_eq!(t.board_ip(), None);
        send(&other, &frame(2, 1, 5));
        assert_eq!(got(&next(&t)), (2, 1, 5));
        assert_eq!(peer(&t), other.local_addr().ok());
        assert_eq!(t.ignored(), 2);
        t.close();
    }

    /// In TCP l'IP della scheda è quello a cui ci si è collegati, da subito.
    #[test]
    fn tcp_knows_the_board_ip_at_once() {
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let remote = listener.local_addr().unwrap();
        let t = tcp(remote).unwrap();
        assert_eq!(t.board_ip(), Some(remote.ip()));
        t.close();
    }

    /// Revisione 2 del task 19, m6: l'ascolto del simulatore sente solo il veicolo finto,
    /// anche dopo una perdita (`follow(None)`); un altro mittente in loopback sulla stessa
    /// porta si scarta e si conta.
    #[test]
    fn the_simulator_listens_only_to_its_fake() {
        let probe = UdpSocket::bind("127.0.0.1:0").unwrap();
        let listen = probe.local_addr().unwrap();
        drop(probe);
        let fake = UdpSocket::bind("127.0.0.1:0").unwrap();
        let other = UdpSocket::bind("127.0.0.1:0").unwrap();
        let t = open_simulator(listen, fake.local_addr().unwrap()).unwrap();
        let send = |s: &UdpSocket, bytes: &[u8]| s.send_to(bytes, listen).unwrap();
        let (tx, rx) = crossbeam_channel::bounded(4);
        let reader = t.clone();
        std::thread::spawn(move || {
            while let Ok(m) = reader.recv() {
                if tx.send(m.0.system_id).is_err() {
                    break;
                }
            }
        });
        send(&other, &frame(7, 1, 0));
        send(&fake, &frame(1, 1, 0));
        assert_eq!(rx.recv_timeout(LONG_WAIT).ok(), Some(1));
        t.follow(Some((1, 1)));
        t.follow(None);
        send(&other, &frame(7, 1, 1));
        send(&fake, &frame(1, 1, 1));
        assert_eq!(rx.recv_timeout(LONG_WAIT).ok(), Some(1));
        assert_eq!(t.ignored(), 2);
        t.close();
    }

    /// Il CRC di MAVLink (X.25, MCRF4XX) di `bytes`, seguito dal byte
    /// `extra` del messaggio.
    fn crc_x25(bytes: &[u8], extra: u8) -> u16 {
        let mut crc: u16 = 0xFFFF;
        for &b in bytes.iter().chain(std::iter::once(&extra)) {
            let mut tmp = b ^ (crc & 0xFF) as u8;
            tmp ^= tmp << 4;
            crc =
                (crc >> 8) ^ (u16::from(tmp) << 8) ^ (u16::from(tmp) << 3) ^ (u16::from(tmp) >> 4);
        }
        crc
    }

    /// MAG_CAL_REPORT con `new_orientation` 43 (`ROTATION_ROLL_315`, che il
    /// crate non conosce), scritto a mano come frame MAVLink 2: passa grezzo,
    /// col payload intatto; un HEARTBEAT arriva decodificato.
    #[test]
    fn udp_passes_mag_cal_report_raw() {
        let t = Arc::new(udp_transport("127.0.0.1:0".parse().unwrap(), None).unwrap());
        let to = t.socket.local_addr().unwrap();
        let board = UdpSocket::bind("127.0.0.1:0").unwrap();

        let mut payload = vec![0u8; 54];
        payload[0..4].copy_from_slice(&3.5f32.to_le_bytes());
        payload[41] = 1; // cal_mask
        payload[42] = 4; // cal_status: SUCCESS
        payload[49] = 43; // new_orientation
        payload[50..54].copy_from_slice(&1.0f32.to_le_bytes());
        // Intestazione MAVLink 2: lunghezza, flag, sequenza 9, sistema 1,
        // componente 1, id 192 su tre byte.
        let mut bytes = vec![0xFD, 54, 0, 0, 9, 1, 1, 192, 0, 0];
        bytes.extend_from_slice(&payload);
        let crc = crc_x25(&bytes[1..], MavMessage::extra_crc(192));
        bytes.extend_from_slice(&crc.to_le_bytes());
        // Il crate stesso non lo legge: la rotazione 43 gli è ignota.
        assert!(<MavMessage as Message>::parse(MavlinkVersion::V2, 192, &payload).is_err());
        board.send_to(&bytes, to).unwrap();
        board.send_to(&frame(1, 1, 10), to).unwrap();

        let next_frame = || {
            let (tx, rx) = crossbeam_channel::bounded(1);
            let t = t.clone();
            std::thread::spawn(move || {
                let _ = tx.send(t.recv_frame());
            });
            rx.recv_timeout(LONG_WAIT).expect("niente letto").unwrap()
        };
        let header = |sequence| MavHeader {
            system_id: 1,
            component_id: 1,
            sequence,
        };
        assert_eq!(next_frame(), Frame::MagCalReport(header(9), payload));
        assert_eq!(
            next_frame(),
            Frame::Message(header(10), MavMessage::HEARTBEAT(HEARTBEAT_DATA::DEFAULT))
        );
        t.close();
    }

    /// La ricezione decodificata (`recv`) scarta un MAG_CAL_REPORT che il
    /// crate non sa leggere e lascia passare quello che sa leggere.
    #[test]
    fn recv_skips_a_report_the_crate_cannot_parse() {
        let (a, _b, raw) = memory_pair_raw();
        let h = MavHeader {
            system_id: 1,
            component_id: 1,
            sequence: 0,
        };
        let mut unknown = vec![0u8; 54];
        unknown[42] = 4;
        unknown[49] = 42;
        raw.send(Frame::MagCalReport(h, unknown)).unwrap();
        // Lo stesso con la rotazione 0, troncato degli zeri finali.
        raw.send(Frame::MagCalReport(
            h,
            vec![0; 42].into_iter().chain([4]).collect(),
        ))
        .unwrap();
        let (_, m) = a.recv().unwrap();
        let MavMessage::MAG_CAL_REPORT(r) = m else {
            panic!("atteso MAG_CAL_REPORT: {m:?}")
        };
        assert_eq!(r.cal_status as u8, 4);
    }

    #[test]
    fn wake_address_points_at_the_socket() {
        let v4: SocketAddr = "0.0.0.0:14550".parse().unwrap();
        assert_eq!(wake_address(v4), "127.0.0.1:14550".parse().unwrap());
        let lan: SocketAddr = "192.168.100.10:14550".parse().unwrap();
        assert_eq!(wake_address(lan), lan);
        // IPv6: lo scope_id (l'interfaccia) resta.
        let v6 = SocketAddr::V6(SocketAddrV6::new(Ipv6Addr::UNSPECIFIED, 14550, 0, 7));
        let SocketAddr::V6(wake) = wake_address(v6) else {
            panic!("risveglio non IPv6");
        };
        assert_eq!(
            (*wake.ip(), wake.port(), wake.scope_id()),
            (Ipv6Addr::LOCALHOST, 14550, 7)
        );
    }
}
