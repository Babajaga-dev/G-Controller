//! Il video della telecamera della scheda per lo sfondo dell'HUD (schermata di volo).
//!
//! Sulla scheda `seacontroller-video.service` (repo del firmware, `hwdef/SeaController`) fa
//! girare `rpicam-vid`: H.264 dall'encoder hardware del Pi 4, 640×480 a 30 fotogrammi al
//! secondo, servito in TCP sulla porta `PORT`. La scheda accende la telecamera solo quando
//! qualcuno si collega, e la spegne quando se ne va.
//!
//! Qui un thread si collega, legge il flusso (H.264 «Annex B»: le unità NAL separate dai
//! codici d'inizio `00 00 01`), le decodifica con OpenH264 e tiene **solo l'ultimo
//! fotogramma**, con l'ora in cui è arrivato: la coda non cresce mai e la latenza non si
//! accumula. Il thread vive finché la pagina lo vuole (`Video::want` a ogni giro della
//! pagina); senza richieste per `IDLE` si ferma da solo e chiude il collegamento.
//! Se il collegamento cade riprova ogni `RETRY`.
//!
//! Solo dati veri: un fotogramma più vecchio di `FRESH` non si mostra come vivo
//! (`Shown::Stale`), come l'assetto vecchio non muove l'orizzonte.

use std::io::Read;
use std::net::{IpAddr, SocketAddr, TcpStream};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use eframe::egui::{self, ColorImage, TextureHandle, TextureOptions};
use gc_core::link::{LinkState, LinkStats};
use openh264::decoder::Decoder;
use openh264::formats::YUVSource;

/// La porta TCP del video sulla scheda (`seacontroller-video.service`).
pub const PORT: u16 = 5600;
/// Un fotogramma è vivo per questo tempo dal suo arrivo; poi l'HUD torna all'orizzonte.
pub const FRESH: Duration = Duration::from_millis(500);
/// Il tempo massimo per aprire il collegamento, e l'attesa prima di riprovare.
const CONNECT: Duration = Duration::from_secs(2);
const RETRY: Duration = Duration::from_secs(1);
/// Ogni lettura aspetta al più così: il thread controlla spesso se deve fermarsi.
const READ_WAIT: Duration = Duration::from_millis(250);
/// Senza `want` per questo tempo (la pagina non è più a schermo) il thread si ferma.
const IDLE: Duration = Duration::from_secs(1);
/// Un flusso che in questo spazio non porta un codice d'inizio non è H.264: si butta.
const MAX_PENDING: usize = 4 << 20;

/// L'indirizzo del video della scheda che ha l'IP `host`.
pub fn board(host: IpAddr) -> SocketAddr {
    SocketAddr::new(host, PORT)
}

/// L'indirizzo del video della scheda del collegamento `link`: solo con una scheda vera
/// collegata (o persa da poco: il video può arrivare ancora), all'IP da cui parla
/// (`LinkStats::board_ip`). `None` senza collegamento, prima che la scheda parli e con il
/// simulatore, che non ha telecamera.
pub fn board_of(link: &LinkStats) -> Option<SocketAddr> {
    let live = matches!(link.state, LinkState::Connected | LinkState::Lost);
    if !live || link.simulator {
        return None;
    }
    link.board_ip.map(board)
}

/// L'ultimo fotogramma decodificato: RGBA, larghezza × altezza, numero progressivo e ora
/// d'arrivo.
struct Frame {
    rgba: Vec<u8>,
    size: [usize; 2],
    seq: u64,
    at: Instant,
}

/// Quello che il thread e la pagina si passano.
#[derive(Default)]
struct Shared {
    frame: Option<Frame>,
    /// L'ultima richiesta della pagina (`Video::want`).
    wanted: Option<Instant>,
}

/// Il thread al lavoro su un indirizzo.
struct Worker {
    addr: SocketAddr,
    stop: Arc<AtomicBool>,
    handle: JoinHandle<()>,
}

/// Il video della scheda come lo vede la pagina: il thread, l'ultimo fotogramma e la
/// texture di egui in cui la pagina lo carica.
#[derive(Default)]
pub struct Video {
    shared: Arc<Mutex<Shared>>,
    worker: Option<Worker>,
    texture: Option<TextureHandle>,
    /// Il numero del fotogramma nella texture.
    shown: u64,
}

/// Il video da mostrare in un quadro.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Shown {
    /// Un fotogramma vivo: la texture e la sua misura in pixel.
    Live {
        texture: egui::TextureId,
        size: [usize; 2],
    },
    /// C'è stato un video, ma l'ultimo fotogramma è più vecchio di `FRESH`.
    Stale,
    /// Nessun video.
    Absent,
}

impl Video {
    /// La pagina vuole il video all'indirizzo `addr` (`board`; `None`: nessuna scheda, per
    /// esempio con il simulatore): avvia il thread se serve, lo cambia se l'indirizzo è
    /// cambiato, e carica nella texture l'ultimo fotogramma se è nuovo. Restituisce quello
    /// che l'HUD mostra a `now`.
    pub fn want(&mut self, ctx: &egui::Context, addr: Option<SocketAddr>, now: Instant) -> Shown {
        // Un thread fermato da solo (la pagina non lo voleva da `IDLE`) si rifà.
        let alive = self
            .worker
            .as_ref()
            .filter(|w| !w.handle.is_finished())
            .map(|w| w.addr);
        if alive != addr {
            self.stop();
            if let Some(addr) = addr {
                self.worker = Some(spawn(addr, self.shared.clone(), ctx.clone()));
            }
        }
        let mut shared = lock(&self.shared);
        shared.wanted = Some(now);
        let Some(frame) = shared.frame.as_ref() else {
            return Shown::Absent;
        };
        if now.saturating_duration_since(frame.at) > FRESH {
            return Shown::Stale;
        }
        if frame.seq != self.shown || self.texture.is_none() {
            let image = ColorImage::from_rgba_unmultiplied(frame.size, &frame.rgba);
            match &mut self.texture {
                Some(t) => t.set(image, TextureOptions::LINEAR),
                None => {
                    self.texture =
                        Some(ctx.load_texture("video della scheda", image, TextureOptions::LINEAR));
                }
            }
            self.shown = frame.seq;
        }
        // Il fotogramma diventa vecchio anche se non ne arrivano altri: un giro allora.
        ctx.request_repaint_after(FRESH.saturating_sub(now.saturating_duration_since(frame.at)));
        let size = frame.size;
        drop(shared);
        match &self.texture {
            Some(t) => Shown::Live {
                texture: t.id(),
                size,
            },
            None => Shown::Absent,
        }
    }

    /// Ferma il thread (se c'è) e dimentica il video: la prossima volta riparte da capo.
    pub fn stop(&mut self) {
        if let Some(w) = self.worker.take() {
            w.stop.store(true, Ordering::Relaxed);
            // Il thread si accorge entro `READ_WAIT` (o `CONNECT`): non si aspetta qui, per
            // non fermare il disegno; il thread finisce da solo.
            drop(w.handle);
        }
        lock(&self.shared).frame = None;
        self.texture = None;
        self.shown = 0;
    }

    /// `true` se il thread è al lavoro (le prove).
    #[cfg(test)]
    pub fn running(&self) -> bool {
        self.worker.is_some()
    }
}

impl Drop for Video {
    fn drop(&mut self) {
        if let Some(w) = self.worker.take() {
            w.stop.store(true, Ordering::Relaxed);
        }
    }
}

fn lock(shared: &Mutex<Shared>) -> std::sync::MutexGuard<'_, Shared> {
    // Un thread che è caduto lasciando il lucchetto avvelenato non ha rotto i dati: un
    // fotogramma è scritto tutto o niente.
    shared.lock().unwrap_or_else(|e| e.into_inner())
}

fn spawn(addr: SocketAddr, shared: Arc<Mutex<Shared>>, ctx: egui::Context) -> Worker {
    let stop = Arc::new(AtomicBool::new(false));
    let flag = stop.clone();
    let handle = std::thread::Builder::new()
        .name("video".into())
        .spawn(move || run(addr, &shared, &flag, &ctx))
        .expect("il thread del video parte");
    Worker { addr, stop, handle }
}

/// `true` se il thread deve finire: fermato, o la pagina non lo vuole da `IDLE`.
fn done(shared: &Mutex<Shared>, stop: &AtomicBool) -> bool {
    stop.load(Ordering::Relaxed) || lock(shared).wanted.is_none_or(|w| w.elapsed() > IDLE)
}

fn run(addr: SocketAddr, shared: &Mutex<Shared>, stop: &AtomicBool, ctx: &egui::Context) {
    let mut seq = 0;
    while !done(shared, stop) {
        // Un errore (scheda spenta, collegamento caduto, flusso guasto) vuol dire riprovare.
        let _ = stream(addr, shared, stop, ctx, &mut seq);
        let until = Instant::now() + RETRY;
        while Instant::now() < until && !done(shared, stop) {
            std::thread::sleep(READ_WAIT);
        }
    }
    if stop.load(Ordering::Relaxed) {
        return;
    }
    // Fermato perché la pagina non lo vuole più: il fotogramma non serve.
    let mut s = lock(shared);
    s.frame = None;
    s.wanted = None;
}

/// Un collegamento: legge e decodifica finché il flusso non finisce o il thread non deve
/// fermarsi.
fn stream(
    addr: SocketAddr,
    shared: &Mutex<Shared>,
    stop: &AtomicBool,
    ctx: &egui::Context,
    seq: &mut u64,
) -> std::io::Result<()> {
    let mut tcp = TcpStream::connect_timeout(&addr, CONNECT)?;
    tcp.set_read_timeout(Some(READ_WAIT))?;
    tcp.set_nodelay(true)?;
    let mut decoder = Decoder::new().map_err(std::io::Error::other)?;
    let mut pending = Vec::new();
    let mut chunk = vec![0u8; 64 * 1024];
    while !done(shared, stop) {
        let n = match tcp.read(&mut chunk) {
            Ok(0) => return Ok(()),
            Ok(n) => n,
            Err(e)
                if matches!(
                    e.kind(),
                    std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
                ) =>
            {
                continue
            }
            Err(e) => return Err(e),
        };
        pending.extend_from_slice(&chunk[..n]);
        let Some(end) = complete_end(&pending) else {
            if pending.len() > MAX_PENDING {
                pending.clear();
            }
            continue;
        };
        for nal in openh264::nal_units(&pending[..end]) {
            // Un'unità guasta (un pezzo perso) non ferma il flusso: la prossima chiave
            // (ogni mezzo secondo) rimette a posto l'immagine.
            let Ok(Some(yuv)) = decoder.decode(nal) else {
                continue;
            };
            let (w, h) = yuv.dimensions();
            let mut rgba = vec![0u8; w * h * 4];
            yuv.write_rgba8(&mut rgba);
            *seq += 1;
            lock(shared).frame = Some(Frame {
                rgba,
                size: [w, h],
                seq: *seq,
                at: Instant::now(),
            });
            ctx.request_repaint();
        }
        pending.drain(..end);
    }
    Ok(())
}

/// Dove finiscono le unità NAL complete di `buf`: all'ultimo codice d'inizio (`00 00 01`,
/// con lo zero in più del codice a quattro byte che gli sta davanti), perché l'unità che
/// comincia lì può non essere ancora arrivata tutta. `None` se prima dell'ultimo codice
/// d'inizio non c'è un'unità intera.
fn complete_end(buf: &[u8]) -> Option<usize> {
    let last = buf.windows(3).rposition(|w| w == [0, 0, 1])?;
    let end = if last > 0 && buf[last - 1] == 0 {
        last - 1
    } else {
        last
    };
    (end > 0).then_some(end)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Write;
    use std::net::TcpListener;

    #[test]
    fn complete_end_stops_at_the_last_start_code() {
        assert_eq!(complete_end(&[]), None);
        assert_eq!(complete_end(&[0, 0, 1, 0x67, 1, 2]), None);
        assert_eq!(complete_end(&[0, 0, 0, 1, 0x67, 1, 2]), None);
        // Due unità: la prima è intera, la seconda forse no.
        let buf = [0, 0, 0, 1, 0x67, 1, 2, 0, 0, 0, 1, 0x68, 3];
        assert_eq!(complete_end(&buf), Some(7));
        let buf = [0, 0, 1, 0x67, 1, 2, 0, 0, 1, 0x68, 3];
        assert_eq!(complete_end(&buf), Some(6));
    }

    #[test]
    fn the_video_is_asked_only_to_a_real_board_that_talks() {
        let ip = IpAddr::from([192, 168, 100, 204]);
        let mut link = LinkStats {
            state: LinkState::Connected,
            board_ip: Some(ip),
            ..LinkStats::default()
        };
        assert_eq!(board_of(&link), Some(SocketAddr::new(ip, PORT)));
        link.state = LinkState::Lost;
        assert_eq!(board_of(&link), Some(SocketAddr::new(ip, PORT)));
        for state in [
            LinkState::Disconnected,
            LinkState::Connecting,
            LinkState::WaitingForVehicle,
        ] {
            link.state = state;
            assert_eq!(board_of(&link), None);
        }
        link.state = LinkState::Connected;
        link.simulator = true;
        assert_eq!(board_of(&link), None);
        link.simulator = false;
        link.board_ip = None;
        assert_eq!(board_of(&link), None);
    }

    #[test]
    fn no_board_no_thread() {
        let ctx = egui::Context::default();
        let mut video = Video::default();
        assert_eq!(video.want(&ctx, None, Instant::now()), Shown::Absent);
        assert!(!video.running());
    }

    /// Un flusso H.264 vero, fatto qui con l'encoder di OpenH264, servito da un server TCP
    /// finto: il thread lo legge, lo decodifica e la pagina vede un fotogramma vivo della
    /// misura giusta; poi il fotogramma invecchia e il video diventa `Stale`.
    #[test]
    fn decodes_a_real_h264_stream_and_ages() {
        use openh264::encoder::Encoder;
        use openh264::formats::YUVBuffer;

        let (w, h) = (64, 48);
        let mut encoder = Encoder::new().expect("encoder");
        let mut bytes = Vec::new();
        for i in 0..5u8 {
            let rgb: Vec<u8> = (0..w * h)
                .flat_map(|p| [i * 40, (p % 255) as u8, 90])
                .collect();
            let yuv = YUVBuffer::from_rgb8_source(openh264::formats::RgbSliceU8::new(&rgb, (w, h)));
            bytes.extend(encoder.encode(&yuv).expect("encode").to_vec());
        }
        let listener = TcpListener::bind("127.0.0.1:0").expect("bind");
        let port = listener.local_addr().expect("addr").port();
        let server = std::thread::spawn(move || {
            let (mut s, _) = listener.accept().expect("accept");
            s.write_all(&bytes).expect("write");
            // Un codice d'inizio in più chiude l'ultima unità.
            s.write_all(&[0, 0, 0, 1, 0x09, 0x10]).expect("write");
            std::thread::sleep(Duration::from_millis(800));
        });

        let ctx = egui::Context::default();
        let mut video = Video::default();
        let addr = SocketAddr::new(IpAddr::from([127, 0, 0, 1]), port);
        let start = Instant::now();
        let shown = loop {
            let shown = video.want(&ctx, Some(addr), Instant::now());
            if shown != Shown::Absent {
                break shown;
            }
            assert!(
                start.elapsed() < Duration::from_secs(5),
                "nessun fotogramma"
            );
            std::thread::sleep(Duration::from_millis(20));
        };
        match shown {
            Shown::Live { size, .. } => assert_eq!(size, [w, h]),
            other => panic!("atteso un fotogramma vivo, c'è {other:?}"),
        }
        let later = Instant::now() + FRESH * 2;
        assert_eq!(video.want(&ctx, Some(addr), later), Shown::Stale);
        video.stop();
        assert!(!video.running());
        server.join().expect("server");
    }
}
