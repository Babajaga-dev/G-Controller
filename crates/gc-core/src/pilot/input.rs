//! Lettore del joypad: thread di lettura a 200 Hz, fotografia condivisa e fronti dei
//! pulsanti.
//!
//! Il thread «gc-pad-read» costruisce la sorgente (`PadFactory`) e la legge a
//! `READ_PERIOD` con scadenze assolute, saltando i giri persi. A ogni giro pubblica una
//! fotografia (`PadSnapshot`) in `PadSlot` e mette i fronti dei pulsanti in una coda
//! limitata. Nessun lucchetto resta preso durante la chiamata alla sorgente.
//!
//! Il lettore non va mai più veloce di `READ_PERIOD`, ma può andare più piano: su un PC
//! Windows carico il sistema può non dargli la CPU. Con 11 cicli occupati su 22 CPU
//! logiche si sono misurate fra 20 e 176 letture al secondo, e in una prova anche solo
//! 2,3 al secondo su 2 s, con metà delle CPU libere: si sospetta la limitazione
//! energetica di Windows, non verificata. Si vede come fotografia vecchia (`Stale`) o
//! joypad muto (`Silent`), e la gestisce la procedura di perdita. La risoluzione del timer
//! e la priorità del thread spettano al runtime (task successivo).
//!
//! L'orologio e l'attesa del giro passano da un `Pacer` privato: nel programma sono
//! `Instant` e `thread::sleep`, nei test un orologio virtuale che fa girare lo stesso
//! ciclo giro per giro.
//!
//! Regole dei fronti (contratto con `gestures::GestureEngine`):
//! - un fronte nasce dal confronto fra quello che il consumatore sa (i fronti davvero
//!   messi in coda) e una lettura buona, e porta l'ora di quella lettura (`at`),
//!   sull'orologio monotono di `Instant`; dopo uno stallo arriva con l'ora della prima
//!   lettura dopo, senza letture inventate in mezzo;
//! - dopo una rottura della serie (avvio, scelta di un joypad, collegamento,
//!   ricollegamento, lettura con un asse non finito) un pulsante già premuto non dà mai
//!   un fronte «giù»: resta coperto finché non si rilascia, e il suo rilascio non dà
//!   fronti;
//! - un pulsante che il consumatore sa premuto e che la prima lettura dopo la rottura
//!   trova rilasciato dà il fronte «su», con l'ora di quella lettura: il rilascio è vero,
//!   e un pulsante creduto premuto per sempre farebbe scattare una tenuta mai fatta;
//! - allo scollegamento non si inventa nessun rilascio;
//! - nessun filtro dei rimbalzi: il campionamento a 200 Hz non vede un rimbalzo più breve
//!   di un periodo. Che i joypad filtrino i contatti nel loro firmware è un'ipotesi da
//!   confermare alla prova al banco: un rimbalzo più lungo di un periodo darebbe fronti
//!   veri, cioè una pressione in più o una tenuta che riparte da capo.
//!
//! Coda dei fronti: 256 posti. Un fronte che non trova posto non conta come consegnato:
//! il consumatore non lo sa, e la lettura dopo lo ricava di nuovo e lo rimanda con la sua
//! ora. Si perde davvero solo un cambio che si annulla prima di trovare posto (una
//! pressione e il suo rilascio, oppure una pressione rimasta fuori e poi coperta da una
//! rottura della serie): `PadSlot::edges_lost` conta quei fronti. Chi vede
//! crescere il conto azzera il motore dei gesti (`GestureEngine::reset`).
//!
//! Segnale di vita: `life_at` è l'ora della lettura *prima* di quella che porta la vita
//! (la vita è arrivata fra le due). Sta sempre prima dell'arrivo vero, al più di un
//! intervallo fra due letture: 5 ms di solito, di più dopo un giro in ritardo o uno
//! stallo. Così il silenzio si vede, al più, in anticipo.
//!
//! Scollegamento: `disconnected_at` si fissa all'evento e resta almeno `DISCONNECT_HOLD`,
//! comunque arrivino gli eventi (via e di nuovo qui nella stessa poll o in due poll
//! vicine), così il pilota a 50 Hz vede sempre la perdita. Passato quel tempo finisce
//! quando il joypad scelto torna (anche un gemello con lo stesso GUID) o quando c'è stata
//! una nuova scelta: una scelta fatta dentro il tempo minimo lo chiude alla sua scadenza,
//! una fatta dopo lo chiude subito. Anche `None` e poi lo stesso GUID dentro un periodo o
//! durante uno stallo valgono come nuova scelta. Senza joypad letto, la fotografia passa
//! poi ad `Absent`. Uno scollegamento del joypad scelto adesso fa sempre ripartire il
//! tempo minimo dal suo istante, anche dentro quello di uno scollegamento di prima: la
//! sorgente riferisce solo gli scollegamenti del GUID scelto quando legge l'evento.
//!
//! La prima lettura dopo una scelta non data la vita: ha `pad: Some` e `life_at: None`
//! (la sua vita, se ne porta, conta solo in `life_hz`), quindi è `Silent`; il segnale vale
//! dalla seconda lettura. Uno scollegamento che riparte nomina solo un joypad della
//! scelta di adesso: se non ne ha mai letto uno, la fotografia è `Absent`. Un joypad
//! che dà vita solo ai cambi (come XInput) resta quindi `Silent`, da fermo, fino al suo
//! prossimo cambio.

use std::any::Any;
use std::collections::VecDeque;
use std::panic::{self, AssertUnwindSafe};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use crossbeam_channel::{Receiver, Sender};

use super::shaping::axes_finite;
use super::{
    ButtonEdge, PadAxis, PadBattery, PadButton, PadFactory, PadInfo, PadInput, PadPoll,
    PadSnapshot, AXES, BENCH_MUTE_MAX, DISCONNECT_HOLD, READ_PERIOD,
};

/// Posti nella coda dei fronti.
const EDGE_QUEUE: usize = 256;
/// Un grilletto oltre questo valore preme il suo pulsante virtuale.
const TRIGGER_PRESS: f32 = 0.6;
/// Un grilletto sotto questo valore rilascia il suo pulsante virtuale.
const TRIGGER_RELEASE: f32 = 0.4;
/// Finestra su cui si contano i segnali di vita (`life_hz`).
const LIFE_WINDOW: Duration = Duration::from_secs(1);

/// I bit dei due pulsanti virtuali dei grilletti.
fn trigger_bits() -> u32 {
    PadButton::LeftTrigger.bit() | PadButton::RightTrigger.bit()
}

/// Stato condiviso fra il lettore e chi lo usa.
struct Shared {
    latest: Option<PadSnapshot>,
    pads: Vec<PadInfo>,
    error: Option<String>,
    notice: Option<String>,
    selected: Option<String>,
    /// Cresce a ogni cambio di `selected`: il lettore vede anche un cambio annullato
    /// prima del suo giro.
    select_gen: u64,
    stall_until: Option<Instant>,
    /// Cresce a ogni `stall`: il lettore scarta la lettura fatta mentre ne parte uno.
    stall_gen: u64,
    rumble: Option<(f32, f32, Duration)>,
}

/// Fotografia del joypad, joypad elencati, errori e fronti: quello che il lettore
/// pubblica e che il pilota e l'interfaccia leggono.
pub struct PadSlot {
    shared: Mutex<Shared>,
    /// Letture pubblicate; cresce dentro il lucchetto di `shared`, insieme a `latest`.
    reads: AtomicU64,
    lost: AtomicU64,
    edges_tx: Sender<ButtonEdge>,
    edges_rx: Receiver<ButtonEdge>,
}

impl PadSlot {
    pub fn new() -> Arc<PadSlot> {
        let (edges_tx, edges_rx) = crossbeam_channel::bounded(EDGE_QUEUE);
        Arc::new(PadSlot {
            shared: Mutex::new(Shared {
                latest: None,
                pads: Vec::new(),
                error: None,
                notice: None,
                selected: None,
                select_gen: 0,
                stall_until: None,
                stall_gen: 0,
                rumble: None,
            }),
            reads: AtomicU64::new(0),
            lost: AtomicU64::new(0),
            edges_tx,
            edges_rx,
        })
    }

    fn lock(&self) -> MutexGuard<'_, Shared> {
        self.shared.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// Ultima fotografia; `None` finché il lettore non ne ha pubblicata una.
    pub fn latest(&self) -> Option<PadSnapshot> {
        self.lock().latest.clone()
    }

    /// Joypad elencati dall'ultima lettura.
    pub fn pads(&self) -> Vec<PadInfo> {
        self.lock().pads.clone()
    }

    /// Errore che ha fermato il lettore: la sorgente non è partita, il thread non è
    /// partito o il lettore è finito per un panico. Non si cancella.
    pub fn error(&self) -> Option<String> {
        self.lock().error.clone()
    }

    /// Avviso dell'ultima lettura (per esempio un file di mappe illeggibile). Non ferma
    /// il lettore e sparisce con la prima lettura che non ne porta.
    pub fn notice(&self) -> Option<String> {
        self.lock().notice.clone()
    }

    /// I fronti in coda, dal più vecchio.
    pub fn drain_edges(&self) -> Vec<ButtonEdge> {
        self.edges_rx.try_iter().collect()
    }

    /// Fronti persi: cambi annullati prima di trovare posto nella coda piena. Quando
    /// cresce, il consumatore azzera i gesti in corso.
    pub fn edges_lost(&self) -> u64 {
        self.lost.load(Ordering::SeqCst)
    }

    /// Sceglie il joypad da leggere, per GUID; `None` non ne legge nessuno. Ripetere la
    /// scelta di adesso non cambia niente.
    pub fn select(&self, guid: Option<String>) {
        let mut s = self.lock();
        if s.selected != guid {
            s.selected = guid;
            s.select_gen += 1;
        }
    }

    pub fn selected(&self) -> Option<String> {
        self.lock().selected.clone()
    }

    /// Ferma la lettura per `d`, al massimo `BENCH_MUTE_MAX` («Blocca la lettura» della
    /// prova al banco): il lettore non chiama la sorgente e non pubblica niente, nemmeno
    /// la lettura già in corso.
    pub fn stall(&self, d: Duration) {
        self.stall_at(Instant::now(), d);
    }

    /// `stall` chiesto all'istante `now`: l'ora del giro di chi lo chiede (il runtime del
    /// pilota), o un istante virtuale nei test.
    pub(crate) fn stall_at(&self, now: Instant, d: Duration) {
        let mut s = self.lock();
        s.stall_until = Some(now + d.min(BENCH_MUTE_MAX));
        s.stall_gen += 1;
    }

    /// `stall_at` per le prove fuori dal crate, a istanti virtuali: la produzione non lo
    /// espone (un istante nel futuro fermerebbe il lettore a lungo).
    #[cfg(feature = "test-hooks")]
    pub fn stall_at_virtual(&self, now: Instant, d: Duration) {
        self.stall_at(now, d);
    }

    /// Chiede una vibrazione al joypad letto; vale l'ultima richiesta.
    pub fn rumble(&self, low: f32, high: f32, d: Duration) {
        self.lock().rumble = Some((low, high, d));
    }

    /// Letture pubblicate dall'avvio.
    pub fn reads(&self) -> u64 {
        self.reads.load(Ordering::SeqCst)
    }
}

/// Il thread del lettore: `Drop` lo ferma e lo aspetta.
///
/// Il `Drop` aspetta la fine del giro in corso: se una poll del driver resta bloccata, il
/// `Drop` resta bloccato con lei. Per questo non si lascia mai cadere dal thread
/// dell'invio («gc-pilot»), che non deve mai aspettare il joypad.
pub struct ReaderHandle {
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}

impl Drop for ReaderHandle {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
        if let Some(t) = self.thread.take() {
            // Un panico del lettore è già in `PadSlot::error`.
            let _ = t.join();
        }
    }
}

/// Avvia il thread «gc-pad-read», che costruisce la sorgente con `factory` e pubblica in
/// `slot`. Se la sorgente o il thread non partono, l'errore va in `slot.error()`.
pub fn spawn_reader(factory: PadFactory, slot: Arc<PadSlot>) -> ReaderHandle {
    let stop = Arc::new(AtomicBool::new(false));
    let flag = Arc::clone(&stop);
    let mine = Arc::clone(&slot);
    let thread = thread::Builder::new()
        .name("gc-pad-read".into())
        .spawn(move || {
            let run = panic::catch_unwind(AssertUnwindSafe(|| run(factory, &mine, &flag)));
            if let Err(p) = run {
                mine.lock().error = Some(format!(
                    "lettore del joypad fermato da un errore interno: {}",
                    panic_text(p.as_ref())
                ));
            }
        });
    match thread {
        Ok(t) => ReaderHandle {
            stop,
            thread: Some(t),
        },
        Err(e) => {
            slot.lock().error = Some(format!("thread di lettura del joypad non avviato: {e}"));
            ReaderHandle { stop, thread: None }
        }
    }
}

/// Il testo di un panico, se ne ha uno.
fn panic_text(p: &(dyn Any + Send)) -> &str {
    p.downcast_ref::<&str>()
        .copied()
        .or_else(|| p.downcast_ref::<String>().map(String::as_str))
        .unwrap_or("senza descrizione")
}

/// Corpo del thread: un giro a ogni scadenza assoluta, finché non si chiede lo stop.
fn run(factory: PadFactory, slot: &PadSlot, stop: &AtomicBool) {
    let mut input = match factory() {
        Ok(i) => i,
        Err(e) => {
            slot.lock().error = Some(e);
            return;
        }
    };
    drive(slot, input.as_mut(), &mut RealPacer, |_| {
        !stop.load(Ordering::SeqCst)
    });
}

/// Gancio dei test: il lettore senza il thread. Ogni giro lo fa `turn_at` all'ora data, con
/// lo stesso codice del thread, così il joypad finto e il runtime del pilota (fatto girare a
/// passi) vivono sullo stesso orologio.
#[cfg(feature = "test-hooks")]
pub struct SteppedReader {
    slot: Arc<PadSlot>,
    input: Box<dyn PadInput>,
    reader: Reader,
}

/// Gancio dei test: il lettore a passi sulla sorgente di `factory`. Se la sorgente non
/// parte, l'errore va in `slot.error()` come per il thread, e i giri non fanno niente.
#[cfg(feature = "test-hooks")]
pub fn stepped_reader(factory: PadFactory, slot: Arc<PadSlot>) -> Option<SteppedReader> {
    match factory() {
        Ok(input) => Some(SteppedReader {
            slot,
            input,
            reader: Reader::new(),
        }),
        Err(e) => {
            slot.lock().error = Some(e);
            None
        }
    }
}

#[cfg(feature = "test-hooks")]
impl SteppedReader {
    /// Un giro del lettore all'ora `now` (che non torna indietro): la poll non dura niente.
    pub fn turn_at(&mut self, now: Instant) {
        turn(
            &self.slot,
            self.input.as_mut(),
            &mut self.reader,
            &mut FixedPacer { now },
        );
    }
}

/// L'orologio fermo a un istante, per un giro a passi.
#[cfg(feature = "test-hooks")]
struct FixedPacer {
    now: Instant,
}

#[cfg(feature = "test-hooks")]
impl Pacer for FixedPacer {
    fn now(&mut self) -> Instant {
        self.now
    }

    fn sleep_until(&mut self, _t: Instant) {}
}

/// Orologio e attesa del ciclo di lettura.
trait Pacer {
    fn now(&mut self) -> Instant;
    /// Aspetta fino a `t` (se è già passato, torna subito).
    fn sleep_until(&mut self, t: Instant);
}

/// L'orologio vero: `Instant` e `thread::sleep`.
struct RealPacer;

impl Pacer for RealPacer {
    fn now(&mut self) -> Instant {
        Instant::now()
    }

    fn sleep_until(&mut self, t: Instant) {
        thread::sleep(t.saturating_duration_since(Instant::now()));
    }
}

/// Il ciclo di lettura: un giro a ogni scadenza assoluta, finché `go`, chiamata con l'ora
/// prima di ogni giro, dice di continuare.
fn drive(
    slot: &PadSlot,
    input: &mut dyn PadInput,
    pacer: &mut dyn Pacer,
    mut go: impl FnMut(Instant) -> bool,
) {
    let mut reader = Reader::new();
    let mut deadline = pacer.now();
    while go(pacer.now()) {
        turn(slot, input, &mut reader, pacer);
        let now = pacer.now();
        deadline = next_deadline(deadline, now);
        pacer.sleep_until(deadline);
    }
}

/// La scadenza del giro dopo quello della scadenza `deadline`, finito a `now`: un periodo
/// dopo, se non è già passata; se no (giri persi) la prima scadenza della stessa griglia
/// dopo `now`, senza recuperare i giri persi.
fn next_deadline(deadline: Instant, now: Instant) -> Instant {
    let next = deadline + READ_PERIOD;
    if next > now {
        return next;
    }
    let period = READ_PERIOD.as_nanos();
    let late = (now - next).as_nanos() % period;
    // `period - late` sta fra 1 e `period`: entra in u64.
    now + Duration::from_nanos((period - late) as u64)
}

/// Un giro: richieste in sospeso, lettura, fotografia e fronti.
fn turn(slot: &PadSlot, input: &mut dyn PadInput, reader: &mut Reader, pacer: &mut dyn Pacer) {
    let start = pacer.now();
    let (selected, select_gen, rumble, stall_gen) = {
        let mut s = slot.lock();
        if s.stall_until.is_some_and(|u| start < u) {
            return;
        }
        (
            s.selected.clone(),
            s.select_gen,
            s.rumble.take(),
            s.stall_gen,
        )
    };
    if reader.select_gen != Some(select_gen) {
        input.select(selected.as_deref());
        reader.select(selected, select_gen, start);
    }
    if let Some((low, high, d)) = rumble {
        input.rumble(low, high, d);
    }
    let poll = input.poll();
    let now = pacer.now();
    let mut s = slot.lock();
    if s.stall_gen != stall_gen {
        // Uno stallo è partito durante la lettura: non si pubblica niente, ma lo
        // scollegamento visto resta per il prossimo giro.
        reader.carry(&poll, now);
        return;
    }
    s.notice.clone_from(&poll.notice);
    let (snapshot, edges) = reader.step(&poll, now);
    // I fronti entrano prima della fotografia: chi vede la fotografia trova i suoi fronti.
    // Un fronte vale come consegnato solo se è entrato davvero.
    for e in edges {
        if slot.edges_tx.try_send(e).is_ok() {
            reader.delivered(&e);
        } else {
            reader.undelivered(&e);
        }
    }
    let lost = reader.take_lost();
    if lost > 0 {
        slot.lost.fetch_add(lost, Ordering::SeqCst);
    }
    s.latest = Some(snapshot);
    s.pads = poll.pads;
    slot.reads.fetch_add(1, Ordering::SeqCst);
}

/// Stato del lettore fra un giro e l'altro: la parte pura, senza thread.
struct Reader {
    /// Generazione della scelta passata alla sorgente; `None` prima del primo giro.
    select_gen: Option<u64>,
    /// GUID scelto.
    guid: Option<String>,
    /// Pulsanti che il consumatore sa premuti (dai fronti entrati nella coda).
    reported: u32,
    /// Pulsanti già premuti a una rottura della serie: nessun fronte fino al rilascio.
    masked: u32,
    /// Pulsanti con un fronte che non ha trovato posto nella coda.
    undelivered: u32,
    /// Fronti persi dall'ultimo giro.
    lost: u64,
    /// La lettura buona precedente manca: la prossima riparte da capo.
    broken: bool,
    /// Pulsanti virtuali dei grilletti, con l'isteresi.
    triggers: u32,
    /// Pulsanti dell'ultima lettura buona.
    buttons: u32,
    /// Ultimo joypad letto, per la fotografia mentre è scollegato.
    info: Option<PadInfo>,
    /// Ora dell'ultima poll, anche scartata: la vita della poll dopo è arrivata dopo.
    last_poll: Option<Instant>,
    life_at: Option<Instant>,
    life_log: VecDeque<(Instant, u32)>,
    disconnected_at: Option<Instant>,
    /// Una nuova scelta fatta durante lo scollegamento: lo chiude alla scadenza di
    /// `DISCONNECT_HOLD` anche senza letture.
    reselected: bool,
    /// Scollegamento visto in una lettura scartata.
    pending_disconnect: bool,
}

impl Reader {
    fn new() -> Self {
        Self {
            select_gen: None,
            guid: None,
            reported: 0,
            masked: 0,
            undelivered: 0,
            lost: 0,
            broken: true,
            triggers: 0,
            buttons: 0,
            info: None,
            last_poll: None,
            life_at: None,
            life_log: VecDeque::new(),
            disconnected_at: None,
            reselected: false,
            pending_disconnect: false,
        }
    }

    /// Nuova scelta a `now`: tutto ciò che riguarda il joypad di prima si dimentica,
    /// tranne i pulsanti che il consumatore sa premuti (il loro rilascio va ancora detto)
    /// e uno scollegamento più giovane di `DISCONNECT_HOLD`, che si chiude alla sua scadenza.
    fn select(&mut self, guid: Option<String>, generation: u64, now: Instant) {
        self.select_gen = Some(generation);
        self.guid = guid;
        self.broken = true;
        self.triggers = 0;
        self.buttons = 0;
        self.life_at = None;
        self.life_log.clear();
        // La vita della prima lettura del joypad scelto non si data: il segnale viene dal
        // secondo giro in poi.
        self.last_poll = None;
        self.reselected = self.disconnected_at.is_some();
        self.close_disconnect(now, false);
        if self.disconnected_at.is_none() {
            self.info = None;
        }
        self.pending_disconnect = false;
    }

    /// Chiude lo scollegamento a `now` se ha passato `DISCONNECT_HOLD` e il joypad scelto
    /// si legge di nuovo (`reading`) o c'è stata una nuova scelta.
    fn close_disconnect(&mut self, now: Instant, reading: bool) {
        if self.disconnected_at.is_some_and(|d| {
            now.saturating_duration_since(d) >= DISCONNECT_HOLD && (reading || self.reselected)
        }) {
            self.disconnected_at = None;
            self.reselected = false;
            if !reading {
                self.info = None;
            }
        }
    }

    /// Lettura scartata a `now`: se ha visto uno scollegamento, lo ricorda; la sua vita è
    /// persa, e quella della poll dopo è arrivata dopo `now`.
    fn carry(&mut self, poll: &PadPoll, now: Instant) {
        self.pending_disconnect |= poll.disconnected;
        self.last_poll = Some(now);
    }

    /// Una lettura fatta a `now`: la fotografia e i fronti da mettere in coda.
    fn step(&mut self, poll: &PadPoll, now: Instant) -> (PadSnapshot, Vec<ButtonEdge>) {
        let listed = self.guid.as_deref().map_or(0, |g| {
            poll.pads
                .iter()
                .filter(|p| p.guid.eq_ignore_ascii_case(g))
                .count()
        });
        let reading = poll.selected.as_ref().filter(|_| self.guid.is_some());
        // La sorgente riferisce lo scollegamento del joypad scelto in quel momento (`SdlPad`
        // confronta il GUID tolto con la scelta quando legge l'evento, dopo `select`): vale
        // per la scelta di adesso, e fa ripartire il tempo minimo dal suo istante, anche se
        // uno scollegamento di prima era ancora aperto.
        if std::mem::take(&mut self.pending_disconnect) | poll.disconnected {
            self.disconnected_at = Some(now);
            self.reselected = false;
            // Il joypad ricordato è di una scelta di prima: lo scollegamento non lo nomina.
            let other = |i: &PadInfo| {
                self.guid
                    .as_deref()
                    .is_none_or(|g| !i.guid.eq_ignore_ascii_case(g))
            };
            if self.info.as_ref().is_some_and(other) {
                self.info = None;
            }
        }
        self.close_disconnect(now, reading.is_some());
        if let Some(r) = reading {
            // L'identità del joypad scelto, anche mentre lo scollegamento è aperto: la
            // fotografia scollegata nomina il joypad di adesso.
            self.info = Some(r.info.clone());
        }
        let reading = reading.filter(|_| self.disconnected_at.is_none());
        let mut edges = Vec::new();
        let mut snapshot = PadSnapshot {
            pad: None,
            taken_at: now,
            life_at: None,
            life_hz: 0.0,
            axes: [0.0; AXES],
            buttons: 0,
            battery: PadBattery::Unknown,
            disconnected_at: self.disconnected_at,
            twins: listed > 1,
        };
        match reading {
            None => {
                // Joypad assente o scollegato: al ritorno la serie riparte da capo,
                // grilletti compresi.
                self.broken = true;
                self.triggers = 0;
                if self.disconnected_at.is_some() {
                    snapshot.pad = self.info.clone();
                }
            }
            Some(r) => {
                snapshot.pad = Some(r.info.clone());
                snapshot.battery = r.battery;
                if axes_finite(&r.axes) {
                    let buttons = self.buttons_of(r.buttons, &r.axes);
                    edges = self.edges(buttons, now);
                    if r.life > 0 {
                        // La vita è arrivata dopo la poll di prima: si data con quella.
                        if let Some(p) = self.last_poll {
                            self.life_at = Some(p);
                        }
                        self.life_log.push_back((now, r.life));
                    }
                    snapshot.axes = r.axes;
                    snapshot.buttons = buttons;
                } else {
                    // Lettura guasta: niente vita, levette al neutro, pulsanti di prima;
                    // la serie si rompe, l'isteresi dei grilletti resta.
                    self.broken = true;
                    snapshot.buttons = self.buttons;
                }
            }
        }
        while self
            .life_log
            .front()
            .is_some_and(|(t, _)| now.saturating_duration_since(*t) >= LIFE_WINDOW)
        {
            self.life_log.pop_front();
        }
        self.last_poll = Some(now);
        snapshot.life_at = self.life_at;
        snapshot.life_hz = self.life_log.iter().map(|(_, n)| *n as f32).sum();
        (snapshot, edges)
    }

    /// Pulsanti della lettura con i grilletti virtuali: premuti oltre 0,6, lasciati
    /// sotto 0,4; in mezzo restano com'erano (alla scelta e al ritorno del joypad,
    /// rilasciati).
    fn buttons_of(&mut self, raw: u32, axes: &[f32; AXES]) -> u32 {
        let mut triggers = 0;
        for (axis, button) in [
            (PadAxis::LeftTrigger, PadButton::LeftTrigger),
            (PadAxis::RightTrigger, PadButton::RightTrigger),
        ] {
            let v = axes[axis.index()];
            let held = self.triggers & button.bit() != 0;
            if v > TRIGGER_PRESS || (v >= TRIGGER_RELEASE && held) {
                triggers |= button.bit();
            }
        }
        self.triggers = triggers;
        (raw & !trigger_bits()) | triggers
    }

    /// Fronti fra quello che il consumatore sa e i pulsanti `buttons` letti a `now`.
    /// `reported` cambia solo con `delivered`.
    fn edges(&mut self, buttons: u32, now: Instant) -> Vec<ButtonEdge> {
        if std::mem::take(&mut self.broken) {
            self.masked |= buttons & !self.reported;
        }
        self.buttons = buttons;
        self.masked &= buttons;
        let released = self.reported & !buttons;
        let pressed = buttons & !self.reported & !self.masked;
        // Un fronte rimasto fuori dalla coda che non serve più: il consumatore ha perso il
        // cambio e il suo ritorno.
        let vanished = self.undelivered & !(released | pressed);
        self.lost += 2 * u64::from(vanished.count_ones());
        self.undelivered = 0;
        let mut out = Vec::new();
        for (bits, down) in [(released, false), (pressed, true)] {
            for b in PadButton::ALL {
                if bits & b.bit() != 0 {
                    out.push(ButtonEdge {
                        button: b,
                        pressed: down,
                        at: now,
                    });
                }
            }
        }
        out
    }

    /// Il fronte è entrato nella coda: ora il consumatore lo sa.
    fn delivered(&mut self, e: &ButtonEdge) {
        if e.pressed {
            self.reported |= e.button.bit();
        } else {
            self.reported &= !e.button.bit();
        }
    }

    /// Il fronte non ha trovato posto: la lettura dopo lo ricava di nuovo.
    fn undelivered(&mut self, e: &ButtonEdge) {
        self.undelivered |= e.button.bit();
    }

    /// Fronti persi dall'ultima chiamata.
    fn take_lost(&mut self) -> u64 {
        std::mem::take(&mut self.lost)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pilot::fake::{fake_pad, FakePadHandle, FAKE_GUID};
    use crate::pilot::{
        pad_health, PadBus, PadHealth, PadReading, PadStyle, LIFE_SILENCE, SNAPSHOT_MAX_AGE,
    };

    const G: &str = "abc";

    fn info() -> PadInfo {
        PadInfo {
            guid: G.into(),
            name: "prova".into(),
            style: PadStyle::Xbox,
            bus: PadBus::Wired,
            sensors: false,
            sdl_mapping: "abc,prova,a:b0,".into(),
        }
    }

    fn poll(buttons: u32, axes: [f32; AXES], life: u32) -> PadPoll {
        PadPoll {
            pads: vec![info()],
            selected: Some(PadReading {
                info: info(),
                axes,
                buttons,
                battery: PadBattery::NoBattery,
                life,
            }),
            disconnected: false,
            notice: None,
        }
    }

    fn calm() -> PadPoll {
        poll(0, [0.0; AXES], 1)
    }

    fn gone(disconnected: bool) -> PadPoll {
        PadPoll {
            pads: vec![],
            selected: None,
            disconnected,
            notice: None,
        }
    }

    fn removed_and_back() -> PadPoll {
        let mut p = calm();
        p.disconnected = true;
        p
    }

    fn reader(t: Instant) -> Reader {
        let mut r = Reader::new();
        r.select(Some(G.to_ascii_uppercase()), 1, t);
        r
    }

    fn ms(n: u64) -> Duration {
        Duration::from_millis(n)
    }

    fn pairs(e: &[ButtonEdge]) -> Vec<(PadButton, bool)> {
        e.iter().map(|e| (e.button, e.pressed)).collect()
    }

    /// Un giro con la coda sempre libera: tutti i fronti consegnati.
    fn step(r: &mut Reader, p: &PadPoll, at: Instant) -> (PadSnapshot, Vec<ButtonEdge>) {
        let (s, e) = r.step(p, at);
        for x in &e {
            r.delivered(x);
        }
        (s, e)
    }

    const S: PadButton = PadButton::South;

    #[test]
    fn deadlines_follow_the_grid_and_skip_missed_turns() {
        let t = Instant::now();
        let p = READ_PERIOD;
        // Giro in orario: un periodo dopo, anche finito sulla sua scadenza o prima.
        assert_eq!(next_deadline(t, t + ms(1)), t + p);
        assert_eq!(next_deadline(t, t), t + p);
        assert_eq!(next_deadline(t + ms(1), t), t + ms(1) + p);
        // In ritardo di 1 ns sulla scadenza dopo: si salta alla seguente.
        assert_eq!(next_deadline(t, t + p + Duration::from_nanos(1)), t + 2 * p);
        // Giro finito proprio sulla scadenza dopo: quella è passata, si va alla seguente.
        assert_eq!(next_deadline(t, t + p), t + 2 * p);
        // In ritardo di 2,3 periodi: la prima scadenza dopo adesso, sulla stessa griglia.
        let now = t + p * 23 / 10;
        assert_eq!(next_deadline(t, now), t + 3 * p);
        // Una lettura bloccata 103 ms: si riparte da t + 105 ms, nessun recupero.
        assert_eq!(next_deadline(t, t + ms(103)), t + ms(105));
    }

    /// Orologio virtuale: l'attesa porta l'ora alla scadenza, la poll non dura niente.
    struct VirtualPacer {
        now: Instant,
    }

    impl Pacer for VirtualPacer {
        fn now(&mut self) -> Instant {
            self.now
        }

        fn sleep_until(&mut self, t: Instant) {
            self.now = self.now.max(t);
        }
    }

    /// Il ciclo vero con il joypad finto e l'orologio virtuale, da `t0` per `length`.
    /// `before` gira prima di ogni giro, con l'ora del giro. Rende le fotografie
    /// pubblicate, una per lettura, in ordine.
    fn virtual_run(
        t0: Instant,
        length: Duration,
        mut before: impl FnMut(Instant, &PadSlot, &FakePadHandle),
    ) -> Vec<PadSnapshot> {
        let (factory, pad) = fake_pad();
        let mut input = factory().expect("joypad finto");
        let slot = PadSlot::new();
        slot.select(Some(FAKE_GUID.into()));
        let mut pacer = VirtualPacer { now: t0 };
        let mut out: Vec<PadSnapshot> = Vec::new();
        drive(&slot, input.as_mut(), &mut pacer, |now| {
            if let Some(s) = slot.latest() {
                if out.last().is_none_or(|l| l.taken_at != s.taken_at) {
                    out.push(s);
                }
            }
            before(now, &slot, &pad);
            now < t0 + length
        });
        assert_eq!(slot.reads(), out.len() as u64, "una fotografia per lettura");
        out
    }

    fn health(s: &PadSnapshot) -> PadHealth {
        pad_health(Some(s), s.taken_at)
    }

    #[test]
    fn the_loop_reads_every_5_ms_and_is_alive_from_the_second_reading() {
        let t = Instant::now();
        let s = virtual_run(t, Duration::from_secs(1), |_, _, _| {});
        assert_eq!(s.len(), 200, "letture in un secondo virtuale");
        for (k, s) in s.iter().enumerate() {
            assert_eq!(s.taken_at, t + READ_PERIOD * k as u32, "lettura {k}");
            // La prima lettura dopo la scelta non data la vita; dalla seconda è viva.
            let want = if k == 0 {
                PadHealth::Silent
            } else {
                PadHealth::Alive
            };
            assert_eq!(health(s), want, "lettura {k}");
        }
    }

    #[test]
    fn the_loop_is_alive_at_the_second_reading_after_a_new_selection() {
        let t = Instant::now();
        let s = virtual_run(t, ms(200), |now, slot, _| {
            if now == t + ms(50) {
                slot.select(None);
            }
            if now == t + ms(100) {
                slot.select(Some(FAKE_GUID.into()));
            }
        });
        let at = |n: u64| s.iter().find(|x| x.taken_at == t + ms(n)).expect("lettura");
        assert_eq!(health(at(95)), PadHealth::Absent);
        assert_eq!(health(at(100)), PadHealth::Silent);
        assert_eq!(health(at(105)), PadHealth::Alive);
    }

    #[test]
    fn the_loop_is_alive_at_the_first_reading_after_the_disconnect_hold() {
        let t = Instant::now();
        let s = virtual_run(t, ms(400), |now, _, pad| {
            if now == t + ms(100) {
                pad.set_connected(false);
            }
            if now == t + ms(105) {
                pad.set_connected(true);
            }
        });
        let d = t + ms(100);
        for x in &s {
            if x.taken_at >= d && x.taken_at < d + DISCONNECT_HOLD {
                assert_eq!(x.disconnected_at, Some(d), "a {:?}", x.taken_at - t);
                assert_eq!(health(x), PadHealth::Disconnected);
            }
        }
        let back = s
            .iter()
            .find(|x| x.taken_at == d + DISCONNECT_HOLD)
            .expect("lettura alla fine del tempo minimo");
        assert_eq!(back.disconnected_at, None);
        assert_eq!(health(back), PadHealth::Alive);
    }

    #[test]
    fn a_stall_publishes_nothing_and_looks_stale_until_it_ends() {
        let t = Instant::now();
        let stall = ms(300);
        let mut seen = Vec::new();
        let s = virtual_run(t, ms(500), |now, slot, _| {
            if now == t + ms(100) {
                slot.stall_at(now, stall);
            }
            if now >= t + ms(100) && now < t + ms(100) + stall {
                // Un consumatore che guarda durante lo stallo.
                let last = slot.latest().expect("fotografia");
                seen.push((now, last.taken_at, pad_health(Some(&last), now)));
            }
        });
        // Nessuna lettura pubblicata dentro lo stallo.
        assert!(s
            .iter()
            .all(|x| x.taken_at < t + ms(100) || x.taken_at >= t + ms(100) + stall));
        for (now, taken, h) in seen {
            assert_eq!(taken, t + ms(95), "a {:?}", now - t);
            // Fotografia del 95: fresca fino a 100 ms d'età, poi vecchia.
            let want = if now - taken > SNAPSHOT_MAX_AGE {
                PadHealth::Stale
            } else {
                PadHealth::Alive
            };
            assert_eq!(h, want, "a {:?}", now - t);
        }
        // Dopo: la prima lettura è fresca, ma la sua vita si data prima dello stallo
        // (muta); dalla seconda è viva.
        let after = |n: u64| s.iter().find(|x| x.taken_at == t + ms(n)).expect("lettura");
        assert_eq!(health(after(400)), PadHealth::Silent);
        assert_eq!(health(after(405)), PadHealth::Alive);
    }

    #[test]
    fn silence_is_seen_after_150_ms_not_a_period_earlier_or_later() {
        let t = Instant::now();
        let s = virtual_run(t, ms(400), |now, _, pad| {
            if now == t + ms(100) {
                pad.set_silent(true);
            }
        });
        // L'ultima vita arriva fra la poll del 90 e quella del 95, e si data 90: al 240
        // sono 150 ms (ancora vivo), al 245 sono 155 (muto).
        for x in s.iter().skip(1) {
            let since = x.taken_at - t;
            let want = if since <= ms(90) + LIFE_SILENCE {
                PadHealth::Alive
            } else {
                PadHealth::Silent
            };
            assert_eq!(health(x), want, "a {since:?}");
        }
    }

    #[test]
    fn a_long_reading_leaves_no_burst() {
        // Giri simulati: ognuno dura 0,1 ms, tranne il terzo, che resta fermo 47 ms nel
        // driver. Ogni giro parte alla sua scadenza.
        let t = Instant::now();
        let mut deadline = t;
        let mut starts = Vec::new();
        for i in 0..20 {
            starts.push(deadline);
            let busy = if i == 2 {
                ms(47)
            } else {
                Duration::from_micros(100)
            };
            deadline = next_deadline(deadline, deadline + busy);
        }
        for w in starts.windows(2) {
            assert_eq!(
                w[1] - w[0],
                if w[0] == t + ms(10) {
                    ms(50)
                } else {
                    READ_PERIOD
                }
            );
        }
        // Tutti sulla griglia di 5 ms.
        for s in &starts {
            assert_eq!((*s - t).as_nanos() % READ_PERIOD.as_nanos(), 0);
        }
    }

    #[test]
    fn edges_come_only_from_changes_between_good_readings() {
        let t = Instant::now();
        let mut r = reader(t);
        let (_, e) = step(&mut r, &poll(S.bit(), [0.0; AXES], 1), t);
        assert_eq!(e, vec![], "premuto alla prima lettura");
        let (_, e) = step(&mut r, &calm(), t + ms(5));
        assert_eq!(e, vec![], "rilascio di un pulsante coperto");
        let (_, e) = step(&mut r, &poll(S.bit(), [0.0; AXES], 1), t + ms(10));
        assert_eq!(
            e,
            vec![ButtonEdge {
                button: S,
                pressed: true,
                at: t + ms(10)
            }]
        );
        let (_, e) = step(&mut r, &calm(), t + ms(15));
        assert_eq!(pairs(&e), vec![(S, false)]);
    }

    #[test]
    fn an_undelivered_edge_is_derived_again() {
        let t = Instant::now();
        let mut r = reader(t);
        step(&mut r, &calm(), t);
        // La pressione non trova posto: il consumatore non la sa.
        let (_, e) = r.step(&poll(S.bit(), [0.0; AXES], 1), t + ms(5));
        r.undelivered(&e[0]);
        let (_, e) = step(&mut r, &poll(S.bit(), [0.0; AXES], 1), t + ms(10));
        assert_eq!(
            e[0].at,
            t + ms(10),
            "rimandata con l'ora della lettura dopo"
        );
        assert_eq!(pairs(&e), vec![(S, true)]);
        assert_eq!(r.take_lost(), 0);
        // Ora il rilascio non trova posto, e il pulsante torna giù prima del posto: il
        // consumatore ha perso il rilascio e la nuova pressione.
        let (_, e) = r.step(&calm(), t + ms(15));
        r.undelivered(&e[0]);
        let (_, e) = step(&mut r, &poll(S.bit(), [0.0; AXES], 1), t + ms(20));
        assert_eq!(e, vec![]);
        assert_eq!(r.take_lost(), 2);
        assert_eq!(r.reported, S.bit(), "il consumatore lo sa giù, ed è giù");
    }

    #[test]
    fn a_bad_reading_breaks_the_series() {
        let t = Instant::now();
        let mut r = reader(t);
        step(&mut r, &calm(), t);
        step(&mut r, &calm(), t + ms(5));
        let mut bad = [0.0; AXES];
        bad[0] = f32::NAN;
        let (s, e) = step(&mut r, &poll(S.bit(), bad, 1), t + ms(10));
        assert_eq!(e, vec![]);
        assert_eq!(s.axes, [0.0; AXES]);
        assert_eq!(s.buttons, 0, "pulsanti dell'ultima lettura buona");
        assert_eq!(s.life_at, Some(t), "nessuna vita dalla lettura guasta");
        // Premuto durante la lettura guasta: coperto fino al rilascio.
        let (_, e) = step(&mut r, &poll(S.bit(), [0.0; AXES], 1), t + ms(15));
        assert_eq!(e, vec![]);
    }

    #[test]
    fn life_is_dated_with_the_reading_before() {
        let t = Instant::now();
        let mut r = reader(t);
        // Alla prima poll non c'è un'ora prima: la vita conta per `life_hz`, non data.
        let (s, _) = step(&mut r, &calm(), t);
        assert_eq!(s.life_at, None);
        assert_eq!(s.life_hz, 1.0);
        let (s, _) = step(&mut r, &calm(), t + ms(5));
        assert_eq!(s.life_at, Some(t));
        // Dopo un giro in ritardo, la vita si data ancora con la poll di prima.
        let (s, _) = step(&mut r, &calm(), t + ms(40));
        assert_eq!(s.life_at, Some(t + ms(5)));
        // Una poll scartata (stallo) sposta l'ora di partenza.
        r.carry(&calm(), t + ms(45));
        let (s, _) = step(&mut r, &calm(), t + ms(400));
        assert_eq!(s.life_at, Some(t + ms(45)));
    }

    #[test]
    fn triggers_start_released_inside_the_band() {
        let t = Instant::now();
        let mut r = reader(t);
        let mut axes = [0.0; AXES];
        axes[PadAxis::RightTrigger.index()] = 0.5;
        let (s, _) = step(&mut r, &poll(PadButton::RightTrigger.bit(), axes, 1), t);
        assert_eq!(s.buttons, 0, "il bit grezzo del grilletto non conta");
        axes[PadAxis::RightTrigger.index()] = 0.61;
        let (s, e) = step(&mut r, &poll(0, axes, 1), t + ms(5));
        assert_eq!(s.buttons, PadButton::RightTrigger.bit());
        assert_eq!(pairs(&e), vec![(PadButton::RightTrigger, true)]);
        axes[PadAxis::RightTrigger.index()] = 0.4;
        let (s, _) = step(&mut r, &poll(0, axes, 1), t + ms(10));
        assert_eq!(s.buttons, PadButton::RightTrigger.bit(), "0,4 tiene ancora");
    }

    #[test]
    fn a_bad_reading_keeps_the_trigger_hysteresis() {
        let t = Instant::now();
        let mut r = reader(t);
        let mut axes = [0.0; AXES];
        step(&mut r, &poll(0, axes, 1), t);
        axes[PadAxis::LeftTrigger.index()] = 0.65;
        let (_, e) = step(&mut r, &poll(0, axes, 1), t + ms(5));
        assert_eq!(pairs(&e), vec![(PadButton::LeftTrigger, true)]);
        axes[PadAxis::LeftTrigger.index()] = 0.5;
        step(&mut r, &poll(0, axes, 1), t + ms(10));
        let mut bad = axes;
        bad[0] = f32::INFINITY;
        step(&mut r, &poll(0, bad, 1), t + ms(15));
        // Grilletto fermo a metà: nessun rilascio senza un cambio vero.
        let (s, e) = step(&mut r, &poll(0, axes, 1), t + ms(20));
        assert_eq!(e, vec![]);
        assert_eq!(s.buttons, PadButton::LeftTrigger.bit());
        // Al ritorno del joypad l'isteresi riparte: a metà banda il grilletto è su.
        step(&mut r, &gone(false), t + ms(25));
        let (s, _) = step(&mut r, &poll(0, axes, 1), t + ms(30));
        assert_eq!(s.buttons, 0);
    }

    /// Lo scollegamento in `p` a `t + 5 ms`, poi letture `calm` ogni 5 ms: resta
    /// esattamente `DISCONNECT_HOLD`.
    fn assert_hold(r: &mut Reader, t: Instant, p: &PadPoll) {
        let (s, _) = step(r, p, t + ms(5));
        let d = t + ms(5);
        assert_eq!(s.disconnected_at, Some(d));
        let mut at = d;
        loop {
            at += ms(5);
            let (s, _) = step(r, &calm(), at);
            if at < d + DISCONNECT_HOLD {
                assert_eq!(s.disconnected_at, Some(d), "a {:?}", at - d);
                assert_eq!(s.pad, Some(info()));
                assert!(
                    s.life_at.is_none_or(|l| l <= d),
                    "vita durante lo scollegamento"
                );
            } else {
                assert_eq!(s.disconnected_at, None, "a {:?}", at - d);
                break;
            }
        }
    }

    #[test]
    fn removed_and_added_in_one_poll_is_held() {
        let t = Instant::now();
        let mut r = reader(t);
        step(&mut r, &calm(), t);
        assert_hold(&mut r, t, &removed_and_back());
    }

    #[test]
    fn removed_and_added_in_adjacent_polls_is_held() {
        let t = Instant::now();
        let mut r = reader(t);
        step(&mut r, &calm(), t);
        assert_hold(&mut r, t, &gone(true));
    }

    #[test]
    fn a_twin_left_behind_is_held_too() {
        let t = Instant::now();
        let mut r = reader(t);
        step(&mut r, &calm(), t);
        // Il joypad letto va via, il gemello resta: la sorgente legge il gemello.
        let mut p = removed_and_back();
        p.pads.push(info());
        assert_hold(&mut r, t, &p);
    }

    #[test]
    fn an_absent_pad_stays_disconnected_until_it_returns() {
        let t = Instant::now();
        let mut r = reader(t);
        step(&mut r, &calm(), t);
        step(&mut r, &gone(true), t + ms(5));
        let (s, _) = step(&mut r, &gone(false), t + ms(5) + 3 * DISCONNECT_HOLD);
        assert_eq!(s.disconnected_at, Some(t + ms(5)));
        let (s, _) = step(&mut r, &calm(), t + ms(10) + 3 * DISCONNECT_HOLD);
        assert_eq!(s.disconnected_at, None);
    }

    #[test]
    fn reselection_ends_only_a_disconnect_older_than_the_hold() {
        let t = Instant::now();
        let mut r = reader(t);
        step(&mut r, &calm(), t);
        step(&mut r, &gone(true), t + ms(5));
        r.select(Some(G.into()), 2, t + ms(100));
        let (s, _) = step(&mut r, &gone(false), t + ms(105));
        assert_eq!(s.disconnected_at, Some(t + ms(5)), "scelta troppo presto");
        assert_eq!(s.pad, Some(info()));
        r.select(Some(G.into()), 3, t + ms(5) + DISCONNECT_HOLD);
        let (s, _) = step(&mut r, &gone(false), t + ms(10) + DISCONNECT_HOLD);
        assert_eq!(s.disconnected_at, None);
        assert_eq!(s.pad, None, "il joypad non c'è");
    }

    #[test]
    fn a_selection_inside_the_hold_ends_the_disconnect_at_its_expiry() {
        let t = Instant::now();
        let mut r = reader(t);
        step(&mut r, &calm(), t);
        step(&mut r, &gone(true), t + ms(5));
        // Scelta di nessun joypad dentro il tempo minimo: niente letture da qui in poi.
        r.select(None, 2, t + ms(50));
        let (s, _) = step(&mut r, &gone(false), t + ms(200));
        assert_eq!(s.disconnected_at, Some(t + ms(5)), "dentro il tempo minimo");
        assert_eq!(s.pad, Some(info()));
        let (s, _) = step(&mut r, &gone(false), t + ms(5) + DISCONNECT_HOLD);
        assert_eq!(s.disconnected_at, None, "alla scadenza");
        assert_eq!(s.pad, None);
        assert_eq!(pad_health(Some(&s), s.taken_at), PadHealth::Absent);
    }

    fn info_b() -> PadInfo {
        PadInfo {
            guid: "def".into(),
            name: "altro".into(),
            sdl_mapping: "def,altro,a:b0,".into(),
            ..info()
        }
    }

    /// Una lettura del joypad B.
    fn poll_b(disconnected: bool) -> PadPoll {
        let mut p = calm();
        p.pads = vec![info_b()];
        if let Some(r) = p.selected.as_mut() {
            r.info = info_b();
        }
        p.disconnected = disconnected;
        p
    }

    #[test]
    fn a_new_pad_unplugged_inside_the_old_hold_restarts_it() {
        let t = Instant::now();
        let mut r = reader(t);
        step(&mut r, &calm(), t);
        // A va via al 5; B si sceglie al 50, si legge, e va via al 100.
        step(&mut r, &gone(true), t + ms(5));
        r.select(Some("def".into()), 2, t + ms(50));
        let mut at = t + ms(55);
        while at < t + ms(100) {
            step(&mut r, &poll_b(false), at);
            at += ms(5);
        }
        let (s, _) = step(&mut r, &gone(true), t + ms(100));
        assert_eq!(
            s.disconnected_at,
            Some(t + ms(100)),
            "riparte dal suo istante"
        );
        // Alla scadenza del tempo minimo di A, e fino a quella di B, resta scollegato e
        // nomina B; dopo, senza B, resta scollegato.
        for n in [205u64, 295, 300, 400] {
            let (s, _) = step(&mut r, &gone(false), t + ms(n));
            assert_eq!(s.disconnected_at, Some(t + ms(100)), "a {n} ms");
            assert_eq!(s.pad, Some(info_b()), "a {n} ms");
            assert_eq!(pad_health(Some(&s), s.taken_at), PadHealth::Disconnected);
        }
        // B torna: lo scollegamento finisce.
        let (s, _) = step(&mut r, &poll_b(false), t + ms(405));
        assert_eq!(s.disconnected_at, None);
    }

    #[test]
    fn a_restarted_disconnect_never_names_the_previous_pad() {
        let t = Instant::now();
        let mut r = reader(t);
        step(&mut r, &calm(), t);
        // A va via al 5; B si sceglie al 50, assente; B si attacca e si toglie fra due
        // giri, e al 100 arriva solo lo scollegamento, senza nessuna lettura di B.
        step(&mut r, &gone(true), t + ms(5));
        r.select(Some("def".into()), 2, t + ms(50));
        let (s, _) = step(&mut r, &gone(false), t + ms(55));
        assert_eq!(s.pad, Some(info()), "dentro il tempo minimo di A");
        let (s, _) = step(&mut r, &gone(true), t + ms(100));
        assert_eq!(s.disconnected_at, Some(t + ms(100)));
        assert_eq!(s.pad, None, "nessun joypad della scelta di adesso");
        assert_eq!(pad_health(Some(&s), s.taken_at), PadHealth::Absent);
    }

    #[test]
    fn reselecting_the_same_guid_keeps_a_pending_removal() {
        // `None` e poi lo stesso GUID dentro un periodo, con uno scollegamento in sospeso
        // nella sorgente: il lettore passa solo il GUID finale, e la sorgente (come
        // `SdlPad`) lo riferisce ancora.
        let t = Instant::now();
        let s = virtual_run(t, ms(400), |now, slot, pad| {
            if now == t + ms(100) {
                pad.replug();
                slot.select(None);
                slot.select(Some(FAKE_GUID.into()));
            }
        });
        let d = t + ms(100);
        let at = |n: u64| s.iter().find(|x| x.taken_at == t + ms(n)).expect("lettura");
        assert_eq!(at(100).disconnected_at, Some(d));
        assert_eq!(health(at(100)), PadHealth::Disconnected);
        assert_eq!(health(at(295)), PadHealth::Disconnected);
        assert_eq!(
            at(300).disconnected_at,
            None,
            "torna alla fine del tempo minimo"
        );
    }

    #[test]
    fn a_removal_reported_right_after_a_selection_counts_for_the_new_pad() {
        // Se la sorgente riferisce uno scollegamento nella prima lettura dopo la scelta di
        // B, presente, il lettore non sa di chi sia: vale per B (il lato prudente), per il
        // tempo minimo, e B torna da solo alla sua scadenza.
        let t = Instant::now();
        let mut r = reader(t);
        step(&mut r, &calm(), t);
        r.select(Some("def".into()), 2, t + ms(5));
        let (s, _) = step(&mut r, &poll_b(true), t + ms(5));
        assert_eq!(s.disconnected_at, Some(t + ms(5)));
        assert_eq!(s.pad, Some(info_b()));
        let (s, _) = step(&mut r, &poll_b(false), t + ms(200));
        assert_eq!(s.disconnected_at, Some(t + ms(5)));
        let (s, _) = step(&mut r, &poll_b(false), t + ms(205));
        assert_eq!(s.disconnected_at, None, "torna da solo");
    }

    #[test]
    fn the_old_pads_removal_is_not_reported_to_the_new_selection() {
        // Il joypad letto va via e, prima del giro dopo, si sceglie un altro GUID: la
        // sorgente confronta lo scollegamento con la scelta di adesso (come `SdlPad`), e il
        // lettore la passa alla sorgente prima della poll. Nessuno scollegamento.
        let t = Instant::now();
        let s = virtual_run(t, ms(150), |now, slot, pad| {
            if now == t + ms(100) {
                pad.set_connected(false);
                slot.select(Some("altro".into()));
            }
        });
        let at = s
            .iter()
            .find(|x| x.taken_at == t + ms(100))
            .expect("lettura");
        assert_eq!(at.disconnected_at, None);
        assert_eq!(health(at), PadHealth::Absent);
        assert!(s.iter().all(|x| x.disconnected_at.is_none()));
    }

    #[test]
    fn disconnection_seen_in_a_discarded_reading_is_kept() {
        let t = Instant::now();
        let mut r = reader(t);
        step(&mut r, &calm(), t);
        r.carry(&gone(true), t + ms(5));
        let (s, _) = step(&mut r, &gone(false), t + ms(300));
        assert_eq!(s.disconnected_at, Some(t + ms(300)));
        assert_eq!(s.pad, Some(info()));
    }

    #[test]
    fn life_hz_counts_the_last_second() {
        let t = Instant::now();
        let mut r = reader(t);
        for i in 0..300u64 {
            step(&mut r, &poll(0, [0.0; AXES], 2), t + ms(5 * i));
        }
        // A 1500 ms restano le letture dopo 500 ms: da 505 a 1495, 199 letture con 2
        // segnali ciascuna.
        let (s, _) = step(&mut r, &poll(0, [0.0; AXES], 0), t + ms(1500));
        assert_eq!(s.life_hz, 398.0);
        assert_eq!(s.life_at, Some(t + ms(1490)));
    }

    #[test]
    fn nothing_selected_publishes_no_pad() {
        let t = Instant::now();
        let mut r = Reader::new();
        r.select(None, 1, t);
        // Una lettura senza un GUID scelto non vale: nessun joypad, nessun fronte.
        let (s, e) = step(&mut r, &poll(S.bit(), [0.0; AXES], 1), t);
        assert_eq!(s.pad, None);
        assert_eq!(s.life_at, None);
        assert!(!s.twins);
        assert_eq!(e, vec![]);
    }
}
