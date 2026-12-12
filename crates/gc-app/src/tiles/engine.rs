//! I thread delle tessere (spec §9.7): «gc-tiles» tiene la coda
//! (`flight::tiles::Scheduler`), il disco e le decisioni; due «gc-tiles-net» fanno
//! le richieste e decodificano. L'interfaccia (`TileEngine`) manda messaggi e
//! raccoglie i risultati con `try_recv`: nessuna sua chiamata aspetta un thread.
//!
//! Regole che contano:
//! - si parte solo con il permesso della coda (`Scheduler::next`), al più
//!   `MAX_IN_FLIGHT` richieste insieme;
//! - `now_s` è l'ora Unix presa subito **prima** di mandare la richiesta: il tempo
//!   del viaggio conta come età, e la tessera vale meno, mai di più. Con l'orologio
//!   in errore il disco non si legge e non si scrive;
//! - `Scheduler::done` con `Ok` o `NotModified` solo dopo che la tessera è in
//!   memoria, così la vista dopo non la chiede di nuovo;
//! - una copia a schermo che scade non si toglie finché la sua rivalidazione è in
//!   viaggio: resta al più `REVALIDATE_WAIT_S` (come `REQUEST_MAX`) senza risposta, e
//!   una risposta la sostituisce sul posto; solo un errore o la scadenza la tolgono;
//! - se `frame` non arriva da 500 ms la coda si svuota (`want` con la vista vuota);
//! - un panico in un thread di rete conta come `Network`: dopo tre di fila la
//!   mappa è «non in linea», e l'applicazione va avanti. Se muore «gc-tiles»,
//!   `state` dice «non in linea».

use std::collections::{HashMap, HashSet, VecDeque};
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::path::PathBuf;
use std::sync::mpsc::{self, Receiver, RecvTimeoutError, Sender, TryRecvError};
use std::sync::Arc;
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use eframe::egui::{self, ColorImage, TextureHandle, TextureOptions};
use gc_core::flight::geo::TileId;
use gc_core::flight::tiles::{
    cache_meta, outcome_of_status, provider, tile_path, CacheHeaders, CacheMeta, HostState, Layer,
    Outcome, Scheduler, MAX_IN_FLIGHT,
};

use super::decode::decode;
use super::disk::Disk;
use super::{FetchError, Secret, TileFetch, TileRequest, TileResponse};

/// Le texture in memoria al più (spec §9.7).
const TEXTURES_MAX: usize = 128;
/// Le immagini caricate in una texture a ogni quadro al più.
const UPLOADS_PER_FRAME: usize = 4;
/// Senza `frame` da tanto, la mappa non si disegna: la coda si svuota.
const FRAME_TIMEOUT: Duration = Duration::from_millis(500);
/// Ogni quanto l'interfaccia ripete la vista anche se non cambia.
const FRAME_RESEND: Duration = Duration::from_millis(100);
/// Il passo del thread «gc-tiles» quando non arriva niente: decide quando la coda
/// lascia partire la prossima richiesta (`MIN_START_GAP` è 125 ms).
const TICK: Duration = Duration::from_millis(20);
/// Le tessere di cui si ricorda lo stato su disco al più; oltre si dimentica tutto
/// e si rilegge.
const KNOWN_MAX: usize = 4096;
/// Una tessera appena confermata dal servizio (un 200 o un 304) non si richiede
/// prima di tanti secondi, anche se la risposta la dà già scaduta (freschezza 0, o
/// un 304 senza `max-age` su una copia scaduta): senza, una tessera visibile si
/// chiederebbe otto volte al secondo. È una scelta di cortesia verso i servizi,
/// non un fatto di HTTP.
const REVALIDATE_MIN_S: u64 = 60;
/// Quanto una copia scaduta resta a schermo in attesa della sua rivalidazione: come
/// `REQUEST_MAX` di WinHTTP, il tempo oltre il quale una richiesta non risponde più.
const REVALIDATE_WAIT_S: u64 = 30;

/// Una tessera mandata all'interfaccia. `span` è (ora d'inizio, ora di fine) della
/// sua validità in secondi Unix: oltre la fine, o prima dell'inizio (orologio
/// tornato indietro, che non allunga niente), non si mostra più. `None`: una copia
/// che non va in cache, mostrata finché esce dalla vista. `revalidating`: la fine è
/// passata e la copia resta a schermo solo fino alla nuova fine di `span`.
#[derive(Clone, Copy)]
struct Shown {
    span: Option<(u64, u64)>,
    revalidating: bool,
}

/// L'ora Unix in secondi, `None` se l'orologio non va: `unix_now` nel programma,
/// un orologio finto nelle prove.
type Clock = Arc<dyn Fn() -> Option<u64> + Send + Sync>;

/// L'istante monotono con cui «gc-tiles» misura l'attesa dell'ultimo quadro e i
/// tempi della coda: `Instant::now` nel programma, un istante finto nelle prove.
type Mono = Arc<dyn Fn() -> Instant + Send + Sync>;

/// Un messaggio per «gc-tiles».
enum Input {
    Frame {
        layer: Layer,
        visible: Vec<TileId>,
        /// Una tessera della vista da chiedere all'altro servizio per sapere se
        /// risponde di nuovo (`TileEngine::probe_other`).
        probe: Option<TileId>,
    },
    Evicted(Layer, TileId),
    SetKey(Option<Secret>, u64),
    ClearDisk,
    /// In una scatola: una risposta è molto più grande degli altri messaggi.
    Net(Box<Done>),
    Shutdown,
}

/// Un messaggio per l'interfaccia.
enum Output {
    Ready(Layer, TileId, ColorImage),
    /// La copia mostrata è uscita dallo schermo (fine della freschezza senza una
    /// risposta entro `REVALIDATE_WAIT_S`, `stale-if-error` finito, risposta che non
    /// la conferma): la texture si toglie, e «gc-tiles» la richiede.
    Expired(Layer, TileId),
    SatelliteCleared,
    Status(Status),
}

/// Lo stato che l'interfaccia mostra.
#[derive(Debug, Clone, PartialEq)]
struct Status {
    streets: HostState,
    satellite: HostState,
    /// Nessuna chiave ArcGIS: Satellite non mostra niente, nemmeno dal disco.
    key_missing: bool,
    disk_writable: bool,
    disk_bytes: Option<u64>,
    fresh_streets: Option<Declared>,
    fresh_satellite: Option<Declared>,
    /// Il numero dell'ultimo `set_key` arrivato al thread: chi lo manda sa che lo
    /// stato qui sopra è di quella chiave solo quando lo rivede uguale.
    key_seq: Option<u64>,
    /// Esri ha mandato un'immagine con la chiave di adesso (anche con l'orologio
    /// fermo, quando `fresh_satellite` resta non nota).
    satellite_ok: bool,
    /// OpenStreetMap ha mandato almeno un'immagine in questa sessione.
    streets_ok: bool,
}

/// Quanto vale l'ultima tessera arrivata da un servizio, come l'ha dichiarato con le
/// intestazioni della cache (spec §8): per quanti secondi si può tenere, oppure non
/// si può conservare (nessuna intestazione di cache, `no-store`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Declared {
    Seconds(u64),
    NotStorable,
}

impl Status {
    fn new() -> Status {
        Status {
            streets: HostState::Ok,
            satellite: HostState::Ok,
            key_missing: true,
            disk_writable: false,
            disk_bytes: None,
            fresh_streets: None,
            fresh_satellite: None,
            key_seq: None,
            satellite_ok: false,
            streets_ok: false,
        }
    }
}

/// Una richiesta per un thread di rete.
struct Job {
    layer: Layer,
    t: TileId,
    key_gen: u64,
    req: TileRequest,
}

/// Una richiesta finita.
struct Done {
    worker: usize,
    layer: Layer,
    t: TileId,
    key_gen: u64,
    /// L'ora Unix presa prima di mandare la richiesta; `None` se l'orologio non va.
    now_s: Option<u64>,
    result: Result<Fetched, FetchError>,
}

/// Una risposta, con l'immagine già decodificata se era un 200 con un'immagine.
struct Fetched {
    resp: TileResponse,
    image: Option<ColorImage>,
}

/// Una texture e il quadro in cui è servita l'ultima volta.
struct Slot {
    handle: TextureHandle,
    used: u64,
}

/// Il motore delle tessere, dal lato dell'interfaccia.
pub struct TileEngine {
    to_core: Sender<Input>,
    from_core: Receiver<Output>,
    core: Option<JoinHandle<()>>,
    textures: HashMap<(Layer, TileId), Slot>,
    pending: VecDeque<(Layer, TileId, ColorImage)>,
    frame_no: u64,
    status: Status,
    /// Lo stato di «gc-tiles» è arrivato almeno una volta: prima `status` è quello
    /// d'inizio, che non sa ancora se il disco si scrive.
    status_seen: bool,
    /// «gc-tiles» non c'è più (o non è partito): mappa non in linea.
    dead: bool,
    last_sent: Option<(Layer, Vec<TileId>, Option<TileId>, Instant)>,
    /// La tessera di prova per l'altro servizio data da `probe_other`.
    probe: Option<TileId>,
}

impl TileEngine {
    /// `cache_dir` `None` = solo memoria. `fetchers` ne costruisce uno per thread di
    /// rete (due). Subito dopo si chiama sempre [`TileEngine::set_key`], anche con
    /// `None` quando non c'è una chiave salvata: fino ad allora Satellite non mostra
    /// niente, e solo così una cartella `esri` di una chiave tolta si svuota.
    pub fn start(
        cache_dir: Option<PathBuf>,
        fetchers: Box<dyn Fn() -> Box<dyn TileFetch> + Send>,
        repaint: Box<dyn Fn() + Send + Sync>,
    ) -> TileEngine {
        TileEngine::start_with_clock(cache_dir, fetchers, repaint, Arc::new(unix_now))
    }

    fn start_with_clock(
        cache_dir: Option<PathBuf>,
        fetchers: Box<dyn Fn() -> Box<dyn TileFetch> + Send>,
        repaint: Box<dyn Fn() + Send + Sync>,
        clock: Clock,
    ) -> TileEngine {
        TileEngine::start_with_clocks(cache_dir, fetchers, repaint, clock, Arc::new(Instant::now))
    }

    pub(crate) fn start_with_clocks(
        cache_dir: Option<PathBuf>,
        fetchers: Box<dyn Fn() -> Box<dyn TileFetch> + Send>,
        repaint: Box<dyn Fn() + Send + Sync>,
        clock: Clock,
        mono: Mono,
    ) -> TileEngine {
        let (to_core, inbox) = mpsc::channel();
        let (outbox, from_core) = mpsc::channel();
        let net_tx = to_core.clone();
        let core = thread::Builder::new()
            .name("gc-tiles".to_owned())
            .spawn(move || {
                run_core(
                    cache_dir,
                    fetchers,
                    repaint,
                    (clock, mono),
                    inbox,
                    net_tx,
                    outbox,
                )
            })
            .ok();
        TileEngine {
            to_core,
            from_core,
            dead: core.is_none(),
            core,
            textures: HashMap::new(),
            pending: VecDeque::new(),
            frame_no: 0,
            status: Status::new(),
            status_seen: false,
            last_sent: None,
            probe: None,
        }
    }

    /// La chiave ArcGIS, col numero `seq` che il motore rimanda nello stato
    /// (`key_seq`). La prima dopo `start` (quella salvata) lascia la cartella
    /// `esri`; `None`, o una chiave diversa da quella di adesso, svuota la cartella
    /// `esri` e toglie le texture Satellite, e le risposte partite con la chiave di
    /// prima si buttano.
    pub fn set_key(&self, key: Option<Secret>, seq: u64) {
        let _ = self.to_core.send(Input::SetKey(key, seq));
    }

    /// La tessera `t` della vista si chiede anche all'altro servizio (Esri se la vista
    /// è di Strade, Strade se è di Satellite), quando la mappa deve sapere se torna a
    /// rispondere: mostra Strade perché Esri non risponde, o resta su Satellite perché
    /// nemmeno Strade risponde. Parte solo quando la coda lo permette (con l'attesa del
    /// servizio finita, una sola per volta, mai per Esri con la chiave rifiutata né
    /// senza chiave), e la prima risposta la chiude. `None` la toglie; chi mostra
    /// Strade per scelta non la dà mai, e l'altro servizio non si chiede da solo. Vale
    /// per i `frame` che seguono.
    pub fn probe_other(&mut self, t: Option<TileId>) {
        self.probe = t;
    }

    /// Mai bloccante: dice che cosa è visibile, raccoglie le tessere pronte, carica
    /// al più 4 texture.
    pub fn frame(&mut self, ctx: &egui::Context, layer: Layer, visible: &[TileId]) {
        self.frame_no += 1;
        self.collect();
        self.send_view(layer, visible);
        let shown: HashSet<TileId> = visible.iter().copied().collect();
        self.upload(ctx, layer, &shown);
        for t in visible {
            if let Some(slot) = self.textures.get_mut(&(layer, *t)) {
                slot.used = self.frame_no;
            }
        }
        self.bound_memory(layer, &shown);
    }

    /// Vero con immagini arrivate e non ancora caricate in una texture (al più 4 per
    /// quadro): chi disegna chiede un altro quadro, perché nessuno lo sveglierà.
    pub fn has_pending(&self) -> bool {
        !self.pending.is_empty()
    }

    pub fn texture(&self, layer: Layer, t: TileId) -> Option<&TextureHandle> {
        self.textures.get(&(layer, t)).map(|s| &s.handle)
    }

    pub fn state(&self, layer: Layer) -> HostState {
        if self.dead {
            return HostState::Offline;
        }
        match layer {
            Layer::Streets => self.status.streets,
            Layer::Satellite => self.status.satellite,
        }
    }

    /// Vero senza una chiave ArcGIS: l'interfaccia lo dice al posto delle tessere.
    pub fn key_missing(&self) -> bool {
        !self.dead && self.status.key_missing
    }

    pub fn disk_writable(&self) -> bool {
        !self.dead && self.status.disk_writable
    }

    /// Vero quando lo stato di «gc-tiles» è arrivato almeno una volta (o il thread
    /// non c'è più): prima, `disk_writable` non dice ancora niente, e la mappa non
    /// scrive che la cache non si scrive.
    pub fn status_known(&self) -> bool {
        self.dead || self.status_seen
    }

    /// L'ultima misura fatta dal thread.
    pub fn disk_bytes(&self) -> Option<u64> {
        self.status.disk_bytes
    }

    /// La validità dichiarata dell'ultima tessera arrivata da `layer`; `None` prima
    /// della prima (e, per Satellite, dopo un cambio della chiave).
    pub fn declared_fresh(&self, layer: Layer) -> Option<Declared> {
        match layer {
            Layer::Streets => self.status.fresh_streets,
            Layer::Satellite => self.status.fresh_satellite,
        }
    }

    /// Il numero dell'ultimo `set_key` che il thread ha ricevuto; `None` prima del
    /// primo. Lo stato di Satellite è della chiave numero `n` solo se vale `Some(n)`.
    pub fn key_seq(&self) -> Option<u64> {
        self.status.key_seq
    }

    /// Esri ha mandato almeno un'immagine con la chiave di adesso.
    pub fn satellite_ok(&self) -> bool {
        self.status.satellite_ok
    }

    /// OpenStreetMap ha mandato almeno un'immagine in questa sessione: la mappa sa che
    /// Strade ha qualcosa da dare (`MapState::resolve`).
    pub fn streets_ok(&self) -> bool {
        self.status.streets_ok
    }

    /// Lo fa il thread.
    pub fn clear_disk(&self) {
        let _ = self.to_core.send(Input::ClearDisk);
    }

    /// Per le prove: ferma «gc-tiles» e aspetta che esca. Quello che aveva mandato
    /// resta da raccogliere, e il suo canale chiuso si vede solo alla raccolta.
    #[cfg(test)]
    pub(crate) fn stop_core(&mut self) {
        let _ = self.to_core.send(Input::Shutdown);
        if let Some(core) = self.core.take() {
            let _ = core.join();
        }
    }

    /// Raccoglie quello che «gc-tiles» ha mandato senza dare una vista e dice quante
    /// immagini aspettano la texture: la mappa lo fa a inizio quadro, per leggere lo
    /// stato del servizio dopo averlo raccolto; le prove, quando la pagina non si
    /// disegna.
    pub(crate) fn collect_without_frame(&mut self) -> usize {
        self.collect();
        self.pending.len()
    }

    /// Raccoglie quello che «gc-tiles» ha mandato.
    fn collect(&mut self) {
        loop {
            match self.from_core.try_recv() {
                Ok(Output::Ready(layer, t, image)) => {
                    self.pending.retain(|(l, p, _)| (*l, *p) != (layer, t));
                    self.pending.push_back((layer, t, image));
                }
                Ok(Output::Expired(layer, t)) => {
                    self.textures.remove(&(layer, t));
                    self.pending.retain(|(l, p, _)| (*l, *p) != (layer, t));
                }
                Ok(Output::SatelliteCleared) => {
                    self.textures.retain(|(l, _), _| *l != Layer::Satellite);
                    self.pending.retain(|(l, _, _)| *l != Layer::Satellite);
                }
                Ok(Output::Status(s)) => {
                    self.status = s;
                    self.status_seen = true;
                }
                Err(TryRecvError::Empty) => break,
                Err(TryRecvError::Disconnected) => {
                    self.dead = true;
                    break;
                }
            }
        }
    }

    /// Manda la vista quando cambia, e comunque ogni `FRAME_RESEND`.
    fn send_view(&mut self, layer: Layer, visible: &[TileId]) {
        let now = Instant::now();
        let probe = self.probe;
        let same = self.last_sent.as_ref().is_some_and(|(l, v, p, at)| {
            *l == layer
                && v.as_slice() == visible
                && *p == probe
                && now.saturating_duration_since(*at) < FRAME_RESEND
        });
        if same {
            return;
        }
        let sent = self.to_core.send(Input::Frame {
            layer,
            visible: visible.to_vec(),
            probe,
        });
        if sent.is_err() {
            self.dead = true;
        }
        self.last_sent = Some((layer, visible.to_vec(), probe, now));
    }

    /// Carica al più `UPLOADS_PER_FRAME` immagini, prima quelle visibili.
    fn upload(&mut self, ctx: &egui::Context, layer: Layer, shown: &HashSet<TileId>) {
        for _ in 0..UPLOADS_PER_FRAME {
            let pos = self
                .pending
                .iter()
                .position(|(l, t, _)| *l == layer && shown.contains(t))
                .or_else(|| (!self.pending.is_empty()).then_some(0));
            let Some((l, t, image)) = pos.and_then(|p| self.pending.remove(p)) else {
                break;
            };
            let name = format!("tessera-{}-{}-{}-{}", provider(l).folder, t.z, t.x, t.y);
            let handle = ctx.load_texture(name, image, TextureOptions::LINEAR);
            self.textures.insert(
                (l, t),
                Slot {
                    handle,
                    used: self.frame_no,
                },
            );
        }
    }

    /// Al più `TEXTURES_MAX` texture: esce la meno usata di recente, mai una
    /// visibile in questo quadro. Lo stesso tetto per le immagini in attesa.
    fn bound_memory(&mut self, layer: Layer, shown: &HashSet<TileId>) {
        let visible = |l: Layer, t: &TileId| l == layer && shown.contains(t);
        while self.textures.len() > TEXTURES_MAX {
            let oldest = self
                .textures
                .iter()
                .filter(|((l, t), _)| !visible(*l, t))
                .min_by_key(|(_, slot)| slot.used)
                .map(|(k, _)| *k);
            let Some(k) = oldest else {
                break;
            };
            self.textures.remove(&k);
            let _ = self.to_core.send(Input::Evicted(k.0, k.1));
        }
        while self.pending.len() > TEXTURES_MAX {
            let Some(pos) = self.pending.iter().position(|(l, t, _)| !visible(*l, t)) else {
                break;
            };
            if let Some((l, t, _)) = self.pending.remove(pos) {
                let _ = self.to_core.send(Input::Evicted(l, t));
            }
        }
    }
}

impl Drop for TileEngine {
    /// Aspetta solo «gc-tiles», che finisce subito: i thread di rete non si
    /// aspettano (vedi `run_core`).
    fn drop(&mut self) {
        let _ = self.to_core.send(Input::Shutdown);
        if let Some(core) = self.core.take() {
            let _ = core.join();
        }
    }
}

/// I secondi dell'epoca Unix adesso; `None` se l'orologio è prima del 1970.
fn unix_now() -> Option<u64> {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .ok()
        .map(|d| d.as_secs())
}

/// Le intestazioni di cache di una risposta.
fn headers(resp: &TileResponse) -> CacheHeaders<'_> {
    CacheHeaders {
        cache_control: resp.cache_control.as_deref(),
        age: resp.age.as_deref(),
        etag: resp.etag.as_deref(),
        expires: resp.expires.as_deref(),
        date: resp.date.as_deref(),
    }
}

/// Un errore della richiesta come esito per la coda.
fn outcome_of_error(layer: Layer, e: FetchError) -> Outcome {
    match e {
        FetchError::Network => Outcome::Network,
        // Mai 304: un reindirizzamento ferma il servizio (`Busy`), mai un ciclo.
        FetchError::Redirect(status) => outcome_of_status(layer, status, false),
        FetchError::TooLarge => Outcome::Invalid,
    }
}

/// Fin quando si mostra una copia appena confermata dal servizio: la fine della
/// sua freschezza, ma non prima di `REVALIDATE_MIN_S` da adesso.
fn confirmed_until(meta: &CacheMeta, now_s: u64) -> u64 {
    meta.stored_s
        .saturating_add(meta.fresh_s)
        .max(now_s.saturating_add(REVALIDATE_MIN_S))
}

/// Vero se la risposta dice di essere JSON (la forma degli errori Esri).
fn is_json(resp: &TileResponse) -> bool {
    resp.content_type.as_deref().is_some_and(|c| {
        c.trim_start()
            .to_ascii_lowercase()
            .starts_with("application/json")
    })
}

/// Vero se la risposta dice di essere un'immagine.
fn is_image(resp: &TileResponse) -> bool {
    resp.content_type
        .as_deref()
        .is_some_and(|c| c.trim_start().to_ascii_lowercase().starts_with("image/"))
}

/// Un thread di rete: fa le richieste che riceve e decodifica le immagini.
fn run_net(
    worker: usize,
    mut fetch: Box<dyn TileFetch>,
    clock: Clock,
    jobs: Receiver<Job>,
    done: Sender<Input>,
) {
    for job in jobs {
        let Job {
            layer,
            t,
            key_gen,
            req,
        } = job;
        // Subito prima della richiesta: il viaggio conta come età.
        let now_s = clock();
        let result = catch_unwind(AssertUnwindSafe(|| {
            fetch.get(&req).map(|resp| {
                let image = (resp.status == 200 && is_image(&resp))
                    .then(|| decode(layer, &resp.body))
                    .flatten();
                Fetched { resp, image }
            })
        }))
        .unwrap_or(Err(FetchError::Network));
        drop(req);
        let sent = done.send(Input::Net(Box::new(Done {
            worker,
            layer,
            t,
            key_gen,
            now_s,
            result,
        })));
        if sent.is_err() {
            break;
        }
    }
}

/// Il thread «gc-tiles».
fn run_core(
    cache_dir: Option<PathBuf>,
    fetchers: Box<dyn Fn() -> Box<dyn TileFetch> + Send>,
    repaint: Box<dyn Fn() + Send + Sync>,
    (clock, mono): (Clock, Mono),
    inbox: Receiver<Input>,
    net_tx: Sender<Input>,
    outbox: Sender<Output>,
) {
    let mut jobs = Vec::new();
    for worker in 0..MAX_IN_FLIGHT {
        let (job_tx, job_rx) = mpsc::channel();
        let fetch = fetchers();
        let done = net_tx.clone();
        let net_clock = Arc::clone(&clock);
        let spawned = thread::Builder::new()
            .name("gc-tiles-net".to_owned())
            .spawn(move || run_net(worker, fetch, net_clock, job_rx, done));
        // Il `JoinHandle` si lascia cadere: il thread resta staccato (vedi sotto).
        if spawned.is_ok() {
            jobs.push(Some(job_tx));
        }
    }
    drop(net_tx);
    let mut core = Core::new(cache_dir, jobs, outbox, repaint, clock, mono);
    core.publish();
    loop {
        let first = match inbox.recv_timeout(TICK) {
            Ok(input) => Some(input),
            Err(RecvTimeoutError::Timeout) => None,
            Err(RecvTimeoutError::Disconnected) => break,
        };
        let mut stop = false;
        for input in first
            .into_iter()
            .chain(std::iter::from_fn(|| inbox.try_recv().ok()))
        {
            if matches!(input, Input::Shutdown) {
                stop = true;
                break;
            }
            core.handle(input);
        }
        if stop {
            break;
        }
        core.tick();
    }
    // I thread di rete non si aspettano: uno può essere fermo in WinHTTP fino a
    // `REQUEST_MAX` (30 s), e l'uscita dall'applicazione non deve aspettarlo.
    // Staccati non possono fare danni: possiedono solo il loro `TileFetch`, la loro
    // coda dei lavori e un `Sender` verso `inbox`. Il disco, le tessere e lo stato
    // stanno tutti in `core`, che se ne va qui; con `core` cadono le code dei
    // lavori e, al ritorno da qui, `inbox`. Il thread di rete finisce la richiesta
    // in corso, il suo `done.send` non riesce (nessuno riceve più) ed esce senza
    // scrivere niente; uno fermo fra due lavori esce subito, perché la sua coda è
    // chiusa.
    drop(core);
}

/// Lo stato di «gc-tiles».
struct Core {
    sched: Scheduler,
    disk: Option<Disk>,
    /// La chiave di adesso; `key_set` è falso finché `set_key` non è mai arrivato.
    key: Option<Secret>,
    key_set: bool,
    key_gen: u64,
    view: Option<(Layer, Vec<TileId>)>,
    /// La tessera di prova per l'altro servizio dell'ultima vista.
    probe: Option<TileId>,
    last_frame: Option<Instant>,
    /// Le tessere già mandate all'interfaccia e non ancora uscite dalla memoria.
    in_memory: HashMap<(Layer, TileId), Shown>,
    /// Le copie su disco scadute: la richiesta porta il loro `ETag`.
    stale: HashMap<(Layer, TileId), CacheMeta>,
    /// Le tessere già cercate sul disco in questa vista.
    checked: HashSet<(Layer, TileId)>,
    /// Le code dei thread di rete; `busy` dice chi ha una richiesta.
    jobs: Vec<Option<Sender<Job>>>,
    busy: Vec<bool>,
    outbox: Sender<Output>,
    repaint: Box<dyn Fn() + Send + Sync>,
    clock: Clock,
    mono: Mono,
    sent: Option<Status>,
    fresh_streets: Option<Declared>,
    fresh_satellite: Option<Declared>,
    key_seq: Option<u64>,
    satellite_ok: bool,
    /// OpenStreetMap ha mandato almeno un'immagine in questa sessione.
    streets_ok: bool,
}

impl Core {
    fn new(
        cache_dir: Option<PathBuf>,
        jobs: Vec<Option<Sender<Job>>>,
        outbox: Sender<Output>,
        repaint: Box<dyn Fn() + Send + Sync>,
        clock: Clock,
        mono: Mono,
    ) -> Core {
        let mut disk = cache_dir.map(Disk::open);
        if let Some(d) = disk.as_mut() {
            d.prune();
        }
        let busy = vec![false; jobs.len()];
        Core {
            sched: Scheduler::new(),
            disk,
            key: None,
            key_set: false,
            key_gen: 0,
            view: None,
            probe: None,
            last_frame: None,
            in_memory: HashMap::new(),
            stale: HashMap::new(),
            checked: HashSet::new(),
            jobs,
            busy,
            outbox,
            repaint,
            clock,
            mono,
            sent: None,
            fresh_streets: None,
            fresh_satellite: None,
            key_seq: None,
            satellite_ok: false,
            streets_ok: false,
        }
    }

    fn handle(&mut self, input: Input) {
        match input {
            Input::Frame {
                layer,
                visible,
                probe,
            } => {
                self.last_frame = Some((self.mono)());
                self.view = Some((layer, visible));
                self.probe = probe;
                self.look_on_disk();
                self.want();
            }
            Input::Evicted(layer, t) => {
                // L'interfaccia l'ha tolta: si cerca di nuovo se torna visibile.
                self.in_memory.remove(&(layer, t));
                self.checked.remove(&(layer, t));
            }
            Input::SetKey(key, seq) => self.set_key(key, seq),
            Input::ClearDisk => {
                if let Some(d) = self.disk.as_mut() {
                    d.clear(Layer::Streets);
                    d.clear(Layer::Satellite);
                }
                self.stale.clear();
                self.checked.clear();
            }
            Input::Net(done) => self.finish(*done),
            Input::Shutdown => {}
        }
    }

    /// Toglie le copie scadute, fa partire quello che la coda permette e manda lo
    /// stato se è cambiato.
    fn tick(&mut self) {
        self.expire();
        let now = (self.mono)();
        let idle = self
            .last_frame
            .is_some_and(|at| now.saturating_duration_since(at) >= FRAME_TIMEOUT);
        if idle {
            // La mappa non si disegna: niente più richieste.
            if let Some((layer, _)) = self.view.take() {
                self.sched.want(layer, &[], &|_| true);
            }
            self.probe = None;
            self.sched.want_probe(None);
            self.last_frame = None;
        }
        while let Some(worker) = self.busy.iter().position(|b| !*b) {
            let Some((layer, t)) = self.sched.next((self.mono)()) else {
                break;
            };
            self.dispatch(worker, layer, t);
        }
        self.publish();
    }

    /// Le copie in memoria arrivate alla loro fine si richiedono (dal disco, ormai
    /// scadute, con il loro `ETag`) e restano a schermo fino a `REVALIDATE_WAIT_S`:
    /// poi, o subito se l'orologio è in errore o è tornato prima dell'inizio, escono
    /// (`Output::Expired`).
    fn expire(&mut self) {
        let now_s = (self.clock)();
        let mut gone: Vec<(Layer, TileId)> = Vec::new();
        let mut renew: Vec<(Layer, TileId)> = Vec::new();
        for (k, shown) in &mut self.in_memory {
            let Some((start, end)) = shown.span else {
                continue;
            };
            match now_s {
                Some(n) if n >= start && n < end => {}
                Some(n) if n >= end && !shown.revalidating => {
                    shown.span = Some((n, n.saturating_add(REVALIDATE_WAIT_S)));
                    shown.revalidating = true;
                    renew.push(*k);
                }
                _ => gone.push(*k),
            }
        }
        if gone.is_empty() && renew.is_empty() {
            return;
        }
        for k in renew {
            self.checked.remove(&k);
        }
        for (layer, t) in gone {
            self.drop_shown(layer, t);
        }
        (self.repaint)();
        self.look_on_disk();
        self.want();
    }

    /// La copia esce dallo schermo: la tessera si cerca da capo.
    fn drop_shown(&mut self, layer: Layer, t: TileId) {
        self.in_memory.remove(&(layer, t));
        self.checked.remove(&(layer, t));
        let _ = self.outbox.send(Output::Expired(layer, t));
    }

    /// La vista per la coda: Satellite senza chiave non chiede niente.
    fn want(&mut self) {
        let Some((layer, visible)) = self.view.as_ref() else {
            return;
        };
        let layer = *layer;
        let asked: &[TileId] = if layer == Layer::Satellite && self.key.is_none() {
            &[]
        } else {
            visible
        };
        let in_memory = &self.in_memory;
        self.sched.want(layer, asked, &|t| {
            in_memory.get(&(layer, t)).is_some_and(|s| !s.revalidating)
        });
        // La prova va all'altro servizio; a Esri solo con una chiave.
        let other = match layer {
            Layer::Streets => Layer::Satellite,
            Layer::Satellite => Layer::Streets,
        };
        let probe = self
            .probe
            .filter(|_| other == Layer::Streets || self.key.is_some());
        self.sched.want_probe(probe.map(|t| (other, t)));
    }

    /// Le tessere visibili che non sono in memoria si cercano sul disco una volta:
    /// fresche si decodificano, scadute si ricordano per la richiesta condizionale.
    /// Senza chiave, niente Satellite: una copia sul disco non si mostra.
    fn look_on_disk(&mut self) {
        let Some((layer, visible)) = self.view.clone() else {
            return;
        };
        if layer == Layer::Satellite && self.key.is_none() {
            return;
        }
        let (Some(now_s), Some(_)) = ((self.clock)(), self.disk.as_ref()) else {
            return;
        };
        if self.checked.len() > KNOWN_MAX {
            self.checked.clear();
            self.stale.clear();
        }
        for t in visible {
            let k = (layer, t);
            if self.in_memory.get(&k).is_some_and(|s| !s.revalidating) || !self.checked.insert(k) {
                continue;
            }
            let Some(disk) = self.disk.as_mut() else {
                return;
            };
            let Some(meta) = disk.lookup(layer, t) else {
                continue;
            };
            if meta.is_fresh(now_s) {
                let span = (meta.stored_s, meta.stored_s.saturating_add(meta.fresh_s));
                if !self.show_from_disk(layer, t, Some(span)) {
                    self.checked.remove(&k);
                }
            } else {
                self.stale.insert(k, meta);
            }
        }
    }

    /// Decodifica la copia su disco e la manda all'interfaccia, da mostrare fino a
    /// `span`; falso (e la copia se ne va) se non si legge.
    fn show_from_disk(&mut self, layer: Layer, t: TileId, span: Option<(u64, u64)>) -> bool {
        let Some(disk) = self.disk.as_mut() else {
            return false;
        };
        match disk.read_image(layer, t).and_then(|b| decode(layer, &b)) {
            Some(image) => {
                self.deliver(layer, t, image, span);
                true
            }
            None => {
                disk.remove(layer, t);
                self.stale.remove(&(layer, t));
                false
            }
        }
    }

    fn deliver(&mut self, layer: Layer, t: TileId, image: ColorImage, span: Option<(u64, u64)>) {
        let shown = Shown {
            span,
            revalidating: false,
        };
        self.in_memory.insert((layer, t), shown);
        let _ = self.outbox.send(Output::Ready(layer, t, image));
        (self.repaint)();
    }

    fn dispatch(&mut self, worker: usize, layer: Layer, t: TileId) {
        let token = match layer {
            Layer::Satellite => self.key.as_ref().map(Secret::duplicate),
            Layer::Streets => None,
        };
        let req = TileRequest {
            host: provider(layer).host,
            path: tile_path(layer, t),
            token,
            if_none_match: self.stale.get(&(layer, t)).and_then(|m| m.etag.clone()),
        };
        let job = Job {
            layer,
            t,
            key_gen: self.key_gen,
            req,
        };
        let sent = self
            .jobs
            .get(worker)
            .and_then(Option::as_ref)
            .is_some_and(|tx| tx.send(job).is_ok());
        if let Some(b) = self.busy.get_mut(worker) {
            *b = sent;
        }
        if !sent {
            // Il thread di rete non c'è più: la sua coda si chiude e la richiesta
            // conta come rete mancata.
            if let Some(slot) = self.jobs.get_mut(worker) {
                *slot = None;
            }
            if let Some(b) = self.busy.get_mut(worker) {
                *b = true;
            }
            self.sched.done(layer, t, Outcome::Network, (self.mono)());
        }
    }

    fn finish(&mut self, done: Done) {
        if let Some(b) = self.busy.get_mut(done.worker) {
            *b = false;
        }
        let Done {
            layer,
            t,
            key_gen,
            now_s,
            result,
            ..
        } = done;
        let outcome = if layer == Layer::Satellite && key_gen != self.key_gen {
            // Una risposta per la chiave di prima: si butta.
            match result {
                Err(FetchError::Network) => Outcome::Network,
                _ => Outcome::NotModified,
            }
        } else {
            match result {
                Err(e) => self.failed(layer, t, e, now_s),
                Ok(f) if f.resp.status == 304 => self.not_modified(layer, t, &f.resp, now_s),
                Ok(f) => self.arrived(layer, t, f, now_s),
            }
        };
        if let Some(disk) = self.disk.as_mut() {
            if disk.prune_due() {
                disk.prune();
            }
        }
        // Una risposta che non l'ha sostituita né confermata toglie la copia che
        // aspettava la rivalidazione (un 304 che non la conferma la lascia: si
        // richiede senza condizioni, entro lo stesso limite).
        let waiting = self
            .in_memory
            .get(&(layer, t))
            .is_some_and(|s| s.revalidating);
        if waiting && !matches!(outcome, Outcome::Ok | Outcome::NotModified) {
            self.drop_shown(layer, t);
        }
        self.sched.done(layer, t, outcome, (self.mono)());
        self.want();
    }

    /// Nessuna risposta da usare. Con la rete mancata la copia scaduta si mostra
    /// solo dentro `stale-if-error`, e oltre si cancella.
    fn failed(&mut self, layer: Layer, t: TileId, e: FetchError, now_s: Option<u64>) -> Outcome {
        let outcome = outcome_of_error(layer, e);
        let Some(meta) = self.stale.get(&(layer, t)) else {
            return outcome;
        };
        let usable = now_s.is_some_and(|n| meta.usable_on_error(n));
        // Mostrata solo fino alla fine della finestra; poi esce e si richiede.
        let window = (
            meta.stored_s,
            meta.stored_s
                .saturating_add(meta.fresh_s)
                .saturating_add(meta.stale_if_error_s),
        );
        if !usable {
            self.forget(layer, t);
        } else if outcome == Outcome::Network {
            self.show_from_disk(layer, t, Some(window));
        }
        outcome
    }

    /// Un 304: il foglietto si rinnova con `CacheMeta::revalidated`. `None` → file
    /// e foglietto tolti; se il 304 conferma proprio la copia (stesso `ETag`) la
    /// tessera resta in memoria, altrimenti si richiede senza condizioni.
    fn not_modified(
        &mut self,
        layer: Layer,
        t: TileId,
        resp: &TileResponse,
        now_s: Option<u64>,
    ) -> Outcome {
        let (Some(meta), Some(now_s)) = (self.stale.get(&(layer, t)).cloned(), now_s) else {
            // Un 304 a una richiesta senza condizioni.
            return Outcome::Invalid;
        };
        let h = headers(resp);
        match meta.revalidated(layer, &h, now_s) {
            Some(renewed) => {
                self.set_fresh(layer, Some(Declared::Seconds(renewed.fresh_s)));
                if !self.show_from_disk(layer, t, Some((now_s, confirmed_until(&renewed, now_s)))) {
                    return Outcome::Invalid;
                }
                self.stale.remove(&(layer, t));
                if let Some(disk) = self.disk.as_mut() {
                    disk.store_meta(layer, t, &renewed);
                }
            }
            None => {
                // Confermata ma da non tenere (come un 200 con `no-store`): si
                // mostra finché esce dalla vista, e il disco la perde.
                let confirmed = resp.etag.as_deref().map(str::trim) == meta.etag.as_deref();
                if confirmed {
                    self.show_from_disk(layer, t, None);
                }
                self.forget(layer, t);
            }
        }
        Outcome::NotModified
    }

    /// Una risposta con un corpo.
    fn arrived(&mut self, layer: Layer, t: TileId, f: Fetched, now_s: Option<u64>) -> Outcome {
        let Fetched { resp, image } = f;
        if resp.status != 200 || !is_image(&resp) {
            self.forget_if_past(layer, t, now_s);
            // Un 200 che non è un'immagine rifiuta la chiave (`outcome_of_status`)
            // solo nella forma degli errori Esri, il JSON: una pagina di un portale
            // captive è solo una risposta non valida.
            if resp.status == 200 && !is_json(&resp) {
                return Outcome::Invalid;
            }
            return outcome_of_status(layer, resp.status, false);
        }
        let Some(image) = image else {
            self.forget_if_past(layer, t, now_s);
            return Outcome::Invalid;
        };
        let meta = now_s.and_then(|n| cache_meta(layer, &headers(&resp), n));
        // Con l'orologio fermo non si sa se la tessera si poteva conservare: resta
        // non nota.
        let declared = now_s.map(|_| {
            meta.as_ref()
                .map_or(Declared::NotStorable, |m| Declared::Seconds(m.fresh_s))
        });
        self.set_fresh(layer, declared);
        if layer == Layer::Satellite {
            // `finish` ha già buttato le risposte della chiave di prima.
            self.satellite_ok = true;
        } else {
            self.streets_ok = true;
        }
        self.stale.remove(&(layer, t));
        if let Some(disk) = self.disk.as_mut() {
            match &meta {
                Some(m) => {
                    disk.store(layer, t, &resp.body, m);
                }
                // Niente disco: anche una copia di prima se ne va.
                None => disk.remove(layer, t),
            }
        }
        let span = meta
            .as_ref()
            .zip(now_s)
            .map(|(m, n)| (n, confirmed_until(m, n)));
        self.deliver(layer, t, image, span);
        Outcome::Ok
    }

    /// Toglie dal disco una copia scaduta oltre il tempo concesso.
    fn forget_if_past(&mut self, layer: Layer, t: TileId, now_s: Option<u64>) {
        let past = self
            .stale
            .get(&(layer, t))
            .is_some_and(|m| now_s.is_none_or(|n| !m.usable_on_error(n)));
        if past {
            self.forget(layer, t);
        }
    }

    /// File e foglietto tolti; la prossima volta la tessera si cerca da capo.
    fn forget(&mut self, layer: Layer, t: TileId) {
        if let Some(disk) = self.disk.as_mut() {
            disk.remove(layer, t);
        }
        self.stale.remove(&(layer, t));
        self.checked.remove(&(layer, t));
    }

    fn set_fresh(&mut self, layer: Layer, fresh: Option<Declared>) {
        match layer {
            Layer::Streets => self.fresh_streets = fresh,
            Layer::Satellite => self.fresh_satellite = fresh,
        }
    }

    /// La prima chiave data non svuota niente (è quella della sessione di prima);
    /// toglierla, o darne una diversa, svuota la cache Esri e le texture Satellite.
    fn set_key(&mut self, key: Option<Secret>, seq: u64) {
        let changed = match (&self.key, &key) {
            (_, None) => true,
            (None, Some(_)) => self.key_set,
            (Some(old), Some(new)) => old.expose() != new.expose(),
        };
        self.key_set = true;
        self.key_seq = Some(seq);
        self.key = key;
        if changed {
            self.key_gen = self.key_gen.wrapping_add(1);
            if let Some(disk) = self.disk.as_mut() {
                disk.clear(Layer::Satellite);
            }
            self.in_memory.retain(|(l, _), _| *l != Layer::Satellite);
            self.stale.retain(|(l, _), _| *l != Layer::Satellite);
            self.checked.retain(|(l, _)| *l != Layer::Satellite);
            self.fresh_satellite = None;
            self.satellite_ok = false;
            self.sched.key_changed();
            let _ = self.outbox.send(Output::SatelliteCleared);
            (self.repaint)();
        }
        // Anche la prima chiave, che non svuota niente: Satellite ora può mostrare
        // il disco e chiedere.
        self.look_on_disk();
        self.want();
    }

    /// Manda lo stato all'interfaccia se è cambiato.
    fn publish(&mut self) {
        let now = (self.mono)();
        let status = Status {
            streets: self.sched.state(Layer::Streets, now),
            satellite: self.sched.state(Layer::Satellite, now),
            key_missing: self.key.is_none(),
            disk_writable: self.disk.as_ref().is_some_and(Disk::writable),
            disk_bytes: self.disk.as_ref().map(Disk::bytes),
            fresh_streets: self.fresh_streets,
            fresh_satellite: self.fresh_satellite,
            key_seq: self.key_seq,
            satellite_ok: self.satellite_ok,
            streets_ok: self.streets_ok,
        };
        if self.sent.as_ref() != Some(&status) {
            let _ = self.outbox.send(Output::Status(status.clone()));
            self.sent = Some(status);
            (self.repaint)();
        }
    }
}

#[cfg(test)]
pub(super) mod tests {
    use super::*;
    use crate::tiles::decode::tests::{jpeg, png};
    use std::path::Path;
    use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
    use std::sync::{Arc, Condvar, Mutex};

    /// Una cartella temporanea propria della prova, tolta alla fine.
    pub(crate) struct TempDir(PathBuf);

    impl TempDir {
        pub(crate) fn new(name: &str) -> TempDir {
            static N: AtomicU64 = AtomicU64::new(0);
            let n = N.fetch_add(1, Ordering::Relaxed);
            let dir = std::env::temp_dir().join(format!(
                "gc-tessere-prova-{name}-{}-{n}",
                std::process::id()
            ));
            let _ = std::fs::remove_dir_all(&dir);
            assert!(
                std::fs::create_dir_all(&dir).is_ok(),
                "cartella della prova"
            );
            TempDir(dir)
        }

        pub(crate) fn path(&self) -> &Path {
            &self.0
        }
    }

    impl Drop for TempDir {
        fn drop(&mut self) {
            let _ = std::fs::remove_dir_all(&self.0);
        }
    }

    /// Una richiesta vista dal finto.
    #[derive(Debug, Clone)]
    struct Seen {
        path: String,
        if_none_match: Option<String>,
        had_token: bool,
        /// I secondi Unix all'ingresso in `get`.
        entry_s: u64,
        visible_at_start: Vec<String>,
    }

    type Reply = dyn Fn(&TileRequest) -> Result<TileResponse, FetchError> + Send + Sync;

    /// Lo stato del finto, condiviso fra i suoi due esemplari e la prova.
    #[derive(Clone)]
    struct Shared {
        log: Arc<Mutex<Vec<Seen>>>,
        reply: Arc<Reply>,
        /// I percorsi della vista data per ultima, per `only_visible_tiles_are_fetched`.
        view: Arc<Mutex<Vec<String>>>,
    }

    impl Shared {
        fn new(
            reply: impl Fn(&TileRequest) -> Result<TileResponse, FetchError> + Send + Sync + 'static,
        ) -> Shared {
            Shared {
                log: Arc::new(Mutex::new(Vec::new())),
                reply: Arc::new(reply),
                view: Arc::new(Mutex::new(Vec::new())),
            }
        }

        fn seen(&self) -> Vec<Seen> {
            self.log.lock().map(|l| l.clone()).unwrap_or_default()
        }
    }

    struct Fake(Shared);

    impl TileFetch for Fake {
        fn get(&mut self, req: &TileRequest) -> Result<TileResponse, FetchError> {
            let visible_at_start = self.0.view.lock().map(|v| v.clone()).unwrap_or_default();
            if let Ok(mut log) = self.0.log.lock() {
                log.push(Seen {
                    path: req.path.clone(),
                    if_none_match: req.if_none_match.clone(),
                    had_token: req.token.is_some(),
                    entry_s: unix_now().unwrap_or(0),
                    visible_at_start,
                });
            }
            (self.0.reply)(req)
        }
    }

    fn start(dir: Option<&Path>, shared: &Shared) -> TileEngine {
        let s = shared.clone();
        TileEngine::start(
            dir.map(Path::to_path_buf),
            Box::new(move || Box::new(Fake(s.clone())) as Box<dyn TileFetch>),
            Box::new(|| {}),
        )
    }

    /// Un'ora finta per le prove del tempo: si sposta solo quando la prova vuole.
    const T0: u64 = 1_700_000_000;

    fn start_clocked(dir: Option<&Path>, shared: &Shared, clock: &Arc<AtomicU64>) -> TileEngine {
        let s = shared.clone();
        let c = Arc::clone(clock);
        TileEngine::start_with_clock(
            dir.map(Path::to_path_buf),
            Box::new(move || Box::new(Fake(s.clone())) as Box<dyn TileFetch>),
            Box::new(|| {}),
            Arc::new(move || Some(c.load(Ordering::SeqCst))),
        )
    }

    fn fresh_at(stored_s: u64, fresh_s: u64, stale_if_error_s: u64) -> CacheMeta {
        CacheMeta {
            stored_s,
            fresh_s,
            stale_if_error_s,
            etag: Some("\"v1\"".to_owned()),
        }
    }

    fn tile(i: u32) -> TileId {
        TileId {
            z: 17,
            x: 69_000 + i,
            y: 47_000,
        }
    }

    /// Il colore di una tessera: dipende dalla tessera.
    fn color(t: TileId) -> [u8; 3] {
        [(t.x % 256) as u8, (t.y % 256) as u8, t.z]
    }

    /// La tessera della richiesta, dal percorso di `tile_path`.
    fn tile_of(req: &TileRequest) -> TileId {
        let parts: Vec<u32> = req
            .path
            .rsplit('/')
            .take(3)
            .map(|p| p.trim_end_matches(".png").parse().unwrap_or(0))
            .collect();
        match (req.host, parts.as_slice()) {
            ("tile.openstreetmap.org", [y, x, z]) => TileId {
                z: *z as u8,
                x: *x,
                y: *y,
            },
            (_, [x, y, z]) => TileId {
                z: *z as u8,
                x: *x,
                y: *y,
            },
            _ => TileId { z: 0, x: 0, y: 0 },
        }
    }

    /// Un 200 con l'immagine della tessera e le intestazioni date.
    fn ok_with(req: &TileRequest, cache_control: Option<&str>, etag: Option<&str>) -> TileResponse {
        let t = tile_of(req);
        let osm = req.host == "tile.openstreetmap.org";
        TileResponse {
            status: 200,
            content_type: Some(if osm { "image/png" } else { "image/jpeg" }.to_owned()),
            cache_control: cache_control.map(str::to_owned),
            etag: etag.map(str::to_owned),
            body: if osm {
                png(256, 256, color(t))
            } else {
                jpeg(256, 256, color(t))
            },
            ..TileResponse::default()
        }
    }

    fn not_modified(cache_control: Option<&str>, etag: Option<&str>) -> TileResponse {
        TileResponse {
            status: 304,
            cache_control: cache_control.map(str::to_owned),
            etag: etag.map(str::to_owned),
            ..TileResponse::default()
        }
    }

    use crate::testkit::WAIT_LIMIT;

    /// Chiama `frame` finché `done` è vero, al più per `WAIT_LIMIT`.
    fn pump(
        engine: &mut TileEngine,
        ctx: &egui::Context,
        layer: Layer,
        visible: &[TileId],
        done: impl Fn(&TileEngine) -> bool,
    ) -> bool {
        let end = Instant::now() + WAIT_LIMIT;
        while Instant::now() < end {
            engine.frame(ctx, layer, visible);
            if done(engine) {
                return true;
            }
            thread::sleep(Duration::from_millis(5));
        }
        false
    }

    /// Chiama `frame` per `d`.
    fn keep_drawing(
        engine: &mut TileEngine,
        ctx: &egui::Context,
        layer: Layer,
        visible: &[TileId],
        d: Duration,
    ) {
        let end = Instant::now() + d;
        while Instant::now() < end {
            engine.frame(ctx, layer, visible);
            thread::sleep(Duration::from_millis(5));
        }
    }

    /// Aspetta una condizione senza disegnare, al più `WAIT_LIMIT`.
    fn wait_for(mut done: impl FnMut() -> bool) -> bool {
        let end = Instant::now() + WAIT_LIMIT;
        while Instant::now() < end {
            if done() {
                return true;
            }
            thread::sleep(Duration::from_millis(5));
        }
        false
    }

    fn image_file(dir: &Path, layer: Layer, t: TileId) -> PathBuf {
        dir.join(gc_core::flight::tiles::cache_file(layer, t))
    }

    fn meta_file(dir: &Path, layer: Layer, t: TileId) -> PathBuf {
        let mut s = image_file(dir, layer, t).into_os_string();
        s.push(".meta");
        PathBuf::from(s)
    }

    fn read_meta(dir: &Path, layer: Layer, t: TileId) -> Option<CacheMeta> {
        std::fs::read_to_string(meta_file(dir, layer, t))
            .ok()
            .and_then(|s| CacheMeta::from_line(&s))
    }

    /// Mette su disco una tessera con il suo foglietto, come l'avrebbe scritta il
    /// motore.
    fn put_on_disk(dir: &Path, layer: Layer, t: TileId, meta: &CacheMeta) {
        let image = image_file(dir, layer, t);
        let body = match layer {
            Layer::Streets => png(256, 256, color(t)),
            Layer::Satellite => jpeg(256, 256, color(t)),
        };
        assert!(image
            .parent()
            .is_some_and(|p| std::fs::create_dir_all(p).is_ok()));
        assert!(std::fs::write(&image, body).is_ok());
        assert!(std::fs::write(meta_file(dir, layer, t), meta.to_line()).is_ok());
    }

    fn files_under(dir: &Path) -> Vec<PathBuf> {
        let mut out = Vec::new();
        let mut todo = vec![dir.to_path_buf()];
        while let Some(d) = todo.pop() {
            for e in std::fs::read_dir(&d).into_iter().flatten().flatten() {
                let p = e.path();
                if p.is_dir() {
                    todo.push(p);
                } else {
                    out.push(p);
                }
            }
        }
        out
    }

    fn now_s() -> u64 {
        unix_now().unwrap_or(0)
    }

    #[test]
    fn a_visible_tile_becomes_a_texture() {
        let shared = Shared::new(|req| Ok(ok_with(req, Some("max-age=600"), Some("\"a\""))));
        let mut engine = start(None, &shared);
        let ctx = egui::Context::default();
        let t = tile(0);
        // La tessera esce prima dello stato che porta la freschezza: si aspettano
        // tutte e due.
        assert!(pump(&mut engine, &ctx, Layer::Streets, &[t], |e| e
            .texture(Layer::Streets, t)
            .is_some()
            && e.declared_fresh(Layer::Streets).is_some()));
        assert_eq!(
            engine.texture(Layer::Streets, t).map(|h| h.size()),
            Some([256, 256])
        );
        assert_eq!(
            engine.declared_fresh(Layer::Streets),
            Some(Declared::Seconds(600))
        );
        assert_eq!(engine.state(Layer::Streets), HostState::Ok);
    }

    #[test]
    fn the_ui_thread_never_waits_for_tiles() {
        let (gate_tx, gate_rx) = mpsc::channel::<()>();
        let gate = Arc::new(Mutex::new(gate_rx));
        let shared = Shared::new(move |_| {
            // Non risponde finché la prova non chiude il cancello.
            let _ = gate.lock().map(|g| g.recv());
            Err(FetchError::Network)
        });
        let mut engine = start(None, &shared);
        let ctx = egui::Context::default();
        let view: Vec<TileId> = (0..20).map(tile).collect();
        let started = Instant::now();
        for _ in 0..200 {
            engine.frame(&ctx, Layer::Streets, &view);
        }
        // Un `frame` che aspetta la rete resterebbe fermo sul cancello per sempre: il
        // limite è largo, perché una macchina carica non deve far fallire la prova.
        assert!(
            started.elapsed() < Duration::from_secs(10),
            "{:?}",
            started.elapsed()
        );
        drop(gate_tx);
        drop(engine);
    }

    /// Un cancello nel finto: ogni richiesta si ferma dentro `get` finché la prova
    /// non la lascia andare.
    #[derive(Clone, Default)]
    struct Hold(Arc<(Mutex<Held>, Condvar)>);

    #[derive(Default)]
    struct Held {
        /// Le richieste ferme adesso.
        waiting: usize,
        /// Quante ne possono ancora passare.
        permits: usize,
    }

    impl Hold {
        /// Dentro `get`: aspetta un permesso.
        fn wait(&self) {
            let (lock, cv) = &*self.0;
            let Ok(mut h) = lock.lock() else {
                return;
            };
            h.waiting += 1;
            cv.notify_all();
            while h.permits == 0 {
                h = match cv.wait(h) {
                    Ok(h) => h,
                    Err(_) => return,
                };
            }
            h.permits -= 1;
            h.waiting -= 1;
        }

        /// Lascia andare le richieste ferme adesso, non le prossime.
        fn release(&self) {
            let (lock, cv) = &*self.0;
            if let Ok(mut h) = lock.lock() {
                h.permits = h.waiting;
            }
            cv.notify_all();
        }

        /// Lascia andare tutte, anche le prossime.
        fn open(&self) {
            let (lock, cv) = &*self.0;
            if let Ok(mut h) = lock.lock() {
                h.permits = usize::MAX;
            }
            cv.notify_all();
        }

        /// Vero con `n` richieste ferme e nessun permesso ancora da usare.
        fn holding(&self, n: usize) -> bool {
            self.0
                 .0
                .lock()
                .is_ok_and(|h| h.waiting == n && h.permits == 0)
        }
    }

    #[test]
    fn only_visible_tiles_are_fetched() {
        // La vista del finto deve essere quella in vigore in «gc-tiles» quando la
        // richiesta è partita. Per questo la vista cambia solo con tutti i thread di
        // rete fermi nel finto: «gc-tiles» non ha a chi dare un lavoro finché una
        // risposta non torna, e le risposte tornano dopo la vista nuova, sullo stesso
        // canale. Le tessere rimaste in coda dalla vista di prima non devono partire.
        let hold = Hold::default();
        let h = hold.clone();
        let shared = Shared::new(move |req| {
            h.wait();
            Ok(ok_with(req, Some("no-store"), None))
        });
        let mut engine = start(None, &shared);
        let ctx = egui::Context::default();
        let views: [Vec<TileId>; 3] = [
            (0..6).map(tile).collect(),
            (10..16).map(tile).collect(),
            (20..26).map(tile).collect(),
        ];
        for view in &views {
            let paths: Vec<String> = view.iter().map(|t| tile_path(Layer::Streets, *t)).collect();
            if let Ok(mut v) = shared.view.lock() {
                *v = paths;
            }
            engine.frame(&ctx, Layer::Streets, view);
            hold.release();
            let all_busy = pump(&mut engine, &ctx, Layer::Streets, view, |_| {
                hold.holding(MAX_IN_FLIGHT)
            });
            assert!(all_busy, "i thread di rete non si sono fermati nel finto");
        }
        hold.open();
        drop(engine);
        let seen = shared.seen();
        assert!(!seen.is_empty());
        for s in &seen {
            assert!(
                s.visible_at_start.contains(&s.path),
                "{} fuori dalla vista",
                s.path
            );
        }
    }

    #[test]
    fn a_fresh_tile_on_disk_makes_no_request() {
        let dir = TempDir::new("fresca");
        let t = tile(1);
        put_on_disk(
            dir.path(),
            Layer::Streets,
            t,
            &CacheMeta {
                stored_s: now_s(),
                fresh_s: 3_600,
                stale_if_error_s: 0,
                etag: Some("\"a\"".to_owned()),
            },
        );
        let shared = Shared::new(|req| Ok(ok_with(req, None, None)));
        let mut engine = start(Some(dir.path()), &shared);
        let ctx = egui::Context::default();
        assert!(pump(&mut engine, &ctx, Layer::Streets, &[t], |e| e
            .texture(Layer::Streets, t)
            .is_some()));
        keep_drawing(
            &mut engine,
            &ctx,
            Layer::Streets,
            &[t],
            Duration::from_millis(200),
        );
        assert!(shared.seen().is_empty());
    }

    fn expired(etag: &str) -> CacheMeta {
        CacheMeta {
            stored_s: now_s() - 1_000,
            fresh_s: 100,
            stale_if_error_s: 0,
            etag: Some(etag.to_owned()),
        }
    }

    #[test]
    fn an_expired_tile_is_revalidated_with_its_etag() {
        let dir = TempDir::new("rivalida");
        let t = tile(2);
        put_on_disk(dir.path(), Layer::Streets, t, &expired("\"v1\""));
        let before = std::fs::metadata(image_file(dir.path(), Layer::Streets, t))
            .and_then(|m| m.modified())
            .ok();
        let shared = Shared::new(|_| Ok(not_modified(Some("max-age=50"), Some("\"v1\""))));
        let mut engine = start(Some(dir.path()), &shared);
        let ctx = egui::Context::default();
        assert!(pump(&mut engine, &ctx, Layer::Streets, &[t], |e| e
            .texture(Layer::Streets, t)
            .is_some()));
        let seen = shared.seen();
        assert_eq!(seen.len(), 1);
        assert_eq!(seen[0].if_none_match.as_deref(), Some("\"v1\""));
        assert!(wait_for(
            || read_meta(dir.path(), Layer::Streets, t).is_some_and(|m| m.fresh_s == 50)
        ));
        let after = std::fs::metadata(image_file(dir.path(), Layer::Streets, t))
            .and_then(|m| m.modified())
            .ok();
        assert_eq!(before, after, "l'immagine non si riscrive");
    }

    #[test]
    fn a_304_with_no_store_deletes_the_tile() {
        let dir = TempDir::new("304-no-store");
        let t = tile(3);
        put_on_disk(dir.path(), Layer::Streets, t, &expired("\"v1\""));
        let shared = Shared::new(|_| Ok(not_modified(Some("no-store"), Some("\"v1\""))));
        let mut engine = start(Some(dir.path()), &shared);
        let ctx = egui::Context::default();
        // Il 304 conferma la copia: resta in memoria, ma non sul disco.
        assert!(pump(&mut engine, &ctx, Layer::Streets, &[t], |e| e
            .texture(Layer::Streets, t)
            .is_some()));
        assert!(wait_for(
            || !image_file(dir.path(), Layer::Streets, t).exists()
        ));
        assert!(!meta_file(dir.path(), Layer::Streets, t).exists());
    }

    #[test]
    fn a_304_with_max_age_restarts_the_tile() {
        let dir = TempDir::new("304-max-age");
        let t = tile(4);
        put_on_disk(dir.path(), Layer::Streets, t, &expired("\"v1\""));
        let shared = Shared::new(|_| Ok(not_modified(Some("max-age=600"), Some("\"v1\""))));
        let mut engine = start(Some(dir.path()), &shared);
        let ctx = egui::Context::default();
        let t0 = now_s();
        assert!(pump(&mut engine, &ctx, Layer::Streets, &[t], |e| e
            .texture(Layer::Streets, t)
            .is_some()));
        assert!(wait_for(
            || read_meta(dir.path(), Layer::Streets, t).is_some_and(|m| m.fresh_s == 600)
        ));
        let m = read_meta(dir.path(), Layer::Streets, t);
        assert!(m
            .as_ref()
            .is_some_and(|m| m.stored_s >= t0 && m.stored_s <= now_s()));
        // Fresca fino a adesso + 600: un motore nuovo non chiede niente.
        drop(engine);
        let again = Shared::new(|req| Ok(ok_with(req, None, None)));
        let mut engine = start(Some(dir.path()), &again);
        assert!(pump(&mut engine, &ctx, Layer::Streets, &[t], |e| e
            .texture(Layer::Streets, t)
            .is_some()));
        keep_drawing(
            &mut engine,
            &ctx,
            Layer::Streets,
            &[t],
            Duration::from_millis(200),
        );
        assert!(again.seen().is_empty());
        assert_eq!(shared.seen().len(), 1);
    }

    #[test]
    fn a_304_without_max_age_never_extends_a_stored_tile() {
        let dir = TempDir::new("304-expires");
        let t = tile(5);
        let old = CacheMeta {
            stored_s: now_s() - 200,
            fresh_s: 100,
            stale_if_error_s: 3_600,
            etag: Some("\"v1\"".to_owned()),
        };
        let old_fresh_end = old.stored_s + old.fresh_s;
        let old_usable_end = old_fresh_end + old.stale_if_error_s;
        put_on_disk(dir.path(), Layer::Streets, t, &old);
        let later = "Fri, 31 Dec 2100 23:59:59 GMT";
        let shared = Shared::new(move |_| {
            Ok(TileResponse {
                expires: Some(later.to_owned()),
                ..not_modified(None, Some("\"v1\""))
            })
        });
        let mut engine = start(Some(dir.path()), &shared);
        let ctx = egui::Context::default();
        assert!(pump(&mut engine, &ctx, Layer::Streets, &[t], |e| e
            .texture(Layer::Streets, t)
            .is_some()));
        assert!(wait_for(
            || read_meta(dir.path(), Layer::Streets, t).is_some_and(|m| m != old)
        ));
        let m = read_meta(dir.path(), Layer::Streets, t);
        // La freschezza era già finita e resta finita; la finestra d'errore non va
        // oltre la fine di prima.
        assert!(old_fresh_end < now_s());
        assert!(
            m.is_some_and(|m| m.fresh_s == 0 && m.stored_s + m.stale_if_error_s <= old_usable_end)
        );
        drop(engine);

        // Un `ETag` diverso: file e foglietto tolti, e la tessera si richiede.
        let t2 = tile(6);
        put_on_disk(dir.path(), Layer::Streets, t2, &expired("\"v1\""));
        let other = Shared::new(|req| {
            if req.if_none_match.is_some() {
                Ok(not_modified(None, Some("\"v2\"")))
            } else {
                Ok(ok_with(req, Some("no-store"), None))
            }
        });
        let mut engine = start(Some(dir.path()), &other);
        assert!(pump(&mut engine, &ctx, Layer::Streets, &[t2], |e| e
            .texture(Layer::Streets, t2)
            .is_some()));
        let seen = other.seen();
        assert_eq!(seen.len(), 2);
        assert_eq!(seen[1].if_none_match, None);
        assert!(!image_file(dir.path(), Layer::Streets, t2).exists());
        assert!(!meta_file(dir.path(), Layer::Streets, t2).exists());
    }

    #[test]
    fn a_tile_past_its_allowance_is_deleted_not_shown() {
        let dir = TempDir::new("oltre");
        let t = tile(7);
        put_on_disk(dir.path(), Layer::Streets, t, &expired("\"v1\""));
        let shared = Shared::new(|_| Err(FetchError::Network));
        let mut engine = start(Some(dir.path()), &shared);
        let ctx = egui::Context::default();
        assert!(pump(&mut engine, &ctx, Layer::Streets, &[t], |_| !shared
            .seen()
            .is_empty()));
        assert!(wait_for(
            || !image_file(dir.path(), Layer::Streets, t).exists()
        ));
        assert!(!meta_file(dir.path(), Layer::Streets, t).exists());
        keep_drawing(
            &mut engine,
            &ctx,
            Layer::Streets,
            &[t],
            Duration::from_millis(100),
        );
        assert!(engine.texture(Layer::Streets, t).is_none());
    }

    #[test]
    fn a_stale_tile_is_shown_only_inside_stale_if_error() {
        let dir = TempDir::new("stale-if-error");
        let t = tile(8);
        put_on_disk(
            dir.path(),
            Layer::Streets,
            t,
            &CacheMeta {
                stored_s: now_s() - 200,
                fresh_s: 100,
                stale_if_error_s: 3_600,
                etag: None,
            },
        );
        let shared = Shared::new(|_| Err(FetchError::Network));
        let mut engine = start(Some(dir.path()), &shared);
        let ctx = egui::Context::default();
        assert!(pump(&mut engine, &ctx, Layer::Streets, &[t], |e| e
            .texture(Layer::Streets, t)
            .is_some()));
        assert!(image_file(dir.path(), Layer::Streets, t).exists());
        assert_eq!(shared.seen().len(), 1);
    }

    #[test]
    fn no_store_never_reaches_the_disk() {
        let dir = TempDir::new("no-store");
        let shared = Shared::new(|req| {
            if req.host == "tile.openstreetmap.org" {
                Ok(ok_with(req, Some("max-age=600, no-store"), Some("\"a\"")))
            } else {
                // Satellite senza intestazioni di cache.
                Ok(ok_with(req, None, None))
            }
        });
        let mut engine = start(Some(dir.path()), &shared);
        engine.set_key(Some(Secret::new("chiave-di-prova".to_owned())), 0);
        let ctx = egui::Context::default();
        let t = tile(9);
        assert!(pump(&mut engine, &ctx, Layer::Streets, &[t], |e| e
            .texture(Layer::Streets, t)
            .is_some()));
        assert!(pump(&mut engine, &ctx, Layer::Satellite, &[t], |e| e
            .texture(Layer::Satellite, t)
            .is_some()));
        // Arrivata senza intestazioni di cache: non conservabile, non «non nota».
        assert!(pump(&mut engine, &ctx, Layer::Satellite, &[t], |e| e
            .declared_fresh(Layer::Satellite)
            == Some(Declared::NotStorable)));
        drop(engine);
        assert!(
            files_under(dir.path()).is_empty(),
            "{:?}",
            files_under(dir.path())
        );
    }

    /// Il numero della chiave torna nello stato quando il thread l'ha ricevuta, e
    /// «Esri ha mandato un'immagine» non dipende dall'orologio (con l'orologio fermo
    /// la validità dichiarata resta non nota); il cambio di chiave lo spegne.
    #[test]
    fn the_key_number_and_the_satellite_outcome_come_from_the_core() {
        let shared = Shared::new(|req| Ok(ok_with(req, Some("max-age=600"), Some("\"a\""))));
        let s = shared.clone();
        let mut engine = TileEngine::start_with_clock(
            None,
            Box::new(move || Box::new(Fake(s.clone())) as Box<dyn TileFetch>),
            Box::new(|| {}),
            Arc::new(|| None),
        );
        assert_eq!(engine.key_seq(), None);
        assert!(!engine.satellite_ok());
        engine.set_key(Some(Secret::new("prova".to_owned())), 7);
        let ctx = egui::Context::default();
        let t = tile(12);
        assert!(pump(&mut engine, &ctx, Layer::Satellite, &[t], |e| e
            .texture(Layer::Satellite, t)
            .is_some()));
        assert_eq!(engine.key_seq(), Some(7));
        assert!(engine.satellite_ok());
        assert_eq!(engine.declared_fresh(Layer::Satellite), None);
        engine.set_key(Some(Secret::new("altra".to_owned())), 8);
        assert!(pump(&mut engine, &ctx, Layer::Streets, &[t], |e| e
            .key_seq()
            == Some(8)));
        assert!(!engine.satellite_ok());
    }

    /// Strade è «risposto» solo da un'immagine arrivata da OpenStreetMap: né all'avvio
    /// né con una richiesta ferma, e non dalle tessere di Esri.
    #[test]
    fn streets_is_answered_only_by_an_image_from_it() {
        let shared = Shared::new(|req| Ok(ok_with(req, Some("max-age=600"), Some("\"a\""))));
        let s = shared.clone();
        let mut engine = TileEngine::start_with_clock(
            None,
            Box::new(move || Box::new(Fake(s.clone())) as Box<dyn TileFetch>),
            Box::new(|| {}),
            Arc::new(|| None),
        );
        assert!(!engine.streets_ok());
        engine.set_key(Some(Secret::new("prova".to_owned())), 1);
        let ctx = egui::Context::default();
        let t = tile(12);
        assert!(pump(&mut engine, &ctx, Layer::Satellite, &[t], |e| e
            .texture(Layer::Satellite, t)
            .is_some()));
        assert!(!engine.streets_ok(), "Esri non è Strade");
        assert!(pump(&mut engine, &ctx, Layer::Streets, &[t], |e| e
            .texture(Layer::Streets, t)
            .is_some()));
        assert!(pump(&mut engine, &ctx, Layer::Streets, &[t], |e| e.streets_ok()));
    }

    #[test]
    fn the_key_never_reaches_files_or_errors() {
        const KEY: &str = "chiave-di-prova";
        let dir = TempDir::new("chiave");
        let shared = Shared::new(|req| {
            if req.host == "tile.openstreetmap.org" {
                Ok(ok_with(req, Some("max-age=600"), Some("\"a\"")))
            } else {
                Ok(TileResponse {
                    status: 498,
                    content_type: Some("application/json".to_owned()),
                    body: b"{\"error\":{\"code\":498,\"message\":\"Invalid token.\"}}".to_vec(),
                    ..TileResponse::default()
                })
            }
        });
        let mut engine = start(Some(dir.path()), &shared);
        engine.set_key(Some(Secret::new(KEY.to_owned())), 0);
        let ctx = egui::Context::default();
        let t = tile(10);
        assert!(pump(&mut engine, &ctx, Layer::Streets, &[t], |e| e
            .texture(Layer::Streets, t)
            .is_some()));
        assert!(pump(
            &mut engine,
            &ctx,
            Layer::Satellite,
            &[t],
            |e| matches!(
                e.state(Layer::Satellite),
                HostState::KeyRejected { status: 498 }
            )
        ));
        drop(engine);
        for f in files_under(dir.path()) {
            assert!(!f.to_string_lossy().contains(KEY));
            let bytes = std::fs::read(&f).unwrap_or_default();
            assert!(!String::from_utf8_lossy(&bytes).contains(KEY));
        }
        for s in shared.seen() {
            assert!(!s.path.contains(KEY));
        }
        assert!(shared.seen().iter().any(|s| s.had_token));
        let req = TileRequest {
            host: provider(Layer::Satellite).host,
            path: tile_path(Layer::Satellite, t),
            token: Some(Secret::new(KEY.to_owned())),
            if_none_match: None,
        };
        let state = HostState::KeyRejected { status: 498 };
        for text in [
            format!("{req:?}"),
            format!("{:?}", Secret::new(KEY.to_owned())),
            format!("{state:?}"),
            format!("{:?}", FetchError::Redirect(301)),
            format!("{:?}", FetchError::Network),
        ] {
            assert!(!text.contains(KEY), "{text}");
        }
    }

    #[test]
    fn changing_or_removing_the_key_clears_the_esri_folder() {
        let dir = TempDir::new("cambio-chiave");
        let shared = Shared::new(|req| Ok(ok_with(req, Some("max-age=600"), Some("\"a\""))));
        let mut engine = start(Some(dir.path()), &shared);
        engine.set_key(Some(Secret::new("chiave-uno".to_owned())), 0);
        let ctx = egui::Context::default();
        let t = tile(11);
        assert!(pump(&mut engine, &ctx, Layer::Streets, &[t], |e| e
            .texture(Layer::Streets, t)
            .is_some()));
        assert!(pump(&mut engine, &ctx, Layer::Satellite, &[t], |e| e
            .texture(Layer::Satellite, t)
            .is_some()));
        let esri = image_file(dir.path(), Layer::Satellite, t);
        let osm = image_file(dir.path(), Layer::Streets, t);
        assert!(wait_for(|| esri.exists() && osm.exists()));
        // La stessa chiave non cambia niente.
        engine.set_key(Some(Secret::new("chiave-uno".to_owned())), 0);
        keep_drawing(
            &mut engine,
            &ctx,
            Layer::Satellite,
            &[t],
            Duration::from_millis(100),
        );
        assert!(esri.exists() && engine.texture(Layer::Satellite, t).is_some());
        // Una chiave diversa svuota `esri` e toglie le texture Satellite.
        engine.set_key(Some(Secret::new("chiave-due".to_owned())), 0);
        assert!(pump(&mut engine, &ctx, Layer::Streets, &[t], |e| e
            .texture(Layer::Satellite, t)
            .is_none()));
        assert!(wait_for(|| !dir.path().join("esri").exists()));
        assert!(osm.exists());
        // Di nuovo la tessera, poi la chiave tolta.
        assert!(pump(&mut engine, &ctx, Layer::Satellite, &[t], |e| e
            .texture(Layer::Satellite, t)
            .is_some()));
        assert!(wait_for(|| esri.exists()));
        engine.set_key(None, 0);
        assert!(pump(&mut engine, &ctx, Layer::Streets, &[t], |e| e
            .texture(Layer::Satellite, t)
            .is_none()));
        assert!(wait_for(|| !dir.path().join("esri").exists()));
        assert!(osm.exists());
    }

    #[test]
    fn a_wrong_size_image_is_invalid() {
        let shared = Shared::new(|_| {
            Ok(TileResponse {
                status: 200,
                content_type: Some("image/png".to_owned()),
                body: png(128, 128, [1, 2, 3]),
                ..TileResponse::default()
            })
        });
        let mut engine = start(None, &shared);
        let ctx = egui::Context::default();
        let t = tile(12);
        assert!(pump(&mut engine, &ctx, Layer::Streets, &[t], |e| e
            .state(Layer::Streets)
            == HostState::Invalid));
        assert!(engine.texture(Layer::Streets, t).is_none());
    }

    #[test]
    fn a_json_error_with_status_200_rejects_the_key() {
        let shared = Shared::new(|_| {
            Ok(TileResponse {
                status: 200,
                content_type: Some("application/json; charset=utf-8".to_owned()),
                body: b"{\"error\":{\"code\":498}}".to_vec(),
                ..TileResponse::default()
            })
        });
        let mut engine = start(None, &shared);
        engine.set_key(Some(Secret::new("chiave-di-prova".to_owned())), 0);
        let ctx = egui::Context::default();
        let t = tile(13);
        assert!(pump(
            &mut engine,
            &ctx,
            Layer::Satellite,
            &[t],
            |e| matches!(
                e.state(Layer::Satellite),
                HostState::KeyRejected { status: 200 }
            )
        ));
    }

    #[test]
    fn an_unwritable_cache_falls_back_to_memory() {
        let dir = TempDir::new("file");
        let not_a_dir = dir.path().join("tiles");
        assert!(std::fs::write(&not_a_dir, b"un file").is_ok());
        let shared = Shared::new(|req| Ok(ok_with(req, Some("max-age=600"), None)));
        let mut engine = start(Some(&not_a_dir), &shared);
        let ctx = egui::Context::default();
        let t = tile(14);
        assert!(pump(&mut engine, &ctx, Layer::Streets, &[t], |e| e
            .texture(Layer::Streets, t)
            .is_some()));
        assert!(!engine.disk_writable());
    }

    #[test]
    fn memory_is_bounded_to_128_textures() {
        // Tessere fresche su disco: nessuna attesa della coda.
        let dir = TempDir::new("memoria");
        let fresh = CacheMeta {
            stored_s: now_s(),
            fresh_s: 3_600,
            stale_if_error_s: 0,
            etag: None,
        };
        for i in 0..140 {
            put_on_disk(dir.path(), Layer::Streets, tile(i), &fresh);
        }
        let shared = Shared::new(|_| Err(FetchError::Network));
        let mut engine = start(Some(dir.path()), &shared);
        let ctx = egui::Context::default();
        let mut most = 0;
        for chunk in 0..14u32 {
            let view: Vec<TileId> = (chunk * 10..chunk * 10 + 10).map(tile).collect();
            assert!(pump(&mut engine, &ctx, Layer::Streets, &view, |e| view
                .iter()
                .all(|t| e.texture(Layer::Streets, *t).is_some())));
            most = most.max(engine.textures.len());
        }
        assert!(most <= TEXTURES_MAX, "{most}");
        // La vista di adesso è tutta in memoria.
        assert!((130..140)
            .map(tile)
            .all(|t| engine.texture(Layer::Streets, t).is_some()));
        assert!(shared.seen().is_empty());
    }

    #[test]
    fn clearing_the_disk_keeps_memory() {
        let dir = TempDir::new("svuota");
        let shared = Shared::new(|req| Ok(ok_with(req, Some("max-age=600"), None)));
        let mut engine = start(Some(dir.path()), &shared);
        let ctx = egui::Context::default();
        let t = tile(19);
        assert!(pump(&mut engine, &ctx, Layer::Streets, &[t], |e| e
            .texture(Layer::Streets, t)
            .is_some()));
        assert!(pump(&mut engine, &ctx, Layer::Streets, &[t], |e| e
            .disk_bytes()
            .is_some_and(|b| b > 0)));
        engine.clear_disk();
        assert!(pump(&mut engine, &ctx, Layer::Streets, &[t], |e| e
            .disk_bytes()
            == Some(0)));
        assert!(!image_file(dir.path(), Layer::Streets, t).exists());
        assert!(engine.texture(Layer::Streets, t).is_some());
    }

    /// Dopo l'ultimo quadro il tempo non passa da solo: l'istante di «gc-tiles» si
    /// sposta solo quando la prova lo vuole, e le richieste ferme nel finto
    /// restano in volo finché la prova non le lascia andare.
    #[test]
    fn leaving_the_page_stops_the_queue() {
        let hold = Hold::default();
        let h = hold.clone();
        let shared = Shared::new(move |req| {
            h.wait();
            Ok(ok_with(req, Some("no-store"), None))
        });
        let base = Instant::now();
        let elapsed_ms = Arc::new(AtomicU64::new(0));
        let e = Arc::clone(&elapsed_ms);
        let s = shared.clone();
        let mut engine = TileEngine::start_with_clocks(
            None,
            Box::new(move || Box::new(Fake(s.clone())) as Box<dyn TileFetch>),
            Box::new(|| {}),
            Arc::new(unix_now),
            Arc::new(move || base + Duration::from_millis(e.load(Ordering::SeqCst))),
        );
        let ctx = egui::Context::default();
        let view: Vec<TileId> = (0..60).map(tile).collect();
        engine.frame(&ctx, Layer::Streets, &view);
        // La prima richiesta parte subito, la seconda dopo `MIN_START_GAP` (125 ms
        // finti): tutte e due ferme nel finto, in volo.
        assert!(wait_for(|| hold.holding(1)), "la prima richiesta non parte");
        elapsed_ms.store(130, Ordering::SeqCst);
        assert!(
            wait_for(|| hold.holding(MAX_IN_FLIGHT)),
            "la seconda non parte"
        );
        assert_eq!(shared.seen().len(), MAX_IN_FLIGHT);
        // Niente più `frame`: passa l'attesa dell'ultimo quadro, poi le due in volo
        // finiscono e la coda, che ne ha ancora 58, non deve farne partire altre.
        elapsed_ms.store(
            u64::try_from(FRAME_TIMEOUT.as_millis()).unwrap_or(u64::MAX) + 130,
            Ordering::SeqCst,
        );
        hold.open();
        // «gc-tiles» ha finito con le due risposte quando le tessere sono uscite;
        // poi un messaggio nuovo (la chiave) e il suo stato, che chiude il giro con
        // il `tick` che avrebbe fatto partire la terza.
        assert!(wait_for(|| {
            engine.collect();
            engine.pending.len() == MAX_IN_FLIGHT
        }));
        engine.set_key(Some(Secret::new("chiave-di-prova".to_owned())), 0);
        assert!(wait_for(|| {
            engine.collect();
            !engine.status.key_missing
        }));
        assert_eq!(shared.seen().len(), MAX_IN_FLIGHT);
        assert!(shared.seen().len() < view.len());
    }

    /// Esri non risponde e la mappa mostra Strade: finché nessuno chiede la prova
    /// Esri non si chiede da solo; con la prova, dopo la sua attesa, una tessera sola, e
    /// la risposta riporta Esri in linea. Il tempo è quello finto di «gc-tiles».
    #[test]
    fn the_esri_probe_finds_out_when_esri_answers_again() {
        let esri_up = Arc::new(AtomicBool::new(false));
        let up = Arc::clone(&esri_up);
        let shared = Shared::new(move |req| {
            if req.token.is_none() || up.load(Ordering::SeqCst) {
                Ok(ok_with(req, Some("no-store"), None))
            } else {
                Err(FetchError::Network)
            }
        });
        let base = Instant::now();
        let elapsed_ms = Arc::new(AtomicU64::new(0));
        let e = Arc::clone(&elapsed_ms);
        let s = shared.clone();
        let mut engine = TileEngine::start_with_clocks(
            None,
            Box::new(move || Box::new(Fake(s.clone())) as Box<dyn TileFetch>),
            Box::new(|| {}),
            Arc::new(unix_now),
            Arc::new(move || base + Duration::from_millis(e.load(Ordering::SeqCst))),
        );
        engine.set_key(Some(Secret::new("chiave-di-prova".to_owned())), 0);
        let ctx = egui::Context::default();
        // Satellite senza risposta: tre richieste di fila, poi non in linea.
        let view: Vec<TileId> = (0..6).map(tile).collect();
        assert!(pump(&mut engine, &ctx, Layer::Satellite, &view, |e| {
            elapsed_ms.fetch_add(130, Ordering::SeqCst);
            e.state(Layer::Satellite) == HostState::Offline
        }));
        let asked = shared.seen().len();
        // La mappa passa a Strade, senza prova: passano 31 s finti e Esri non si chiede.
        elapsed_ms.fetch_add(31_000, Ordering::SeqCst);
        keep_drawing(
            &mut engine,
            &ctx,
            Layer::Streets,
            &[tile(0)],
            Duration::from_millis(300),
        );
        assert_eq!(
            shared.seen().iter().filter(|s| s.had_token).count(),
            asked,
            "Esri non si chiede da solo"
        );
        assert_eq!(engine.state(Layer::Satellite), HostState::Offline);
        // Con la prova, una tessera: Esri ancora muto, resta non in linea.
        // Una tessera che la vista di prima non aveva: con la stessa avrebbe anche il
        // ritardo di quella già fallita.
        engine.probe_other(Some(tile(50)));
        assert!(pump(&mut engine, &ctx, Layer::Streets, &[tile(0)], |_| {
            shared.seen().iter().filter(|s| s.had_token).count() == asked + 1
        }));
        assert_eq!(engine.state(Layer::Satellite), HostState::Offline);
        // Esri torna: dopo l'attesa la prova passa e lo stato torna in ordine.
        esri_up.store(true, Ordering::SeqCst);
        elapsed_ms.fetch_add(31_000, Ordering::SeqCst);
        assert!(pump(&mut engine, &ctx, Layer::Streets, &[tile(0)], |e| e
            .state(Layer::Satellite)
            == HostState::Ok));
        // Una prova per ogni attesa: dopo la risposta non ne partono altre.
        let after = shared.seen().len();
        keep_drawing(
            &mut engine,
            &ctx,
            Layer::Streets,
            &[tile(0)],
            Duration::from_millis(300),
        );
        assert_eq!(shared.seen().len(), after);
    }

    /// Strade non risponde e la mappa mostra Satellite: la prova va a Strade, una
    /// tessera sola dopo la sua attesa, e la risposta riporta Strade in linea.
    #[test]
    fn the_streets_probe_finds_out_when_streets_answers_again() {
        let streets_up = Arc::new(AtomicBool::new(false));
        let up = Arc::clone(&streets_up);
        let shared = Shared::new(move |req| {
            if req.token.is_some() || up.load(Ordering::SeqCst) {
                Ok(ok_with(req, Some("no-store"), None))
            } else {
                Err(FetchError::Network)
            }
        });
        let base = Instant::now();
        let elapsed_ms = Arc::new(AtomicU64::new(0));
        let e = Arc::clone(&elapsed_ms);
        let s = shared.clone();
        let mut engine = TileEngine::start_with_clocks(
            None,
            Box::new(move || Box::new(Fake(s.clone())) as Box<dyn TileFetch>),
            Box::new(|| {}),
            Arc::new(unix_now),
            Arc::new(move || base + Duration::from_millis(e.load(Ordering::SeqCst))),
        );
        engine.set_key(Some(Secret::new("chiave-di-prova".to_owned())), 0);
        let ctx = egui::Context::default();
        let streets_asked = || shared.seen().iter().filter(|s| !s.had_token).count();
        let view: Vec<TileId> = (0..6).map(tile).collect();
        assert!(pump(&mut engine, &ctx, Layer::Streets, &view, |e| {
            elapsed_ms.fetch_add(130, Ordering::SeqCst);
            e.state(Layer::Streets) == HostState::Offline
        }));
        let asked = streets_asked();
        // La mappa passa a Satellite, senza prova: Strade non si chiede.
        elapsed_ms.fetch_add(31_000, Ordering::SeqCst);
        keep_drawing(
            &mut engine,
            &ctx,
            Layer::Satellite,
            &[tile(0)],
            Duration::from_millis(300),
        );
        assert_eq!(streets_asked(), asked, "Strade non si chiede da sola");
        // Con la prova, una tessera: Strade ancora muta, resta non in linea.
        engine.probe_other(Some(tile(50)));
        assert!(pump(
            &mut engine,
            &ctx,
            Layer::Satellite,
            &[tile(0)],
            |_| { streets_asked() == asked + 1 }
        ));
        assert_eq!(engine.state(Layer::Streets), HostState::Offline);
        // Strade torna: dopo l'attesa la prova passa e lo stato torna in ordine.
        streets_up.store(true, Ordering::SeqCst);
        elapsed_ms.fetch_add(31_000, Ordering::SeqCst);
        assert!(pump(&mut engine, &ctx, Layer::Satellite, &[tile(0)], |e| e
            .state(Layer::Streets)
            == HostState::Ok));
    }

    /// Senza chiave la prova non parte: nessuna richiesta a Esri.
    #[test]
    fn the_esri_probe_needs_a_key() {
        let shared = Shared::new(|req| Ok(ok_with(req, Some("no-store"), None)));
        let mut engine = start(None, &shared);
        engine.set_key(None, 0);
        engine.probe_other(Some(tile(1)));
        let ctx = egui::Context::default();
        keep_drawing(
            &mut engine,
            &ctx,
            Layer::Streets,
            &[],
            Duration::from_millis(300),
        );
        assert!(shared.seen().is_empty());
    }

    #[test]
    fn a_finished_tile_is_not_asked_twice() {
        let shared = Shared::new(|req| Ok(ok_with(req, Some("no-store"), None)));
        let mut engine = start(None, &shared);
        let ctx = egui::Context::default();
        let view: Vec<TileId> = (0..4).map(tile).collect();
        assert!(pump(&mut engine, &ctx, Layer::Streets, &view, |e| view
            .iter()
            .all(|t| e.texture(Layer::Streets, *t).is_some())));
        keep_drawing(
            &mut engine,
            &ctx,
            Layer::Streets,
            &view,
            Duration::from_millis(300),
        );
        let mut paths: Vec<String> = shared.seen().into_iter().map(|s| s.path).collect();
        let n = paths.len();
        paths.sort();
        paths.dedup();
        assert_eq!(paths.len(), n);
        assert_eq!(n, 4);
    }

    /// Fresca dal disco, scaduta in memoria, rivalidata con il suo `ETag`: un 304
    /// con il suo `max-age` la fa ripartire, e fino alla nuova fine non si chiede.
    #[test]
    fn a_tile_in_memory_is_revalidated_when_it_expires() {
        let dir = TempDir::new("scade-in-memoria");
        let t = tile(20);
        put_on_disk(dir.path(), Layer::Streets, t, &fresh_at(T0, 100, 0));
        let clock = Arc::new(AtomicU64::new(T0 + 10));
        let shared = Shared::new(|_| Ok(not_modified(Some("max-age=600"), Some("\"v1\""))));
        let mut engine = start_clocked(Some(dir.path()), &shared, &clock);
        let ctx = egui::Context::default();
        assert!(pump(&mut engine, &ctx, Layer::Streets, &[t], |e| e
            .texture(Layer::Streets, t)
            .is_some()));
        assert!(shared.seen().is_empty());
        clock.store(T0 + 100, Ordering::SeqCst);
        assert!(pump(&mut engine, &ctx, Layer::Streets, &[t], |_| shared
            .seen()
            .len()
            == 1));
        assert_eq!(shared.seen()[0].if_none_match.as_deref(), Some("\"v1\""));
        assert!(pump(&mut engine, &ctx, Layer::Streets, &[t], |e| e
            .texture(Layer::Streets, t)
            .is_some()));
        assert!(wait_for(|| read_meta(dir.path(), Layer::Streets, t)
            .is_some_and(|m| m.stored_s == T0 + 100 && m.fresh_s == 600)));
        clock.store(T0 + 699, Ordering::SeqCst);
        keep_drawing(
            &mut engine,
            &ctx,
            Layer::Streets,
            &[t],
            Duration::from_millis(200),
        );
        assert_eq!(shared.seen().len(), 1);
        assert!(engine.texture(Layer::Streets, t).is_some());
        clock.store(T0 + 700, Ordering::SeqCst);
        assert!(pump(&mut engine, &ctx, Layer::Streets, &[t], |_| shared
            .seen()
            .len()
            == 2));
    }

    /// Un 304 senza `max-age` non allunga la vita: la tessera confermata resta a
    /// schermo solo `REVALIDATE_MIN_S`, poi si richiede.
    #[test]
    fn a_304_without_max_age_keeps_the_tile_only_as_the_rule_allows() {
        let dir = TempDir::new("304-senza-max-age");
        let t = tile(21);
        put_on_disk(dir.path(), Layer::Streets, t, &fresh_at(T0, 100, 0));
        let clock = Arc::new(AtomicU64::new(T0 + 10));
        let shared = Shared::new(|_| Ok(not_modified(None, Some("\"v1\""))));
        let mut engine = start_clocked(Some(dir.path()), &shared, &clock);
        let ctx = egui::Context::default();
        assert!(pump(&mut engine, &ctx, Layer::Streets, &[t], |e| e
            .texture(Layer::Streets, t)
            .is_some()));
        clock.store(T0 + 100, Ordering::SeqCst);
        assert!(pump(&mut engine, &ctx, Layer::Streets, &[t], |e| shared
            .seen()
            .len()
            == 1
            && e.texture(Layer::Streets, t).is_some()));
        // Il foglietto non va oltre la fine di prima.
        assert!(read_meta(dir.path(), Layer::Streets, t)
            .is_some_and(|m| m.stored_s + m.fresh_s <= T0 + 100));
        clock.store(T0 + 100 + REVALIDATE_MIN_S - 1, Ordering::SeqCst);
        keep_drawing(
            &mut engine,
            &ctx,
            Layer::Streets,
            &[t],
            Duration::from_millis(200),
        );
        assert_eq!(shared.seen().len(), 1);
        clock.store(T0 + 100 + REVALIDATE_MIN_S, Ordering::SeqCst);
        assert!(pump(&mut engine, &ctx, Layer::Streets, &[t], |_| shared
            .seen()
            .len()
            == 2));
    }

    /// Scaduta e con la rete in errore si mostra dentro `stale-if-error`; alla fine
    /// della finestra (più l'attesa della rivalidazione) la texture se ne va, e non
    /// torna con la rete ancora in errore.
    #[test]
    fn a_stale_tile_leaves_the_screen_at_the_end_of_stale_if_error() {
        let dir = TempDir::new("fine-finestra");
        let t = tile(22);
        put_on_disk(dir.path(), Layer::Streets, t, &fresh_at(T0, 100, 300));
        let clock = Arc::new(AtomicU64::new(T0 + 10));
        let shared = Shared::new(|_| Err(FetchError::Network));
        let mut engine = start_clocked(Some(dir.path()), &shared, &clock);
        let ctx = egui::Context::default();
        assert!(pump(&mut engine, &ctx, Layer::Streets, &[t], |e| e
            .texture(Layer::Streets, t)
            .is_some()));
        clock.store(T0 + 100, Ordering::SeqCst);
        assert!(pump(&mut engine, &ctx, Layer::Streets, &[t], |e| shared
            .seen()
            .len()
            == 1
            && e.texture(Layer::Streets, t).is_some()));
        assert_eq!(shared.seen()[0].if_none_match.as_deref(), Some("\"v1\""));
        // L'errore arriva dentro l'attesa della rivalidazione: la copia resta nella
        // finestra di `stale-if-error`.
        keep_drawing(
            &mut engine,
            &ctx,
            Layer::Streets,
            &[t],
            Duration::from_millis(200),
        );
        clock.store(T0 + 399, Ordering::SeqCst);
        keep_drawing(
            &mut engine,
            &ctx,
            Layer::Streets,
            &[t],
            Duration::from_millis(200),
        );
        assert!(engine.texture(Layer::Streets, t).is_some());
        // Alla fine della finestra la copia aspetta ancora la rivalidazione, e la
        // ritirata della coda dopo l'errore può tenerla lontana oltre il limite:
        // allo scadere di `REVALIDATE_WAIT_S` se ne va comunque.
        clock.store(T0 + 400, Ordering::SeqCst);
        keep_drawing(
            &mut engine,
            &ctx,
            Layer::Streets,
            &[t],
            Duration::from_millis(100),
        );
        clock.store(T0 + 400 + REVALIDATE_WAIT_S, Ordering::SeqCst);
        assert!(pump(&mut engine, &ctx, Layer::Streets, &[t], |e| e
            .texture(Layer::Streets, t)
            .is_none()));
        keep_drawing(
            &mut engine,
            &ctx,
            Layer::Streets,
            &[t],
            Duration::from_millis(200),
        );
        assert!(engine.texture(Layer::Streets, t).is_none());
    }

    /// Una copia scaduta resta a schermo mentre la sua rivalidazione è in viaggio, e
    /// la risposta la sostituisce sul posto, senza un quadro vuoto.
    #[test]
    fn an_expired_tile_stays_while_its_revalidation_is_in_flight() {
        let dir = TempDir::new("scaduta-in-viaggio");
        let t = tile(30);
        put_on_disk(dir.path(), Layer::Streets, t, &fresh_at(T0, 100, 0));
        let clock = Arc::new(AtomicU64::new(T0 + 10));
        let (gate_tx, gate_rx) = mpsc::channel::<()>();
        let gate = Arc::new(Mutex::new(gate_rx));
        let shared = Shared::new(move |_| {
            let _ = gate.lock().map(|g| g.recv_timeout(Duration::from_secs(5)));
            Ok(not_modified(Some("max-age=600"), Some("\"v1\"")))
        });
        let mut engine = start_clocked(Some(dir.path()), &shared, &clock);
        let ctx = egui::Context::default();
        assert!(pump(&mut engine, &ctx, Layer::Streets, &[t], |e| e
            .texture(Layer::Streets, t)
            .is_some()));
        clock.store(T0 + 100, Ordering::SeqCst);
        assert!(pump(&mut engine, &ctx, Layer::Streets, &[t], |_| shared
            .seen()
            .len()
            == 1));
        keep_drawing(
            &mut engine,
            &ctx,
            Layer::Streets,
            &[t],
            Duration::from_millis(200),
        );
        assert!(engine.texture(Layer::Streets, t).is_some(), "in viaggio");
        drop(gate_tx);
        let end = Instant::now() + Duration::from_secs(5);
        while Instant::now() < end
            && !read_meta(dir.path(), Layer::Streets, t).is_some_and(|m| m.fresh_s == 600)
        {
            engine.frame(&ctx, Layer::Streets, &[t]);
            assert!(engine.texture(Layer::Streets, t).is_some(), "un vuoto");
            thread::sleep(Duration::from_millis(5));
        }
        assert!(read_meta(dir.path(), Layer::Streets, t).is_some_and(|m| m.fresh_s == 600));
        assert!(engine.texture(Layer::Streets, t).is_some());
    }

    /// Senza risposta entro `REVALIDATE_WAIT_S` la copia scaduta lascia lo schermo.
    #[test]
    fn an_expired_tile_without_an_answer_leaves_at_the_bound() {
        let dir = TempDir::new("scaduta-senza-risposta");
        let t = tile(31);
        put_on_disk(dir.path(), Layer::Streets, t, &fresh_at(T0, 100, 0));
        let clock = Arc::new(AtomicU64::new(T0 + 10));
        let (gate_tx, gate_rx) = mpsc::channel::<()>();
        let gate = Arc::new(Mutex::new(gate_rx));
        let shared = Shared::new(move |_| {
            let _ = gate.lock().map(|g| g.recv_timeout(Duration::from_secs(5)));
            Err(FetchError::Network)
        });
        let mut engine = start_clocked(Some(dir.path()), &shared, &clock);
        let ctx = egui::Context::default();
        assert!(pump(&mut engine, &ctx, Layer::Streets, &[t], |e| e
            .texture(Layer::Streets, t)
            .is_some()));
        clock.store(T0 + 100, Ordering::SeqCst);
        assert!(pump(&mut engine, &ctx, Layer::Streets, &[t], |_| shared
            .seen()
            .len()
            == 1));
        clock.store(T0 + 100 + REVALIDATE_WAIT_S - 1, Ordering::SeqCst);
        keep_drawing(
            &mut engine,
            &ctx,
            Layer::Streets,
            &[t],
            Duration::from_millis(200),
        );
        assert!(engine.texture(Layer::Streets, t).is_some());
        clock.store(T0 + 100 + REVALIDATE_WAIT_S, Ordering::SeqCst);
        assert!(pump(&mut engine, &ctx, Layer::Streets, &[t], |e| e
            .texture(Layer::Streets, t)
            .is_none()));
        drop(gate_tx);
    }

    /// Un orologio tornato indietro non allunga la vita di una copia a schermo: esce
    /// e si richiede con il suo `ETag`.
    #[test]
    fn a_clock_going_back_expires_tiles_in_memory() {
        let dir = TempDir::new("orologio-indietro");
        let t = tile(32);
        put_on_disk(dir.path(), Layer::Streets, t, &fresh_at(T0, 100, 0));
        let clock = Arc::new(AtomicU64::new(T0 + 10));
        let shared = Shared::new(|_| Err(FetchError::Network));
        let mut engine = start_clocked(Some(dir.path()), &shared, &clock);
        let ctx = egui::Context::default();
        assert!(pump(&mut engine, &ctx, Layer::Streets, &[t], |e| e
            .texture(Layer::Streets, t)
            .is_some()));
        clock.store(T0 - 5, Ordering::SeqCst);
        assert!(pump(&mut engine, &ctx, Layer::Streets, &[t], |e| e
            .texture(Layer::Streets, t)
            .is_none()));
        assert!(pump(&mut engine, &ctx, Layer::Streets, &[t], |_| !shared
            .seen()
            .is_empty()));
        assert_eq!(shared.seen()[0].if_none_match.as_deref(), Some("\"v1\""));
    }

    /// Con il motore morto non si dice «nessuna chiave»: lo stato è già «non in linea».
    #[test]
    fn a_dead_engine_does_not_blame_the_key() {
        let shared = Shared::new(|_| Err(FetchError::Network));
        let mut engine = start(None, &shared);
        let ctx = egui::Context::default();
        assert!(pump(
            &mut engine,
            &ctx,
            Layer::Satellite,
            &[tile(33)],
            |e| e.key_missing()
        ));
        engine.dead = true;
        assert!(!engine.key_missing());
        assert_eq!(engine.state(Layer::Satellite), HostState::Offline);
    }

    /// Chiudere il motore non aspetta una richiesta ferma nella rete.
    #[test]
    fn dropping_the_engine_does_not_wait_for_the_network() {
        let (gate_tx, gate_rx) = mpsc::channel::<()>();
        let gate = Arc::new(Mutex::new(gate_rx));
        let shared = Shared::new(move |_| {
            let _ = gate.lock().map(|g| g.recv_timeout(Duration::from_secs(60)));
            Err(FetchError::Network)
        });
        let mut engine = start(None, &shared);
        let ctx = egui::Context::default();
        assert!(pump(&mut engine, &ctx, Layer::Streets, &[tile(23)], |_| {
            !shared.seen().is_empty()
        }));
        let started = Instant::now();
        drop(engine);
        let took = started.elapsed();
        drop(gate_tx);
        // Il finto aspetta 60 s: chiudere che li aspettasse sforerebbe di molto.
        assert!(took < Duration::from_secs(20), "{took:?}");
    }

    /// Le tessere Esri sul disco non si mostrano prima di una chiave.
    #[test]
    fn esri_tiles_on_disk_need_a_key() {
        let dir = TempDir::new("esri-senza-chiave");
        let t = tile(24);
        put_on_disk(
            dir.path(),
            Layer::Satellite,
            t,
            &fresh_at(now_s(), 3_600, 0),
        );
        let shared = Shared::new(|_| Err(FetchError::Network));
        let mut engine = start(Some(dir.path()), &shared);
        let ctx = egui::Context::default();
        keep_drawing(
            &mut engine,
            &ctx,
            Layer::Satellite,
            &[t],
            Duration::from_millis(300),
        );
        assert!(engine.texture(Layer::Satellite, t).is_none());
        assert!(engine.key_missing());
        assert!(shared.seen().is_empty());
        // La prima chiave dopo l'avvio non svuota `esri`: la tessera si mostra.
        engine.set_key(Some(Secret::new("chiave-uno".to_owned())), 0);
        assert!(pump(&mut engine, &ctx, Layer::Satellite, &[t], |e| e
            .texture(Layer::Satellite, t)
            .is_some()
            && !e.key_missing()));
        assert!(image_file(dir.path(), Layer::Satellite, t).exists());
        assert!(shared.seen().is_empty());
    }

    /// Una prima `set_key(None)` svuota `esri`: nessuna chiave salvata.
    #[test]
    fn a_first_missing_key_clears_the_esri_folder() {
        let dir = TempDir::new("prima-senza-chiave");
        let t = tile(25);
        put_on_disk(
            dir.path(),
            Layer::Satellite,
            t,
            &fresh_at(now_s(), 3_600, 0),
        );
        put_on_disk(dir.path(), Layer::Streets, t, &fresh_at(now_s(), 3_600, 0));
        let shared = Shared::new(|_| Err(FetchError::Network));
        let engine = start(Some(dir.path()), &shared);
        engine.set_key(None, 0);
        assert!(wait_for(|| !dir.path().join("esri").exists()));
        assert!(image_file(dir.path(), Layer::Streets, t).exists());
    }

    /// Una risposta partita con la chiave di prima si butta: non rifiuta la chiave
    /// nuova e non scrive niente.
    #[test]
    fn answers_for_the_previous_key_are_dropped() {
        const OLD: &str = "chiave-uno";
        for old_answer in [498u16, 200] {
            let dir = TempDir::new("chiave-di-prima");
            let (gate_tx, gate_rx) = mpsc::channel::<()>();
            let gate = Arc::new(Mutex::new(gate_rx));
            let shared = Shared::new(move |req| {
                if req.token.as_ref().map(Secret::expose) != Some(OLD) {
                    return Err(FetchError::Network);
                }
                let _ = gate.lock().map(|g| g.recv_timeout(Duration::from_secs(5)));
                if old_answer == 200 {
                    return Ok(ok_with(req, Some("max-age=600"), Some("\"a\"")));
                }
                Ok(TileResponse {
                    status: 498,
                    content_type: Some("application/json".to_owned()),
                    body: b"{\"error\":{\"code\":498}}".to_vec(),
                    ..TileResponse::default()
                })
            });
            let mut engine = start(Some(dir.path()), &shared);
            engine.set_key(Some(Secret::new(OLD.to_owned())), 0);
            let ctx = egui::Context::default();
            let t = tile(26);
            assert!(pump(&mut engine, &ctx, Layer::Satellite, &[t], |_| !shared
                .seen()
                .is_empty()));
            engine.set_key(Some(Secret::new("chiave-due".to_owned())), 0);
            drop(gate_tx);
            keep_drawing(
                &mut engine,
                &ctx,
                Layer::Satellite,
                &[t],
                Duration::from_millis(300),
            );
            assert!(
                !matches!(
                    engine.state(Layer::Satellite),
                    HostState::KeyRejected { .. }
                ),
                "{old_answer}"
            );
            assert!(
                engine.texture(Layer::Satellite, t).is_none(),
                "{old_answer}"
            );
            drop(engine);
            assert!(files_under(dir.path()).is_empty(), "{old_answer}");
        }
    }

    /// Un portale captive (il Wi-Fi di un albergo) risponde 200 con una pagina: è
    /// una risposta non valida, non una chiave rifiutata.
    #[test]
    fn a_captive_portal_page_does_not_reject_the_key() {
        let shared = Shared::new(|_| {
            Ok(TileResponse {
                status: 200,
                content_type: Some("text/html; charset=utf-8".to_owned()),
                body: b"<html>Accedi alla rete</html>".to_vec(),
                ..TileResponse::default()
            })
        });
        let mut engine = start(None, &shared);
        engine.set_key(Some(Secret::new("chiave-di-prova".to_owned())), 0);
        let ctx = egui::Context::default();
        let t = tile(27);
        assert!(pump(&mut engine, &ctx, Layer::Satellite, &[t], |e| e
            .state(Layer::Satellite)
            == HostState::Invalid));
    }

    #[test]
    fn fetch_errors_map_to_outcomes() {
        for layer in [Layer::Streets, Layer::Satellite] {
            assert_eq!(
                outcome_of_error(layer, FetchError::Network),
                Outcome::Network
            );
            assert_eq!(
                outcome_of_error(layer, FetchError::TooLarge),
                Outcome::Invalid
            );
            for s in [301, 302, 307, 308] {
                assert_eq!(
                    outcome_of_error(layer, FetchError::Redirect(s)),
                    Outcome::Busy(s)
                );
            }
        }
    }

    #[test]
    fn expires_and_date_reach_cache_meta() {
        let dir = TempDir::new("expires");
        let t = tile(15);
        let date = "Sun, 06 Nov 1994 08:49:37 GMT";
        let expires = "Sun, 06 Nov 1994 09:49:37 GMT";
        let shared = Shared::new(move |req| {
            Ok(TileResponse {
                expires: Some(expires.to_owned()),
                date: Some(date.to_owned()),
                ..ok_with(req, None, None)
            })
        });
        let mut engine = start(Some(dir.path()), &shared);
        let ctx = egui::Context::default();
        assert!(pump(&mut engine, &ctx, Layer::Streets, &[t], |e| e
            .texture(Layer::Streets, t)
            .is_some()));
        // Un'ora da `Date`, ma l'età da `Date` la consuma tutta: fresca 0. Senza
        // `Date` il ripiego di 7 giorni avrebbe dato 604 800.
        assert!(pump(&mut engine, &ctx, Layer::Streets, &[t], |e| e
            .declared_fresh(Layer::Streets)
            == Some(Declared::Seconds(0))));
    }

    #[test]
    fn meta_files_use_unix_seconds() {
        let dir = TempDir::new("secondi");
        let t = tile(16);
        let shared = Shared::new(|req| Ok(ok_with(req, Some("max-age=600"), None)));
        let mut engine = start(Some(dir.path()), &shared);
        let ctx = egui::Context::default();
        let t0 = now_s();
        assert!(pump(&mut engine, &ctx, Layer::Streets, &[t], |e| e
            .texture(Layer::Streets, t)
            .is_some()));
        assert!(wait_for(
            || read_meta(dir.path(), Layer::Streets, t).is_some()
        ));
        let m = read_meta(dir.path(), Layer::Streets, t);
        assert!(m.is_some_and(|m| m.stored_s >= t0 && m.stored_s <= now_s() && m.fresh_s == 600));
    }

    /// Il finto annota i secondi del suo ingresso e risponde solo dopo che il
    /// secondo è cambiato: con `now_s` preso dopo la risposta lo `stored_s` sarebbe
    /// più grande.
    #[test]
    fn now_s_is_taken_before_the_request() {
        let dir = TempDir::new("prima");
        let slow = |reply: TileResponse| {
            let entry = now_s();
            let end = Instant::now() + Duration::from_millis(1_100);
            while now_s() == entry && Instant::now() < end {
                thread::sleep(Duration::from_millis(5));
            }
            Ok(reply)
        };
        // Un 200.
        let t = tile(17);
        let shared = Shared::new(move |req| slow(ok_with(req, Some("max-age=600"), None)));
        let mut engine = start(Some(dir.path()), &shared);
        let ctx = egui::Context::default();
        assert!(pump(&mut engine, &ctx, Layer::Streets, &[t], |e| e
            .texture(Layer::Streets, t)
            .is_some()));
        assert!(wait_for(
            || read_meta(dir.path(), Layer::Streets, t).is_some()
        ));
        let entry = shared.seen().first().map(|s| s.entry_s);
        let stored = read_meta(dir.path(), Layer::Streets, t).map(|m| m.stored_s);
        assert!(stored.is_some() && stored <= entry, "{stored:?} {entry:?}");
        drop(engine);
        // Un 304 su una tessera scaduta.
        let t2 = tile(18);
        put_on_disk(dir.path(), Layer::Streets, t2, &expired("\"v1\""));
        let shared = Shared::new(move |_| slow(not_modified(Some("max-age=600"), Some("\"v1\""))));
        let mut engine = start(Some(dir.path()), &shared);
        assert!(pump(&mut engine, &ctx, Layer::Streets, &[t2], |e| e
            .texture(Layer::Streets, t2)
            .is_some()));
        assert!(wait_for(
            || read_meta(dir.path(), Layer::Streets, t2).is_some_and(|m| m.fresh_s == 600)
        ));
        let entry = shared.seen().first().map(|s| s.entry_s);
        let stored = read_meta(dir.path(), Layer::Streets, t2).map(|m| m.stored_s);
        assert!(stored.is_some() && stored <= entry, "{stored:?} {entry:?}");
    }
}
