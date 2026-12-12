//! La mappa della schermata di volo (spec §9; piano del volo, task 15): tessere,
//! traccia, casa, drone o ultima posizione nota e, sopra, le etichette e i comandi.
//!
//! Ordine del disegno: le tessere (o, dove manca una tessera, il quadrato
//! `map_land` con il filetto `map_road`), la traccia, casa, il drone o l'ultima
//! posizione nota, poi le etichette. Le etichette stanno in posti fissi, che non
//! dipendono dal centro né dallo zoom: trascinare o ingrandire muove solo la mappa e
//! i valori (drone, traccia, barra di scala). In alto a sinistra, una sotto l'altra,
//! l'etichetta di casa, il selettore dei livelli e, con Satellite spento o sostituito
//! da Strade, il motivo (con «Apri Impostazioni» dove la chiave si sistema); in alto a
//! destra il nord e i tre comandi; in basso, dal
//! fondo, l'attribuzione (sempre, anche senza tessere: è una condizione della
//! licenza), la barra di scala e le etichette dell'ultima posizione e dello stato.
//! Una mappa troppo bassa per tutto toglie prima la barra di scala, poi il selettore dei
//! livelli (la predefinita si cambia anche nelle Impostazioni); il motivo di un
//! passaggio da solo a Strade, o di Satellite spento senza chiave, si toglie solo senza
//! chiave, ultimo di tutti.
//!
//! Il livello mostrato (`MapState::layer`) lo decide `MapState::resolve` a ogni quadro:
//! la mappa predefinita delle Impostazioni (di fabbrica Satellite), o quella scelta a
//! mano sul selettore, che vale solo per la sessione (l'ultima scelta vale: Strade a
//! mano ferma il ritorno a Satellite, Satellite a mano poi lo riprende). Con Satellite
//! voluto e senza chiave, con la chiave rifiutata o con Esri che non risponde la mappa
//! passa da sola a Strade e lo dice in una nota (una per causa), e il segmento
//! Satellite si spegne finché la nota c'è; quando la causa passa torna a Satellite da
//! sola, ma solo se Satellite è la predefinita e l'utente non ha scelto Strade a mano.
//! Con Esri e Strade tutte e due non in linea (la rete manca) non passa: Strade non ha
//! niente più di Satellite da dare, e la mappa resta su Satellite con le tessere del
//! disco e l'etichetta «non in linea». Con Strade predefinita Esri non si chiede mai da
//! soli. Esri non in linea (e, rimasta su Satellite, Strade) si prova con una tessera
//! della vista (`TileEngine::probe_other`), l'unico modo di saperlo: fermo e tessere
//! non valide tornano da soli allo scadere dell'attesa.
//! L'attribuzione e le etichette che dicono uno stato (casa, ultima posizione, stato
//! del servizio, nessuna posizione) restano sempre. Un trascinamento che parte da un
//! comando, dal selettore, da un pulsante o dall'attribuzione non sposta la mappa.
//!
//! Il motore delle tessere (`tiles::TileEngine`) sta nel posto condiviso con le
//! Impostazioni (`slot::TileSlot`) e parte la prima volta che una delle due pagine lo
//! vuole, con la funzione d'avvio del posto: nel programma `program_engine` (la cache
//! dell'utente e WinHTTP), nelle prove lo stesso `start_engine` con il servizio finto e
//! una cartella della prova. La mappa gli dice a ogni quadro le tessere visibili, e
//! solo quelle, e disegna dopo che ha caricato quelle arrivate. Quando la pagina non si
//! disegna più il motore non riceve viste e si ferma da solo. La mappa si ridisegna
//! solo quando qualcosa cambia: una tessera arriva (il motore sveglia l'interfaccia,
//! anche dalla cache su disco senza rete), restano tessere da caricare, il drone si
//! muove (lo chiede il collegamento), l'utente trascina; in più, adagio, finché
//! mancano tessere di una vista nuova con il servizio in ordine, al secondo per l'età
//! dell'ultima posizione nota e al minuto per l'attesa di un servizio fermo.

use std::cell::RefMut;
use std::path::PathBuf;
use std::sync::Arc;
use std::time::{Duration, Instant};

use eframe::egui::{
    self, pos2, vec2, Align2, Button, Color32, CornerRadius, CursorIcon, Event, Galley, Layout,
    MouseWheelUnit, Painter, PointerButton, Pos2, Rect, RichText, Sense, Shape, Stroke, StrokeKind,
    Ui, UiBuilder, Vec2,
};
use gc_core::flight::geo::{self, LatLon, TileId, MAX_ZOOM, MIN_ZOOM, START_ZOOM, TILE_PX};
use gc_core::flight::prefs::DefaultMap;
use gc_core::flight::tiles::{provider, HostState, Layer};
use gc_core::flight::view::{Fix, FlightData};

use super::slot::TileSlot;
use crate::fmt::{num, MISSING};
use crate::keystore::MapKey;
use crate::theme::{Face, Tokens};
use crate::tiles::{TileEngine, TileFetch};
use crate::widgets::{self, Icon, SEGMENTED_H};

/// Senza un centro (spec §9.4).
pub(crate) const NO_POSITION: &str =
    "Nessuna posizione dall'EKF: la mappa compare quando usa il GPS.";
/// Il motivo di Satellite spento (spec §9.2).
pub(crate) const NO_KEY: &str = "Satellite: serve la chiave ArcGIS";
/// Il pulsante che porta alla chiave.
pub(crate) const OPEN_SETTINGS: &str = "Apri Impostazioni";
/// Le note di Satellite sostituito da Strade perché Esri non funziona, una per causa
/// (la chiave che manca ha `NO_KEY`). Mai il solo colore, mai la chiave né l'indirizzo.
pub(crate) const ESRI_OFFLINE: &str = "Esri non risponde: mappa su Strade.";
pub(crate) const ESRI_INVALID: &str = "Esri manda tessere non valide: mappa su Strade.";
/// Gli stati del servizio (spec §9.6).
pub(crate) const OFFLINE: &str =
    "Mappa non in linea: si vedono drone, casa e traccia, e le tessere già in cache.";
pub(crate) const INVALID: &str = "Tessere non valide dal servizio.";
pub(crate) const DISK: &str =
    "Cache delle mappe non scrivibile: le tessere restano in memoria fino alla chiusura.";
/// Da disarmati, accanto a casa (spec §2.6, §9.3).
pub(crate) const DISARMED: &str = "Disarmato: nessun volo in corso";
/// L'etichetta dell'ultima posizione nota (spec §2.5).
pub(crate) const LAST_KNOWN: &str = "Ultima posizione nota";
/// I due segmenti del selettore dei livelli.
pub(crate) const STREETS: &str = "Strade";
pub(crate) const SATELLITE: &str = "Satellite";
/// I nomi dei comandi, nel loro tooltip.
const ZOOM_IN: &str = "Ingrandisci";
const ZOOM_OUT: &str = "Rimpicciolisci";
const CENTER: &str = "Centra sul drone";
/// I tooltip dei comandi spenti: il motivo.
const ZOOM_IN_OFF: &str = "Ingrandisci: già al massimo";
const ZOOM_OUT_OFF: &str = "Rimpicciolisci: già al minimo";
const CENTER_OFF: &str = "Centra sul drone: la mappa lo segue già";
/// La lettera del nord.
const NORTH: &str = "N";

/// La mappa più bassa provata senza testi che si toccano, dalla colonna più stretta
/// della pagina (240) in su, a ogni scala (`tests::the_map_is_clean_at_its_floor`):
/// sotto, già a 218 punti, la barra di scala tocca un'icona e la chiave rifiutata
/// tocca il selettore.
const CLEAN_HEIGHT: f32 = 220.0;
/// Lo scarto che la pagina tiene sopra il più basso provato: il pavimento non è
/// sul bordo di una prova.
const FLOOR_MARGIN: f32 = 8.0;
/// La mappa più bassa che la pagina le dà: il testo della vista 3D che non c'è non la
/// fa mai più bassa (`pages/volo.rs`, `unavailable_note`).
pub(crate) const MIN_HEIGHT: f32 = CLEAN_HEIGHT + FLOOR_MARGIN;
/// Distanza delle etichette e dei comandi dai bordi della mappa: ognuna è larga al
/// più la mappa meno due volte questo (spec §9.3).
pub(super) const EDGE: f32 = 12.0;
/// I comandi a destra: quadrati da 28 px, 6 px fra loro (spec §9.3).
const BUTTON: f32 = 28.0;
const BUTTON_GAP: f32 = 6.0;
/// Fra la colonna di sinistra e quella dei comandi.
const COLUMN_GAP: f32 = 8.0;
/// Fra due etichette della stessa colonna.
pub(super) const STACK_GAP: f32 = 6.0;
/// Il margine del testo dentro un'etichetta (`overlay-tag` di DESIGN.md, in piccolo:
/// le etichette della mappa vanno a capo).
pub(super) const PAD_X: f32 = 8.0;
pub(super) const PAD_Y: f32 = 4.0;
/// Il margine del selettore dentro la sua etichetta.
const LAYER_PAD: f32 = 2.0;
pub(super) const ICON: f32 = 14.0;
pub(super) const ICON_GAP: f32 = 6.0;
/// Le dimensioni dei testi: le etichette e l'attribuzione.
pub(super) const TAG_FONT: f32 = 12.5;
const NOTE_FONT: f32 = 11.5;
/// La barra di scala: lunga al più 100 punti (spec §9.3), in un'etichetta alta 22.
const SCALE_MAX: f64 = 100.0;
const SCALE_H: f32 = 22.0;
const SCALE_TICK: f32 = 6.0;
/// Il raggio del simbolo del drone e di quello di casa. Tutti e due più larghi di
/// 24 px: sono disegni della mappa, non icone.
const DRONE_R: f32 = 18.0;
const HOME_R: f32 = 13.0;
/// I punti del contorno del drone.
const DRONE_POINTS: usize = 48;
/// Linee: drone e casa 2 px, traccia 2 px al 60 % (spec §9.3).
const LINE_W: f32 = 2.0;
const TRACK_ALPHA: f32 = 0.6;
/// Il tratteggio dell'ultima posizione nota.
const DASH: f32 = 4.0;
const DASH_GAP: f32 = 3.0;
/// Il ridisegno adagio finché mancano tessere di una vista nuova: meno dell'attesa
/// oltre cui il motore svuota la coda (500 ms), e solo per 30 s dal cambio di vista
/// (il tempo massimo di una richiesta).
const WAIT_REPAINT: Duration = Duration::from_millis(400);
const WAIT_FOR_TILES_S: f64 = 30.0;
/// Lo scatto della rotella in punti, per le rotelle e i trackpad che li contano così.
const WHEEL_STEP_POINTS: f32 = 50.0;

/// La vista della mappa: lo zoom, il livello, se segue il drone e il centro lasciato
/// trascinando (in memoria fino alla chiusura, spec §9.4).
#[derive(Debug, Clone, PartialEq)]
pub struct MapState {
    pub zoom: u8,
    /// Il livello che la mappa mostra adesso (`resolve`).
    pub layer: Layer,
    pub follow: bool,
    free_center: Option<LatLon>,
    /// La mappa predefinita delle Impostazioni.
    default: Layer,
    /// Quello che l'utente ha scelto a mano sul selettore in questa sessione; `None`
    /// vale la predefinita. Non si salva.
    manual: Option<Layer>,
    /// La mappa mostra Strade solo perché Satellite, voluto, non funziona: la nota
    /// dice perché.
    fell_back: bool,
    /// Strade non ha ancora mandato un'immagine in questa sessione (lo dice il motore a
    /// ogni quadro, `draw_map`): non si sa se ha qualcosa da dare, e finché non lo si
    /// sa il ripiego su Strade non scatta.
    streets_untried: bool,
    /// I punti della rotella non ancora diventati un livello.
    wheel_points: f32,
    /// La vista data al motore per ultima e il tempo del quadro in cui è cambiata.
    asked: Option<(Layer, Vec<TileId>, f64)>,
}

impl MapState {
    /// La vista che si apre sulla mappa predefinita `default`.
    pub fn new(zoom: u8, default: Layer) -> MapState {
        MapState {
            zoom: zoom.clamp(MIN_ZOOM, MAX_ZOOM),
            layer: default,
            follow: true,
            free_center: None,
            default,
            manual: None,
            fell_back: false,
            streets_untried: false,
            wheel_points: 0.0,
            asked: None,
        }
    }

    /// La mappa predefinita è cambiata nelle Impostazioni: la scelta fatta a mano sul
    /// selettore non vale più, la mappa riparte dalla nuova.
    pub(crate) fn set_default(&mut self, default: Layer) {
        if default != self.default {
            self.default = default;
            self.manual = None;
            self.fell_back = false;
            self.layer = default;
        }
    }

    /// L'utente sceglie un livello sul selettore: vale per la sessione. Strade scelto
    /// con Satellite predefinita ferma il ritorno automatico a Satellite.
    pub(crate) fn choose(&mut self, layer: Layer) {
        self.manual = (layer != self.default).then_some(layer);
        self.fell_back = false;
        self.layer = layer;
    }

    /// Decide il livello da mostrare: quello voluto (la scelta a mano, o la
    /// predefinita) se si può avere. Satellite si può avere con una chiave e con Esri
    /// in ordine (`esri`); altrimenti si mostra Strade e `fell_back` lo dice, ma solo se
    /// Strade ha qualcosa da dare. Con la chiave buona, Esri non in ordine (non in
    /// linea, fermo, tessere non valide) e Strade (`streets`) non in ordine o mai
    /// risposta (`streets_untried`: all'avvio senza rete non si sa se risponde) non c'è
    /// un servizio migliore: si resta su Satellite, con le tessere che ha il disco e
    /// l'etichetta di stato di Esri (il campo senza internet), senza nota, mai nemmeno
    /// per un quadro. Con Satellite predefinita e nessuna
    /// scelta a mano la causa che passa riporta Satellite; con Satellite scelto a mano
    /// sopra una predefinita Strade, un fallimento lascia Strade fino a un'altra scelta
    /// (o a Esri che torna in ordine: allora la nota passa e Satellite si può scegliere).
    pub(crate) fn resolve(&mut self, key_present: bool, esri: HostState, streets: HostState) {
        let wanted = self.manual.unwrap_or(self.default);
        let esri_ok = key_present && esri == HostState::Ok;
        if wanted != Layer::Satellite {
            self.layer = Layer::Streets;
            self.fell_back &= !esri_ok;
        } else if esri_ok || (key_present && self.streets_gives_nothing(esri, streets)) {
            self.layer = Layer::Satellite;
            self.fell_back = false;
        } else {
            self.layer = Layer::Streets;
            self.fell_back = true;
            if self.default == Layer::Streets {
                self.manual = Some(Layer::Streets);
            }
        }
    }

    /// La mappa mostra Strade perché Satellite non funziona.
    pub(crate) fn fell_back(&self) -> bool {
        self.fell_back
    }

    /// Esri non è in ordine per ragioni sue (non in linea, fermo, tessere non valide: la
    /// chiave rifiutata no) e Strade non ha niente più di Satellite da dare, perché non
    /// è in ordine o non ha ancora mandato un'immagine: il ripiego non serve a niente.
    fn streets_gives_nothing(&self, esri: HostState, streets: HostState) -> bool {
        let esri_down = matches!(
            esri,
            HostState::Offline | HostState::Paused { .. } | HostState::Invalid
        );
        esri_down && (streets != HostState::Ok || self.streets_untried)
    }

    /// Il servizio che la mappa non mostra va provato con una tessera della vista, per
    /// sapere quando torna: Esri, con la mappa su Strade al posto di Satellite per Esri
    /// che non risponde (non per la chiave, che non si può provare); Strade, con la
    /// mappa rimasta su Satellite perché nemmeno Strade risponde, ma solo se è non in
    /// linea o mai risposta. Fermo e tessere non valide passano da soli allo scadere dell'attesa, e la
    /// mappa lo vede da sé.
    fn wants_probe(&self, key_present: bool, esri: HostState, streets: HostState) -> bool {
        let esri_back =
            self.layer == Layer::Streets && self.fell_back && esri == HostState::Offline;
        let streets_back = self.layer == Layer::Satellite
            && self.streets_gives_nothing(esri, streets)
            && matches!(streets, HostState::Ok | HostState::Offline);
        key_present && (esri_back || streets_back)
    }

    /// La vista lasciata dall'utente su `c` (le prove della pagina intera).
    #[cfg(test)]
    pub(crate) fn look_at(&mut self, c: LatLon) {
        self.follow = false;
        self.free_center = Some(c);
    }
}

/// Quello che la mappa disegna in un quadro.
pub struct MapView<'a> {
    pub data: &'a FlightData,
    /// I tratti della traccia, dal più vecchio (`TrackCopy`).
    pub track: &'a [Vec<LatLon>],
    /// C'è una chiave ArcGIS nelle Impostazioni.
    pub key_present: bool,
    /// «4:23 da armato» o «— da armato» (armati senza inizio noto), solo quando l'HUD
    /// non mostra gli angoli (spec §5.5, §9.3).
    pub armed_for_text: Option<&'a str>,
}

/// Il livello della mappa predefinita delle Impostazioni.
pub(crate) fn layer_of(default: DefaultMap) -> Layer {
    match default {
        DefaultMap::Satellite => Layer::Satellite,
        DefaultMap::Streets => Layer::Streets,
    }
}

/// Quello che la mappa chiede alla pagina.
#[derive(Debug, PartialEq)]
pub enum MapAction {
    OpenSettings,
}

/// Come parte il motore delle tessere: `MapMemory` lo chiama al primo disegno. Nel
/// programma è `program_engine`; le prove danno lo stesso `start_engine` con il
/// servizio finto e una cartella loro.
pub(crate) type EngineStart = Box<dyn FnOnce(&egui::Context) -> Option<TileEngine>>;

/// Quello che la mappa tiene fra un quadro e l'altro: la vista, il posto del motore
/// delle tessere (`TileSlot`, lo stesso delle Impostazioni), che parte al primo
/// disegno, e se c'è una chiave (`Volo` tiene questa memoria e la passa a
/// `map_area`). La chiave stessa non c'è: la dà al motore `TileSlot::sync_key`.
#[derive(Debug)]
pub(crate) struct MapMemory {
    pub(crate) state: MapState,
    tiles: TileSlot,
    /// Le Impostazioni hanno una chiave (all'ultimo `sync_key`).
    key_present: bool,
}

#[cfg(test)]
impl Default for MapMemory {
    fn default() -> MapMemory {
        MapMemory::sharing(TileSlot::program())
    }
}

impl MapMemory {
    /// Una memoria con il motore del posto `tiles`.
    pub(crate) fn sharing(tiles: TileSlot) -> MapMemory {
        MapMemory {
            state: MapState::new(START_ZOOM, layer_of(tiles.default_map())),
            tiles,
            key_present: false,
        }
    }

    /// La mappa predefinita delle Impostazioni com'è adesso: se è cambiata, la mappa
    /// riparte da quella.
    pub(crate) fn follow_default(&mut self) {
        self.state.set_default(layer_of(self.tiles.default_map()));
    }

    /// Una memoria il cui motore parte con `start` al primo disegno, in un posto suo.
    #[cfg(test)]
    pub(crate) fn starting(start: EngineStart) -> MapMemory {
        MapMemory::sharing(TileSlot::starting(None, start))
    }

    /// La chiave delle Impostazioni com'è adesso: la mappa tiene solo «c'è / non
    /// c'è»; il motore la riceve da `TileSlot::sync_key` quando cambia.
    pub(crate) fn sync_key(&mut self, ctx: &egui::Context, key: &MapKey) {
        self.key_present = key.arcgis_key().is_some();
        self.tiles.sync_key(ctx, key);
    }

    /// Se c'è una chiave: la mappa lo dice alla pagina e tiene il livello Satellite.
    pub(crate) fn key_present(&self) -> bool {
        self.key_present
    }

    /// La vista e il motore, che parte qui al primo disegno se non è già partito,
    /// una volta sola: se non parte, la mappa resta senza tessere.
    pub(crate) fn parts(
        &mut self,
        ctx: &egui::Context,
    ) -> (&mut MapState, Option<RefMut<'_, TileEngine>>) {
        (&mut self.state, self.tiles.engine(ctx))
    }

    /// Una memoria con il motore dato (le prove, con il servizio finto).
    #[cfg(test)]
    pub(crate) fn with_engine(engine: TileEngine) -> MapMemory {
        MapMemory::sharing(TileSlot::with_engine(engine))
    }

    /// Il motore, se è partito.
    #[cfg(test)]
    pub(crate) fn engine(&mut self) -> Option<RefMut<'_, TileEngine>> {
        self.tiles.running()
    }

    /// Le tessere dell'ultima vista data al motore che non hanno ancora la texture;
    /// `None` prima della prima vista o senza motore.
    #[cfg(test)]
    pub(crate) fn missing(&self) -> Option<usize> {
        let engine = self.tiles.running()?;
        let (layer, visible, _) = self.state.asked.as_ref()?;
        Some(
            visible
                .iter()
                .filter(|t| engine.texture(*layer, **t).is_none())
                .count(),
        )
    }
}

/// Fa partire il motore delle tessere con la cartella della cache e i servizi dati e
/// un ridisegno di `ctx` quando arriva qualcosa. Nessuna chiave: la prima la dà
/// `TileSlot::sync_key`, ed è quella salvata (con `None` prima, il motore svuoterebbe
/// la cache Esri della chiave salvata a ogni avvio). È la strada del programma e
/// delle prove.
pub(crate) fn start_engine(
    ctx: &egui::Context,
    cache_dir: Option<PathBuf>,
    fetchers: Box<dyn Fn() -> Box<dyn TileFetch> + Send>,
) -> TileEngine {
    let ctx = ctx.clone();
    TileEngine::start(cache_dir, fetchers, Box::new(move || ctx.request_repaint()))
}

/// Il motore del programma: la cache in `folder` (`%LOCALAPPDATA%`) e WinHTTP. È
/// l'unica riga che le prove non eseguono: nessuna rete e nessuna cartella
/// dell'utente.
#[cfg(not(test))]
pub(super) fn program_engine(ctx: &egui::Context, folder: Option<PathBuf>) -> Option<TileEngine> {
    Some(start_engine(ctx, folder, crate::tiles::system_fetchers()))
}

/// Nelle prove il posto del programma non ha motore: quelle che lo vogliono danno
/// `start_engine` con il servizio finto (`TileSlot::fake`, `MapMemory::starting`) o
/// un motore fatto (`MapMemory::with_engine`).
#[cfg(test)]
pub(super) fn program_engine(_ctx: &egui::Context, _folder: Option<PathBuf>) -> Option<TileEngine> {
    None
}

/// Il centro della vista: in «libera» il centro lasciato; altrimenti il drone,
/// l'ultima posizione nota, casa, o niente (spec §9.4).
pub fn center(state: &MapState, data: &FlightData) -> Option<LatLon> {
    if !state.follow {
        if let Some(c) = state.free_center {
            return Some(c);
        }
    }
    match data.fix {
        Fix::Live(p) => Some(p),
        Fix::Last { at, .. } => Some(at),
        Fix::None => data.home,
    }
}

/// L'etichetta di stato del servizio delle tessere (spec §9.6), con il numero HTTP e
/// mai il corpo né l'indirizzo; `None` quando non serve. `disk_writable` falso dice
/// la cache che non si scrive, solo con il servizio in ordine.
pub fn status_text(state: HostState, disk_writable: bool, now: Instant) -> Option<(Icon, String)> {
    match state {
        HostState::Ok => (!disk_writable).then(|| (Icon::File, DISK.to_owned())),
        HostState::Offline => Some((Icon::Alert, OFFLINE.to_owned())),
        HostState::Paused { status, until } => {
            let min = minutes_left(until, now);
            Some((
                Icon::Clock,
                format!(
                    "Il servizio delle mappe non risponde (HTTP {status}): nuove richieste fra {min} min."
                ),
            ))
        }
        HostState::KeyRejected { status } => Some((
            Icon::Lock,
            format!("Chiave ArcGIS rifiutata (HTTP {status}): controllala nelle Impostazioni."),
        )),
        HostState::Invalid => Some((Icon::Alert, INVALID.to_owned())),
    }
}

/// I minuti che mancano a `until`, arrotondati in su, almeno 1.
fn minutes_left(until: Instant, now: Instant) -> u64 {
    until
        .saturating_duration_since(now)
        .as_secs()
        .div_ceil(60)
        .max(1)
}

/// Quanto aspettare perché i minuti di `minutes_left` cambino.
fn until_next_minute(until: Instant, now: Instant) -> Duration {
    let left = until.saturating_duration_since(now);
    let whole = Duration::from_secs((minutes_left(until, now) - 1) * 60);
    left.saturating_sub(whole).max(Duration::from_millis(100))
}

/// Lo stato dei due servizi come lo vede la mappa: dal motore, o in ordine senza
/// motore.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Service {
    /// OpenStreetMap.
    pub(crate) streets: HostState,
    /// Esri, anche quando la mappa mostra Strade: serve a sapere se Satellite si può
    /// avere (`MapState::resolve`).
    pub(crate) esri: HostState,
    /// Falso solo quando il motore ha detto che il disco non si scrive.
    pub(crate) disk_writable: bool,
}

impl Service {
    const FINE: Service = Service {
        streets: HostState::Ok,
        esri: HostState::Ok,
        disk_writable: true,
    };

    fn of(engine: Option<&TileEngine>) -> Service {
        engine.map_or(Service::FINE, |e| Service {
            streets: e.state(Layer::Streets),
            esri: e.state(Layer::Satellite),
            disk_writable: !e.status_known() || e.disk_writable(),
        })
    }

    /// Lo stato del servizio del livello `layer`.
    pub(crate) fn state(&self, layer: Layer) -> HostState {
        match layer {
            Layer::Streets => self.streets,
            Layer::Satellite => self.esri,
        }
    }
}

/// Disegna la mappa nel rettangolo `rect` e dice al motore che cosa è visibile.
/// Restituisce quello che la mappa chiede alla pagina. Senza motore (solo nelle
/// prove) le tessere mancano tutte e il servizio è in ordine. Lo stato del servizio
/// si legge dopo aver raccolto quello che «gc-tiles» ha mandato: un cambio arrivato
/// fra due quadri si scrive nel primo quadro che lo vede (uno arrivato a quadro
/// iniziato sveglia l'interfaccia, come ogni risposta del motore).
pub fn draw_map(
    ui: &mut Ui,
    rect: Rect,
    t: &Tokens,
    state: &mut MapState,
    mut engine: Option<&mut TileEngine>,
    v: &MapView,
) -> Option<MapAction> {
    if let Some(e) = engine.as_deref_mut() {
        e.collect_without_frame();
    }
    let service = Service::of(engine.as_deref());
    state.streets_untried = engine.as_deref().is_some_and(|e| !e.streets_ok());
    draw_with(ui, rect, t, state, engine, service, v)
}

/// `draw_map` con lo stato del servizio dato: le prove della disposizione lo
/// scelgono senza far fallire richieste vere.
pub(crate) fn draw_with(
    ui: &mut Ui,
    rect: Rect,
    t: &Tokens,
    state: &mut MapState,
    mut engine: Option<&mut TileEngine>,
    service: Service,
    v: &MapView,
) -> Option<MapAction> {
    state.resolve(v.key_present, service.esri, service.streets);
    if !rect.is_positive() {
        if let Some(e) = engine.as_deref_mut() {
            e.probe_other(None);
            e.frame(ui.ctx(), state.layer, &[]);
        }
        return None;
    }
    let painter = ui.painter_at(rect);
    let backdrop = painter.add(Shape::Noop);
    let body = ui.interact(rect, ui.scope_id().with("mappa"), Sense::click_and_drag());
    let look = TagLook::of(ui, t);
    // I comandi dove l'utente li vede prima di questo quadro: un trascinamento che
    // parte da uno di loro non sposta la mappa. Poi la disposizione con la vista
    // nuova (la barra di scala dipende dal centro e dallo zoom).
    let controls = Plan::new(ui, rect, &look, state, v, service).controls();
    let panning = handle_pointer(ui, rect, &body, state, v.data, &controls);
    let plan = Plan::new(ui, rect, &look, state, v, service);
    let mut action = None;
    let mut chosen = None;
    plan.home.tag.paint(&painter, &look, plan.home.at);
    if let Some(layers) = &plan.layers {
        if layers.selector {
            let satellite_off = !v.key_present || state.fell_back();
            chosen = layers.draw(ui, &painter, t, &look, state.layer, satellite_off);
        }
        if let Some(reason) = &layers.reason {
            reason.tag.paint(&painter, &look, reason.at);
        }
        if let Some(button) = layers.button {
            if settings_button(ui, button) {
                action = Some(MapAction::OpenSettings);
            }
        }
    }
    draw_north(&painter, &look, plan.column[0]);
    let icons = [Icon::Plus, Icon::Minus, Icon::Center];
    let mut pressed = [false; 3];
    let places = pressed.iter_mut().zip(icons).zip(&plan.column[1..]);
    for (((hit, icon), &r), (name, tip, enabled)) in places.zip(commands(state)) {
        *hit = map_button(ui, &painter, t, &look, r, icon, name, tip, enabled);
    }
    for item in &plan.bottom {
        item.tag.paint(&painter, &look, item.at);
    }
    if let Some(scale) = &plan.scale {
        scale.paint(&painter, &look);
    }
    let link = provider(plan.layer).link;
    let attribution = ui
        .interact(
            plan.attribution_at,
            ui.scope_id().with("mappa-attribuzione"),
            Sense::click(),
        )
        .on_hover_cursor(CursorIcon::PointingHand);
    let attribution = widgets::tip(attribution, link);
    if attribution.clicked() {
        ui.ctx().open_url(egui::OpenUrl::new_tab(link));
    }
    if let Some(centered) = &plan.centered {
        centered.tag.paint(&painter, &look, centered.at);
    }

    // I comandi cambiano la vista del quadro dopo: questo resta tutto della stessa.
    // Prima il motore raccoglie e carica le tessere arrivate, poi si disegnano: una
    // tessera caricata si vede in questo quadro, non in uno che magari non viene.
    let c = center(state, v.data);
    let visible = c.map_or_else(Vec::new, |c| {
        let (tz, size) = tile_view(ui, rect, state.zoom);
        geo::visible_tiles(c, tz, size)
    });
    ask_for_tiles(
        ui,
        state,
        engine.as_deref_mut(),
        service,
        v.key_present,
        &visible,
    );
    let shapes = backdrop_shapes(ui, rect, t, state, engine.as_deref(), v, c);
    painter.set(backdrop, Shape::Vec(shapes));
    repaint_for_time(ui, v.data, state, service);

    if pressed[0] {
        state.zoom = (state.zoom + 1).min(MAX_ZOOM);
    }
    if pressed[1] {
        state.zoom = state.zoom.saturating_sub(1).max(MIN_ZOOM);
    }
    if pressed[2] {
        state.follow = true;
        state.free_center = None;
    }
    if let Some(layer) = chosen {
        state.choose(layer);
        ui.ctx().request_repaint();
    }
    if panning {
        ui.ctx().set_cursor_icon(CursorIcon::Grabbing);
    }
    action
}

/// Il livello delle tessere e la misura della vista in pixel di quel livello (spec
/// §9.1): con 1,5 pixel per punto o più le tessere del livello dopo, a metà misura.
fn tile_view(ui: &Ui, rect: Rect, zoom: u8) -> (u8, (f64, f64)) {
    let tz = geo::tile_zoom(zoom, ui.ctx().pixels_per_point());
    let k = tile_factor(tz, zoom);
    (
        tz,
        (f64::from(rect.width()) * k, f64::from(rect.height()) * k),
    )
}

/// Quanti pixel del livello delle tessere fanno un punto della vista: 2 con 1,5 pixel per
/// punto o più, 1 normalmente, e 1/2 o 1/4 a 20 e 21, dove la vista ingrandisce le tessere
/// del 19 (×2 e ×4).
fn tile_factor(tz: u8, zoom: u8) -> f64 {
    2f64.powi(i32::from(tz) - i32::from(zoom))
}

/// Le tessere da disegnare e il loro posto sullo schermo, con il giro del mondo già
/// fatto da `geo::placed_tiles`.
pub(crate) fn tiles_on_screen(
    center: LatLon,
    zoom: u8,
    ppp: f32,
    rect: Rect,
) -> Vec<(TileId, Rect)> {
    let tz = geo::tile_zoom(zoom, ppp);
    let k = tile_factor(tz, zoom);
    let size = (f64::from(rect.width()) * k, f64::from(rect.height()) * k);
    let (cx, cy) = geo::world_px(center, tz);
    let side = (TILE_PX / k) as f32;
    geo::placed_tiles(center, tz, size)
        .into_iter()
        .map(|p| {
            let dx = ((p.origin.0 - cx) / k) as f32;
            let dy = ((p.origin.1 - cy) / k) as f32;
            let min = rect.center() + vec2(dx, dy);
            (p.tile, Rect::from_min_size(min, Vec2::splat(side)))
        })
        .collect()
}

/// Le tessere, la traccia, casa e il drone (o l'ultima posizione nota), nel posto
/// tenuto sotto le etichette.
fn backdrop_shapes(
    ui: &Ui,
    rect: Rect,
    t: &Tokens,
    state: &MapState,
    engine: Option<&TileEngine>,
    v: &MapView,
    c: Option<LatLon>,
) -> Vec<Shape> {
    let mut shapes = vec![Shape::rect_filled(rect, CornerRadius::ZERO, t.map_land)];
    let Some(c) = c else {
        shapes.push(Shape::rect_stroke(
            rect,
            CornerRadius::ZERO,
            Stroke::new(1.0, t.map_road),
            StrokeKind::Inside,
        ));
        return shapes;
    };
    let ppp = ui.ctx().pixels_per_point();
    let uv = Rect::from_min_max(Pos2::ZERO, pos2(1.0, 1.0));
    for (tile, r) in tiles_on_screen(c, state.zoom, ppp, rect) {
        match engine.and_then(|e| e.texture(state.layer, tile)) {
            Some(tex) => shapes.push(Shape::image(tex.id(), r, uv, Color32::WHITE)),
            // Il quadrato si ferma al bordo della mappa: oltre non si vede, e la riga
            // di stato sopra non ha rettangoli che la attraversano.
            None => shapes.push(Shape::rect_stroke(
                r.intersect(rect),
                CornerRadius::ZERO,
                Stroke::new(1.0, t.map_road),
                StrokeKind::Inside,
            )),
        }
    }
    let scene = Scene::new(rect, c, state.zoom);
    let track = Stroke::new(LINE_W, t.acc.gamma_multiply(TRACK_ALPHA));
    for seg in v.track.iter().filter(|s| s.len() >= 2) {
        let path = geo::unwrap_path(seg, state.zoom);
        let (lo, hi) = path
            .iter()
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| {
                (lo.min(p.0), hi.max(p.0))
            });
        let half = f64::from(LINE_W);
        for shift in scene.shifts((lo - half, hi + half)) {
            let points = path.iter().map(|&p| scene.at(p, shift)).collect();
            shapes.push(Shape::line(points, track));
        }
    }
    if let Some(home) = v.data.home {
        let p = geo::world_px(home, state.zoom);
        for shift in scene.shifts_around(p.0, HOME_R + 2.0) {
            home_mark(&mut shapes, scene.at(p, shift), t);
        }
    }
    match v.data.fix {
        Fix::Live(at) => {
            let p = geo::world_px(at, state.zoom);
            let heading = v.data.heading_deg;
            for shift in scene.shifts_around(p.0, DRONE_R + 6.0) {
                drone_mark(&mut shapes, scene.at(p, shift), heading, t);
            }
        }
        Fix::Last { at, .. } => {
            let p = geo::world_px(at, state.zoom);
            for shift in scene.shifts_around(p.0, DRONE_R) {
                last_mark(&mut shapes, scene.at(p, shift), t);
            }
        }
        Fix::None => {}
    }
    shapes
}

/// La vista in pixel del mondo allo zoom della vista (un punto = un pixel).
struct Scene {
    rect: Rect,
    center: LatLon,
    zoom: u8,
    origin: (f64, f64),
}

impl Scene {
    fn new(rect: Rect, center: LatLon, zoom: u8) -> Scene {
        Scene {
            rect,
            center,
            zoom,
            origin: geo::world_px(center, zoom),
        }
    }

    /// Gli spostamenti con cui un oggetto largo `span` in x tocca la vista.
    fn shifts(&self, span: (f64, f64)) -> Vec<f64> {
        geo::world_shifts(self.center, self.zoom, f64::from(self.rect.width()), span)
    }

    fn shifts_around(&self, x: f64, r: f32) -> Vec<f64> {
        self.shifts((x - f64::from(r), x + f64::from(r)))
    }

    /// Il punto del mondo `p`, spostato di `shift`, sullo schermo.
    fn at(&self, p: (f64, f64), shift: f64) -> Pos2 {
        let dx = (p.0 + shift - self.origin.0) as f32;
        let dy = (p.1 - self.origin.1) as f32;
        self.rect.center() + vec2(dx, dy)
    }
}

/// Il contorno del quadricottero X visto dall'alto attorno a `c`, girato di `rot`
/// gradi: quattro lobi sulle diagonali (i bracci e le eliche).
fn quad_outline(c: Pos2, rot_deg: f32) -> Vec<Pos2> {
    (0..DRONE_POINTS)
        .map(|i| {
            let a = i as f32 / DRONE_POINTS as f32 * std::f32::consts::TAU;
            let lobe = (2.0 * (a - std::f32::consts::FRAC_PI_4))
                .cos()
                .abs()
                .powi(3);
            let r = DRONE_R * (0.42 + 0.58 * lobe);
            let b = a + rot_deg.to_radians();
            pos2(c.x + r * b.sin(), c.y - r * b.cos())
        })
        .collect()
}

/// Il drone: il contorno in `*-set` 2 px e, con la prua nota, la sua linea.
fn drone_mark(shapes: &mut Vec<Shape>, c: Pos2, heading: Option<f32>, t: &Tokens) {
    let stroke = Stroke::new(LINE_W, t.acc);
    let rot = heading.unwrap_or(0.0);
    shapes.push(Shape::closed_line(quad_outline(c, rot), stroke));
    if let Some(h) = heading {
        let dir = vec2(h.to_radians().sin(), -h.to_radians().cos());
        shapes.push(Shape::line_segment([c, c + dir * (DRONE_R + 6.0)], stroke));
    }
}

/// L'ultima posizione nota: lo stesso contorno, vuoto e tratteggiato, in testo 2,
/// senza la prua (non si sa).
fn last_mark(shapes: &mut Vec<Shape>, c: Pos2, t: &Tokens) {
    let mut points = quad_outline(c, 0.0);
    if let Some(first) = points.first().copied() {
        points.push(first);
    }
    shapes.extend(Shape::dashed_line(
        &points,
        Stroke::new(LINE_W, t.tx2),
        DASH,
        DASH_GAP,
    ));
}

/// Casa: il cerchio con la «H», fondo pannello e bordo testo.
fn home_mark(shapes: &mut Vec<Shape>, c: Pos2, t: &Tokens) {
    shapes.push(Shape::circle_filled(c, HOME_R, t.panel));
    shapes.push(Shape::circle_stroke(c, HOME_R, Stroke::new(1.5, t.tx)));
    let ink = Stroke::new(LINE_W, t.tx);
    let (w, h) = (4.5, 6.0);
    shapes.push(Shape::line_segment(
        [c + vec2(-w, -h), c + vec2(-w, h)],
        ink,
    ));
    shapes.push(Shape::line_segment([c + vec2(w, -h), c + vec2(w, h)], ink));
    shapes.push(Shape::line_segment(
        [c + vec2(-w, 0.0), c + vec2(w, 0.0)],
        ink,
    ));
}

/// Trascinare con il tasto sinistro sposta la mappa e toglie «segui», tranne quando
/// la pressione è partita da uno dei `controls` (egui dà il clic al comando e il
/// trascinamento alla mappa sotto); la rotella cambia un livello per scatto, attorno
/// al drone (segui) o al puntatore (libera). Dice se la mappa si sta trascinando.
fn handle_pointer(
    ui: &Ui,
    rect: Rect,
    body: &egui::Response,
    state: &mut MapState,
    data: &FlightData,
    controls: &[Rect],
) -> bool {
    let Some(c) = center(state, data) else {
        return false;
    };
    let mut c = c;
    let on_control = ui
        .input(|i| i.pointer.press_origin())
        .is_some_and(|p| controls.iter().any(|r| r.contains(p)));
    let panning = body.dragged_by(PointerButton::Primary) && !on_control;
    if panning {
        let d = body.drag_delta();
        if d != Vec2::ZERO {
            let (x, y) = geo::world_px(c, state.zoom);
            if let Some(p) = geo::lat_lon(x - f64::from(d.x), y - f64::from(d.y), state.zoom) {
                state.follow = false;
                state.free_center = Some(p);
                c = p;
            }
        }
    }
    let pointer = ui.input(|i| i.pointer.hover_pos());
    if !pointer.is_some_and(|p| rect.contains(p)) {
        return panning;
    }
    let steps = ui.input(|i| wheel_steps(&i.events, &mut state.wheel_points));
    if steps != 0 {
        let anchor = if state.follow {
            None
        } else {
            pointer.map(|p| p - rect.center())
        };
        zoom_by(state, c, steps, anchor);
    }
    panning
}

/// Gli scatti della rotella in un quadro: uno per evento a righe o a pagine; i punti
/// si sommano in `acc` e fanno uno scatto ogni `WHEEL_STEP_POINTS`. Positivo =
/// ingrandire.
pub(super) fn wheel_steps(events: &[Event], acc: &mut f32) -> i32 {
    let mut steps = 0;
    for e in events {
        if let Event::MouseWheel { unit, delta, .. } = e {
            match unit {
                MouseWheelUnit::Line | MouseWheelUnit::Page => {
                    if delta.y > 0.0 {
                        steps += 1;
                    } else if delta.y < 0.0 {
                        steps -= 1;
                    }
                }
                MouseWheelUnit::Point => {
                    *acc += delta.y;
                    while *acc >= WHEEL_STEP_POINTS {
                        *acc -= WHEEL_STEP_POINTS;
                        steps += 1;
                    }
                    while *acc <= -WHEEL_STEP_POINTS {
                        *acc += WHEEL_STEP_POINTS;
                        steps -= 1;
                    }
                }
            }
        }
    }
    steps
}

/// Cambia lo zoom di `steps` livelli, fra `MIN_ZOOM` e `MAX_ZOOM`. Con `anchor` (lo
/// scarto del puntatore dal centro della mappa) il punto sotto il puntatore resta
/// sotto il puntatore.
fn zoom_by(state: &mut MapState, c: LatLon, steps: i32, anchor: Option<Vec2>) {
    let wanted = (i32::from(state.zoom) + steps).clamp(i32::from(MIN_ZOOM), i32::from(MAX_ZOOM));
    let Ok(new) = u8::try_from(wanted) else {
        return;
    };
    if new == state.zoom {
        return;
    }
    if let Some(off) = anchor {
        let (ox, oy) = (f64::from(off.x), f64::from(off.y));
        let (x, y) = geo::world_px(c, state.zoom);
        let kept = geo::lat_lon(x + ox, y + oy, state.zoom)
            .map(|p| geo::world_px(p, new))
            .and_then(|(px, py)| geo::lat_lon(px - ox, py - oy, new));
        if let Some(nc) = kept {
            state.free_center = Some(nc);
        }
    }
    state.zoom = new;
}

/// Dice al motore le tessere visibili (nessuna senza centro), che raccoglie e carica
/// quelle arrivate; chiede il quadro dopo finché ne restano da caricare e, finché ne
/// mancano di una vista nuova con il servizio in ordine, un ridisegno adagio.
fn ask_for_tiles(
    ui: &Ui,
    state: &mut MapState,
    engine: Option<&mut TileEngine>,
    service: Service,
    key_present: bool,
    visible: &[TileId],
) {
    let Some(engine) = engine else {
        return;
    };
    // Una tessera della vista all'altro servizio, per sapere se risponde di nuovo.
    let probe = state
        .wants_probe(key_present, service.esri, service.streets)
        .then(|| visible.first().copied())
        .flatten();
    engine.probe_other(probe);
    engine.frame(ui.ctx(), state.layer, visible);
    // Un quadro carica al più 4 tessere: il motore ha svegliato l'interfaccia una
    // volta, e le altre aspettano il quadro dopo, che va chiesto qui.
    if engine.has_pending() {
        ui.ctx().request_repaint();
    }
    let now = ui.input(|i| i.time);
    let changed = state
        .asked
        .as_ref()
        .is_none_or(|(l, v, _)| *l != state.layer || v.as_slice() != visible);
    if changed {
        state.asked = Some((state.layer, visible.to_vec(), now));
    }
    let since = state.asked.as_ref().map_or(now, |a| a.2);
    let missing = visible
        .iter()
        .any(|t| engine.texture(state.layer, *t).is_none());
    if missing && service.state(state.layer) == HostState::Ok && now - since < WAIT_FOR_TILES_S {
        ui.ctx().request_repaint_after(WAIT_REPAINT);
    }
}

/// I testi che cambiano con il tempo e non con i dati: l'età dell'ultima posizione
/// (al secondo) e l'attesa di un servizio fermo (al minuto).
fn repaint_for_time(ui: &Ui, data: &FlightData, state: &MapState, service: Service) {
    if let Fix::Last { age, .. } = data.fix {
        let next = Duration::from_secs(1)
            .saturating_sub(Duration::from_nanos(u64::from(age.subsec_nanos())));
        ui.ctx()
            .request_repaint_after(next.max(Duration::from_millis(10)));
    }
    // Anche la nota di Esri fermo, quando la mappa mostra Strade al suo posto.
    let esri = state.fell_back().then_some(service.esri);
    for host in [Some(service.state(state.layer)), esri]
        .into_iter()
        .flatten()
    {
        if let HostState::Paused { until, .. } = host {
            ui.ctx()
                .request_repaint_after(until_next_minute(until, Instant::now()));
        }
    }
}

/// L'etichetta di casa (spec §9.3): «Casa N m · NNN°», «Casa N m · —» senza
/// direzione, «Casa —» senza casa o senza posizione; da disarmati, accanto, «Disarmato:
/// nessun volo in corso»; da armati, quando l'HUD non lo mostra, il tempo da armato.
pub(crate) fn home_line(data: &FlightData, armed_for: Option<&str>) -> String {
    let mut s = match (data.home, data.home_distance_m) {
        (Some(_), Some(d)) => {
            let bearing = data.home_bearing_deg.map_or_else(
                || MISSING.to_owned(),
                |b| format!("{:03.0}°", b.round().rem_euclid(360.0)),
            );
            format!("Casa {} m · {bearing}", num(Some(f64::from(d)), 0))
        }
        _ => format!("Casa {MISSING}"),
    };
    let extra = match data.armed {
        Some(false) => Some(DISARMED),
        _ => armed_for,
    };
    if let Some(extra) = extra {
        s.push_str(" · ");
        s.push_str(extra);
    }
    s
}

/// L'etichetta dell'ultima posizione nota: l'ora e l'età.
pub(crate) fn last_line(wall: std::time::SystemTime, age: Duration) -> String {
    format!(
        "{LAST_KNOWN} · {} (da {})",
        crate::fmt::clock(wall),
        age_text(age)
    )
}

/// Un'età in secondi, minuti o ore interi.
fn age_text(age: Duration) -> String {
    let s = age.as_secs();
    match s {
        0..60 => format!("{s} s"),
        60..3600 => format!("{} min", s / 60),
        _ => format!("{} h", s / 3600),
    }
}

/// La lunghezza tonda della barra di scala: «20 m», «1 km», «0,5 m».
pub(crate) fn length_text(m: f64) -> String {
    let (v, unit) = if m >= 1000.0 {
        (m / 1000.0, "km")
    } else {
        (m, "m")
    };
    let decimals = if v >= 1.0 {
        0
    } else {
        (-v.log10().floor()).clamp(0.0, 9.0) as usize
    };
    format!("{} {unit}", num(Some(v), decimals))
}

/// I colori delle etichette sopra la mappa (`overlay-tag` di DESIGN.md, i token
/// `overlay`): scuro semitrasparente nel tema scuro, chiaro al 90 % con il filetto nel
/// tema chiaro.
#[derive(Clone, Copy)]
pub(super) struct TagLook {
    pub(super) fill: Color32,
    pub(super) stroke: Stroke,
    pub(super) ink: Color32,
}

impl TagLook {
    pub(super) fn of(ui: &Ui, t: &Tokens) -> TagLook {
        let stroke = if ui.visuals().dark_mode {
            Stroke::NONE
        } else {
            Stroke::new(1.0, t.line)
        };
        TagLook {
            fill: t.overlay,
            stroke,
            ink: t.overlay_ink,
        }
    }
}

/// Un'etichetta: il testo a capo fra le parole e, se c'è, l'icona prima.
pub(super) struct Tag {
    pub(super) galley: Arc<Galley>,
    icon: Option<(Icon, Color32)>,
    pub(super) size: Vec2,
}

impl Tag {
    pub(super) fn new(
        ui: &Ui,
        text: &str,
        font: egui::FontId,
        ink: Color32,
        icon: Option<(Icon, Color32)>,
        max_w: f32,
    ) -> Tag {
        let icon_w = if icon.is_some() { ICON + ICON_GAP } else { 0.0 };
        let wrap = (max_w - 2.0 * PAD_X - icon_w).max(1.0);
        let galley = ui.painter().layout(text.to_owned(), font, ink, wrap);
        let size = vec2(
            galley.size().x + 2.0 * PAD_X + icon_w,
            galley.size().y.max(ICON) + 2.0 * PAD_Y,
        );
        Tag { galley, icon, size }
    }

    pub(super) fn paint(&self, p: &Painter, look: &TagLook, at: Pos2) -> Rect {
        let rect = Rect::from_min_size(at, self.size);
        p.rect(
            rect,
            CornerRadius::same(6),
            look.fill,
            look.stroke,
            StrokeKind::Inside,
        );
        let mut x = rect.left() + PAD_X;
        let top = rect.top() + PAD_Y;
        if let Some((icon, color)) = self.icon {
            let row = self.galley.size().y / self.galley.rows.len().max(1) as f32;
            let r = Rect::from_min_size(pos2(x, top + (row - ICON) / 2.0), Vec2::splat(ICON));
            widgets::paint_icon(p, r, icon, color);
            x += ICON + ICON_GAP;
        }
        p.galley(pos2(x, top), self.galley.clone(), look.ink);
        rect
    }
}

/// Un'etichetta nello stile di quelle della mappa (`overlay-tag`), in alto a sinistra
/// nel rettangolo `rect` a `inset` dai bordi, a capo fra le parole entro la sua
/// larghezza: la vista 3D del simulatore la usa per «Ambiente simulato» e per il
/// testo della vista che non c'è. L'icona ha il colore `tone`, quello del testo
/// senza. Restituisce dove l'ha disegnata.
pub(super) fn corner_tag(
    ui: &Ui,
    t: &Tokens,
    rect: Rect,
    text: &str,
    icon: Icon,
    tone: Option<Color32>,
    inset: f32,
) -> Rect {
    let look = TagLook::of(ui, t);
    let tag = Tag::new(
        ui,
        text,
        Face::Medium.font(TAG_FONT),
        look.ink,
        Some((icon, tone.unwrap_or(look.ink))),
        (rect.width() - 2.0 * inset).max(1.0),
    );
    tag.paint(&ui.painter_at(rect), &look, rect.min + Vec2::splat(inset))
}

/// La misura dell'etichetta che `corner_tag` disegnerebbe con lo stesso testo e la
/// stessa icona nel rettangolo `rect`, senza disegnarla.
pub(super) fn corner_tag_size(
    ui: &Ui,
    t: &Tokens,
    rect: Rect,
    text: &str,
    icon: Icon,
    inset: f32,
) -> Vec2 {
    let look = TagLook::of(ui, t);
    Tag::new(
        ui,
        text,
        Face::Medium.font(TAG_FONT),
        look.ink,
        Some((icon, look.ink)),
        (rect.width() - 2.0 * inset).max(1.0),
    )
    .size
}

/// Un'etichetta e il suo posto.
struct Placed {
    tag: Tag,
    at: Pos2,
}

/// Il selettore dei livelli, con il suo motivo quando Satellite è spento o sostituito
/// da Strade.
struct Layers {
    /// L'etichetta che contiene l'icona dei livelli e il selettore.
    rect: Rect,
    /// Il selettore c'è: una mappa troppo bassa lo toglie (`Top`), con o senza motivo.
    selector: bool,
    labels: bool,
    reason: Option<Placed>,
    button: Option<Rect>,
}

/// Che cosa sta sotto l'etichetta di casa, dal più completo (l'ordine in cui cade è
/// quello della scelta in `Plan::new`): il selettore con il suo motivo, il motivo
/// con il suo pulsante, il solo testo del motivo, o niente.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Top {
    Selector,
    Reason,
    ReasonText,
    /// Nemmeno il motivo: solo senza chiave, quando la mappa è troppo bassa (le
    /// Impostazioni dicono a che cosa serve la chiave).
    Nothing,
}

/// Le scelte del selettore: senza icone, che dice l'icona dei livelli accanto.
const LAYER_OPTIONS: [(Option<Icon>, &str); 2] = [(None, STREETS), (None, SATELLITE)];

impl Layers {
    /// Disegna il selettore; restituisce il livello scelto, se cambia.
    fn draw(
        &self,
        ui: &mut Ui,
        p: &Painter,
        t: &Tokens,
        look: &TagLook,
        layer: Layer,
        satellite_off: bool,
    ) -> Option<Layer> {
        p.rect(
            self.rect,
            CornerRadius::same(6),
            look.fill,
            look.stroke,
            StrokeKind::Inside,
        );
        let icon = Rect::from_min_size(
            pos2(self.rect.left() + PAD_X, self.rect.center().y - ICON / 2.0),
            Vec2::splat(ICON),
        );
        widgets::paint_icon(p, icon, Icon::Layers, look.ink);
        let seg = Rect::from_min_max(
            pos2(icon.right() + ICON_GAP, self.rect.top() + LAYER_PAD),
            pos2(
                self.rect.right() - LAYER_PAD,
                self.rect.bottom() - LAYER_PAD,
            ),
        );
        let selected = usize::from(layer == Layer::Satellite);
        let off = satellite_off.then_some(1);
        let chosen = ui
            .scope_builder(
                UiBuilder::new()
                    .max_rect(seg)
                    .layout(Layout::left_to_right(egui::Align::Center)),
                |ui| widgets::segmented_with_off(ui, t, &LAYER_OPTIONS, selected, self.labels, off),
            )
            .inner;
        chosen.map(|i| {
            if i == 1 {
                Layer::Satellite
            } else {
                Layer::Streets
            }
        })
    }
}

/// La barra di scala, nella sua etichetta.
struct Scale {
    rect: Rect,
    bar_px: f32,
    galley: Arc<Galley>,
}

impl Scale {
    fn paint(&self, p: &Painter, look: &TagLook) {
        p.rect(
            self.rect,
            CornerRadius::same(6),
            look.fill,
            look.stroke,
            StrokeKind::Inside,
        );
        let y = self.rect.center().y;
        let x0 = self.rect.left() + PAD_X;
        let x1 = x0 + self.bar_px;
        let ink = Stroke::new(LINE_W, look.ink);
        p.line_segment([pos2(x0, y), pos2(x1, y)], ink);
        for x in [x0, x1] {
            p.line_segment(
                [pos2(x, y - SCALE_TICK / 2.0), pos2(x, y + SCALE_TICK / 2.0)],
                ink,
            );
        }
        let at = pos2(x1 + ICON_GAP, y - self.galley.size().y / 2.0);
        p.galley(at, self.galley.clone(), look.ink);
    }
}

/// Dove va ogni etichetta in questo quadro.
struct Plan {
    layer: Layer,
    home: Placed,
    layers: Option<Layers>,
    /// Il nord e i tre comandi, dall'alto.
    column: [Rect; 4],
    /// Le etichette in basso a sinistra (ultima posizione nota, stato) e
    /// l'attribuzione, dall'alto.
    bottom: Vec<Placed>,
    attribution_at: Rect,
    scale: Option<Scale>,
    centered: Option<Placed>,
}

/// Il pulsante «Apri Impostazioni» nel posto dato.
fn settings_button(ui: &mut Ui, r: Rect) -> bool {
    let text = RichText::new(OPEN_SETTINGS).font(Face::Semibold.font(TAG_FONT));
    ui.put(r, Button::new(text).min_size(r.size())).clicked()
}

/// La larghezza del pulsante «Apri Impostazioni».
fn settings_width(ui: &Ui) -> f32 {
    let galley = ui.painter().layout_no_wrap(
        OPEN_SETTINGS.to_owned(),
        Face::Semibold.font(TAG_FONT),
        Color32::PLACEHOLDER,
    );
    galley.size().x + 2.0 * ui.spacing().button_padding.x + 2.0
}

impl Plan {
    fn new(
        ui: &Ui,
        rect: Rect,
        look: &TagLook,
        state: &MapState,
        v: &MapView,
        service: Service,
    ) -> Plan {
        let tag_font = Face::Medium.font(TAG_FONT);
        let left = rect.left() + EDGE;
        let col_x = rect.right() - EDGE - BUTTON;
        let narrow = (col_x - COLUMN_GAP - left).max(1.0);
        let wide = (rect.width() - 2.0 * EDGE).max(1.0);
        let mut column = [Rect::NOTHING; 4];
        for (i, r) in column.iter_mut().enumerate() {
            let y = rect.top() + EDGE + i as f32 * (BUTTON + BUTTON_GAP);
            *r = Rect::from_min_size(pos2(col_x, y), Vec2::splat(BUTTON));
        }
        let column_bottom = column[3].bottom();
        let c = center(state, v.data);

        // In alto a sinistra: casa, poi i livelli con il loro motivo.
        let home = Tag::new(
            ui,
            &home_line(v.data, v.armed_for_text),
            tag_font.clone(),
            look.ink,
            Some((Icon::Home, look.ink)),
            narrow,
        );
        let home_end = rect.top() + EDGE + home.size.y;
        let labels_w = widgets::segmented_width(ui, &LAYER_OPTIONS, 0, true);
        let icons_w = widgets::segmented_width(ui, &LAYER_OPTIONS, 0, false);
        let row_extra = PAD_X + ICON + ICON_GAP + LAYER_PAD;
        let labels = row_extra + labels_w <= narrow;
        let seg_w = if labels { labels_w } else { icons_w };
        let layer_row = vec2(row_extra + seg_w, SEGMENTED_H + 2.0 * LAYER_PAD);
        let layer = state.layer;
        let note = reason_of(state, v.key_present, service.esri, Instant::now());
        let reason = note.map(|n| {
            let tag = Tag::new(
                ui,
                &n.text,
                tag_font.clone(),
                look.ink,
                Some((n.icon, look.ink)),
                narrow,
            );
            (tag, n.settings)
        });
        let button_w = settings_width(ui).min(narrow);
        // L'altezza del motivo, con il suo pulsante se la scelta lo tiene, sotto il
        // selettore o, senza, sotto casa.
        let reason_h = |button: bool| {
            reason.as_ref().map_or(0.0, |(r, settings)| {
                let button_h = if *settings && button {
                    STACK_GAP + BUTTON
                } else {
                    0.0
                };
                STACK_GAP + r.size.y + button_h
            })
        };
        let top_h = |top: Top| match top {
            Top::Selector => STACK_GAP + layer_row.y + reason_h(true),
            Top::Reason => reason_h(true),
            Top::ReasonText => reason_h(false),
            Top::Nothing => 0.0,
        };

        // In basso: l'attribuzione, la barra di scala, l'ultima posizione, lo stato.
        let status = c
            .and_then(|_| status_text(service.state(layer), service.disk_writable, Instant::now()));
        let last = match v.data.fix {
            Fix::Last { wall, age, .. } => Some(last_line(wall, age)),
            Fix::Live(_) | Fix::None => None,
        };
        let bottom_tags = |w: f32, with_status: bool| -> (Tag, Vec<Tag>) {
            let attribution = Tag::new(
                ui,
                provider(layer).attribution,
                Face::Body.font(NOTE_FONT),
                look.ink,
                None,
                w,
            );
            let mut upper = Vec::new();
            if let Some(text) = &last {
                upper.push(Tag::new(ui, text, tag_font.clone(), look.ink, None, w));
            }
            if let Some((icon, text)) = status.as_ref().filter(|_| with_status) {
                upper.push(Tag::new(
                    ui,
                    text,
                    tag_font.clone(),
                    look.ink,
                    Some((*icon, look.ink)),
                    w,
                ));
            }
            (attribution, upper)
        };
        let stack_h = |tags: &(Tag, Vec<Tag>), scale: bool| -> f32 {
            let mut h = tags.0.size.y;
            if scale {
                h += STACK_GAP + SCALE_H;
            }
            for t in &tags.1 {
                h += STACK_GAP + t.size.y;
            }
            h
        };
        // Il motivo senza posizione, largo quanto la mappa o, quando arriva all'altezza
        // dei comandi (una mappa bassa), quanto la colonna a sinistra dei comandi.
        let centered_tag = |w: f32| {
            c.is_none().then(|| {
                Tag::new(
                    ui,
                    NO_POSITION,
                    tag_font.clone(),
                    look.ink,
                    Some((Icon::Gps, look.ink)),
                    w,
                )
            })
        };
        let (centered_wide, centered_narrow) = (centered_tag(wide), centered_tag(narrow));
        let middle = centered_narrow
            .as_ref()
            .map_or(0.0, |t| t.size.y + 2.0 * STACK_GAP);

        // L'ordine in cui una mappa bassa lascia cadere i testi, il meno importante per
        // primo, scritto qui e basta: la barra di scala; il selettore (a Satellite si
        // torna dalle Impostazioni, che la predefinita la cambiano); il pulsante «Apri
        // Impostazioni» del motivo; il motivo della chiave che manca, che le Impostazioni
        // spiegano; l'etichetta dello stato del servizio delle tessere, che il motivo e
        // la mappa vuota già fanno capire. Non cadono mai: la nota di Satellite
        // sostituito da Strade (chiave rifiutata, Esri che non risponde), l'attribuzione
        // e l'ultima posizione. Il selettore cede anche quando non c'è nessun motivo, e
        // allora non lascia niente al suo posto. Se nemmeno l'ultima sta (una mappa
        // sotto `MIN_HEIGHT`, che la pagina non dà) si prende comunque: senza motivo il
        // selettore, con il motivo il suo testo, senza l'etichetta di stato.
        let base = rect.bottom() - EDGE;
        let evaluate = |top: Top, with_scale: bool, with_status: bool| {
            let with_scale = with_scale && c.is_some();
            let wide_tags = bottom_tags(wide, with_status);
            let wide_h = stack_h(&wide_tags, with_scale);
            // La barra di scala sta a destra, sotto la colonna dei comandi: solo con
            // la pila larga, che comincia sotto la colonna. Con quella stretta, a
            // sinistra dei comandi, la barra li toccherebbe e non c'è.
            let (tags, h, with_scale) = if base - wide_h >= column_bottom + STACK_GAP {
                (wide_tags, wide_h, with_scale)
            } else {
                let narrow_tags = bottom_tags(narrow, with_status);
                let h = stack_h(&narrow_tags, false);
                (narrow_tags, h, false)
            };
            let top_end = home_end + top_h(top);
            let fits = top_end + STACK_GAP + middle <= base - h;
            (fits, (top, with_scale, tags, top_end, base - h))
        };
        let last = match (reason.is_some(), v.key_present) {
            (false, _) => Top::Selector,
            (true, true) => Top::ReasonText,
            (true, false) => Top::Nothing,
        };
        let (_, mut choice) = evaluate(last, false, false);
        let steps = [
            (Top::Selector, true, true),
            (Top::Selector, false, true),
            (Top::Reason, false, true),
            (Top::ReasonText, false, true),
            (Top::Nothing, false, true),
        ];
        for (top, with_scale, with_status) in steps {
            let allowed = match top {
                Top::Selector => true,
                Top::Reason | Top::ReasonText => true,
                Top::Nothing => !v.key_present,
            };
            if !allowed {
                continue;
            }
            let (fits, candidate) = evaluate(top, with_scale, with_status);
            if fits {
                choice = candidate;
                break;
            }
        }
        let (top, with_scale, (attribution, upper), top_end, bottom_top) = choice;

        let home = Placed {
            tag: home,
            at: pos2(left, rect.top() + EDGE),
        };
        let selector = top == Top::Selector;
        let layers = (top != Top::Nothing && (selector || reason.is_some())).then(|| {
            let row = Rect::from_min_size(pos2(left, home_end + STACK_GAP), layer_row);
            let mut y = if selector {
                row.bottom() + STACK_GAP
            } else {
                home_end + STACK_GAP
            };
            let mut settings = false;
            let reason = reason.map(|(tag, button)| {
                let placed = Placed {
                    at: pos2(left, y),
                    tag,
                };
                y += placed.tag.size.y + STACK_GAP;
                settings = button && top != Top::ReasonText;
                placed
            });
            let button =
                settings.then(|| Rect::from_min_size(pos2(left, y), vec2(button_w, BUTTON)));
            Layers {
                rect: row,
                selector,
                labels,
                reason,
                button,
            }
        });

        // Dall'alto in giù, partendo da `bottom_top`.
        let mut y = bottom_top;
        let mut bottom = Vec::new();
        for tag in upper {
            let h = tag.size.y;
            bottom.push(Placed {
                tag,
                at: pos2(left, y),
            });
            y += h + STACK_GAP;
        }
        let scale = if with_scale {
            let s = c.and_then(|c| scale_of(ui, rect, look, c, state.zoom, y));
            y += SCALE_H + STACK_GAP;
            s
        } else {
            None
        };
        let attribution_rect = Rect::from_min_size(
            pos2(rect.right() - EDGE - attribution.size.x, y),
            attribution.size,
        );
        bottom.push(Placed {
            at: attribution_rect.min,
            tag: attribution,
        });
        let mid = (top_end + bottom_top) / 2.0;
        let clear_of_column = |t: &Tag| mid - t.size.y / 2.0 >= column_bottom + STACK_GAP;
        let centered = match (centered_wide, centered_narrow) {
            (Some(tag), _) if clear_of_column(&tag) => Some(Placed {
                at: pos2(rect.center().x - tag.size.x / 2.0, mid - tag.size.y / 2.0),
                tag,
            }),
            (_, Some(tag)) => {
                let x = left + (narrow - tag.size.x) / 2.0;
                Some(Placed {
                    at: pos2(x, mid - tag.size.y / 2.0),
                    tag,
                })
            }
            _ => None,
        };
        Plan {
            layer,
            home,
            layers,
            column,
            bottom,
            attribution_at: attribution_rect,
            scale,
            centered,
        }
    }
}

impl Plan {
    /// I posti che rispondono al puntatore: i tre comandi (anche spenti), il
    /// selettore dei livelli, i pulsanti «Apri Impostazioni» e l'attribuzione.
    fn controls(&self) -> Vec<Rect> {
        let mut all = self.column[1..].to_vec();
        if let Some(layers) = &self.layers {
            if layers.selector {
                all.push(layers.rect);
            }
            all.extend(layers.button);
        }
        all.push(self.attribution_at);
        all
    }
}

/// La nota sotto il selettore: Satellite non si può avere o la mappa è passata da sola
/// a Strade.
struct Note {
    icon: Icon,
    text: String,
    /// Il pulsante «Apri Impostazioni»: la causa si sistema lì (la chiave).
    settings: bool,
}

/// Il motivo di Satellite spento o sostituito da Strade, una nota per causa: senza
/// chiave sempre (Satellite è spento, anche se Strade è la mappa voluta); poi, solo
/// se la mappa è passata da sola a Strade, quello che Esri dice (`esri`). Mai il solo
/// colore: icona e parole, con il numero HTTP ma senza chiave né indirizzo.
fn reason_of(state: &MapState, key_present: bool, esri: HostState, now: Instant) -> Option<Note> {
    if !key_present {
        return Some(Note {
            icon: Icon::Lock,
            text: NO_KEY.to_owned(),
            settings: true,
        });
    }
    if !state.fell_back() {
        return None;
    }
    let (icon, text, settings) = match esri {
        HostState::Ok => return None,
        HostState::KeyRejected { status } => (
            Icon::Lock,
            format!("Chiave ArcGIS rifiutata (HTTP {status}): mappa su Strade."),
            true,
        ),
        HostState::Offline => (Icon::Alert, ESRI_OFFLINE.to_owned(), false),
        HostState::Paused { status, until } => (
            Icon::Clock,
            format!(
                "Esri non risponde (HTTP {status}), riprova fra {} min: mappa su Strade.",
                minutes_left(until, now)
            ),
            false,
        ),
        HostState::Invalid => (Icon::Alert, ESRI_INVALID.to_owned(), false),
    };
    Some(Note {
        icon,
        text,
        settings,
    })
}

/// La barra di scala allo zoom della vista, a destra, alla riga `y`.
fn scale_of(ui: &Ui, rect: Rect, look: &TagLook, c: LatLon, zoom: u8, y: f32) -> Option<Scale> {
    let (m, px) = geo::scale_bar(geo::meters_per_px(c, zoom), SCALE_MAX)?;
    let galley = ui
        .painter()
        .layout_no_wrap(length_text(m), Face::Num.font(NOTE_FONT), look.ink);
    let bar_px = px as f32;
    let w = PAD_X + bar_px + ICON_GAP + galley.size().x + PAD_X;
    let r = Rect::from_min_size(pos2(rect.right() - EDGE - w, y), vec2(w, SCALE_H));
    Some(Scale {
        rect: r,
        bar_px,
        galley,
    })
}

/// Il nord: la freccia e la «N» in un quadrato come i comandi.
fn draw_north(p: &Painter, look: &TagLook, r: Rect) {
    p.rect(
        r,
        CornerRadius::same(6),
        look.fill,
        look.stroke,
        StrokeKind::Inside,
    );
    let x = r.center().x;
    p.add(Shape::convex_polygon(
        vec![
            pos2(x, r.top() + 3.0),
            pos2(x + 4.0, r.top() + 10.0),
            pos2(x - 4.0, r.top() + 10.0),
        ],
        look.ink,
        Stroke::NONE,
    ));
    p.text(
        pos2(x, r.top() + 12.0),
        Align2::CENTER_TOP,
        NORTH,
        Face::Semibold.font(11.0),
        look.ink,
    );
}

/// I tre comandi, dall'alto: il nome (anche l'id), il tooltip e se si possono
/// usare. Spento, il tooltip dice perché: lo stato non lo dice solo il colore.
fn commands(state: &MapState) -> [(&'static str, &'static str, bool); 3] {
    [
        (ZOOM_IN, ZOOM_IN, ZOOM_IN_OFF, state.zoom < MAX_ZOOM),
        (ZOOM_OUT, ZOOM_OUT, ZOOM_OUT_OFF, state.zoom > MIN_ZOOM),
        (CENTER, CENTER, CENTER_OFF, !state.follow),
    ]
    .map(|(name, on, off, enabled)| (name, if enabled { on } else { off }, enabled))
}

/// Un comando da 28 px con l'icona e il tooltip `tip`; spento in testo 3, senza
/// clic. Dice se è stato premuto.
#[expect(
    clippy::too_many_arguments,
    reason = "il comando e il suo aspetto, tutti diversi"
)]
fn map_button(
    ui: &mut Ui,
    p: &Painter,
    t: &Tokens,
    look: &TagLook,
    r: Rect,
    icon: Icon,
    name: &str,
    tip: &str,
    enabled: bool,
) -> bool {
    let sense = if enabled {
        Sense::click()
    } else {
        Sense::hover()
    };
    let resp = widgets::tip(
        ui.interact(r, ui.scope_id().with(("mappa-comando", name)), sense),
        tip,
    );
    let stroke = if enabled && resp.hovered() {
        Stroke::new(1.0, t.acc)
    } else {
        look.stroke
    };
    p.rect(
        r,
        CornerRadius::same(6),
        look.fill,
        stroke,
        StrokeKind::Inside,
    );
    let color = if enabled { look.ink } else { t.tx3 };
    widgets::paint_icon(
        p,
        Rect::from_center_size(r.center(), Vec2::splat(ICON)),
        icon,
        color,
    );
    enabled && resp.clicked()
}

#[cfg(test)]
pub(super) mod tests {
    use std::time::SystemTime;

    use eframe::egui::epaint::{ClippedShape, ColorMode, RectShape};
    use eframe::egui::{FullOutput, Modifiers, MouseWheelSource, RawInput, TouchPhase};
    use gc_core::flight::geo::MAX_TILE_ZOOM;
    use gc_core::flight::view::{Att, EkfVerdict, LinkPhase, Remaining};

    use super::*;
    use crate::testkit::{self, Shot, SCALES};
    use crate::theme::{tokens, ThemeKind};
    use crate::tiles::fake::FakeServer;

    /// Il testo `what` disegnato intero, anche se va a capo.
    pub(in crate::pages::volo) fn find<'a>(
        shot: &'a Shot,
        what: &str,
    ) -> Option<&'a testkit::Drawn> {
        let squeeze = |s: &str| s.split_whitespace().collect::<String>();
        shot.texts
            .iter()
            .find(|d| squeeze(&d.text) == squeeze(what))
    }

    /// Le regole della mappa nel rettangolo `map` di un disegno: quelle dei disegni con
    /// le scritte sopra (`check_overlay`: ogni testo intero, dentro la mappa, nessuno
    /// sopra un altro o sopra un'icona) sul pezzo della mappa, e l'attribuzione del
    /// livello `layer` intera, dentro la mappa, senza nessun altro testo che la tocchi.
    pub(in crate::pages::volo) fn check_map(shot: &Shot, map: Rect, layer: Layer, case: &str) {
        let cut = shot.cut(map);
        testkit::check_overlay(&cut, &format!("{case}: mappa"));
        let text = provider(layer).attribution;
        let d = find(&cut, text).unwrap_or_else(|| panic!("{case}: manca l'attribuzione"));
        assert!(map.contains_rect(d.rect), "{case}: attribuzione fuori");
        for other in cut.texts.iter().filter(|o| o.text != d.text) {
            assert!(
                !other.rect.shrink(0.5).intersects(d.rect),
                "{case}: \"{}\" tocca l'attribuzione",
                other.text
            );
        }
    }

    fn p(lat: f64, lon: f64) -> LatLon {
        LatLon::new(lat, lon).unwrap_or_else(|| panic!("punto {lat} {lon}"))
    }

    const LAT: f64 = 45.0703;
    const LON: f64 = 7.6869;

    pub(in crate::pages::volo) fn here() -> LatLon {
        p(LAT, LON)
    }

    /// `m` metri a nord di qui.
    pub(in crate::pages::volo) fn north(m: f64) -> LatLon {
        p(LAT + m / 111_195.0, LON)
    }

    /// Collegati e disarmati, senza posizione né casa.
    fn data() -> FlightData {
        FlightData {
            link: LinkPhase::Connected,
            copter: Some(true),
            custom_mode: Some(0),
            armed: Some(false),
            system_status: None,
            armed_for: None,
            attitude: Att::Missing,
            heading_deg: None,
            ground_speed: None,
            rel_alt: None,
            climb: None,
            fix: Fix::None,
            home: None,
            home_distance_m: None,
            home_bearing_deg: None,
            gps: None,
            gps_glitch: false,
            loss_percent: None,
            volt: None,
            current_a: None,
            consumed_mah: None,
            remaining: Remaining::Unknown,
            battery_unhealthy: false,
            rc_unhealthy: false,
            servo: None,
            ekf: EkfVerdict::Missing,
        }
    }

    /// In volo qui, prua 33°, casa 60 m a nord.
    fn flying() -> FlightData {
        FlightData {
            armed: Some(true),
            armed_for: Some(Duration::from_secs(263)),
            heading_deg: Some(33.0),
            fix: Fix::Live(here()),
            home: Some(north(60.0)),
            home_distance_m: Some(60.0),
            home_bearing_deg: Some(0.0),
            ..data()
        }
    }

    /// Il collegamento perso: l'ultima posizione nota qui, di 25 s fa.
    fn lost(wall: SystemTime) -> FlightData {
        FlightData {
            link: LinkPhase::Lost { secs: Some(25) },
            armed: None,
            custom_mode: None,
            fix: Fix::Last {
                at: here(),
                wall,
                age: Duration::from_secs(25),
            },
            home: Some(north(60.0)),
            ..data()
        }
    }

    /// Una traccia lunga: 4096 punti a spirale attorno a qui.
    fn long_track() -> Vec<Vec<LatLon>> {
        let points = (0..4096)
            .map(|i| {
                let a = f64::from(i) * 0.05;
                let r = 0.000_02 * f64::from(i).sqrt();
                p(LAT + r * a.sin(), LON + r * a.cos())
            })
            .collect();
        vec![points]
    }

    fn view<'a>(data: &'a FlightData, track: &'a [Vec<LatLon>], key: bool) -> MapView<'a> {
        MapView {
            data,
            track,
            key_present: key,
            armed_for_text: None,
        }
    }

    /// Un disegno della mappa in `rect`.
    struct Frame {
        out: FullOutput,
        shot: Shot,
        action: Option<MapAction>,
    }

    /// Il tempo dei quadri delle prove: avanza di 1/60 s a ogni quadro.
    fn next_time(ctx: &egui::Context) -> f64 {
        let id = egui::Id::NULL.with("tempo-prove-mappa");
        ctx.data_mut(|d| {
            let t = d.get_temp::<f64>(id).unwrap_or(0.0) + 1.0 / 60.0;
            d.insert_temp(id, t);
            t
        })
    }

    /// Un quadro della mappa nel rettangolo `rect`, con gli eventi `events`; con
    /// `service` al posto di quello del motore.
    #[expect(
        clippy::too_many_arguments,
        reason = "un quadro di prova con tutto quello che lo fa"
    )]
    fn frame(
        ctx: &egui::Context,
        rect: Rect,
        t: &Tokens,
        state: &mut MapState,
        mut engine: Option<&mut TileEngine>,
        service: Option<Service>,
        v: &MapView,
        events: Vec<Event>,
    ) -> Frame {
        let ppp = testkit::ppp(ctx);
        let screen = Rect::from_min_size(Pos2::ZERO, rect.max.to_vec2() + vec2(20.0, 20.0));
        let mut input = RawInput {
            screen_rect: Some(screen),
            time: Some(next_time(ctx)),
            predicted_dt: 1.0 / 60.0,
            events,
            ..Default::default()
        };
        input
            .viewports
            .entry(egui::ViewportId::ROOT)
            .or_default()
            .native_pixels_per_point = Some(ppp);
        let mut action = None;
        let mut out = ctx.run_ui(input, |ui| {
            action = match service {
                Some(s) => draw_with(ui, rect, t, state, engine.as_deref_mut(), s, v),
                None => draw_map(ui, rect, t, state, engine.as_deref_mut(), v),
            };
        });
        out.textures_delta.clear();
        let found = testkit::shapes(&out.shapes);
        let shot = Shot {
            texts: found.texts,
            frames: found.frames,
            lines: found.lines,
            icons: found.icons,
            open: found.open,
            area: rect,
            height: rect.height(),
        };
        Frame { out, shot, action }
    }

    /// Due quadri uguali senza eventi e senza motore: il secondo.
    fn still(
        ctx: &egui::Context,
        rect: Rect,
        t: &Tokens,
        state: &mut MapState,
        service: Option<Service>,
        v: &MapView,
    ) -> Frame {
        frame(ctx, rect, t, state, None, service, v, Vec::new());
        frame(ctx, rect, t, state, None, service, v, Vec::new())
    }

    fn map_at(w: f32, h: f32) -> Rect {
        Rect::from_min_size(pos2(10.0, 10.0), vec2(w, h))
    }

    /// Tutte le forme del disegno, senza i gruppi.
    fn flat(out: &FullOutput) -> Vec<Shape> {
        fn walk(s: &Shape, into: &mut Vec<Shape>) {
            match s {
                Shape::Vec(v) => v.iter().for_each(|s| walk(s, into)),
                other => into.push(other.clone()),
            }
        }
        let mut all = Vec::new();
        for ClippedShape { shape, .. } in &out.shapes {
            walk(shape, &mut all);
        }
        all
    }

    /// Il riquadro di ogni simbolo del drone (il contorno chiuso a 48 punti).
    pub(in crate::pages::volo) fn drones(out: &FullOutput) -> Vec<Rect> {
        flat(out)
            .into_iter()
            .filter_map(|s| match s {
                Shape::Path(p) if p.closed && p.points.len() == DRONE_POINTS => {
                    Some(Rect::from_points(&p.points))
                }
                _ => None,
            })
            .collect()
    }

    /// Il centro di ogni segno di casa.
    fn homes(out: &FullOutput) -> Vec<Pos2> {
        flat(out)
            .into_iter()
            .filter_map(|s| match s {
                Shape::Circle(c) if c.radius == HOME_R && c.fill != Color32::TRANSPARENT => {
                    Some(c.center)
                }
                _ => None,
            })
            .collect()
    }

    /// Le linee della traccia.
    pub(in crate::pages::volo) fn tracks(out: &FullOutput, t: &Tokens) -> Vec<Vec<Pos2>> {
        let color = t.acc.gamma_multiply(TRACK_ALPHA);
        flat(out)
            .into_iter()
            .filter_map(|s| match s {
                Shape::Path(p)
                    if !p.closed
                        && p.stroke.width == LINE_W
                        && p.stroke.color == ColorMode::Solid(color) =>
                {
                    Some(p.points)
                }
                _ => None,
            })
            .collect()
    }

    /// I trattini in testo 2 (l'ultima posizione nota).
    fn dashes(out: &FullOutput, t: &Tokens) -> usize {
        flat(out)
            .into_iter()
            .filter(|s| matches!(s, Shape::LineSegment { stroke, .. } if stroke.color == t.tx2))
            .count()
    }

    /// I riquadri delle tessere disegnate come immagini.
    pub(in crate::pages::volo) fn images(out: &FullOutput) -> Vec<(egui::TextureId, Rect)> {
        flat(out)
            .into_iter()
            .filter_map(|s| match s {
                Shape::Mesh(m) if m.texture_id != egui::TextureId::default() => {
                    Some((m.texture_id, m.calc_bounds()))
                }
                _ => None,
            })
            .collect()
    }

    /// I posti delle tessere: le immagini e i quadrati con il filetto `map_road`.
    fn tile_rects(out: &FullOutput, t: &Tokens) -> Vec<Rect> {
        let squares = flat(out).into_iter().filter_map(|s| match s {
            Shape::Rect(RectShape { rect, stroke, .. }) if stroke.color == t.map_road => Some(rect),
            _ => None,
        });
        images(out)
            .into_iter()
            .map(|(_, r)| r)
            .chain(squares)
            .collect()
    }

    /// Ogni punto della mappa (a passi di 10 px) sta sotto una tessera.
    fn covered(out: &FullOutput, t: &Tokens, rect: Rect, case: &str) {
        let tiles = tile_rects(out, t);
        let mut y = rect.top() + 0.5;
        while y < rect.bottom() {
            let mut x = rect.left() + 0.5;
            while x < rect.right() {
                assert!(
                    tiles.iter().any(|r| r.expand(0.01).contains(pos2(x, y))),
                    "{case}: un buco in {x}, {y}"
                );
                x += 10.0;
            }
            y += 10.0;
        }
    }

    fn click_events(at: Pos2, pressed: bool) -> Vec<Event> {
        let mut events = Vec::new();
        if pressed {
            events.push(Event::PointerMoved(at));
        }
        events.push(Event::PointerButton {
            pos: at,
            button: PointerButton::Primary,
            pressed,
            modifiers: Modifiers::NONE,
        });
        events
    }

    /// Un clic in `at` su due quadri; restituisce l'azione chiesta.
    fn click(
        ctx: &egui::Context,
        rect: Rect,
        t: &Tokens,
        state: &mut MapState,
        v: &MapView,
        at: Pos2,
    ) -> Option<MapAction> {
        let down = frame(ctx, rect, t, state, None, None, v, click_events(at, true));
        let up = frame(ctx, rect, t, state, None, None, v, click_events(at, false));
        frame(ctx, rect, t, state, None, None, v, vec![Event::PointerGone]);
        down.action.or(up.action)
    }

    fn wheel(at: Pos2, unit: MouseWheelUnit, dy: f32, n: usize) -> Vec<Event> {
        let mut events = vec![Event::PointerMoved(at)];
        for _ in 0..n {
            events.push(Event::MouseWheel {
                unit,
                delta: vec2(0.0, dy),
                phase: TouchPhase::Move,
                source: MouseWheelSource::Unknown,
                modifiers: Modifiers::NONE,
            });
        }
        events
    }

    /// Disegna con il motore finché `done` è vero, al più per `WAIT_LIMIT`.
    fn pump(
        ctx: &egui::Context,
        rect: Rect,
        t: &Tokens,
        state: &mut MapState,
        engine: &mut TileEngine,
        v: &MapView,
        mut done: impl FnMut(&Frame, &TileEngine) -> bool,
    ) -> Option<Frame> {
        let end = Instant::now() + testkit::WAIT_LIMIT;
        while Instant::now() < end {
            let f = frame(ctx, rect, t, state, Some(engine), None, v, Vec::new());
            if done(&f, engine) {
                return Some(f);
            }
            std::thread::sleep(Duration::from_millis(5));
        }
        None
    }

    #[test]
    fn the_center_follows_the_spec_order() {
        let mut state = MapState::new(START_ZOOM, Layer::Streets);
        let home = north(60.0);
        let mut d = FlightData {
            fix: Fix::Live(here()),
            home: Some(home),
            ..data()
        };
        assert_eq!(center(&state, &d), Some(here()));
        let last = p(45.0, 7.0);
        d.fix = Fix::Last {
            at: last,
            wall: SystemTime::now(),
            age: Duration::from_secs(3),
        };
        assert_eq!(center(&state, &d), Some(last));
        d.fix = Fix::None;
        assert_eq!(center(&state, &d), Some(home));
        d.home = None;
        assert_eq!(center(&state, &d), None);
        // In «libera», il centro lasciato, qualunque cosa dica il drone.
        let left = p(44.0, 8.0);
        state.follow = false;
        state.free_center = Some(left);
        d.fix = Fix::Live(here());
        assert_eq!(center(&state, &d), Some(left));
    }

    #[test]
    fn the_attribution_is_always_drawn_and_never_covered() {
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let d = flying();
        let track = long_track();
        let v = view(&d, &track, true);
        for (w, h) in [(240.0, 258.0), (714.0, 746.0)] {
            let rect = map_at(w, h);
            for layer in [Layer::Streets, Layer::Satellite] {
                let case = format!("{w}×{h}, {layer:?}");
                // Senza tessere.
                let mut state = MapState::new(START_ZOOM, layer);
                let f = still(&ctx, rect, &t, &mut state, None, &v);
                check_map(&f.shot, rect, layer, &format!("{case}, senza tessere"));
                // Con le tessere del finto (una chiave qualunque: il finto non la guarda).
                let server = FakeServer::tiles();
                let mut engine = server.engine();
                engine.set_key(Some(crate::tiles::Secret::new("prova".to_owned())), 0);
                let mut state = MapState::new(START_ZOOM, layer);
                let drawn = pump(&ctx, rect, &t, &mut state, &mut engine, &v, |f, _| {
                    !images(&f.out).is_empty()
                })
                .unwrap_or_else(|| panic!("{case}: nessuna tessera arrivata"));
                check_map(&drawn.shot, rect, layer, &format!("{case}, con le tessere"));
            }
        }
    }

    #[test]
    fn satellite_without_a_key_is_off_with_its_reason() {
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let rect = map_at(714.0, 746.0);
        let d = flying();
        let v = view(&d, &[], false);
        let mut state = MapState::new(START_ZOOM, Layer::Streets);
        let f = still(&ctx, rect, &t, &mut state, None, &v);
        let reason = find(&f.shot, NO_KEY).unwrap_or_else(|| panic!("manca il motivo"));
        let button = find(&f.shot, OPEN_SETTINGS).unwrap_or_else(|| panic!("manca il pulsante"));
        assert!(reason.rect.bottom() <= button.rect.top());
        // Il segmento spento non si sceglie.
        let sat = find(&f.shot, SATELLITE).unwrap_or_else(|| panic!("manca Satellite"));
        let at = sat.rect.center();
        assert_eq!(click(&ctx, rect, &t, &mut state, &v, at), None);
        assert_eq!(state.layer, Layer::Streets);
        // Il pulsante chiede le Impostazioni.
        let at = button.rect.center();
        assert_eq!(
            click(&ctx, rect, &t, &mut state, &v, at),
            Some(MapAction::OpenSettings)
        );
        // Nessuna tessera Satellite chiesta, anche con il livello Satellite dato.
        let server = FakeServer::tiles();
        let mut engine = server.engine();
        let mut state = MapState::new(START_ZOOM, Layer::Satellite);
        let f = pump(&ctx, rect, &t, &mut state, &mut engine, &v, |_, _| {
            !server.asked().is_empty()
        })
        .unwrap_or_else(|| panic!("nessuna richiesta"));
        assert_eq!(state.layer, Layer::Streets);
        assert!(find(&f.shot, NO_KEY).is_some(), "manca il motivo");
        let esri = provider(Layer::Satellite).host;
        assert!(server.asked().iter().all(|a| a.host != esri));
    }

    /// Un'attesa di Esri finta, per le prove delle cause.
    fn esri_paused() -> HostState {
        HostState::Paused {
            status: 429,
            until: Instant::now() + Duration::from_secs(300),
        }
    }

    /// La mappa si apre sulla sua predefinita.
    #[test]
    fn the_map_opens_on_its_default_layer() {
        for default in [Layer::Satellite, Layer::Streets] {
            assert_eq!(MapState::new(START_ZOOM, default).layer, default);
        }
    }

    /// Satellite predefinita: per ognuna delle cause (nessuna chiave, chiave rifiutata,
    /// Esri non in linea, fermo, tessere non valide) la mappa passa da sola a Strade, e
    /// quando la causa passa torna a Satellite da sola.
    #[test]
    fn a_satellite_default_falls_back_for_each_cause_and_comes_back() {
        let causes = [
            (false, HostState::Ok),
            (true, HostState::KeyRejected { status: 498 }),
            (true, HostState::Offline),
            (true, esri_paused()),
            (true, HostState::Invalid),
        ];
        for (key, esri) in causes {
            let mut state = MapState::new(START_ZOOM, Layer::Satellite);
            state.resolve(true, HostState::Ok, HostState::Ok);
            assert_eq!(state.layer, Layer::Satellite);
            assert!(!state.fell_back());
            state.resolve(key, esri, HostState::Ok);
            assert_eq!(state.layer, Layer::Streets, "{key} {esri:?}");
            assert!(state.fell_back(), "{key} {esri:?}");
            state.resolve(true, HostState::Ok, HostState::Ok);
            assert_eq!(state.layer, Layer::Satellite, "{key} {esri:?}: non torna");
            assert!(!state.fell_back());
        }
    }

    /// Regola (Piano_Volo, task 33): l'ultima scelta a mano vale. Strade a mano con
    /// Satellite predefinita ferma il ritorno automatico; Satellite scelto poi a mano lo
    /// riprende, anche se prima in sessione era stato scelto Strade.
    #[test]
    fn a_streets_pick_by_hand_blocks_the_return() {
        let mut state = MapState::new(START_ZOOM, Layer::Satellite);
        state.resolve(true, HostState::Ok, HostState::Ok);
        state.choose(Layer::Streets);
        for esri in [HostState::Ok, HostState::Offline, HostState::Ok] {
            state.resolve(true, esri, HostState::Ok);
            assert_eq!(state.layer, Layer::Streets, "{esri:?}");
            assert!(!state.fell_back(), "{esri:?}: nessuna nota per una scelta");
            assert!(
                !state.wants_probe(true, esri, HostState::Ok),
                "{esri:?}: Esri non si prova"
            );
        }
        // Strade scelto mentre Satellite era già caduto: non torna.
        let mut state = MapState::new(START_ZOOM, Layer::Satellite);
        state.resolve(true, HostState::Offline, HostState::Ok);
        assert!(state.fell_back());
        state.choose(Layer::Streets);
        state.resolve(true, HostState::Ok, HostState::Ok);
        assert_eq!(state.layer, Layer::Streets);
        // Satellite scelto di nuovo a mano: il ritorno automatico torna.
        state.choose(Layer::Satellite);
        state.resolve(true, HostState::Ok, HostState::Ok);
        assert_eq!(state.layer, Layer::Satellite);
        state.resolve(true, HostState::Offline, HostState::Ok);
        assert_eq!(state.layer, Layer::Streets);
        state.resolve(true, HostState::Ok, HostState::Ok);
        assert_eq!(state.layer, Layer::Satellite);
    }

    /// Con Strade predefinita Esri non si tenta da soli: la mappa resta su Strade,
    /// qualunque cosa dica Esri, e non lo prova. Satellite scelto a mano vale finché
    /// funziona; se cade, resta Strade, con la nota, e non torna da sola.
    #[test]
    fn a_streets_default_never_goes_to_esri_by_itself() {
        let mut state = MapState::new(START_ZOOM, Layer::Streets);
        for esri in [HostState::Ok, HostState::Offline, HostState::Ok] {
            state.resolve(true, esri, HostState::Ok);
            assert_eq!(state.layer, Layer::Streets, "{esri:?}");
            assert!(!state.fell_back());
            assert!(!state.wants_probe(true, esri, HostState::Ok));
        }
        state.choose(Layer::Satellite);
        state.resolve(true, HostState::Ok, HostState::Ok);
        assert_eq!(state.layer, Layer::Satellite);
        state.resolve(true, HostState::Offline, HostState::Ok);
        assert_eq!(state.layer, Layer::Streets);
        assert!(state.fell_back(), "la nota dice perché");
        assert!(
            state.wants_probe(true, HostState::Offline, HostState::Ok),
            "Esri era voluto a mano: si prova, per spegnere la nota quando torna"
        );
        state.resolve(true, HostState::Ok, HostState::Ok);
        assert!(!state.fell_back());
        assert_eq!(state.layer, Layer::Streets, "non torna da sola");
        state.choose(Layer::Satellite);
        state.resolve(true, HostState::Ok, HostState::Ok);
        assert_eq!(state.layer, Layer::Satellite);
    }

    /// Una predefinita nuova nelle Impostazioni sostituisce la scelta fatta a mano; la
    /// stessa predefinita non la tocca.
    #[test]
    fn a_new_default_replaces_the_pick_of_the_session() {
        let mut state = MapState::new(START_ZOOM, Layer::Satellite);
        state.choose(Layer::Streets);
        state.set_default(Layer::Satellite);
        state.resolve(true, HostState::Ok, HostState::Ok);
        assert_eq!(
            state.layer,
            Layer::Streets,
            "stessa predefinita: nessun cambio"
        );
        state.set_default(Layer::Streets);
        assert_eq!(state.layer, Layer::Streets);
        state.set_default(Layer::Satellite);
        state.resolve(true, HostState::Ok, HostState::Ok);
        assert_eq!(
            state.layer,
            Layer::Satellite,
            "la scelta a mano non vale più"
        );
    }

    /// Esri si prova solo con la mappa su Strade per Esri che non risponde, e una chiave;
    /// mai per la chiave rifiutata o senza chiave. Fermo e tessere non valide tornano
    /// da soli allo scadere dell'attesa: non si provano.
    #[test]
    fn the_probe_is_for_an_esri_that_does_not_answer_and_nothing_else() {
        let ok = HostState::Ok;
        let mut state = MapState::new(START_ZOOM, Layer::Satellite);
        assert!(
            !state.wants_probe(true, HostState::Offline, ok),
            "prima di cadere"
        );
        for (key, esri, wants) in [
            (true, HostState::Offline, true),
            (true, esri_paused(), false),
            (true, HostState::Invalid, false),
            (true, HostState::KeyRejected { status: 498 }, false),
            (false, ok, false),
        ] {
            state.resolve(key, esri, ok);
            assert_eq!(state.wants_probe(key, esri, ok), wants, "{key} {esri:?}");
        }
        state.resolve(true, ok, ok);
        assert!(!state.wants_probe(true, ok, ok), "Esri in ordine");
    }

    /// Senza rete (Esri e Strade non in linea) la mappa resta su Satellite, senza nota
    /// di ripiego: Strade non ha niente da dare, e Satellite ha le tessere del disco.
    /// Strade si prova per sapere quando torna; appena Strade risponde la mappa passa a
    /// Strade con la sua nota, e torna a Satellite quando Esri risponde.
    #[test]
    fn without_a_network_the_map_stays_on_satellite_and_probes_streets() {
        let (ok, off) = (HostState::Ok, HostState::Offline);
        let mut state = MapState::new(START_ZOOM, Layer::Satellite);
        state.resolve(true, ok, ok);
        state.resolve(true, off, off);
        assert_eq!(state.layer, Layer::Satellite);
        assert!(!state.fell_back(), "nessuna nota di ripiego");
        assert!(state.wants_probe(true, off, off), "Strade si prova");
        assert!(!state.wants_probe(false, off, off), "senza chiave no");
        // Strade risponde, Esri no: Strade ha qualcosa da dare, si passa a Strade.
        state.resolve(true, off, ok);
        assert_eq!(state.layer, Layer::Streets);
        assert!(state.fell_back());
        assert!(state.wants_probe(true, off, ok), "ora si prova Esri");
        state.resolve(true, ok, ok);
        assert_eq!(state.layer, Layer::Satellite);
        // Da una mappa che parte senza rete: prima Strade (mai chiesta), poi, con Strade
        // che non risponde, di nuovo Satellite.
        let mut state = MapState::new(START_ZOOM, Layer::Satellite);
        state.resolve(true, off, ok);
        assert_eq!(state.layer, Layer::Streets);
        state.resolve(true, off, off);
        assert_eq!(state.layer, Layer::Satellite);
        assert!(!state.fell_back());
        // La chiave rifiutata o mancante non è la rete: Strade resta il ripiego.
        for (key, esri) in [(true, HostState::KeyRejected { status: 498 }), (false, off)] {
            let mut state = MapState::new(START_ZOOM, Layer::Satellite);
            state.resolve(key, esri, off);
            assert_eq!(state.layer, Layer::Streets, "{key} {esri:?}");
            assert!(state.fell_back());
        }
    }

    /// Il ripiego su Strade scatta solo se Strade ha qualcosa da dare: con Esri non in
    /// ordine (non in linea, fermo, tessere non valide) e Strade a sua volta non in
    /// linea, ferma o con tessere non valide la mappa resta su Satellite, senza nota
    /// (lo stato di Esri lo dice l'etichetta in basso). Strade si prova solo se non in
    /// linea: fermo e non valide tornano da sole. Con Strade in ordine il ripiego c'è.
    #[test]
    fn the_fallback_needs_a_streets_that_can_answer() {
        let (ok, off, inv) = (HostState::Ok, HostState::Offline, HostState::Invalid);
        let states = [off, esri_paused(), inv];
        for esri in states {
            for streets in states {
                let mut state = MapState::new(START_ZOOM, Layer::Satellite);
                state.resolve(true, ok, ok);
                state.resolve(true, esri, streets);
                let case = format!("Esri {esri:?}, Strade {streets:?}");
                assert_eq!(state.layer, Layer::Satellite, "{case}");
                assert!(!state.fell_back(), "{case}: nessuna nota");
                assert_eq!(
                    state.wants_probe(true, esri, streets),
                    streets == off,
                    "{case}: Strade si prova solo se non in linea"
                );
                assert!(
                    !state.wants_probe(false, esri, streets),
                    "{case}: no chiave"
                );
            }
            let mut state = MapState::new(START_ZOOM, Layer::Satellite);
            state.resolve(true, esri, ok);
            assert_eq!(
                state.layer,
                Layer::Streets,
                "Esri {esri:?}, Strade in ordine"
            );
            assert!(state.fell_back());
        }
    }

    /// Strade mai risposta (all'avvio, senza rete) non ha niente da dare: con Esri non in
    /// ordine la mappa resta su Satellite senza nota e Strade si prova, anche se il suo
    /// stato è «in ordine» perché non ha mai fallito; appena manda un'immagine il ripiego
    /// scatta. Chiave rifiutata o mancante: Strade subito, non c'è altro.
    #[test]
    fn a_streets_never_heard_is_probed_before_the_fallback() {
        let (ok, off) = (HostState::Ok, HostState::Offline);
        for esri in [off, esri_paused(), HostState::Invalid] {
            let mut state = MapState::new(START_ZOOM, Layer::Satellite);
            state.streets_untried = true;
            state.resolve(true, ok, ok);
            state.resolve(true, esri, ok);
            assert_eq!(state.layer, Layer::Satellite, "{esri:?}");
            assert!(
                !state.fell_back(),
                "{esri:?}: nessuna nota, nemmeno per un quadro"
            );
            assert!(
                state.wants_probe(true, esri, ok),
                "{esri:?}: Strade si prova"
            );
            state.streets_untried = false;
            state.resolve(true, esri, ok);
            assert_eq!(state.layer, Layer::Streets, "{esri:?}: Strade ha risposto");
            assert!(state.fell_back());
        }
        for (key, esri) in [(true, HostState::KeyRejected { status: 498 }), (false, off)] {
            let mut state = MapState::new(START_ZOOM, Layer::Satellite);
            state.streets_untried = true;
            state.resolve(key, esri, ok);
            assert_eq!(state.layer, Layer::Streets, "{key} {esri:?}");
            assert!(state.fell_back());
        }
    }

    /// Satellite scelto a mano sopra una predefinita Strade che cade: la nota resta, e
    /// passa quando Esri torna in ordine; allora Satellite si può scegliere di nuovo.
    #[test]
    fn the_note_of_a_failed_pick_goes_when_esri_is_back() {
        let ok = HostState::Ok;
        let mut state = MapState::new(START_ZOOM, Layer::Streets);
        state.choose(Layer::Satellite);
        state.resolve(true, HostState::Offline, ok);
        assert!(state.fell_back());
        state.resolve(true, HostState::Offline, ok);
        assert!(state.fell_back(), "la nota resta finché Esri tace");
        state.resolve(true, ok, ok);
        assert!(!state.fell_back(), "Esri è tornato: nessuna nota");
        assert_eq!(state.layer, Layer::Streets, "ma non torna da solo");
    }

    /// Il segmento Satellite è spento mentre la mappa è passata da sola a Strade, con la
    /// nota accanto: non c'è un clic muto. Con Strade scelto a mano e Esri che tace,
    /// il clic su Satellite fa comparire la nota e spegne il segmento.
    #[test]
    fn a_click_on_satellite_while_esri_is_mute_shows_the_note() {
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let rect = map_at(714.0, 746.0);
        let d = flying();
        let v = view(&d, &[], true);
        let mute = Service {
            esri: HostState::Offline,
            ..Service::FINE
        };
        let mut state = MapState::new(START_ZOOM, Layer::Satellite);
        state.choose(Layer::Streets);
        let f = still(&ctx, rect, &t, &mut state, Some(mute), &v);
        assert!(find(&f.shot, ESRI_OFFLINE).is_none(), "Strade è una scelta");
        let at = find(&f.shot, SATELLITE)
            .unwrap_or_else(|| panic!("manca Satellite"))
            .rect
            .center();
        let press = |state: &mut MapState| {
            let events = click_events(at, true);
            frame(&ctx, rect, &t, state, None, Some(mute), &v, events);
            let events = click_events(at, false);
            frame(&ctx, rect, &t, state, None, Some(mute), &v, events);
            frame(
                &ctx,
                rect,
                &t,
                state,
                None,
                Some(mute),
                &v,
                vec![Event::PointerGone],
            )
        };
        let f = press(&mut state);
        assert_eq!(state.layer, Layer::Streets);
        assert!(find(&f.shot, ESRI_OFFLINE).is_some(), "la nota dice perché");
        assert!(state.fell_back());
        // Con la nota già lì il segmento è spento: il clic non sceglie niente, nemmeno
        // per un quadro.
        let events = click_events(at, true);
        frame(&ctx, rect, &t, &mut state, None, Some(mute), &v, events);
        let events = click_events(at, false);
        frame(&ctx, rect, &t, &mut state, None, Some(mute), &v, events);
        assert_eq!(state.layer, Layer::Streets, "il segmento è spento");
        assert!(state.fell_back());
    }

    /// Una nota per causa, in parole (icona e testo, mai il solo colore), sotto il
    /// selettore; «Apri Impostazioni» solo dove la causa si sistema lì (la chiave). Con
    /// Esri in ordine nessuna nota e la mappa è Satellite.
    #[test]
    fn every_cause_has_its_own_note() {
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let rect = map_at(714.0, 746.0);
        let d = flying();
        let v = view(&d, &[], true);
        let paused = esri_paused();
        let rejected = HostState::KeyRejected { status: 498 };
        let rejected_note = "Chiave ArcGIS rifiutata (HTTP 498): mappa su Strade.";
        let paused_note = "Esri non risponde (HTTP 429), riprova fra 5 min: mappa su Strade.";
        let cases = [
            (rejected, rejected_note, true),
            (HostState::Offline, ESRI_OFFLINE, false),
            (paused, paused_note, false),
            (HostState::Invalid, ESRI_INVALID, false),
        ];
        let others = cases.map(|c| c.1).into_iter().chain([NO_KEY]);
        for (esri, note, settings) in cases {
            let service = Service {
                esri,
                ..Service::FINE
            };
            let mut state = MapState::new(START_ZOOM, Layer::Satellite);
            let f = still(&ctx, rect, &t, &mut state, Some(service), &v);
            assert_eq!(state.layer, Layer::Streets, "{esri:?}");
            assert!(find(&f.shot, note).is_some(), "{esri:?}: manca «{note}»");
            for other in others.clone().filter(|o| *o != note) {
                assert!(find(&f.shot, other).is_none(), "{esri:?}: anche «{other}»");
            }
            assert_eq!(
                find(&f.shot, OPEN_SETTINGS).is_some(),
                settings,
                "{esri:?}: pulsante"
            );
            check_map(&f.shot, rect, Layer::Streets, &format!("{esri:?}"));
        }
        let mut state = MapState::new(START_ZOOM, Layer::Satellite);
        let f = still(&ctx, rect, &t, &mut state, Some(Service::FINE), &v);
        assert_eq!(state.layer, Layer::Satellite);
        for note in others {
            assert!(find(&f.shot, note).is_none(), "Esri in ordine: «{note}»");
        }
        // Con Strade scelta a mano, nessuna nota: non è un guasto.
        let service = Service {
            esri: HostState::Offline,
            ..Service::FINE
        };
        let mut state = MapState::new(START_ZOOM, Layer::Satellite);
        state.choose(Layer::Streets);
        let f = still(&ctx, rect, &t, &mut state, Some(service), &v);
        assert!(find(&f.shot, ESRI_OFFLINE).is_none());
    }

    /// Mentre la mappa è su Strade al posto di Satellite una tessera della vista va a
    /// Esri, con la chiave: l'unico modo di sapere che torna. Con Strade predefinita, o
    /// con Strade scelto a mano, Esri non si chiede mai.
    #[test]
    fn esri_is_probed_only_while_the_map_waits_for_it_to_return() {
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let rect = map_at(714.0, 746.0);
        let d = flying();
        let v = view(&d, &[], true);
        let esri = provider(Layer::Satellite).host;
        let service = Service {
            esri: HostState::Offline,
            ..Service::FINE
        };
        let asked_esri = |server: &FakeServer| {
            server
                .asked()
                .into_iter()
                .filter(|a| a.host == esri)
                .collect::<Vec<_>>()
        };
        let run = |state: &mut MapState, server: &FakeServer, probe_expected: bool| {
            let mut engine = server.engine();
            engine.set_key(
                Some(crate::tiles::Secret::new("chiave-di-prova".to_owned())),
                0,
            );
            let end = Instant::now() + testkit::WAIT_LIMIT;
            let mut frames = 0;
            while Instant::now() < end {
                frame(
                    &ctx,
                    rect,
                    &t,
                    state,
                    Some(&mut engine),
                    Some(service),
                    &v,
                    vec![],
                );
                std::thread::sleep(Duration::from_millis(5));
                frames += 1;
                // Con la prova si aspetta che parta, poi altri quadri: non ne parte un'altra.
                // Senza, le richieste di Strade sono partite e un po' di quadri bastano.
                let arrived = !asked_esri(server).is_empty();
                if (arrived || !probe_expected) && frames >= 80 {
                    break;
                }
            }
        };
        // Satellite predefinita, Esri non risponde: Strade e una prova, con la chiave.
        let server = FakeServer::tiles();
        let mut state = MapState::new(START_ZOOM, Layer::Satellite);
        run(&mut state, &server, true);
        assert_eq!(state.layer, Layer::Streets);
        let asked = asked_esri(&server);
        assert_eq!(asked.len(), 1, "una sola prova: {asked:?}");
        assert!(asked[0].keyed, "la prova porta la chiave");
        // Strade predefinita: nessuna richiesta a Esri.
        let server = FakeServer::tiles();
        let mut state = MapState::new(START_ZOOM, Layer::Streets);
        run(&mut state, &server, false);
        assert!(asked_esri(&server).is_empty(), "{:?}", server.asked());
        // Strade scelto a mano con Satellite predefinita: nessuna richiesta a Esri.
        let server = FakeServer::tiles();
        let mut state = MapState::new(START_ZOOM, Layer::Satellite);
        state.choose(Layer::Streets);
        run(&mut state, &server, false);
        assert!(asked_esri(&server).is_empty(), "{:?}", server.asked());
    }

    #[test]
    fn the_vehicle_is_drawn_at_the_center_when_following() {
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let rect = map_at(714.0, 746.0);
        let d = flying();
        let mut state = MapState::new(START_ZOOM, Layer::Streets);
        let f = still(&ctx, rect, &t, &mut state, None, &view(&d, &[], true));
        let found = drones(&f.out);
        assert_eq!(found.len(), 1);
        assert!(
            (found[0].center() - rect.center()).length() < 3.0,
            "{found:?}"
        );
    }

    #[test]
    fn the_home_mark_is_north_of_the_vehicle_when_home_is_north() {
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let rect = map_at(714.0, 746.0);
        let d = flying();
        let mut state = MapState::new(START_ZOOM, Layer::Streets);
        let f = still(&ctx, rect, &t, &mut state, None, &view(&d, &[], true));
        let h = homes(&f.out);
        assert_eq!(h.len(), 1);
        let c = rect.center();
        // 60 m a z 17 a 45° di latitudine: circa 71 punti.
        let px = (60.0 / geo::meters_per_px(here(), START_ZOOM)) as f32;
        assert!((h[0].x - c.x).abs() < 0.5, "{h:?}");
        assert!((c.y - h[0].y - px).abs() < 1.0, "{h:?} {px}");
    }

    #[test]
    fn a_last_known_position_is_hollow_and_labelled() {
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let rect = map_at(714.0, 746.0);
        let wall = SystemTime::now();
        let d = lost(wall);
        let mut state = MapState::new(START_ZOOM, Layer::Streets);
        let f = still(&ctx, rect, &t, &mut state, None, &view(&d, &[], true));
        assert!(drones(&f.out).is_empty(), "un drone pieno");
        assert!(dashes(&f.out, &t) > 10, "senza il contorno tratteggiato");
        let label = format!(
            "Ultima posizione nota · {} (da 25 s)",
            crate::fmt::clock(wall)
        );
        assert!(find(&f.shot, &label).is_some(), "manca «{label}»");
    }

    /// Su una mappa bassa (per esempio sotto il testo della vista 3D che non c'è) il
    /// motivo «Nessuna posizione…», che all'altezza dei comandi starebbe sopra la loro
    /// colonna, si stringe alla colonna di sinistra: a ogni altezza da 200 a 400 punti
    /// (anche sotto `MIN_HEIGHT`, che la pagina rispetta), alle due scale estreme,
    /// nessun comando coperto e le regole della mappa; le altezze basse lo stringono
    /// davvero, una mappa alta lo lascia largo quanto la mappa.
    #[test]
    fn the_no_position_note_never_covers_the_buttons() {
        let t = tokens(ThemeKind::Dark);
        let d = data();
        let v = view(&d, &[], true);
        for ppp in [1.0, 2.0] {
            let ctx = testkit::context(ThemeKind::Dark, ppp);
            let mut narrowed = 0;
            for h in (200..=400).step_by(10).chain([746]) {
                let case = format!("{ppp} × {h}");
                let rect = map_at(354.0, h as f32);
                let mut state = MapState::new(START_ZOOM, Layer::Streets);
                let f = still(&ctx, rect, &t, &mut state, None, &v);
                let note = find(&f.shot, NO_POSITION).unwrap_or_else(|| panic!("{case}"));
                let column_x = rect.right() - EDGE - BUTTON;
                let column = Rect::from_min_max(
                    pos2(column_x, rect.top() + EDGE),
                    pos2(
                        rect.right() - EDGE,
                        rect.top() + EDGE + 4.0 * BUTTON + 3.0 * BUTTON_GAP,
                    ),
                );
                assert!(!note.rect.intersects(column), "{case}: {:?}", note.rect);
                if note.rect.right() <= column_x {
                    narrowed += 1;
                }
                if h == 746 {
                    assert!(note.rect.right() > column_x, "{case}: alta, ma stretto");
                }
                check_map(&f.shot, rect, Layer::Streets, &case);
            }
            assert!(narrowed > 0, "{ppp}: nessuna altezza lo stringe");
        }
    }

    #[test]
    fn without_a_position_the_map_says_so() {
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let rect = map_at(714.0, 746.0);
        let d = data();
        let v = view(&d, &[], true);
        let server = FakeServer::tiles();
        let mut engine = server.engine();
        let mut state = MapState::new(START_ZOOM, Layer::Streets);
        // Il motore dice il suo stato: da lì in poi una richiesta sarebbe già partita.
        let f = pump(&ctx, rect, &t, &mut state, &mut engine, &v, |_, e| {
            e.status_known()
        })
        .unwrap_or_else(|| panic!("nessuno stato dal motore"));
        assert!(find(&f.shot, NO_POSITION).is_some());
        check_map(&f.shot, rect, Layer::Streets, "senza posizione");
        for _ in 0..10 {
            frame(
                &ctx,
                rect,
                &t,
                &mut state,
                Some(&mut engine),
                None,
                &v,
                Vec::new(),
            );
        }
        drop(engine);
        assert!(server.asked().is_empty(), "{:?}", server.asked());
    }

    #[test]
    fn missing_tiles_do_not_hide_the_overlays() {
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let rect = map_at(714.0, 746.0);
        let d = flying();
        let track = long_track();
        let v = view(&d, &track, true);
        let server = FakeServer::silent();
        let mut engine = server.engine();
        let mut state = MapState::new(START_ZOOM, Layer::Streets);
        pump(&ctx, rect, &t, &mut state, &mut engine, &v, |_, e| {
            e.state(Layer::Streets) == HostState::Offline
        })
        .unwrap_or_else(|| panic!("mai non in linea"));
        let f = frame(
            &ctx,
            rect,
            &t,
            &mut state,
            Some(&mut engine),
            None,
            &v,
            Vec::new(),
        );
        assert_eq!(drones(&f.out).len(), 1);
        assert_eq!(homes(&f.out).len(), 1);
        assert!(!tracks(&f.out, &t).is_empty());
        assert!(find(&f.shot, NORTH).is_some());
        assert!(
            f.shot.texts.iter().any(|d| d.text.ends_with(" m")),
            "barra di scala"
        );
        assert!(find(&f.shot, OFFLINE).is_some(), "manca lo stato");
        covered(&f.out, &t, rect, "finto muto");
        check_map(&f.shot, rect, Layer::Streets, "finto muto");
    }

    #[test]
    fn status_texts() {
        let now = Instant::now();
        assert_eq!(status_text(HostState::Ok, true, now), None);
        let text = |s: HostState, disk: bool| status_text(s, disk, now).map(|(_, s)| s);
        assert_eq!(text(HostState::Offline, true).as_deref(), Some(OFFLINE));
        let paused = HostState::Paused {
            status: 429,
            until: now + Duration::from_secs(4 * 60 + 10),
        };
        assert_eq!(
            text(paused, true).as_deref(),
            Some("Il servizio delle mappe non risponde (HTTP 429): nuove richieste fra 5 min.")
        );
        let soon = HostState::Paused {
            status: 503,
            until: now + Duration::from_secs(3),
        };
        assert_eq!(
            text(soon, true).as_deref(),
            Some("Il servizio delle mappe non risponde (HTTP 503): nuove richieste fra 1 min.")
        );
        assert_eq!(
            text(HostState::KeyRejected { status: 498 }, true).as_deref(),
            Some("Chiave ArcGIS rifiutata (HTTP 498): controllala nelle Impostazioni.")
        );
        assert_eq!(text(HostState::Invalid, true).as_deref(), Some(INVALID));
        assert_eq!(text(HostState::Ok, false).as_deref(), Some(DISK));
        // Le note di Satellite sostituito da Strade e la mappa senza posizione hanno i
        // loro testi.
        assert_eq!(ESRI_OFFLINE, "Esri non risponde: mappa su Strade.");
        assert_eq!(
            ESRI_INVALID,
            "Esri manda tessere non valide: mappa su Strade."
        );
        assert_eq!(
            NO_POSITION,
            "Nessuna posizione dall'EKF: la mappa compare quando usa il GPS."
        );
        // Nessun indirizzo nei testi.
        for s in [
            HostState::Offline,
            paused,
            HostState::Invalid,
            HostState::KeyRejected { status: 401 },
        ] {
            let (_, t) = status_text(s, true, now).unwrap_or_else(|| panic!("{s:?}"));
            assert!(!t.contains("http") && !t.contains(".com") && !t.contains(".org"));
        }
    }

    #[test]
    fn dragging_leaves_follow_and_center_returns_to_it() {
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let rect = map_at(714.0, 746.0);
        let d = flying();
        let v = view(&d, &[], true);
        let mut state = MapState::new(START_ZOOM, Layer::Streets);
        still(&ctx, rect, &t, &mut state, None, &v);
        let start = rect.center() + vec2(0.0, 120.0);
        let mut events = vec![click_events(start, true)];
        for dx in [10.0, 30.0, 60.0] {
            events.push(vec![Event::PointerMoved(start + vec2(dx, 0.0))]);
        }
        events.push(click_events(start + vec2(60.0, 0.0), false));
        for e in events {
            frame(&ctx, rect, &t, &mut state, None, None, &v, e);
        }
        assert!(!state.follow, "trascinare toglie «segui»");
        let c = center(&state, &d).unwrap_or_else(|| panic!("senza centro"));
        let moved = geo::world_px(here(), START_ZOOM).0 - geo::world_px(c, START_ZOOM).0;
        assert!((30.0..=61.0).contains(&moved), "{moved}");
        // «Centra sul drone» torna a seguire.
        let button = Rect::from_min_size(
            pos2(
                rect.right() - EDGE - BUTTON,
                rect.top() + EDGE + 3.0 * (BUTTON + BUTTON_GAP),
            ),
            Vec2::splat(BUTTON),
        );
        click(&ctx, rect, &t, &mut state, &v, button.center());
        assert!(state.follow);
        assert_eq!(center(&state, &d), Some(here()));
    }

    #[test]
    fn the_wheel_changes_one_level_and_stops_at_the_limits() {
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let rect = map_at(714.0, 746.0);
        let d = flying();
        let v = view(&d, &[], true);
        let mut state = MapState::new(START_ZOOM, Layer::Streets);
        let at = rect.center() + vec2(0.0, 120.0);
        let roll = |state: &mut MapState, unit, dy, n| {
            frame(
                &ctx,
                rect,
                &t,
                state,
                None,
                None,
                &v,
                wheel(at, unit, dy, n),
            );
        };
        roll(&mut state, MouseWheelUnit::Line, 1.0, 1);
        assert_eq!(state.zoom, START_ZOOM + 1);
        roll(&mut state, MouseWheelUnit::Line, -1.0, 1);
        assert_eq!(state.zoom, START_ZOOM);
        roll(&mut state, MouseWheelUnit::Line, 1.0, 10);
        assert_eq!(state.zoom, MAX_ZOOM);
        roll(&mut state, MouseWheelUnit::Line, -1.0, 40);
        assert_eq!(state.zoom, MIN_ZOOM);
        // In punti: uno scatto ogni 50.
        roll(&mut state, MouseWheelUnit::Point, 30.0, 1);
        assert_eq!(state.zoom, MIN_ZOOM);
        roll(&mut state, MouseWheelUnit::Point, 30.0, 1);
        assert_eq!(state.zoom, MIN_ZOOM + 1);
        // Seguendo, il centro resta il drone.
        assert!(state.follow);
        assert_eq!(center(&state, &d), Some(here()));
    }

    /// La vista arriva a 21 e non oltre, con la rotella e con i pulsanti; a 21 «Ingrandisci»
    /// è spento.
    #[test]
    fn the_view_zooms_to_21_and_no_further() {
        assert_eq!(MAX_ZOOM, 21);
        let mut state = MapState::new(MAX_TILE_ZOOM, Layer::Streets);
        let c = here();
        zoom_by(&mut state, c, 1, None);
        assert_eq!(state.zoom, 20);
        zoom_by(&mut state, c, 5, Some(vec2(30.0, -20.0)));
        assert_eq!(state.zoom, 21);
        zoom_by(&mut state, c, 1, None);
        assert_eq!(state.zoom, 21);
        assert!(!commands(&state)[0].2, "Ingrandisci acceso a 21");
        state.zoom = 20;
        assert!(commands(&state)[0].2, "Ingrandisci spento a 20");
        assert_eq!(MapState::new(60, Layer::Streets).zoom, MAX_ZOOM);
    }

    /// A 20 e 21 le tessere sono solo del livello 19 e coprono tutta la vista senza
    /// buchi, con ogni scala; un punto della vista (il drone, la casa, la traccia) cade
    /// nella tessera giusta, nel posto giusto: la tessera lo vede dove lo mette la mappa.
    #[test]
    fn beyond_the_tile_levels_the_view_magnifies_level_19() {
        let rect = map_at(354.0, 450.0);
        for zoom in MAX_TILE_ZOOM..=MAX_ZOOM {
            for ppp in [1.0, 1.25, 1.5, 2.0] {
                let case = format!("zoom {zoom}, scala {ppp}");
                let placed = tiles_on_screen(here(), zoom, ppp, rect);
                assert!(!placed.is_empty(), "{case}");
                let tz = placed[0].0.z;
                assert_eq!(tz, MAX_TILE_ZOOM, "{case}: livello delle tessere");
                assert!(placed.iter().all(|(t, _)| t.z == MAX_TILE_ZOOM), "{case}");
                // La loro misura sulla vista è 256 × 2^(zoom − 19), per i due livelli in più.
                let side = placed[0].1.width();
                assert!(
                    (side - 256.0 * 2f32.powi(i32::from(zoom - tz))).abs() < 0.01,
                    "{case}: {side}"
                );
                // Nessun buco: ogni punto della vista sta in una tessera.
                for fx in [0.0, 0.25, 0.5, 0.75, 1.0] {
                    for fy in [0.0, 0.25, 0.5, 0.75, 1.0] {
                        let at = rect.min + vec2(fx * rect.width(), fy * rect.height());
                        assert!(
                            placed.iter().any(|(_, r)| r.expand(0.01).contains(at)),
                            "{case}: buco in {at:?}"
                        );
                    }
                }
                // Il punto a 30 m a nord: dove lo mette la mappa è dentro la sua tessera, nel
                // posto giusto della tessera.
                let there = north(30.0);
                let (cx, cy) = geo::world_px(here(), zoom);
                let (px, py) = geo::world_px(there, zoom);
                let at = rect.center() + vec2((px - cx) as f32, (py - cy) as f32);
                let (wx, wy) = geo::world_px(there, tz);
                let want = TileId {
                    z: tz,
                    x: (wx / TILE_PX) as u32,
                    y: (wy / TILE_PX) as u32,
                };
                let (_, r) = placed
                    .iter()
                    .find(|(t, _)| *t == want)
                    .unwrap_or_else(|| panic!("{case}: senza la tessera {want:?}"));
                let k = r.width() / TILE_PX as f32;
                let (ox, oy) = ((wx % TILE_PX) as f32 * k, (wy % TILE_PX) as f32 * k);
                assert!(
                    (at.x - (r.left() + ox)).abs() < 0.05 && (at.y - (r.top() + oy)).abs() < 0.05,
                    "{case}: {at:?} nella tessera {r:?}"
                );
            }
        }
    }

    /// A 20 e 21 la rete non è toccata: le tessere chieste al motore (`tile_view`, la lista
    /// di `visible_tiles`) sono del 19, quelle che coprono la vista, e nessuna di 20 o 21.
    #[test]
    fn the_network_is_never_asked_beyond_level_19() {
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let rect = map_at(354.0, 450.0);
        let mut asked = Vec::new();
        let _ = testkit::draw_fixed(&ctx, vec2(600.0, 600.0), testkit::Chrome::FLIGHT, |ui| {
            asked.clear();
            for zoom in MAX_TILE_ZOOM..=MAX_ZOOM {
                let (tz, size) = tile_view(ui, rect, zoom);
                asked.push(geo::visible_tiles(here(), tz, size));
            }
        });
        assert_eq!(asked.len(), 3);
        for list in &asked {
            assert!(!list.is_empty());
            assert!(list.iter().all(|t| t.z == MAX_TILE_ZOOM), "{list:?}");
        }
        // A 20 e 21 la vista copre meno mondo: le tessere chieste non crescono.
        assert!(asked[2].len() <= asked[1].len() && asked[1].len() <= asked[0].len());
    }

    #[test]
    fn the_scale_bar_is_round_and_fits() {
        assert_eq!(length_text(20.0), "20 m");
        assert_eq!(length_text(1000.0), "1 km");
        assert_eq!(length_text(2000.0), "2 km");
        assert_eq!(length_text(0.5), "0,5 m");
        assert_eq!(length_text(0.05), "0,05 m");
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let rect = map_at(354.0, 450.0);
        let d = flying();
        let v = view(&d, &[], true);
        for zoom in MIN_ZOOM..=MAX_ZOOM {
            let mut state = MapState::new(zoom, Layer::Streets);
            let f = still(&ctx, rect, &t, &mut state, None, &v);
            let (m, px) = geo::scale_bar(geo::meters_per_px(here(), zoom), SCALE_MAX)
                .unwrap_or_else(|| panic!("z {zoom}: senza barra"));
            assert!(px <= SCALE_MAX + 1e-9, "z {zoom}: {px}");
            let mantissa = m / 10f64.powf(m.log10().floor());
            assert!(
                [1.0, 2.0, 5.0].iter().any(|r| (mantissa - r).abs() < 1e-6),
                "z {zoom}: {m}"
            );
            let text = length_text(m);
            assert!(find(&f.shot, &text).is_some(), "z {zoom}: manca «{text}»");
            let bar = f.shot.lines.iter().any(|[a, b]| {
                (a.y - b.y).abs() < 0.01 && ((b.x - a.x).abs() - px as f32).abs() < 0.01
            });
            assert!(bar, "z {zoom}: manca la barra di {px} px");
            check_map(&f.shot, rect, Layer::Streets, &format!("z {zoom}"));
        }
    }

    #[test]
    fn the_antimeridian_has_no_gap() {
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let rect = map_at(714.0, 746.0);
        let at = p(10.0, 179.9);
        let d = FlightData {
            fix: Fix::Live(at),
            home: Some(p(10.0, -179.95)),
            home_distance_m: Some(10.0),
            ..data()
        };
        let track = vec![vec![p(10.0, 179.95), p(10.0, -179.95)]];
        let mut state = MapState::new(MIN_ZOOM, Layer::Streets);
        let f = still(&ctx, rect, &t, &mut state, None, &view(&d, &track, true));
        let placed = tiles_on_screen(at, MIN_ZOOM, 1.0, rect);
        let row = placed
            .iter()
            .find(|(tile, _)| tile.x == 7)
            .map(|(tile, _)| tile.y)
            .unwrap_or_else(|| panic!("senza la colonna 7"));
        let col = |x: u32| {
            placed
                .iter()
                .find(|(tile, _)| tile.x == x && tile.y == row)
                .map(|(_, r)| *r)
                .unwrap_or_else(|| panic!("senza la colonna {x}"))
        };
        assert!((col(0).left() - col(7).right()).abs() < 0.01, "{placed:?}");
        covered(&f.out, &t, rect, "antimeridiano");
        let drone = drones(&f.out);
        let home = homes(&f.out);
        assert_eq!((drone.len(), home.len()), (1, 1));
        assert!(home[0].x > drone[0].center().x, "casa a sinistra del drone");
        let lines = tracks(&f.out, &t);
        assert_eq!(lines.len(), 1);
        assert!(Rect::from_points(&lines[0]).width() < 5.0, "{lines:?}");
    }

    #[test]
    fn a_map_wider_than_the_world_has_no_holes() {
        let t = tokens(ThemeKind::Dark);
        // Più larga di due mondi a z 3 (2048 punti): il drone in tre copie.
        let rect = map_at(4400.0, 400.0);
        let d = FlightData {
            fix: Fix::Live(here()),
            ..data()
        };
        for ppp in [1.0, 2.0] {
            let ctx = testkit::context(ThemeKind::Dark, ppp);
            let mut state = MapState::new(MIN_ZOOM, Layer::Streets);
            let f = still(&ctx, rect, &t, &mut state, None, &view(&d, &[], true));
            covered(&f.out, &t, rect, &format!("scala {ppp}"));
            let x = geo::world_px(here(), MIN_ZOOM).0;
            let r = f64::from(DRONE_R + 6.0);
            let copies =
                geo::world_shifts(here(), MIN_ZOOM, f64::from(rect.width()), (x - r, x + r));
            assert!(copies.len() >= 2, "{copies:?}");
            assert_eq!(drones(&f.out).len(), copies.len(), "scala {ppp}");
        }
    }

    #[test]
    fn the_home_label_without_a_bearing() {
        let d = FlightData {
            armed: Some(true),
            fix: Fix::Live(here()),
            home: Some(here()),
            home_distance_m: Some(0.0),
            home_bearing_deg: None,
            ..data()
        };
        assert_eq!(home_line(&d, None), "Casa 0 m · —");
        let far = FlightData {
            home_bearing_deg: Some(359.7),
            home_distance_m: Some(1234.4),
            ..d.clone()
        };
        assert_eq!(
            home_line(&far, Some("4:23 da armato")),
            "Casa 1234 m · 000° · 4:23 da armato"
        );
        let disarmed = FlightData {
            armed: Some(false),
            ..d.clone()
        };
        assert_eq!(
            home_line(&disarmed, Some("4:23 da armato")),
            "Casa 0 m · — · Disarmato: nessun volo in corso"
        );
        assert_eq!(
            home_line(&data(), None),
            "Casa — · Disarmato: nessun volo in corso"
        );
    }

    #[test]
    fn the_track_follows_the_session_rule() {
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let rect = map_at(714.0, 746.0);
        let disarmed = FlightData {
            fix: Fix::Live(here()),
            home: Some(north(60.0)),
            home_distance_m: Some(60.0),
            home_bearing_deg: Some(0.0),
            ..data()
        };
        let label = format!("Casa 60 m · 000° · {DISARMED}");
        // Mai armati nella sessione: drone e casa, nessuna traccia.
        let mut state = MapState::new(START_ZOOM, Layer::Streets);
        let f = still(
            &ctx,
            rect,
            &t,
            &mut state,
            None,
            &view(&disarmed, &[], true),
        );
        assert_eq!((drones(&f.out).len(), homes(&f.out).len()), (1, 1));
        assert!(tracks(&f.out, &t).is_empty());
        assert!(find(&f.shot, &label).is_some(), "manca «{label}»");
        // Dopo un volo, disarmati: la traccia dell'ultimo volo, intera.
        let flight: Vec<LatLon> = (0..50).map(|i| north(f64::from(i))).collect();
        let track = vec![flight];
        let f = still(
            &ctx,
            rect,
            &t,
            &mut state,
            None,
            &view(&disarmed, &track, true),
        );
        let lines = tracks(&f.out, &t);
        assert_eq!(lines.len(), 1);
        assert_eq!(lines[0].len(), 50);
        assert!(find(&f.shot, &label).is_some(), "manca «{label}»");
    }

    #[test]
    fn an_idle_map_asks_for_no_repaint() {
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let rect = map_at(714.0, 746.0);
        let delay = |f: &Frame| {
            f.out
                .viewport_output
                .get(&egui::ViewportId::ROOT)
                .map(|v| v.repaint_delay)
        };
        let d = flying();
        let mut state = MapState::new(START_ZOOM, Layer::Streets);
        let f = still(&ctx, rect, &t, &mut state, None, &view(&d, &[], true));
        assert_eq!(delay(&f), Some(Duration::MAX));
        // L'età dell'ultima posizione si scrive al secondo.
        let lost = lost(SystemTime::now());
        let f = still(&ctx, rect, &t, &mut state, None, &view(&lost, &[], true));
        assert!(delay(&f).is_some_and(|d| d <= Duration::from_secs(1)));
    }

    /// Lo stato del servizio arriva dal motore, e prima del suo primo stato la mappa
    /// non dice che la cache non si scrive: un motore senza cartella (il disco non si
    /// scrive) non lo dice finché «gc-tiles» non ha mandato il suo stato, e lo dice nel
    /// quadro che lo raccoglie, non in quello dopo.
    #[test]
    fn the_service_state_comes_from_the_engine() {
        assert_eq!(Service::of(None), Service::FINE);
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let rect = map_at(714.0, 746.0);
        let d = flying();
        let v = view(&d, &[], true);
        // Le richieste restano ferme nel finto: il servizio resta in ordine, e lo
        // stato da dire è solo quello del disco.
        let server = FakeServer::held();
        let mut engine = server.engine();
        assert!(!engine.status_known());
        let early = Service::of(Some(&engine));
        assert!(
            early.disk_writable,
            "prima del suo stato il disco non è giudicato"
        );
        let status =
            |s: Service| status_text(s.state(Layer::Streets), s.disk_writable, Instant::now());
        assert_eq!(status(early), None);
        let mut state = MapState::new(START_ZOOM, Layer::Streets);
        let f = pump(&ctx, rect, &t, &mut state, &mut engine, &v, |f, e| {
            e.status_known() && find(&f.shot, DISK).is_some()
        });
        assert!(f.is_some(), "«{DISK}» mai scritto");
        let known = Service::of(Some(&engine));
        assert!(!known.disk_writable);
        assert_eq!(status(known), Some((Icon::File, DISK.to_owned())));
        server.open();
    }

    /// Un cambio dello stato del servizio già arrivato dal motore si scrive nel primo
    /// quadro, non in quello dopo: «gc-tiles» finisce (il suo canale si chiude: da
    /// qui il servizio è «non in linea») prima del primo quadro, che lo raccoglie
    /// all'inizio e lo scrive subito.
    #[test]
    fn a_service_change_already_sent_is_written_in_the_first_frame() {
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let rect = map_at(714.0, 746.0);
        let d = flying();
        let v = view(&d, &[], true);
        let server = FakeServer::tiles();
        let mut engine = server.engine();
        engine.stop_core();
        let mut state = MapState::new(START_ZOOM, Layer::Streets);
        let first = frame(
            &ctx,
            rect,
            &t,
            &mut state,
            Some(&mut engine),
            None,
            &v,
            Vec::new(),
        );
        assert!(
            find(&first.shot, OFFLINE).is_some(),
            "«{OFFLINE}» non scritto nel primo quadro"
        );
    }

    /// Il quadrato del comando `i` della colonna di destra (0 il nord).
    fn column(rect: Rect, i: usize) -> Rect {
        Rect::from_min_size(
            pos2(
                rect.right() - EDGE - BUTTON,
                rect.top() + EDGE + i as f32 * (BUTTON + BUTTON_GAP),
            ),
            Vec2::splat(BUTTON),
        )
    }

    /// Un trascinamento che preme in `path[0]`, passa per gli altri punti (un quadro
    /// per passo) e rilascia nell'ultimo; quello che la mappa ha chiesto.
    fn drag_through(
        ctx: &egui::Context,
        rect: Rect,
        t: &Tokens,
        state: &mut MapState,
        v: &MapView,
        path: &[Pos2],
    ) -> Option<MapAction> {
        let (Some(&start), Some(&end)) = (path.first(), path.last()) else {
            return None;
        };
        let mut events = vec![click_events(start, true)];
        events.extend(path[1..].iter().map(|&p| vec![Event::PointerMoved(p)]));
        events.push(click_events(end, false));
        events.push(vec![Event::PointerGone]);
        let mut action = None;
        for e in events {
            action = action.or(frame(ctx, rect, t, state, None, None, v, e).action);
        }
        action
    }

    /// Un trascinamento di 60 px verso destra che parte da `start`.
    fn drag(
        ctx: &egui::Context,
        rect: Rect,
        t: &Tokens,
        state: &mut MapState,
        v: &MapView,
        start: Pos2,
    ) -> Option<MapAction> {
        let path: Vec<Pos2> = [0.0, 10.0, 30.0, 60.0]
            .iter()
            .map(|&dx| start + vec2(dx, 0.0))
            .collect();
        drag_through(ctx, rect, t, state, v, &path)
    }

    /// Un trascinamento che parte da un comando (anche spento), dal selettore, dal
    /// pulsante delle Impostazioni o dall'attribuzione non sposta la mappa, non
    /// toglie «segui» e non preme niente.
    #[test]
    fn a_drag_from_a_control_does_not_pan() {
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let rect = map_at(714.0, 746.0);
        let d = flying();
        for key in [true, false] {
            let v = view(&d, &[], key);
            let mut state = MapState::new(START_ZOOM, Layer::Streets);
            let f = still(&ctx, rect, &t, &mut state, None, &v);
            let text = |what: &str| {
                find(&f.shot, what)
                    .map(|d| d.rect.center())
                    .unwrap_or_else(|| panic!("manca «{what}»"))
            };
            let mut controls = vec![
                (ZOOM_IN, column(rect, 1).center()),
                (ZOOM_OUT, column(rect, 2).center()),
                (CENTER, column(rect, 3).center()),
                (STREETS, text(STREETS)),
                (SATELLITE, text(SATELLITE)),
                ("attribuzione", text(provider(Layer::Streets).attribution)),
            ];
            if !key {
                controls.push((OPEN_SETTINGS, text(OPEN_SETTINGS)));
            }
            for (name, at) in controls {
                let mut state = MapState::new(START_ZOOM, Layer::Streets);
                still(&ctx, rect, &t, &mut state, None, &v);
                let action = drag(&ctx, rect, &t, &mut state, &v, at);
                let case = format!("{name}, chiave {key}");
                assert_eq!(action, None, "{case}: ha premuto");
                assert!(state.follow, "{case}: «segui» tolto");
                assert_eq!(center(&state, &d), Some(here()), "{case}: mappa spostata");
                assert_eq!(state.zoom, START_ZOOM, "{case}: zoom cambiato");
                assert_eq!(state.layer, Layer::Streets, "{case}: livello cambiato");
            }
        }
    }

    /// Il caso contrario: un trascinamento che parte dalla mappa e passa sopra un
    /// comando (e rilascia fuori) sposta ancora la mappa, e il comando non preme.
    #[test]
    fn a_drag_from_the_map_over_a_control_still_pans() {
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let rect = map_at(714.0, 746.0);
        let d = flying();
        let v = view(&d, &[], true);
        let mut state = MapState::new(START_ZOOM, Layer::Streets);
        still(&ctx, rect, &t, &mut state, None, &v);
        let plus = column(rect, 1).center();
        let start = plus - vec2(200.0, 0.0);
        let path = [
            start,
            start + vec2(60.0, 0.0),
            plus,
            start + vec2(0.0, 100.0),
        ];
        let action = drag_through(&ctx, rect, &t, &mut state, &v, &path);
        assert_eq!(action, None, "il comando ha premuto");
        assert!(!state.follow, "«segui» non tolto");
        assert_ne!(center(&state, &d), Some(here()), "mappa ferma");
        assert_eq!(state.zoom, START_ZOOM, "zoom cambiato");
    }

    /// Il motore parte una volta sola, al primo disegno, anche su più quadri; con
    /// `start_engine` parte con il servizio e la cartella dati.
    #[test]
    fn the_engine_starts_once() {
        use std::sync::atomic::{AtomicUsize, Ordering};
        let ctx = egui::Context::default();
        let started = Arc::new(AtomicUsize::new(0));
        let n = Arc::clone(&started);
        let mut empty = MapMemory::starting(Box::new(move |_| {
            n.fetch_add(1, Ordering::SeqCst);
            None
        }));
        for _ in 0..3 {
            assert!(empty.parts(&ctx).1.is_none());
        }
        assert_eq!(started.load(Ordering::SeqCst), 1, "senza motore");
        let dir = crate::tiles::fake::TempDir::new("mappa-avvio");
        let server = FakeServer::tiles();
        let (cache, fetchers) = (dir.path().to_path_buf(), server.fetchers());
        let mut fetchers = Some(fetchers);
        let n = Arc::clone(&started);
        let mut memory = MapMemory::starting(Box::new(move |ctx| {
            n.fetch_add(1, Ordering::SeqCst);
            Some(start_engine(ctx, Some(cache.clone()), fetchers.take()?))
        }));
        for _ in 0..3 {
            assert!(memory.parts(&ctx).1.is_some());
        }
        assert_eq!(started.load(Ordering::SeqCst), 2, "con il motore");
    }

    /// Le richieste di ridisegno subito di `ctx`, contate: la sveglia
    /// dell'interfaccia, come in eframe.
    fn wakes(ctx: &egui::Context) -> Arc<std::sync::atomic::AtomicUsize> {
        let n = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let seen = Arc::clone(&n);
        ctx.set_request_repaint_callback(move |info| {
            if info.delay.is_zero() {
                seen.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
            }
        });
        n
    }

    fn repaint_delay(f: &Frame) -> Duration {
        f.out
            .viewport_output
            .get(&egui::ViewportId::ROOT)
            .map_or(Duration::MAX, |v| v.repaint_delay)
    }

    /// Disegna solo quando l'interfaccia è svegliata, come eframe: dopo una richiesta
    /// di ridisegno subito (del quadro stesso o del motore) o allo scadere del
    /// ritardo chiesto dal quadro. Al più `WAIT_LIMIT`; il quadro in cui `done` è vero.
    #[expect(
        clippy::too_many_arguments,
        reason = "un quadro di prova con tutto quello che lo fa, più la sveglia"
    )]
    fn woken(
        ctx: &egui::Context,
        rect: Rect,
        t: &Tokens,
        state: &mut MapState,
        engine: &mut TileEngine,
        v: &MapView,
        wakes: &std::sync::atomic::AtomicUsize,
        mut done: impl FnMut(&Frame, &TileEngine) -> bool,
    ) -> Option<Frame> {
        use std::sync::atomic::Ordering;
        let end = Instant::now() + testkit::WAIT_LIMIT;
        loop {
            let seen = wakes.load(Ordering::SeqCst);
            let f = frame(ctx, rect, t, state, Some(engine), None, v, Vec::new());
            if done(&f, engine) {
                return Some(f);
            }
            let delay = repaint_delay(&f);
            let since = Instant::now();
            while wakes.load(Ordering::SeqCst) == seen && since.elapsed() < delay {
                if Instant::now() >= end {
                    return None;
                }
                std::thread::sleep(Duration::from_millis(1));
            }
        }
    }

    /// Sul campo con la cache: senza rete («non in linea», nessun ridisegno adagio),
    /// le tessere che arrivano dalla cache su disco svegliano l'interfaccia da sole
    /// e si disegnano tutte, anche più di quelle che un quadro carica.
    #[test]
    fn tiles_from_the_disk_cache_draw_when_offline() {
        let t = tokens(ThemeKind::Dark);
        let dir = crate::tiles::fake::TempDir::new("mappa-sul-campo");
        let rect = map_at(600.0, 600.0);
        let d = flying();
        let v = view(&d, &[], true);
        let visible = geo::visible_tiles(here(), START_ZOOM, (600.0, 600.0));
        assert!(visible.len() > 4, "più tessere di quelle di un quadro");
        let all_in = |e: &TileEngine| {
            visible
                .iter()
                .all(|t| e.texture(Layer::Streets, *t).is_some())
        };
        // In casa, con la rete: le tessere attorno a qui vanno nella cache.
        {
            let ctx = testkit::context(ThemeKind::Dark, 1.0);
            let server = FakeServer::cacheable();
            let mut engine = start_engine(&ctx, Some(dir.path().to_path_buf()), server.fetchers());
            let mut state = MapState::new(START_ZOOM, Layer::Streets);
            let home = pump(&ctx, rect, &t, &mut state, &mut engine, &v, |_, e| {
                all_in(e)
            });
            assert!(home.is_some(), "la cache non si riempie");
        }
        // Sul campo, senza rete: prima un posto senza cache, fino a «non in linea».
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let wakes = wakes(&ctx);
        let server = FakeServer::silent();
        let mut engine = start_engine(&ctx, Some(dir.path().to_path_buf()), server.fetchers());
        let mut state = MapState::new(START_ZOOM, Layer::Streets);
        state.look_at(p(40.0, 12.0));
        let offline = pump(&ctx, rect, &t, &mut state, &mut engine, &v, |_, e| {
            e.state(Layer::Streets) == HostState::Offline
        });
        assert!(offline.is_some(), "mai «non in linea»");
        // Senza rete e senza cache le tessere di qui mancano, e non c'è niente da
        // aspettare: il quadro sta fermo, nessun ridisegno adagio.
        let lonely = geo::visible_tiles(p(40.0, 12.0), START_ZOOM, (600.0, 600.0));
        // L'attesa adagio dura 30 s di tempo dei quadri (un quadro ne conta 1/60): un
        // quadro fermo ci deve essere molto prima, a poche decine di quadri.
        let mut still = false;
        for _ in 0..120 {
            let f = frame(
                &ctx,
                rect,
                &t,
                &mut state,
                Some(&mut engine),
                None,
                &v,
                Vec::new(),
            );
            if repaint_delay(&f) == Duration::MAX {
                still = true;
                break;
            }
            std::thread::sleep(Duration::from_millis(5));
        }
        assert!(still, "«non in linea» ridisegna senza fine");
        assert!(
            lonely
                .iter()
                .all(|t| engine.texture(Layer::Streets, *t).is_none()),
            "tessere di qui già arrivate"
        );
        // Poi qui: la vista nuova va al motore, e tutte le tessere della cache
        // arrivano prima del quadro dopo (più di quelle che un quadro carica). Ogni
        // tessera si disegna, svegliati solo dal motore e dalla mappa.
        state.look_at(here());
        frame(
            &ctx,
            rect,
            &t,
            &mut state,
            Some(&mut engine),
            None,
            &v,
            Vec::new(),
        );
        let end = Instant::now() + testkit::WAIT_LIMIT;
        let shown = |e: &TileEngine| {
            visible
                .iter()
                .filter(|t| e.texture(Layer::Streets, **t).is_some())
                .count()
        };
        while engine.collect_without_frame() + shown(&engine) < visible.len() {
            assert!(Instant::now() < end, "la cache non risponde");
            std::thread::sleep(Duration::from_millis(5));
        }
        let drawn = woken(
            &ctx,
            rect,
            &t,
            &mut state,
            &mut engine,
            &v,
            &wakes,
            |f, e| {
                let shown: Vec<egui::TextureId> =
                    images(&f.out).into_iter().map(|(id, _)| id).collect();
                visible.iter().all(|t| {
                    e.texture(Layer::Streets, *t)
                        .is_some_and(|tex| shown.contains(&tex.id()))
                })
            },
        );
        assert!(drawn.is_some(), "le tessere della cache non si disegnano");
        assert_eq!(engine.state(Layer::Streets), HostState::Offline);
    }

    /// Con tutte le tessere arrivate e niente in arrivo, nessun quadro chiede un
    /// ridisegno e nessuno sveglia l'interfaccia.
    #[test]
    fn a_loaded_map_asks_for_no_repaint() {
        use std::sync::atomic::Ordering;
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let wakes = wakes(&ctx);
        let dir = crate::tiles::fake::TempDir::new("mappa-ferma");
        let server = FakeServer::tiles();
        let mut engine = start_engine(&ctx, Some(dir.path().to_path_buf()), server.fetchers());
        let rect = map_at(600.0, 600.0);
        let d = flying();
        let v = view(&d, &[], true);
        let visible = geo::visible_tiles(here(), START_ZOOM, (600.0, 600.0));
        let mut state = MapState::new(START_ZOOM, Layer::Streets);
        let loaded = pump(&ctx, rect, &t, &mut state, &mut engine, &v, |f, e| {
            visible
                .iter()
                .all(|t| e.texture(Layer::Streets, *t).is_some())
                && repaint_delay(f) == Duration::MAX
        });
        assert!(loaded.is_some(), "le tessere non arrivano");
        // Niente più in arrivo, senza contare il tempo: «gc-tiles» legge i messaggi
        // in ordine, e quando risponde a una chiave (qualunque: il finto non la
        // guarda) ha già mandato tutto quello che veniva prima, ultimo stato
        // compreso, e le sue sveglie sono già fatte. Poi un quadro raccoglie e
        // disegna, e da qui nessun quadro e nessuna sveglia.
        engine.set_key(Some(crate::tiles::Secret::new("prova".to_owned())), 0);
        let end = Instant::now() + testkit::WAIT_LIMIT;
        while engine.key_missing() {
            engine.collect_without_frame();
            assert!(Instant::now() < end, "il motore non risponde");
            std::thread::sleep(Duration::from_millis(5));
        }
        // Il primo quadro raccoglie e porta con sé la sveglia della chiave; il
        // secondo è fermo.
        let mut settled = None;
        for _ in 0..2 {
            settled = Some(frame(
                &ctx,
                rect,
                &t,
                &mut state,
                Some(&mut engine),
                None,
                &v,
                Vec::new(),
            ));
        }
        assert!(!engine.has_pending(), "immagini ancora in attesa");
        assert_eq!(settled.map(|f| repaint_delay(&f)), Some(Duration::MAX));
        let before = wakes.load(Ordering::SeqCst);
        for n in 0..10 {
            let f = frame(
                &ctx,
                rect,
                &t,
                &mut state,
                Some(&mut engine),
                None,
                &v,
                Vec::new(),
            );
            assert_eq!(repaint_delay(&f), Duration::MAX, "quadro {n}");
            std::thread::sleep(Duration::from_millis(20));
        }
        assert_eq!(
            wakes.load(Ordering::SeqCst),
            before,
            "svegliata senza niente in arrivo"
        );
    }

    /// Senza motivo, in una mappa più bassa della più piccola della pagina (`MIN_HEIGHT`,
    /// dove niente sta) il selettore dei livelli è la scelta che si prende comunque: da
    /// Satellite si torna a Strade.
    #[test]
    fn below_the_floor_the_selector_is_the_last_resort() {
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let rect = map_at(240.0, 200.0);
        let d = lost(SystemTime::now());
        let track = long_track();
        let v = view(&d, &track, true);
        let service = Service {
            disk_writable: false,
            ..Service::FINE
        };
        let mut state = MapState::new(START_ZOOM, Layer::Satellite);
        let f = still(&ctx, rect, &t, &mut state, Some(service), &v);
        assert_eq!(state.layer, Layer::Satellite);
        let at = find(&f.shot, STREETS)
            .map(|d| d.rect.center())
            .unwrap_or_else(|| panic!("manca «{STREETS}»"));
        frame(
            &ctx,
            rect,
            &t,
            &mut state,
            None,
            Some(service),
            &v,
            click_events(at, true),
        );
        frame(
            &ctx,
            rect,
            &t,
            &mut state,
            None,
            Some(service),
            &v,
            click_events(at, false),
        );
        assert_eq!(state.layer, Layer::Streets);
    }

    /// Un comando spento dice nel tooltip perché.
    #[test]
    fn the_off_commands_say_why() {
        let mut state = MapState::new(MAX_ZOOM, Layer::Streets);
        let tips = |s: &MapState| commands(s).map(|(_, tip, on)| (tip, on));
        assert_eq!(
            tips(&state),
            [
                ("Ingrandisci: già al massimo", false),
                (ZOOM_OUT, true),
                ("Centra sul drone: la mappa lo segue già", false),
            ]
        );
        state.zoom = MIN_ZOOM;
        state.follow = false;
        assert_eq!(
            tips(&state),
            [
                (ZOOM_IN, true),
                ("Rimpicciolisci: già al minimo", false),
                (CENTER, true),
            ]
        );
    }

    /// Uno stato della mappa da provare.
    struct Case {
        name: &'static str,
        data: FlightData,
        key: bool,
        armed_for: Option<&'static str>,
        service: Service,
        layer: Layer,
        zoom: u8,
        track: Vec<Vec<LatLon>>,
        /// L'altezza più bassa a cui lo stato è provato pulito, in una colonna di 240 e
        /// più (`the_map_is_clean_at_its_floor`): mai sopra `MIN_HEIGHT`, la più bassa
        /// che la pagina dà alla mappa.
        floor: f32,
    }

    fn cases() -> Vec<Case> {
        let with = |streets| Service {
            streets,
            ..Service::FINE
        };
        let esri = |esri| Service {
            esri,
            ..Service::FINE
        };
        let base = |name| Case {
            name,
            data: flying(),
            key: true,
            armed_for: None,
            service: Service::FINE,
            layer: Layer::Streets,
            zoom: START_ZOOM,
            track: Vec::new(),
            floor: CLEAN_HEIGHT,
        };
        let wall = SystemTime::now();
        let paused = HostState::Paused {
            status: 429,
            until: Instant::now() + Duration::from_secs(300),
        };
        vec![
            Case {
                track: long_track(),
                armed_for: Some("4:23 da armato"),
                ..base("in volo, traccia lunga")
            },
            Case {
                data: lost(wall),
                ..base("ultima posizione nota")
            },
            Case {
                data: data(),
                ..base("nessuna posizione")
            },
            Case {
                data: data(),
                key: false,
                ..base("nessuna posizione, senza chiave")
            },
            Case {
                key: false,
                armed_for: Some("— da armato"),
                ..base("Satellite senza chiave")
            },
            Case {
                service: with(HostState::Offline),
                ..base("non in linea")
            },
            Case {
                service: esri(HostState::KeyRejected { status: 498 }),
                layer: Layer::Satellite,
                ..base("chiave rifiutata")
            },
            Case {
                service: esri(HostState::Offline),
                layer: Layer::Satellite,
                ..base("Esri non risponde")
            },
            Case {
                service: esri(paused),
                layer: Layer::Satellite,
                ..base("Esri fermo")
            },
            Case {
                service: esri(HostState::Invalid),
                layer: Layer::Satellite,
                data: lost(wall),
                track: long_track(),
                armed_for: Some("4:23 da armato"),
                ..base("Esri tessere non valide, ultima posizione")
            },
            Case {
                service: Service {
                    esri: HostState::Offline,
                    streets: HostState::Offline,
                    disk_writable: false,
                },
                layer: Layer::Satellite,
                data: lost(wall),
                track: long_track(),
                floor: MIN_HEIGHT,
                ..base("rete assente, Esri e Strade non in linea, ultima posizione")
            },
            Case {
                service: esri(paused),
                layer: Layer::Satellite,
                data: lost(wall),
                track: long_track(),
                armed_for: Some("— da armato"),
                ..base("Esri fermo, ultima posizione")
            },
            Case {
                service: esri(HostState::Offline),
                layer: Layer::Satellite,
                data: data(),
                ..base("Esri non risponde, nessuna posizione")
            },
            Case {
                service: Service {
                    disk_writable: false,
                    ..Service::FINE
                },
                ..base("cache non scrivibile")
            },
            Case {
                service: with(paused),
                ..base("servizio fermo")
            },
            Case {
                service: with(HostState::Invalid),
                ..base("tessere non valide")
            },
            Case {
                layer: Layer::Satellite,
                key: false,
                ..base("chiave tolta")
            },
            Case {
                layer: Layer::Satellite,
                ..base("Satellite, in caricamento")
            },
            Case {
                zoom: MIN_ZOOM,
                ..base("zoom minimo")
            },
            Case {
                zoom: MAX_ZOOM,
                ..base("zoom massimo")
            },
            Case {
                data: lost(wall),
                key: false,
                service: with(HostState::Offline),
                track: long_track(),
                ..base("ultima posizione, senza chiave, non in linea")
            },
            Case {
                service: Service {
                    esri: paused,
                    streets: HostState::Offline,
                    disk_writable: true,
                },
                layer: Layer::Satellite,
                data: lost(wall),
                track: long_track(),
                floor: MIN_HEIGHT,
                ..base("Esri fermo e Strade non in linea, ultima posizione")
            },
            Case {
                service: Service {
                    esri: HostState::Invalid,
                    streets: paused,
                    disk_writable: true,
                },
                layer: Layer::Satellite,
                data: lost(wall),
                track: long_track(),
                floor: MIN_HEIGHT,
                ..base("Esri non valido e Strade fermo, ultima posizione")
            },
            Case {
                service: Service {
                    esri: HostState::KeyRejected { status: 498 },
                    streets: HostState::Offline,
                    disk_writable: false,
                },
                layer: Layer::Satellite,
                data: lost(wall),
                track: long_track(),
                floor: MIN_HEIGHT,
                ..base("chiave rifiutata e Strade non in linea, ultima posizione")
            },
            Case {
                service: with(HostState::Offline),
                layer: Layer::Satellite,
                key: false,
                data: lost(wall),
                track: long_track(),
                floor: MIN_HEIGHT,
                ..base("senza chiave e Strade non in linea, ultima posizione")
            },
        ]
    }

    /// Le colonne della mappa provate: la più piccola (colonna trascinata al minimo,
    /// con la cornice più bassa, quella della fascia dei messaggi fissa), la finestra minima, quella di
    /// partenza e uno schermo largo.
    const COLUMNS: [(f32, f32); 4] = [
        (240.0, 370.0),
        (354.0, 526.0),
        (714.0, 746.0),
        (966.0, 966.0),
    ];

    /// L'altezza della riga di stato con i valori più larghi nella colonna `left`.
    fn status_height(ctx: &egui::Context, t: &Tokens, left: Rect) -> f32 {
        let st = super::super::tests::widest_status();
        let mut h = 0.0;
        let mut input = RawInput::default();
        input
            .viewports
            .entry(egui::ViewportId::ROOT)
            .or_default()
            .native_pixels_per_point = Some(testkit::ppp(ctx));
        let mut out = ctx.run_ui(input, |ui| {
            h = super::super::status_line(ui, t, &st, left);
        });
        out.textures_delta.clear();
        h
    }

    /// Senza rete, in una colonna stretta e bassa, i testi di stato (non in linea,
    /// ultima posizione) hanno la precedenza sul selettore dei livelli: il selettore
    /// sparisce invece di toccarli, e ricompare con la mappa più alta.
    #[test]
    fn the_selector_yields_to_the_status_texts_in_a_low_map() {
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let wall = SystemTime::now();
        let d = lost(wall);
        let track = long_track();
        let v = MapView {
            data: &d,
            track: &track,
            key_present: true,
            armed_for_text: None,
        };
        let net_down = Service {
            esri: HostState::Offline,
            streets: HostState::Offline,
            disk_writable: false,
        };
        let drawn = |h: f32| {
            let rect = map_at(240.0, h);
            let mut state = MapState::new(START_ZOOM, Layer::Satellite);
            let f = still(&ctx, rect, &t, &mut state, Some(net_down), &v);
            check_map(&f.shot, rect, state.layer, &format!("240 × {h}"));
            assert_eq!(state.layer, Layer::Satellite, "senza rete resta Satellite");
            find(&f.shot, STREETS).is_some()
        };
        assert!(!drawn(MIN_HEIGHT), "bassa: nessun selettore");
        assert!(drawn(370.0), "alta: il selettore c'è");
    }

    /// Con la chiave il selettore dei livelli c'è sempre: da Satellite si torna a
    /// Strade con un clic, sul segmento «Strade» o sul comando dei livelli.
    fn back_to_streets(
        ctx: &egui::Context,
        rect: Rect,
        t: &Tokens,
        c: &Case,
        v: &MapView,
        case: &str,
    ) {
        let mut state = MapState::new(c.zoom, Layer::Satellite);
        let f = still(ctx, rect, t, &mut state, Some(c.service), v);
        let at = find(&f.shot, STREETS).map_or(column(rect, 4).center(), |d| d.rect.center());
        let down = frame(
            ctx,
            rect,
            t,
            &mut state,
            None,
            Some(c.service),
            v,
            click_events(at, true),
        );
        let up = frame(
            ctx,
            rect,
            t,
            &mut state,
            None,
            Some(c.service),
            v,
            click_events(at, false),
        );
        frame(
            ctx,
            rect,
            t,
            &mut state,
            None,
            Some(c.service),
            v,
            vec![Event::PointerGone],
        );
        assert_eq!(down.action.or(up.action), None, "{case}: azione");
        assert_eq!(state.layer, Layer::Streets, "{case}: Strade non si sceglie");
    }

    fn sweep(kind: ThemeKind, scales: &[f32], columns: &[(f32, f32)]) {
        let t = tokens(kind);
        for &ppp in scales {
            let ctx = testkit::context(kind, ppp);
            for &(w, h) in columns {
                let left = Rect::from_min_size(pos2(78.0, 70.0), vec2(w, h));
                let rect = super::super::map_rect(left, status_height(&ctx, &t, left));
                for c in cases() {
                    let case = format!(
                        "colonna {w}×{h}, mappa {}×{}, {kind:?}, scala {ppp}, {}",
                        rect.width(),
                        rect.height(),
                        c.name
                    );
                    let mut state = MapState::new(c.zoom, c.layer);
                    let v = MapView {
                        data: &c.data,
                        track: &c.track,
                        key_present: c.key,
                        armed_for_text: c.armed_for,
                    };
                    let f = still(&ctx, rect, &t, &mut state, Some(c.service), &v);
                    check_map(&f.shot, rect, state.layer, &case);
                    if c.key {
                        back_to_streets(&ctx, rect, &t, &c, &v, &case);
                    }
                }
            }
        }
    }

    /// I due temi alle scale 1 e 2, alle due colonne più piccole, in ogni stato.
    #[test]
    fn map_texts_never_touch() {
        sweep(ThemeKind::Dark, &[1.0, 2.0], &COLUMNS[..2]);
        sweep(ThemeKind::Light, &[1.0, 2.0], &COLUMNS[..2]);
    }

    #[test]
    #[ignore = "lenta: la fa girare il coordinatore all'unione"]
    fn map_texts_never_touch_dark_every_scale() {
        sweep(ThemeKind::Dark, &SCALES, &COLUMNS);
    }

    #[test]
    #[ignore = "lenta: la fa girare il coordinatore all'unione"]
    fn map_texts_never_touch_light_every_scale() {
        sweep(ThemeKind::Light, &SCALES, &COLUMNS);
    }

    /// Il pavimento della mappa: dalla colonna più stretta della pagina (240) a quella
    /// di partenza, a ogni scala, ogni stato ha le sue regole al più basso provato
    /// (`CLEAN_HEIGHT`) e a `MIN_HEIGHT`, che gli sta sopra di `FLOOR_MARGIN`. Già a
    /// 218 punti, larga 240 o 270, la barra di scala tocca un'icona e la chiave
    /// rifiutata tocca il selettore: per questo il pavimento non scende sotto 220.
    #[test]
    fn the_map_is_clean_at_its_floor() {
        let t = tokens(ThemeKind::Dark);
        assert_eq!(MIN_HEIGHT, CLEAN_HEIGHT + FLOOR_MARGIN);
        for c in cases() {
            assert!(
                (CLEAN_HEIGHT..=MIN_HEIGHT).contains(&c.floor),
                "{}: pavimento {} fuori da {CLEAN_HEIGHT}..={MIN_HEIGHT}",
                c.name,
                c.floor
            );
        }
        for ppp in SCALES {
            let ctx = testkit::context(ThemeKind::Dark, ppp);
            for w in [240.0, 270.0, 354.0, 714.0] {
                for c in cases() {
                    for h in [c.floor, MIN_HEIGHT] {
                        let rect = map_at(w, h);
                        let case = format!("{w} × {h}, scala {ppp}, {}", c.name);
                        let mut state = MapState::new(c.zoom, c.layer);
                        let v = MapView {
                            data: &c.data,
                            track: &c.track,
                            key_present: c.key,
                            armed_for_text: c.armed_for,
                        };
                        let f = still(&ctx, rect, &t, &mut state, Some(c.service), &v);
                        check_map(&f.shot, rect, state.layer, &case);
                    }
                }
            }
        }
    }
}
