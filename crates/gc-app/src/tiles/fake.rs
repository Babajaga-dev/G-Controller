//! Un servizio di tessere finto per le prove della mappa (piano del volo, task 15):
//! nessuna rete e nessuna cartella. Risponde a ogni richiesta con un'immagine da
//! 256 × 256 del formato del servizio, oppure non risponde mai (`silent`, la rete
//! assente); un cancello facoltativo ferma le richieste dentro `get` finché la prova
//! non le lascia andare. Tiene l'elenco delle richieste, senza la chiave (che il finto
//! non vede: arriva solo come `Secret`). Le sue tessere non vanno in cache
//! (`no-store`), tranne quelle di `cacheable` e di `accepting`. Con `accepting` fa
//! come Esri: accetta solo la chiave data e rifiuta ogni altra (HTTP 498).

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::time::Instant;

use super::decode::tests::{jpeg, png};
pub(crate) use super::engine::tests::TempDir;
use super::{FetchError, TileEngine, TileFetch, TileRequest, TileResponse};

/// Chi costruisce un `TileFetch` per ogni thread di rete del motore.
pub(crate) type Fetchers = Box<dyn Fn() -> Box<dyn TileFetch> + Send>;

/// L'host di OpenStreetMap (`provider(Layer::Streets).host`): le sue tessere sono PNG.
const OSM: &str = "tile.openstreetmap.org";

/// Una richiesta vista dal finto.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Asked {
    pub(crate) host: &'static str,
    pub(crate) path: String,
    /// La richiesta portava una chiave (mai il suo valore).
    pub(crate) keyed: bool,
}

#[derive(Default)]
struct Gate {
    /// Con il cancello chiuso ogni richiesta aspetta un permesso.
    closed: bool,
    waiting: usize,
    permits: usize,
}

struct Inner {
    answers: bool,
    cache_control: &'static str,
    /// La sola chiave che il Satellite finto accetta; `None`: le accetta tutte.
    esri_key: Option<&'static str>,
    /// Esri non risponde (errore di rete) finché la prova non lo riporta in linea.
    esri_mute: AtomicBool,
    log: Mutex<Vec<Asked>>,
    gate: Mutex<Gate>,
    cv: Condvar,
}

/// Il servizio finto, condiviso fra i due thread di rete del motore e la prova.
#[derive(Clone)]
pub(crate) struct FakeServer(Arc<Inner>);

impl FakeServer {
    fn new(answers: bool, closed: bool, cache_control: &'static str) -> FakeServer {
        FakeServer(Arc::new(Inner {
            answers,
            cache_control,
            esri_key: None,
            esri_mute: AtomicBool::new(false),
            log: Mutex::new(Vec::new()),
            gate: Mutex::new(Gate {
                closed,
                ..Gate::default()
            }),
            cv: Condvar::new(),
        }))
    }

    /// Risponde subito a ogni richiesta con la tessera.
    pub(crate) fn tiles() -> FakeServer {
        FakeServer::new(true, false, "no-store")
    }

    /// Come `tiles`, con tessere che valgono 10 minuti: vanno nella cache su disco.
    pub(crate) fn cacheable() -> FakeServer {
        FakeServer::new(true, false, "max-age=600")
    }

    /// Come `cacheable`, ma il Satellite finto accetta solo la chiave `key` (un
    /// valore finto della prova) e rifiuta le altre come Esri, con HTTP 498.
    pub(crate) fn accepting(key: &'static str) -> FakeServer {
        let mut server = FakeServer::cacheable();
        if let Some(inner) = Arc::get_mut(&mut server.0) {
            inner.esri_key = Some(key);
        }
        server
    }

    /// Come `tiles`, ma Esri non risponde (errore di rete) finché la prova non lo
    /// riporta in linea con `esri_back`; Strade risponde.
    pub(crate) fn esri_mute() -> FakeServer {
        let server = FakeServer::tiles();
        server.0.esri_mute.store(true, Ordering::SeqCst);
        server
    }

    /// Esri torna a rispondere.
    pub(crate) fn esri_back(&self) {
        self.0.esri_mute.store(false, Ordering::SeqCst);
    }

    /// Non risponde mai: ogni richiesta è un errore di rete.
    pub(crate) fn silent() -> FakeServer {
        FakeServer::new(false, false, "no-store")
    }

    /// Risponde con la tessera, ma ogni richiesta si ferma nel finto finché la prova
    /// non la lascia andare (`release`, `open`).
    pub(crate) fn held() -> FakeServer {
        FakeServer::new(true, true, "no-store")
    }

    /// Le richieste viste fin qui, in ordine.
    pub(crate) fn asked(&self) -> Vec<Asked> {
        self.0.log.lock().map(|l| l.clone()).unwrap_or_default()
    }

    /// Vero con `n` richieste ferme nel finto e nessun permesso ancora da usare.
    pub(crate) fn holding(&self, n: usize) -> bool {
        self.0
            .gate
            .lock()
            .is_ok_and(|g| g.waiting == n && g.permits == 0)
    }

    /// Lascia andare le richieste ferme adesso, non le prossime.
    pub(crate) fn release(&self) {
        if let Ok(mut g) = self.0.gate.lock() {
            g.permits = g.waiting;
        }
        self.0.cv.notify_all();
    }

    /// Apre il cancello: passano tutte, anche le prossime.
    pub(crate) fn open(&self) {
        if let Ok(mut g) = self.0.gate.lock() {
            g.closed = false;
        }
        self.0.cv.notify_all();
    }

    /// Vero quando nessun altro tiene il finto: i thread di rete del motore sono
    /// usciti, e con loro ogni richiesta che avevano. Da qui `asked` non cambia più.
    pub(crate) fn alone(&self) -> bool {
        Arc::strong_count(&self.0) == 1
    }

    /// Questo servizio per tutti e due i livelli, come `tiles::system_fetchers`.
    pub(crate) fn fetchers(&self) -> Fetchers {
        let server = self.clone();
        Box::new(move || Box::new(server.clone()) as Box<dyn TileFetch>)
    }

    /// Un motore senza cartella con questo servizio per tutti e due i livelli.
    pub(crate) fn engine(&self) -> TileEngine {
        self.engine_with_mono(Arc::new(Instant::now))
    }

    /// Come `engine`, con l'istante monotono di «gc-tiles» dato dalla prova.
    pub(crate) fn engine_with_mono(
        &self,
        mono: Arc<dyn Fn() -> Instant + Send + Sync>,
    ) -> TileEngine {
        TileEngine::start_with_clocks(
            None,
            self.fetchers(),
            Box::new(|| {}),
            Arc::new(|| Some(1_700_000_000)),
            mono,
        )
    }

    /// Dentro `get`, con il cancello chiuso: aspetta un permesso.
    fn wait(&self) {
        let Ok(mut g) = self.0.gate.lock() else {
            return;
        };
        if !g.closed {
            return;
        }
        g.waiting += 1;
        self.0.cv.notify_all();
        while g.closed && g.permits == 0 {
            g = match self.0.cv.wait(g) {
                Ok(g) => g,
                Err(_) => return,
            };
        }
        g.permits = g.permits.saturating_sub(1);
        g.waiting -= 1;
    }
}

impl TileFetch for FakeServer {
    fn get(&mut self, req: &TileRequest) -> Result<TileResponse, FetchError> {
        if let Ok(mut log) = self.0.log.lock() {
            log.push(Asked {
                host: req.host,
                path: req.path.clone(),
                keyed: req.token.is_some(),
            });
        }
        self.wait();
        if !self.0.answers {
            return Err(FetchError::Network);
        }
        let osm = req.host == OSM;
        if !osm && self.0.esri_mute.load(Ordering::SeqCst) {
            return Err(FetchError::Network);
        }
        if let Some(key) = self.0.esri_key.filter(|_| !osm) {
            if req.token.as_ref().map(|s| s.expose()) != Some(key) {
                // Il rifiuto di Esri: un errore in JSON con lo stato 498.
                return Ok(TileResponse {
                    status: 498,
                    content_type: Some("application/json".to_owned()),
                    body: br#"{"error":{"code":498,"message":"Invalid token."}}"#.to_vec(),
                    ..TileResponse::default()
                });
            }
        }
        Ok(TileResponse {
            status: 200,
            content_type: Some(if osm { "image/png" } else { "image/jpeg" }.to_owned()),
            cache_control: Some(self.0.cache_control.to_owned()),
            body: if osm {
                png(256, 256, [90, 140, 90])
            } else {
                jpeg(256, 256, [60, 80, 60])
            },
            ..TileResponse::default()
        })
    }
}
