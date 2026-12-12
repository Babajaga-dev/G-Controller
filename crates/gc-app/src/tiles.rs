//! Il motore delle tessere della mappa (spec §8, §9.7): thread suoi, cache HTTP su
//! disco, decodifica delle immagini e, su Windows, WinHTTP.
//!
//! La logica pura (servizi, indirizzi, foglietti della cache, coda delle richieste)
//! sta in `gc_core::flight::tiles`; qui ci sono solo i thread, il disco e la rete.
//! L'interfaccia non aspetta mai: manda messaggi a «gc-tiles» e raccoglie i
//! risultati con `try_recv` (`engine.rs`).
//!
//! La chiave ArcGIS arriva come [`Secret`]: non la scrivono `Debug` né `Display`,
//! non va in nessun file, testo d'errore o registro, e si aggiunge all'indirizzo
//! solo dentro la funzione di WinHTTP che manda la richiesta (`winhttp.rs`).

mod decode;
mod disk;
mod engine;
#[cfg(test)]
pub(crate) mod fake;
#[cfg(windows)]
mod winhttp;

use std::fmt;
use std::path::PathBuf;

pub use engine::{Declared, TileEngine};

/// Un segreto (la chiave ArcGIS): `Debug` e `Display` scrivono «‹chiave›», e alla
/// fine della sua vita i byte si azzerano. Non ha un `Clone` pubblico.
pub struct Secret(String);

impl Secret {
    pub fn new(s: String) -> Secret {
        Secret(s)
    }

    /// Il testo vero, solo per chi compone la richiesta e per il confronto fra due
    /// chiavi.
    fn expose(&self) -> &str {
        &self.0
    }

    /// Una copia per una richiesta: ogni copia si azzera da sola.
    fn duplicate(&self) -> Secret {
        Secret(self.0.clone())
    }
}

impl fmt::Debug for Secret {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("‹chiave›")
    }
}

impl fmt::Display for Secret {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("‹chiave›")
    }
}

impl Drop for Secret {
    fn drop(&mut self) {
        zero_string(&mut self.0);
    }
}

/// Azzera i byte di una stringa prima di lasciarla: `into_bytes` tiene lo stesso
/// buffer, e `black_box` non lascia togliere la scrittura come inutile.
fn zero_string(s: &mut String) {
    let mut bytes = std::mem::take(s).into_bytes();
    bytes.fill(0);
    std::hint::black_box(&bytes);
}

/// Una richiesta di tessera. Il `Debug` mostra il token come «‹chiave›».
#[derive(Debug)]
pub struct TileRequest {
    /// L'host del servizio (`Provider::host`): solo HTTPS, porta 443.
    pub host: &'static str,
    /// Il percorso **senza la chiave** (`tile_path`).
    pub path: String,
    /// La chiave ArcGIS, per Esri; la aggiunge al percorso solo WinHTTP.
    pub token: Option<Secret>,
    /// L'`ETag` della copia su disco scaduta, per la richiesta condizionale.
    pub if_none_match: Option<String>,
}

/// La risposta di un servizio. Le intestazioni sono il valore grezzo, con tutte le
/// righe della stessa intestazione unite con «, ».
#[derive(Debug, Default)]
pub struct TileResponse {
    pub status: u16,
    pub content_type: Option<String>,
    pub cache_control: Option<String>,
    pub age: Option<String>,
    pub etag: Option<String>,
    pub expires: Option<String>,
    pub date: Option<String>,
    pub body: Vec<u8>,
}

/// Perché una richiesta non ha dato una risposta da usare.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FetchError {
    /// Nessuna risposta (rete, nomi, tempo scaduto, TLS).
    Network,
    /// Il corpo supera i 2 MB.
    TooLarge,
    /// Un 3xx che non è un 304: i reindirizzamenti non si seguono mai.
    Redirect(u16),
}

/// Chi fa le richieste: WinHTTP nel programma, un finto nelle prove.
pub trait TileFetch: Send {
    fn get(&mut self, req: &TileRequest) -> Result<TileResponse, FetchError>;
}

/// Il nome con cui G-Controller si presenta ai servizi (spec §8.1).
pub const USER_AGENT: &str = concat!("G-Controller/", env!("CARGO_PKG_VERSION"));

/// Un `TileFetch` senza rete: risponde sempre `Network` (mappa «non in linea»).
struct NoNetwork;

impl TileFetch for NoNetwork {
    fn get(&mut self, _req: &TileRequest) -> Result<TileResponse, FetchError> {
        Err(FetchError::Network)
    }
}

/// Su Windows WinHTTP; sugli altri sistemi un `TileFetch` che risponde sempre
/// `FetchError::Network` (mappa «non in linea»). Anche su Windows, una sessione
/// WinHTTP che non si apre dà la mappa non in linea.
pub fn system_fetchers() -> Box<dyn Fn() -> Box<dyn TileFetch> + Send> {
    Box::new(|| {
        #[cfg(windows)]
        if let Some(fetch) = winhttp::WinHttp::open() {
            return Box::new(fetch) as Box<dyn TileFetch>;
        }
        Box::new(NoNetwork) as Box<dyn TileFetch>
    })
}

/// La cartella della cache: `%LOCALAPPDATA%\G-Controller\tiles`, che non segue
/// l'utente su altri PC (spec §9.7). `None` senza `LOCALAPPDATA`: solo memoria.
pub fn default_cache_dir() -> Option<PathBuf> {
    let base = PathBuf::from(std::env::var_os("LOCALAPPDATA")?);
    base.is_absolute()
        .then(|| base.join(crate::APP_ID).join("tiles"))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn secrets_never_print_the_key() {
        let s = Secret::new("chiave-di-prova".to_owned());
        assert_eq!(format!("{s:?}"), "‹chiave›");
        assert_eq!(format!("{s}"), "‹chiave›");
        assert_eq!(s.duplicate().expose(), "chiave-di-prova");
    }

    #[test]
    fn the_no_network_fetcher_is_offline() {
        let req = TileRequest {
            host: "tile.openstreetmap.org",
            path: "/3/1/1.png".to_owned(),
            token: None,
            if_none_match: None,
        };
        assert_eq!(NoNetwork.get(&req).err(), Some(FetchError::Network));
    }

    /// Solo la fabbrica: chiamarla aprirebbe una sessione WinHTTP, e nessuna prova
    /// tocca la rete.
    #[test]
    fn system_fetchers_is_only_a_factory() {
        let _factory = system_fetchers();
    }

    /// Calcola il percorso e basta: nessuna cartella si crea o si legge.
    #[test]
    fn the_cache_lives_under_local_app_data() {
        if let Some(dir) = default_cache_dir() {
            assert!(dir.is_absolute());
            assert!(dir.ends_with(std::path::Path::new("G-Controller").join("tiles")));
        }
    }
}
