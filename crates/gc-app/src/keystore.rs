//! La chiave ArcGIS Location Platform e dove si tiene: un file suo nella cartella
//! dei dati di G-Controller per l'utente (la stessa dove eframe salva tema e
//! collegamento), cifrato con la DPAPI di Windows per l'utente collegato.
//!
//! La chiave appartiene all'applicazione (`MapKey`, in `GcApp`), non a una pagina:
//! ogni pagina la trova in `PageCx::map_key`; la pagina Impostazioni la cambia da lì.
//!
//! Nelle prove non esiste nessuna strada verso la cartella dell'utente: il file vero
//! (`FileStore::user`) c'è solo fuori da `cfg(test)`, e lì `MapKey::user` è in memoria.
//!
//! La chiave non compare mai in `Debug` (`ApiKey` la nasconde, e non ha `Display`),
//! nei messaggi d'errore né nei log: chi la vuole davvero chiama `ApiKey::as_str`.

use std::fmt;
use std::fs::{self, File};
use std::io::{self, Write};
use std::path::{Path, PathBuf};

/// Il nome del file della chiave, nella cartella dei dati di G-Controller.
pub const KEY_FILE: &str = "arcgis-key.dpapi";
/// L'inizio del file: dice che cosa è e in che formato. Dopo c'è il blob della DPAPI.
/// Il numero va di pari passo con l'entropia di `dpapi::ENTROPY`: cambiare l'una o
/// l'altra rende illeggibili le chiavi già salvate, quindi si cambiano insieme,
/// alzando questo numero.
const MAGIC: &[u8] = b"G-Controller ArcGIS DPAPI 1\n";
/// Le ultime cifre si mostrano solo da questa lunghezza: di una chiave più corta
/// quattro caratteri ne direbbero una parte troppo grande.
const TAIL_FROM: usize = 16;
const TAIL: usize = 4;

/// Una chiave ArcGIS con un formato possibile. Il `Debug` non la mostra.
#[derive(Clone, PartialEq, Eq)]
pub struct ApiKey(String);

impl fmt::Debug for ApiKey {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("ApiKey(«nascosta»)")
    }
}

/// Perché un testo non può essere una chiave.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FormatError {
    Empty,
    /// Spazi in mezzo o caratteri che un token "Bearer" non ha.
    BadChar,
}

impl FormatError {
    /// La spiegazione, senza ripetere il testo scritto.
    pub fn reason(self) -> &'static str {
        match self {
            FormatError::Empty => "Il campo è vuoto.",
            FormatError::BadChar => {
                "Una chiave è una sola parola di lettere, cifre e - . _ ~ + / (con \
                 eventuali = in fondo): niente spazi né altri caratteri."
            }
        }
    }
}

/// Un carattere di un token "Bearer" (RFC 6750, `b64token`): Esri manda la chiave
/// nel parametro `token` o nell'intestazione `Authorization: Bearer`, quindi una
/// chiave vera è fatta solo di questi, con eventuali `=` in fondo.
fn token_char(c: char) -> bool {
    c.is_ascii_alphanumeric() || matches!(c, '-' | '.' | '_' | '~' | '+' | '/')
}

impl ApiKey {
    /// Una chiave dal testo incollato: gli spazi e gli a capo ai due lati si tolgono
    /// (vengono dalla copia), il resto deve essere un token "Bearer". Nessun altro
    /// controllo: Esri non pubblica lunghezza né prefisso delle chiavi.
    pub fn parse(text: &str) -> Result<ApiKey, FormatError> {
        let key = text.trim();
        if key.is_empty() {
            return Err(FormatError::Empty);
        }
        let body = key.trim_end_matches('=');
        if body.is_empty() || !body.chars().all(token_char) {
            return Err(FormatError::BadChar);
        }
        Ok(ApiKey(key.to_string()))
    }

    /// La chiave vera, per chi la manda al servizio delle mappe e per il file cifrato.
    pub fn as_str(&self) -> &str {
        &self.0
    }

    /// Gli ultimi quattro caratteri, per riconoscerla senza mostrarla; nessuno per una
    /// chiave corta.
    pub fn tail(&self) -> Option<&str> {
        let n = self.0.len();
        (n >= TAIL_FROM).then(|| &self.0[n - TAIL..])
    }
}

/// Perché la chiave non si legge o non si scrive. I testi non contengono mai la chiave.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum StoreError {
    /// Windows non ha dato la cartella dei dati dell'utente.
    NoFolder,
    /// Il file c'è ma non si decifra o non contiene una chiave.
    Unreadable,
    /// La cifratura della DPAPI non è riuscita.
    Seal(String),
    /// Scrittura o cancellazione del file non riuscite.
    Io(String),
}

impl StoreError {
    pub fn message(&self) -> String {
        match self {
            StoreError::NoFolder => {
                "Windows non dà la cartella dei dati di questo utente: la chiave non si può \
                 salvare."
                    .to_string()
            }
            StoreError::Unreadable => UNREADABLE.to_string(),
            StoreError::Seal(e) => format!("La cifratura di Windows non è riuscita: {e}."),
            StoreError::Io(e) => format!("Errore sul file della chiave: {e}."),
        }
    }
}

/// La frase di un file della chiave che non si legge.
pub const UNREADABLE: &str = "Chiave salvata non leggibile: inseriscila di nuovo";

/// Dove si tiene la chiave.
pub trait KeyStore {
    /// `Ok(None)` se non c'è nessuna chiave salvata.
    fn load(&self) -> Result<Option<ApiKey>, StoreError>;
    fn save(&mut self, key: &ApiKey) -> Result<(), StoreError>;
    /// Toglie la chiave; senza chiave non fa niente.
    fn remove(&mut self) -> Result<(), StoreError>;
    /// Se scrive su disco (solo per le prove: nessuna deve arrivare a un file vero).
    #[cfg(test)]
    fn on_disk(&self) -> bool;
}

/// Quello che c'è salvato.
#[derive(Debug, Clone, PartialEq)]
pub enum Stored {
    Nothing,
    Key(ApiKey),
    /// Il file c'è ma non si legge (rovinato, o cifrato da un altro utente).
    Unreadable,
}

/// La chiave delle mappe dell'applicazione: dove si tiene e che cosa c'è salvato.
/// Vive in `GcApp` e arriva a ogni pagina con `PageCx::map_key`.
pub struct MapKey {
    store: Box<dyn KeyStore>,
    stored: Stored,
    /// Sale a ogni salvataggio e a ogni rimozione riusciti (`version`).
    version: u64,
}

impl MapKey {
    /// Legge subito quello che c'è: un file che non si legge si dice, non ferma niente.
    pub fn open(store: Box<dyn KeyStore>) -> MapKey {
        let stored = match store.load() {
            Ok(Some(key)) => Stored::Key(key),
            Ok(None) => Stored::Nothing,
            Err(_) => Stored::Unreadable,
        };
        MapKey {
            store,
            stored,
            version: 0,
        }
    }

    /// La chiave dell'utente di Windows, nel suo file cifrato.
    #[cfg(not(test))]
    pub fn user() -> MapKey {
        MapKey::open(Box::new(FileStore::user()))
    }

    /// Nelle prove la chiave «dell'utente» è in memoria: nessuna prova legge o scrive
    /// la cartella dei dati vera.
    #[cfg(test)]
    pub fn user() -> MapKey {
        MapKey::open(Box::new(MemoryStore::default()))
    }

    pub fn stored(&self) -> &Stored {
        &self.stored
    }

    /// La chiave salvata, per chi disegna le mappe; `None` senza chiave o con un file
    /// che non si legge.
    pub fn arcgis_key(&self) -> Option<&ApiKey> {
        match &self.stored {
            Stored::Key(key) => Some(key),
            Stored::Nothing | Stored::Unreadable => None,
        }
    }

    /// Il numero di versione della chiave: sale a ogni salvataggio e a ogni rimozione
    /// riusciti. Chi la usa (il motore delle tessere, attraverso `TileSlot`) confronta
    /// questo numero e «c'è / non c'è», mai la chiave.
    pub fn version(&self) -> u64 {
        self.version
    }

    /// Salva la chiave; non riuscito, resta quello che c'era.
    pub fn save(&mut self, key: ApiKey) -> Result<(), StoreError> {
        self.store.save(&key)?;
        self.stored = Stored::Key(key);
        self.version = self.version.wrapping_add(1);
        Ok(())
    }

    /// Toglie la chiave; non riuscito, resta quello che c'era.
    pub fn remove(&mut self) -> Result<(), StoreError> {
        self.store.remove()?;
        self.stored = Stored::Nothing;
        self.version = self.version.wrapping_add(1);
        Ok(())
    }
}

/// Cifra o decifra dei byte (la DPAPI; nelle prove una finta).
pub type Seal = fn(&[u8]) -> io::Result<Vec<u8>>;

/// La chiave in un file, cifrata con `seal` e riletta con `unseal`.
pub struct FileStore {
    path: Option<PathBuf>,
    seal: Seal,
    unseal: Seal,
}

impl FileStore {
    pub fn new(path: Option<PathBuf>, seal: Seal, unseal: Seal) -> FileStore {
        FileStore { path, seal, unseal }
    }

    /// Il file dell'utente di Windows, cifrato con la DPAPI: nella cartella dei dati
    /// di G-Controller (`%APPDATA%\G-Controller\data`), accanto a quello di eframe.
    /// Qui si calcola solo il percorso: il file si legge con `load`. Non esiste nelle
    /// prove.
    #[cfg(not(test))]
    fn user() -> FileStore {
        let path = eframe::storage_dir(crate::APP_ID).map(|dir| key_path(&dir));
        FileStore::new(path, protect, unprotect)
    }
}

/// Il file della chiave nella cartella dei dati `dir`.
fn key_path(dir: &Path) -> PathBuf {
    dir.join(KEY_FILE)
}

#[cfg(all(windows, not(test)))]
fn protect(plain: &[u8]) -> io::Result<Vec<u8>> {
    crate::dpapi::protect(plain)
}

#[cfg(all(windows, not(test)))]
fn unprotect(sealed: &[u8]) -> io::Result<Vec<u8>> {
    crate::dpapi::unprotect(sealed)
}

/// Fuori da Windows non c'è la DPAPI: la chiave non si salva (mai in chiaro).
#[cfg(all(not(windows), not(test)))]
fn protect(_: &[u8]) -> io::Result<Vec<u8>> {
    Err(io::Error::new(
        io::ErrorKind::Unsupported,
        "la cifratura per l'utente c'è solo su Windows",
    ))
}

#[cfg(all(not(windows), not(test)))]
fn unprotect(_: &[u8]) -> io::Result<Vec<u8>> {
    protect(&[])
}

impl KeyStore for FileStore {
    fn load(&self) -> Result<Option<ApiKey>, StoreError> {
        let Some(path) = &self.path else {
            return Ok(None);
        };
        let bytes = match fs::read(path) {
            Ok(bytes) => bytes,
            Err(e) if e.kind() == io::ErrorKind::NotFound => return Ok(None),
            Err(_) => return Err(StoreError::Unreadable),
        };
        let sealed = bytes.strip_prefix(MAGIC).ok_or(StoreError::Unreadable)?;
        let plain = (self.unseal)(sealed).map_err(|_| StoreError::Unreadable)?;
        let text = String::from_utf8(plain).map_err(|_| StoreError::Unreadable)?;
        ApiKey::parse(&text)
            .map(Some)
            .map_err(|_| StoreError::Unreadable)
    }

    /// Scrittura atomica: il file nuovo si scrive accanto, si porta sul disco e poi
    /// prende il posto di quello vecchio; a metà strada resta il vecchio, intero.
    fn save(&mut self, key: &ApiKey) -> Result<(), StoreError> {
        let path = self.path.as_ref().ok_or(StoreError::NoFolder)?;
        let sealed =
            (self.seal)(key.as_str().as_bytes()).map_err(|e| StoreError::Seal(e.to_string()))?;
        let io_err = |e: io::Error| StoreError::Io(e.to_string());
        if let Some(dir) = path.parent() {
            fs::create_dir_all(dir).map_err(io_err)?;
        }
        let temp = path.with_extension("tmp");
        let written = (|| {
            let mut file = File::create(&temp)?;
            file.write_all(MAGIC)?;
            file.write_all(&sealed)?;
            file.sync_all()?;
            drop(file);
            fs::rename(&temp, path)
        })();
        if let Err(e) = written {
            // Il file a metà non serve a niente; se non si toglie, il prossimo
            // salvataggio lo sovrascrive.
            let _ = fs::remove_file(&temp);
            return Err(io_err(e));
        }
        Ok(())
    }

    fn remove(&mut self) -> Result<(), StoreError> {
        let Some(path) = &self.path else {
            return Ok(());
        };
        match fs::remove_file(path) {
            Ok(()) => Ok(()),
            Err(e) if e.kind() == io::ErrorKind::NotFound => Ok(()),
            Err(e) => Err(StoreError::Io(e.to_string())),
        }
    }

    #[cfg(test)]
    fn on_disk(&self) -> bool {
        self.path.is_some()
    }
}

/// Un posto in memoria per le prove delle pagine: niente file, niente DPAPI.
#[cfg(test)]
#[derive(Default)]
pub struct MemoryStore {
    pub key: Option<ApiKey>,
    /// Il file c'è ma non si legge.
    pub unreadable: bool,
    /// Ogni scrittura o cancellazione fallisce con questo errore.
    pub fail: Option<StoreError>,
}

#[cfg(test)]
impl KeyStore for MemoryStore {
    fn load(&self) -> Result<Option<ApiKey>, StoreError> {
        if self.unreadable {
            return Err(StoreError::Unreadable);
        }
        Ok(self.key.clone())
    }

    fn save(&mut self, key: &ApiKey) -> Result<(), StoreError> {
        if let Some(e) = &self.fail {
            return Err(e.clone());
        }
        self.key = Some(key.clone());
        self.unreadable = false;
        Ok(())
    }

    fn remove(&mut self) -> Result<(), StoreError> {
        if let Some(e) = &self.fail {
            return Err(e.clone());
        }
        self.key = None;
        self.unreadable = false;
        Ok(())
    }

    fn on_disk(&self) -> bool {
        false
    }
}

#[cfg(test)]
mod tests {
    use std::path::Path;
    use std::sync::atomic::{AtomicUsize, Ordering};

    use super::*;

    /// Il valore finto delle prove: chiaramente non una chiave vera.
    const FAKE: &str = "chiave-di-prova-lunga";

    #[test]
    fn the_debug_text_never_shows_the_key() {
        let key = ApiKey::parse(FAKE).expect("formato");
        let shown = format!("{key:?} {:?}", Some(key.clone()));
        assert!(!shown.contains("chiave-di-prova"), "la chiave nel Debug");
        assert!(shown.contains("nascosta"));
    }

    #[test]
    fn the_format_follows_a_bearer_token() {
        assert!(ApiKey::parse(FAKE).is_ok());
        assert!(ApiKey::parse("prova.abc_DEF~12+3/x==").is_ok());
        // Gli spazi e gli a capo della copia ai due lati si tolgono.
        let key = ApiKey::parse(&format!("  {FAKE}\r\n")).expect("formato");
        assert!(key.as_str() == FAKE);
        assert_eq!(ApiKey::parse("").err(), Some(FormatError::Empty));
        assert_eq!(ApiKey::parse(" \n ").err(), Some(FormatError::Empty));
        for bad in [
            "chiave prova",
            "chiave\nprova",
            "chiave\"",
            "àèì",
            "==",
            "a=b",
            "a;b",
        ] {
            assert_eq!(
                ApiKey::parse(bad).err(),
                Some(FormatError::BadChar),
                "{bad}"
            );
        }
    }

    #[test]
    fn only_the_last_four_characters_of_a_long_key_are_shown() {
        let key = ApiKey::parse(FAKE).expect("formato");
        assert_eq!(key.tail(), Some("unga"));
        assert_eq!(ApiKey::parse("CORTA123").expect("formato").tail(), None);
    }

    #[test]
    fn every_error_has_a_sentence() {
        assert_eq!(StoreError::Unreadable.message(), UNREADABLE);
        for e in [
            StoreError::NoFolder,
            StoreError::Seal("x".into()),
            StoreError::Io("y".into()),
        ] {
            let text = e.message();
            assert!(text.ends_with('.') && !text.contains("  "), "{text}");
        }
    }

    /// Una cartella nuova nella cartella temporanea del sistema (mai `%APPDATA%`).
    fn temp_dir() -> PathBuf {
        static N: AtomicUsize = AtomicUsize::new(0);
        let n = N.fetch_add(1, Ordering::Relaxed);
        let dir =
            std::env::temp_dir().join(format!("gc-keystore-prova-{}-{n}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        dir
    }

    /// Una cifratura finta e reversibile: rovescia i byte e li inverte.
    fn fake_seal(data: &[u8]) -> io::Result<Vec<u8>> {
        Ok(data.iter().rev().map(|b| !b).collect())
    }

    fn failing_seal(_: &[u8]) -> io::Result<Vec<u8>> {
        Err(io::Error::other("rifiutata"))
    }

    fn store(dir: &Path) -> FileStore {
        FileStore::new(Some(dir.join("sotto").join(KEY_FILE)), fake_seal, fake_seal)
    }

    #[test]
    fn a_saved_key_is_read_back_and_the_file_never_holds_it_in_clear() {
        let dir = temp_dir();
        let mut s = store(&dir);
        assert!(matches!(s.load(), Ok(None)));
        let key = ApiKey::parse(FAKE).expect("formato");
        s.save(&key).expect("salvataggio");
        let bytes = fs::read(dir.join("sotto").join(KEY_FILE)).expect("file");
        assert!(bytes.starts_with(MAGIC));
        assert!(!bytes.windows(FAKE.len()).any(|w| w == FAKE.as_bytes()));
        // Il file temporaneo non resta.
        assert!(!dir.join("sotto").join("arcgis-key.tmp").exists());
        assert!(s.load().expect("lettura") == Some(key.clone()));
        // Una seconda chiave prende il posto della prima.
        let other = ApiKey::parse("altra-chiave").expect("formato");
        s.save(&other).expect("salvataggio");
        assert!(s.load().expect("lettura") == Some(other));
        s.remove().expect("rimozione");
        assert!(matches!(s.load(), Ok(None)));
        // Rimuovere senza chiave non è un errore.
        s.remove().expect("rimozione");
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_damaged_file_is_reported_and_never_crashes() {
        let dir = temp_dir();
        let path = dir.join("sotto").join(KEY_FILE);
        fs::create_dir_all(path.parent().expect("cartella")).expect("cartella");
        let s = store(&dir);
        for content in [
            b"".to_vec(),
            b"qualcos'altro".to_vec(),
            [MAGIC, &[0xFF, 0xFE]].concat(),
            [MAGIC, &fake_seal(b"due parole").expect("finta")].concat(),
        ] {
            fs::write(&path, content).expect("file");
            assert_eq!(s.load(), Err(StoreError::Unreadable));
        }
        let broken = FileStore::new(Some(path.clone()), fake_seal, failing_seal);
        fs::write(&path, [MAGIC, b"x"].concat()).expect("file");
        assert_eq!(broken.load(), Err(StoreError::Unreadable));
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_failed_seal_writes_nothing() {
        let dir = temp_dir();
        let path = dir.join(KEY_FILE);
        let mut s = FileStore::new(Some(path.clone()), failing_seal, fake_seal);
        let key = ApiKey::parse(FAKE).expect("formato");
        assert!(matches!(s.save(&key), Err(StoreError::Seal(_))));
        assert!(!path.exists());
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn without_a_data_folder_nothing_is_read_and_saving_says_why() {
        let mut s = FileStore::new(None, fake_seal, fake_seal);
        assert!(matches!(s.load(), Ok(None)));
        let key = ApiKey::parse(FAKE).expect("formato");
        assert_eq!(s.save(&key), Err(StoreError::NoFolder));
        assert_eq!(s.remove(), Ok(()));
    }

    #[test]
    fn the_key_file_has_its_own_name_in_the_data_folder() {
        let dir = Path::new("cartella-dei-dati");
        assert_eq!(key_path(dir), dir.join("arcgis-key.dpapi"));
    }

    /// Nelle prove la chiave «dell'utente» non arriva mai a un file: `FileStore::user`
    /// non esiste sotto `cfg(test)`, e `MapKey::user` usa la memoria.
    #[test]
    fn no_test_reaches_the_user_folder() {
        let mut key = MapKey::user();
        assert!(!key.store.on_disk());
        assert_eq!(key.stored(), &Stored::Nothing);
        key.save(ApiKey::parse(FAKE).expect("formato"))
            .expect("in memoria");
        assert!(!key.store.on_disk());
    }

    #[test]
    fn the_map_key_follows_saving_and_removing() {
        let mut key = MapKey::open(Box::new(MemoryStore {
            unreadable: true,
            ..MemoryStore::default()
        }));
        assert_eq!(key.stored(), &Stored::Unreadable);
        assert!(key.arcgis_key().is_none());
        let fake = ApiKey::parse(FAKE).expect("formato");
        key.save(fake.clone()).expect("salvataggio");
        assert!(key.arcgis_key() == Some(&fake));
        key.remove().expect("rimozione");
        assert_eq!(key.stored(), &Stored::Nothing);
        let mut failing = MapKey::open(Box::new(MemoryStore {
            key: Some(fake.clone()),
            fail: Some(StoreError::Io("negato".into())),
            ..MemoryStore::default()
        }));
        assert!(failing.remove().is_err());
        // Una rimozione non riuscita lascia la chiave dov'era.
        assert!(failing.arcgis_key() == Some(&fake));
    }

    /// Il numero di versione sale a ogni salvataggio e a ogni rimozione riusciti, anche
    /// della stessa chiave: chi usa la chiave confronta il numero, mai la chiave.
    #[test]
    fn the_version_moves_with_every_successful_change() {
        let mut key = MapKey::open(Box::new(MemoryStore::default()));
        let start = key.version();
        let fake = ApiKey::parse("nonunachiave").expect("formato");
        key.save(fake.clone()).expect("salvataggio");
        assert_eq!(key.version(), start + 1);
        key.save(fake.clone()).expect("salvataggio");
        assert_eq!(key.version(), start + 2);
        key.remove().expect("rimozione");
        assert_eq!(key.version(), start + 3);
        let mut failing = MapKey::open(Box::new(MemoryStore {
            fail: Some(StoreError::Io("negato".into())),
            ..MemoryStore::default()
        }));
        let before = failing.version();
        assert!(failing.save(fake).is_err());
        assert!(failing.remove().is_err());
        assert_eq!(failing.version(), before, "un errore non cambia niente");
    }
}
