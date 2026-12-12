//! Il motore delle tessere dell'applicazione, uno solo per la schermata di volo e per
//! le Impostazioni (piano del volo, task 17): la mappa ci chiede le tessere, le
//! Impostazioni ne leggono la cache (misura, validità dichiarata, esito della chiave)
//! e la svuotano. Il motore parte la prima volta che una delle due pagine lo vuole.
//!
//! Il posto tiene anche la mappa predefinita (task 33): la scelgono le Impostazioni, la
//! legge la mappa, e si salva subito in un file suo (`flight::prefs::MAP_FILE`, accanto
//! a quello della schermata di volo) senza passare dalla pagina di volo, che può non
//! essere mai aperta. Nelle prove non esiste nessuna strada verso la cartella
//! dell'utente: il file c'è solo se la prova dà la sua cartella (`with_prefs_dir`).
//!
//! La chiave ArcGIS non resta qui: `TileSlot` tiene solo «c'è / non c'è» e il numero
//! di versione di `MapKey` dati al motore per ultimi. Quando cambiano, il `Secret` si
//! costruisce dalla chiave delle Impostazioni nel momento in cui la si legge e va
//! subito al motore. La prima chiave data dopo l'avvio è quella salvata (il motore la
//! tiene con la sua cache Esri); poi ogni salvataggio o rimozione arriva come un
//! cambio, e il motore svuota la cartella `esri` se la chiave è davvero diversa.

use std::cell::{RefCell, RefMut};
use std::fmt;
use std::path::{Path, PathBuf};
use std::rc::Rc;

use eframe::egui;
use gc_core::flight::prefs::{self, DefaultMap};

use super::map::EngineStart;
use crate::keystore::MapKey;
use crate::tiles::{Secret, TileEngine};

/// La nota di un file della mappa predefinita che non si è potuto usare.
pub(crate) const UNREADABLE_DEFAULT: &str = "File della mappa predefinita illeggibile: \
     uso Satellite (Esri). Si riscrive alla prossima scelta.";
/// La nota di una scrittura non riuscita.
pub(crate) const NOT_SAVED_DEFAULT: &str =
    "Mappa predefinita non salvata: il file non si è potuto scrivere. Vale fino alla chiusura.";

/// Quello che il posto tiene.
struct Slot {
    engine: Option<TileEngine>,
    /// Come parte il motore; tolta alla partenza (si prova una volta sola).
    start: Option<EngineStart>,
    /// La cartella della cache del motore, da mostrare nelle Impostazioni.
    folder: Option<PathBuf>,
    /// «C'è una chiave» e la versione di `MapKey` date al motore per ultime; `None`
    /// finché non ne ha avuta nessuna.
    given: Option<(bool, u64)>,
    /// La mappa predefinita di adesso.
    default_map: DefaultMap,
    /// La cartella del file della mappa predefinita; `None`: solo memoria.
    prefs_dir: Option<PathBuf>,
    /// Il motivo del file illeggibile o della scrittura non riuscita, da dire nelle
    /// Impostazioni; sparisce alla prima scrittura riuscita.
    default_note: Option<String>,
}

/// Il motore delle tessere condiviso fra le pagine (un `Rc`: le pagine vivono tutte
/// nel thread dell'interfaccia). Un clone è lo stesso posto.
#[derive(Clone)]
pub(crate) struct TileSlot(Rc<RefCell<Slot>>);

impl fmt::Debug for TileSlot {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let slot = self.0.try_borrow();
        f.debug_struct("TileSlot")
            .field("engine", &slot.as_ref().map(|s| s.engine.is_some()).ok())
            .field("given", &slot.as_ref().map(|s| s.given).ok())
            .field("default_map", &slot.as_ref().map(|s| s.default_map).ok())
            .finish()
    }
}

#[cfg(test)]
thread_local! {
    /// Quanti posti del programma ha costruito questo thread di prova: due sulla
    /// stessa cartella sarebbero due motori in gara sui suoi file.
    static PROGRAMS: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

/// Quanti `TileSlot::program()` ha costruito il thread di prova finora.
#[cfg(test)]
pub(crate) fn programs_built() -> usize {
    PROGRAMS.with(std::cell::Cell::get)
}

impl TileSlot {
    /// Quante copie del posto ci sono (le prove: la mappa e le Impostazioni tengono
    /// una copia ciascuna dello stesso posto).
    #[cfg(test)]
    pub(crate) fn holders(&self) -> usize {
        Rc::strong_count(&self.0)
    }

    /// Un posto il cui motore parte con `start` la prima volta che serve; `folder` è
    /// la cartella della cache che `start` gli dà.
    pub(crate) fn starting(folder: Option<PathBuf>, start: EngineStart) -> TileSlot {
        TileSlot(Rc::new(RefCell::new(Slot {
            engine: None,
            start: Some(start),
            folder,
            given: None,
            default_map: DefaultMap::default(),
            prefs_dir: None,
            default_note: None,
        })))
    }

    /// Lo stesso posto con la mappa predefinita letta da `dir` (e scritta lì).
    pub(crate) fn with_prefs_dir(self, dir: Option<PathBuf>) -> TileSlot {
        if let Some(dir) = &dir {
            let (map, why) = prefs::load_default_map(dir);
            let mut slot = self.0.borrow_mut();
            slot.default_map = map;
            slot.default_note = why.map(|_| UNREADABLE_DEFAULT.to_owned());
        }
        self.0.borrow_mut().prefs_dir = dir;
        self
    }

    /// Lo stesso posto che ha letto la mappa predefinita e non scrive più: le prove di
    /// disposizione che danno una cartella loro e la tolgono subito.
    #[cfg(test)]
    pub(crate) fn read_only(self) -> TileSlot {
        self.0.borrow_mut().prefs_dir = None;
        self
    }

    /// La mappa predefinita: quella con cui si apre la schermata di volo.
    pub(crate) fn default_map(&self) -> DefaultMap {
        self.0.borrow().default_map
    }

    /// Il motivo da dire accanto alla scelta: il file illeggibile o la scrittura non
    /// riuscita.
    pub(crate) fn default_note(&self) -> Option<String> {
        self.0.borrow().default_note.clone()
    }

    /// Cambia la mappa predefinita e la scrive subito (un file piccolo, atomico, a un
    /// clic dell'utente). Se non si scrive la scelta vale fino alla chiusura e la nota
    /// lo dice.
    pub(crate) fn set_default_map(&self, map: DefaultMap) {
        let mut slot = self.0.borrow_mut();
        slot.default_map = map;
        let Some(dir) = slot.prefs_dir.clone() else {
            return;
        };
        slot.default_note = prefs::save_default_map(&dir, map)
            .is_err()
            .then(|| NOT_SAVED_DEFAULT.to_owned());
    }

    /// Il posto del programma: la cache dell'utente e WinHTTP (`map::program_engine`).
    /// Nelle prove senza motore e senza cartella: nessuna rete, nessuna cartella vera.
    pub(crate) fn program() -> TileSlot {
        #[cfg(test)]
        PROGRAMS.with(|n| n.set(n.get() + 1));
        #[cfg(not(test))]
        let folder = crate::tiles::default_cache_dir();
        #[cfg(test)]
        let folder = None;
        #[cfg(not(test))]
        let prefs_dir = eframe::storage_dir(crate::APP_ID);
        #[cfg(test)]
        let prefs_dir = None;
        TileSlot::starting(
            folder.clone(),
            Box::new(move |ctx| super::map::program_engine(ctx, folder)),
        )
        .with_prefs_dir(prefs_dir)
    }

    /// Un posto con il motore dato (le prove, con il servizio finto).
    #[cfg(test)]
    pub(crate) fn with_engine(engine: TileEngine) -> TileSlot {
        TileSlot(Rc::new(RefCell::new(Slot {
            engine: Some(engine),
            start: None,
            folder: None,
            given: None,
            default_map: DefaultMap::default(),
            prefs_dir: None,
            default_note: None,
        })))
    }

    /// Un posto il cui motore parte come nel programma (`map::start_engine`), con i
    /// servizi `fetchers` e la cache in `cache` (le prove).
    #[cfg(test)]
    pub(crate) fn fake(fetchers: crate::tiles::fake::Fetchers, cache: PathBuf) -> TileSlot {
        let dir = cache.clone();
        TileSlot::starting(
            Some(cache),
            Box::new(move |ctx| Some(super::map::start_engine(ctx, Some(dir), fetchers))),
        )
    }

    /// Il motore, fatto partire qui la prima volta (una volta sola: se non parte, si
    /// resta senza). Senza chiave finché `sync_key` non la dà.
    pub(crate) fn engine(&self, ctx: &egui::Context) -> Option<RefMut<'_, TileEngine>> {
        let mut slot = self.0.borrow_mut();
        if let Some(start) = slot.start.take() {
            slot.engine = start(ctx);
        }
        RefMut::filter_map(slot, |s| s.engine.as_mut()).ok()
    }

    /// Il motore se è già partito (non lo fa partire).
    pub(crate) fn running(&self) -> Option<RefMut<'_, TileEngine>> {
        RefMut::filter_map(self.0.borrow_mut(), |s| s.engine.as_mut()).ok()
    }

    /// Fa partire il motore se serve e gli dà la chiave delle Impostazioni quando
    /// «c'è / non c'è» o la versione di `key` sono diversi da quelli dati per ultimi.
    pub(crate) fn sync_key(&self, ctx: &egui::Context, key: &MapKey) {
        let wanted = (key.arcgis_key().is_some(), key.version());
        let Some(engine) = self.engine(ctx) else {
            return;
        };
        drop(engine);
        let mut slot = self.0.borrow_mut();
        if slot.given == Some(wanted) {
            return;
        }
        if let Some(engine) = &slot.engine {
            engine.set_key(
                key.arcgis_key().map(|k| Secret::new(k.as_str().to_owned())),
                key.version(),
            );
        }
        slot.given = Some(wanted);
    }

    /// La cartella della cache, se il motore ne ha una.
    pub(crate) fn folder(&self) -> Option<PathBuf> {
        self.0.borrow().folder.as_deref().map(Path::to_path_buf)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tiles::fake::TempDir;
    use gc_core::flight::prefs::MAP_FILE;

    fn slot_in(dir: &TempDir) -> TileSlot {
        TileSlot::starting(None, Box::new(|_| None)).with_prefs_dir(Some(dir.path().to_path_buf()))
    }

    /// Di fabbrica la mappa predefinita è Satellite, con o senza cartella e file.
    #[test]
    fn the_factory_default_map_is_satellite() {
        assert_eq!(TileSlot::program().default_map(), DefaultMap::Satellite);
        let dir = TempDir::new("mappa-di-fabbrica");
        let slot = slot_in(&dir);
        assert_eq!(slot.default_map(), DefaultMap::Satellite);
        assert_eq!(slot.default_note(), None);
        assert!(
            !dir.path().join(MAP_FILE).exists(),
            "nessun file prima di una scelta"
        );
    }

    /// La scelta si scrive subito, da sola, e alla riapertura è quella.
    #[test]
    fn the_default_map_is_written_at_once_and_read_back() {
        let dir = TempDir::new("mappa-scritta");
        let slot = slot_in(&dir);
        slot.set_default_map(DefaultMap::Streets);
        assert_eq!(slot.default_map(), DefaultMap::Streets);
        assert!(dir.path().join(MAP_FILE).exists());
        assert_eq!(slot_in(&dir).default_map(), DefaultMap::Streets);
        // Una copia del posto è lo stesso posto.
        let copy = slot.clone();
        copy.set_default_map(DefaultMap::Satellite);
        assert_eq!(slot.default_map(), DefaultMap::Satellite);
        assert_eq!(slot_in(&dir).default_map(), DefaultMap::Satellite);
    }

    /// Le note mostrate nelle Impostazioni non hanno due spazi di fila (una frase con un
    /// vuoto largo in mezzo) né un a capo vero.
    #[test]
    fn the_notes_have_single_spaces_and_no_line_breaks() {
        for note in [UNREADABLE_DEFAULT, NOT_SAVED_DEFAULT] {
            assert!(!note.contains("  "), "due spazi di fila in «{note}»");
            assert!(!note.contains('\n'), "a capo vero in «{note}»");
        }
    }

    /// Un file illeggibile dà Satellite e la nota; la prima scelta lo riscrive e toglie
    /// la nota. Una scrittura che non riesce lo dice, e la scelta vale fino alla chiusura.
    #[test]
    fn a_bad_file_is_said_and_a_failed_write_is_said() {
        let dir = TempDir::new("mappa-guasta");
        std::fs::write(dir.path().join(MAP_FILE), "{guasto").expect("file della prova");
        let slot = slot_in(&dir);
        assert_eq!(slot.default_map(), DefaultMap::Satellite);
        assert_eq!(slot.default_note().as_deref(), Some(UNREADABLE_DEFAULT));
        slot.set_default_map(DefaultMap::Streets);
        assert_eq!(slot.default_note(), None);
        assert_eq!(slot_in(&dir).default_map(), DefaultMap::Streets);
        // Dove va il file c'è una cartella: la scrittura non riesce.
        let blocked = TempDir::new("mappa-bloccata");
        let slot = slot_in(&blocked);
        std::fs::create_dir(blocked.path().join(MAP_FILE)).expect("cartella della prova");
        slot.set_default_map(DefaultMap::Streets);
        assert_eq!(slot.default_map(), DefaultMap::Streets);
        assert_eq!(slot.default_note().as_deref(), Some(NOT_SAVED_DEFAULT));
    }
}
