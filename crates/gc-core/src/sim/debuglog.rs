//! Il registro di debug del simulatore: `debug.log` accanto a `scheda.parm`, una
//! riga per ogni evento e cambio di stato (mai un flusso continuo), con l'ora
//! locale e il tempo dal collegamento. Esiste solo con il simulatore dell'app e
//! la sua memoria su file (`FakeVehicle::try_simulator`): mai con una scheda vera.
//!
//! - Riparte da vuoto a ogni collegamento del simulatore: `debug.log` e
//!   `debug.log.1` si cancellano.
//! - Raggiunto `CAP` il file corrente diventa `debug.log.1` (sovrascrive il
//!   precedente) e `debug.log` riparte con una riga che lo dice: la coda, che è
//!   quella che serve, non si perde mai; il tetto vale per ogni file, senza sforo.
//! - Un errore di scrittura (o di apertura) lo spegne in silenzio: non ferma niente
//!   e non va in panico.
//! - Niente chiavi né percorsi: del file si dice solo il nome.

use std::fs::{self, File};
use std::io::Write;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, PoisonError};
use std::time::{Instant, SystemTime, UNIX_EPOCH};

/// Il nome del file del registro, nella cartella di `scheda.parm`.
pub const DEBUG_LOG_NAME: &str = "debug.log";
/// Il nome del file pieno messo da parte.
pub const DEBUG_LOG_OLD_NAME: &str = "debug.log.1";

/// La dimensione di ogni file del registro: 2 MB.
const CAP: u64 = 2 * 1024 * 1024;

/// L'ora da scrivere in testa a ogni riga, `hh:mm:ss.mmm`: l'ora locale la dà
/// l'applicazione, che ha un orologio locale; gc-core non ne ha uno.
pub type Clock = fn() -> String;

/// L'ora UTC `hh:mm:ss.mmm`, per chi non ha un orologio locale (le prove).
pub fn utc_clock() -> String {
    let since = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default();
    let secs = since.as_secs() % 86_400;
    format!(
        "{:02}:{:02}:{:02}.{:03}",
        secs / 3600,
        secs % 3600 / 60,
        secs % 60,
        since.subsec_millis()
    )
}

enum State {
    Open(File),
    /// La scrittura è fallita: non si scrive più.
    Off,
}

struct Inner {
    state: State,
    path: PathBuf,
    start: Instant,
    written: u64,
    cap: u64,
    clock: Clock,
}

/// Il registro, una maniglia che si clona: il ciclo del finto e le pagine
/// scrivono sullo stesso file.
#[derive(Clone)]
pub struct DebugLog {
    inner: Arc<Mutex<Inner>>,
}

impl std::fmt::Debug for DebugLog {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("DebugLog")
    }
}

/// Il file messo da parte accanto a `path`.
fn old_path(path: &Path) -> PathBuf {
    path.with_file_name(DEBUG_LOG_OLD_NAME)
}

impl DebugLog {
    /// Il registro in `path`, da vuoto (anche il file messo da parte si cancella); se il
    /// file non si crea il registro è spento.
    pub fn create(path: &Path, clock: Clock) -> DebugLog {
        Self::create_with_cap(path, clock, CAP)
    }

    pub(crate) fn create_with_cap(path: &Path, clock: Clock, cap: u64) -> DebugLog {
        let _ = fs::remove_file(old_path(path));
        let state = File::create(path).map_or(State::Off, State::Open);
        Self::with_state(path, state, clock, cap)
    }

    fn with_state(path: &Path, state: State, clock: Clock, cap: u64) -> DebugLog {
        DebugLog {
            inner: Arc::new(Mutex::new(Inner {
                state,
                path: path.to_path_buf(),
                start: Instant::now(),
                written: 0,
                cap,
                clock,
            })),
        }
    }

    /// Questa maniglia e `other` sono lo stesso registro (non uno nuovo sullo stesso
    /// file).
    pub fn same(&self, other: &DebugLog) -> bool {
        Arc::ptr_eq(&self.inner, &other.inner)
    }

    /// Scrive una riga: `ora +tempo testo`. Un a capo nel testo diventa uno spazio.
    /// Con il file pieno lo mette da parte e riparte da un file nuovo.
    pub fn event(&self, text: &str) {
        let mut inner = self.inner.lock().unwrap_or_else(PoisonError::into_inner);
        if !matches!(inner.state, State::Open(_)) {
            return;
        }
        let elapsed = inner.start.elapsed();
        let stamp = format!(
            "{} +{}.{:03}s ",
            (inner.clock)(),
            elapsed.as_secs(),
            elapsed.subsec_millis()
        );
        let line = format!("{stamp}{}\n", text.replace(['\n', '\r'], " "));
        if inner.written + line.len() as u64 > inner.cap {
            inner.rotate(&stamp);
            // Una riga che non sta nemmeno in un file nuovo si perde.
            if !matches!(inner.state, State::Open(_))
                || inner.written + line.len() as u64 > inner.cap
            {
                return;
            }
        }
        inner.append(&line);
    }

    /// Il registro è ancora acceso (per le prove).
    #[cfg(test)]
    pub(crate) fn is_on(&self) -> bool {
        let inner = self.inner.lock().unwrap_or_else(PoisonError::into_inner);
        matches!(inner.state, State::Open(_))
    }
}

impl Inner {
    /// Scrive `text` in fondo al file; un errore spegne il registro.
    fn append(&mut self, text: &str) {
        let State::Open(file) = &mut self.state else {
            return;
        };
        if file.write_all(text.as_bytes()).is_ok() {
            self.written += text.len() as u64;
        } else {
            self.state = State::Off;
        }
    }

    /// Il file corrente diventa `debug.log.1` e `debug.log` riparte con una riga che lo
    /// dice; se non riesce il registro si spegne.
    fn rotate(&mut self, stamp: &str) {
        // Il file si chiude prima di essere rinominato.
        self.state = State::Off;
        if fs::rename(&self.path, old_path(&self.path)).is_err() {
            return;
        }
        let Ok(file) = File::create(&self.path) else {
            return;
        };
        self.state = State::Open(file);
        self.written = 0;
        let note = format!(
            "{stamp}registro precedente pieno (oltre {} byte) in {DEBUG_LOG_OLD_NAME}: si continua qui\n",
            self.cap
        );
        if note.len() as u64 > self.cap {
            self.state = State::Off;
            return;
        }
        self.append(&note);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn fixed() -> String {
        "12:34:56.789".to_string()
    }

    fn dir(name: &str) -> std::path::PathBuf {
        let d =
            std::env::temp_dir().join(format!("gc-core-debuglog-{}-{name}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(&d).unwrap();
        d
    }

    #[test]
    fn a_line_has_the_clock_the_time_since_the_start_and_the_text() {
        let d = dir("riga");
        let path = d.join(DEBUG_LOG_NAME);
        let log = DebugLog::create(&path, fixed);
        log.event("prima\nseconda");
        let text = std::fs::read_to_string(&path).unwrap();
        assert!(text.starts_with("12:34:56.789 +0."), "{text}");
        assert!(text.ends_with("s prima seconda\n"), "{text}");
        let _ = std::fs::remove_dir_all(d);
    }

    #[test]
    fn creating_the_log_again_starts_from_empty() {
        let d = dir("vuoto");
        let path = d.join(DEBUG_LOG_NAME);
        DebugLog::create(&path, fixed).event("vecchio");
        let log = DebugLog::create(&path, fixed);
        assert_eq!(std::fs::read_to_string(&path).unwrap(), "");
        log.event("nuovo");
        assert_eq!(std::fs::read_to_string(&path).unwrap().lines().count(), 1);
        let _ = std::fs::remove_dir_all(d);
    }

    #[test]
    fn creating_the_log_again_deletes_the_set_aside_file_too() {
        let d = dir("vecchio");
        let path = d.join(DEBUG_LOG_NAME);
        std::fs::write(old_path(&path), "vecchissimo").unwrap();
        let _ = DebugLog::create(&path, fixed);
        assert!(!old_path(&path).exists());
        let _ = std::fs::remove_dir_all(d);
    }

    #[test]
    fn a_full_file_is_set_aside_and_the_tail_goes_on_in_a_new_one_within_the_cap() {
        let d = dir("tetto");
        let path = d.join(DEBUG_LOG_NAME);
        let log = DebugLog::create_with_cap(&path, fixed, 400);
        for i in 0..40 {
            log.event(&format!("evento {i}"));
        }
        let now = std::fs::read_to_string(&path).unwrap();
        let old = std::fs::read_to_string(old_path(&path)).unwrap();
        assert!(
            now.len() <= 400 && old.len() <= 400,
            "{} {}",
            now.len(),
            old.len()
        );
        assert!(now
            .lines()
            .next()
            .unwrap()
            .contains("debug.log.1: si continua qui"));
        // Gli ultimi eventi sono nel file corrente, e niente va perso fra i due.
        assert!(now.contains("evento 39"), "{now}");
        assert!(log.is_on());
        let first_now: usize = now
            .lines()
            .nth(1)
            .and_then(|l| l.rsplit(' ').next())
            .and_then(|n| n.parse().ok())
            .unwrap();
        assert!(old.contains(&format!("evento {}", first_now - 1)), "{old}");
        let _ = std::fs::remove_dir_all(d);
    }

    #[test]
    fn a_failed_write_after_the_opening_turns_the_log_off_without_a_panic() {
        let d = dir("scrittura");
        let path = d.join(DEBUG_LOG_NAME);
        std::fs::write(&path, "").unwrap();
        // Un file aperto in sola lettura: la scrittura fallisce.
        let file = File::open(&path).unwrap();
        let log = DebugLog::with_state(&path, State::Open(file), fixed, CAP);
        assert!(log.is_on());
        log.event("non si scrive");
        assert!(!log.is_on());
        log.event("e nemmeno dopo");
        assert_eq!(std::fs::read_to_string(&path).unwrap(), "");
        let _ = std::fs::remove_dir_all(d);
    }

    #[test]
    fn the_same_log_is_the_same_handle_and_a_new_one_is_not() {
        let d = dir("identita");
        let path = d.join(DEBUG_LOG_NAME);
        let log = DebugLog::create(&path, fixed);
        assert!(log.same(&log.clone()));
        assert!(!log.same(&DebugLog::create(&path, fixed)));
        let _ = std::fs::remove_dir_all(d);
    }

    #[test]
    fn a_log_that_cannot_be_created_is_off_and_never_panics() {
        let d = dir("errore");
        let path = d.join("manca").join(DEBUG_LOG_NAME);
        let log = DebugLog::create(&path, fixed);
        log.event("niente");
        assert!(!log.is_on());
        assert!(!path.exists());
        let _ = std::fs::remove_dir_all(d);
    }
}
