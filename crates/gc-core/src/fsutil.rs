//! Scrittura atomica dei file degli archivi di G-Controller (configurazione del joypad,
//! registro degli ESC): un `.tmp` dal nome unico nella stessa cartella, portato sul disco,
//! poi rinominato sopra il file. Chi legge trova il file vecchio o quello nuovo, mai uno a
//! metà.

use std::fmt;
use std::fs;
use std::io::{self, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};

/// Tentativi al massimo per trovare un nome libero per il `.tmp` di una scrittura.
pub(crate) const TMP_ATTEMPTS: u32 = 64;

/// Perché una scrittura atomica non è riuscita; il file di prima resta intatto.
#[derive(Debug)]
pub(crate) enum AtomicWriteError {
    /// Un errore del sistema su `path` (la cartella, il `.tmp` o il file di arrivo).
    Io { path: PathBuf, source: io::Error },
    /// Tutti i [`TMP_ATTEMPTS`] nomi provati per il `.tmp` di `target` erano già presi.
    NoFreeName { target: PathBuf },
}

impl fmt::Display for AtomicWriteError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            AtomicWriteError::Io { path, source } => write!(f, "{}: {source}", path.display()),
            AtomicWriteError::NoFreeName { target } => write!(
                f,
                "{}: nessun nome libero per il file temporaneo dopo {TMP_ATTEMPTS} tentativi",
                target.display()
            ),
        }
    }
}

/// Il file di arrivo di un `.tmp` di [`write_atomic`]: per `<name>.<pid>-<n>.tmp`
/// dà `Some(name)`, per ogni altro nome `None`.
pub(crate) fn tmp_target(file: &str) -> Option<&str> {
    let digits = |s: &str| !s.is_empty() && s.bytes().all(|b| b.is_ascii_digit());
    let (target, tag) = file.strip_suffix(".tmp")?.rsplit_once('.')?;
    let (pid, n) = tag.split_once('-')?;
    (digits(pid) && digits(n) && !target.is_empty()).then_some(target)
}

/// Toglie da `dir` gli avanzi dei `.tmp` di [`write_atomic`] il cui file di arrivo
/// soddisfa `own`; gli altri file restano. Al meglio: un errore lascia l'avanzo, che
/// non dà fastidio.
pub(crate) fn remove_orphan_tmps(dir: &Path, own: impl Fn(&str) -> bool) {
    let Ok(entries) = fs::read_dir(dir) else {
        return;
    };
    for e in entries.flatten() {
        let orphan = e.file_type().is_ok_and(|t| t.is_file())
            && e.file_name()
                .to_str()
                .and_then(tmp_target)
                .is_some_and(&own);
        if orphan {
            let _ = fs::remove_file(e.path());
        }
    }
}

/// Scrive `bytes` in `<dir>/<name>` in modo atomico. Il `.tmp` si chiama
/// `<name>.<pid>-<n>.tmp`, con `n` preso da `counter`; un nome già preso (per esempio un
/// avanzo di un processo con lo stesso pid) fa provare il numero dopo, così due scritture non
/// usano mai lo stesso `.tmp`. La cartella si crea se manca. Se qualcosa va storto il `.tmp`
/// si toglie e il file di prima resta com'era.
pub(crate) fn write_atomic(
    dir: &Path,
    name: &str,
    bytes: &[u8],
    counter: &AtomicU64,
) -> Result<(), AtomicWriteError> {
    let io_err = |path: &Path, source: io::Error| AtomicWriteError::Io {
        path: path.to_path_buf(),
        source,
    };
    fs::create_dir_all(dir).map_err(|e| io_err(dir, e))?;
    let target = dir.join(name);
    let mut created = None;
    for _ in 0..TMP_ATTEMPTS {
        let n = counter.fetch_add(1, Ordering::Relaxed);
        let tmp = dir.join(format!("{name}.{}-{n}.tmp", std::process::id()));
        match fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&tmp)
        {
            Ok(f) => {
                created = Some((tmp, f));
                break;
            }
            Err(e) if e.kind() == io::ErrorKind::AlreadyExists => continue,
            Err(e) => return Err(io_err(&tmp, e)),
        }
    }
    let Some((tmp, mut file)) = created else {
        return Err(AtomicWriteError::NoFreeName { target });
    };
    let written = file.write_all(bytes).and_then(|()| file.sync_all());
    drop(file);
    written
        .and_then(|()| fs::rename(&tmp, &target))
        .map_err(|e| {
            // Il .tmp rimasto non vale niente: il file buono è ancora quello di prima.
            let _ = fs::remove_file(&tmp);
            io_err(&target, e)
        })
}

#[cfg(test)]
mod tests {
    use super::tmp_target;

    #[test]
    fn tmp_names() {
        assert_eq!(tmp_target("esc.json.123-4.tmp"), Some("esc.json"));
        assert_eq!(tmp_target("a.toml.1-0.tmp"), Some("a.toml"));
        for name in [
            "esc.json",
            "esc.json.tmp",
            "esc.json.1-.tmp",
            "esc.json.-1.tmp",
            "esc.json.x-1.tmp",
            "esc.json.1-1",
            ".1-1.tmp",
            "1-1.tmp",
        ] {
            assert_eq!(tmp_target(name), None, "{name}");
        }
    }
}
