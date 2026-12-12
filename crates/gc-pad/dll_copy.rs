//! La scelta di `build.rs` sulla copia di `SDL3.dll`. Sta in un file a parte
//! perché `build.rs` non ha test suoi: `src/lib.rs` lo include solo nei test.

use std::fs;
use std::io;
use std::path::Path;

/// Vero se `dest` ha già esattamente i byte di `src`: allora la copia si salta.
///
/// Serve quando un `gc-app.exe` o un test in esecuzione tiene caricata la copia:
/// Windows non la lascia sovrascrivere, ma se è uguale non c'è niente da fare.
/// Prima si confrontano le lunghezze, poi tutto il contenuto (meno di 3 MB).
/// Una `dest` che non esiste dà falso; ogni altro errore torna a chi chiama.
pub fn same_bytes(src: &Path, dest: &Path) -> io::Result<bool> {
    let dest_len = match fs::metadata(dest) {
        Ok(meta) => meta.len(),
        Err(e) if e.kind() == io::ErrorKind::NotFound => return Ok(false),
        Err(e) => return Err(e),
    };
    if fs::metadata(src)?.len() != dest_len {
        return Ok(false);
    }
    Ok(fs::read(src)? == fs::read(dest)?)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    /// Una cartella vuota e solo di questo test, nella cartella temporanea.
    fn scratch(name: &str) -> PathBuf {
        let dir =
            std::env::temp_dir().join(format!("gc-pad-dll-copy-{}-{name}", std::process::id()));
        if dir.exists() {
            fs::remove_dir_all(&dir).unwrap();
        }
        fs::create_dir_all(&dir).unwrap();
        dir
    }

    #[test]
    fn identical_destination_skips_the_copy() {
        let dir = scratch("identical");
        let (src, dest) = (dir.join("src.dll"), dir.join("dest.dll"));
        fs::write(&src, b"SDL3 3.4.20").unwrap();
        fs::write(&dest, b"SDL3 3.4.20").unwrap();
        assert!(same_bytes(&src, &dest).unwrap());
        fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn missing_destination_needs_the_copy() {
        let dir = scratch("missing");
        let src = dir.join("src.dll");
        fs::write(&src, b"SDL3 3.4.20").unwrap();
        assert!(!same_bytes(&src, &dir.join("dest.dll")).unwrap());
        fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn same_length_with_other_bytes_needs_the_copy() {
        let dir = scratch("same-length");
        let (src, dest) = (dir.join("src.dll"), dir.join("dest.dll"));
        fs::write(&src, b"SDL3 3.4.20").unwrap();
        fs::write(&dest, b"SDL3 3.4.18").unwrap();
        assert!(!same_bytes(&src, &dest).unwrap());
        fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn other_length_needs_the_copy() {
        let dir = scratch("other-length");
        let (src, dest) = (dir.join("src.dll"), dir.join("dest.dll"));
        fs::write(&src, b"SDL3 3.4.20").unwrap();
        fs::write(&dest, b"SDL3").unwrap();
        assert!(!same_bytes(&src, &dest).unwrap());
        fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn missing_source_is_an_error() {
        let dir = scratch("no-source");
        let dest = dir.join("dest.dll");
        fs::write(&dest, b"SDL3 3.4.20").unwrap();
        let err = same_bytes(&dir.join("src.dll"), &dest).unwrap_err();
        assert_eq!(err.kind(), io::ErrorKind::NotFound);
        fs::remove_dir_all(&dir).unwrap();
    }
}
