//! La cache HTTP su disco delle tessere (spec §8, §9.7): un file per tessera più il
//! suo foglietto (`<file>.meta`, una riga di `CacheMeta::to_line`), nella cartella
//! data al motore. I nomi vengono solo da `cache_file` (cifre e stringhe fisse): non
//! escono dalla cartella e non contengono la chiave. Ogni file si scrive in un
//! `.tmp` e poi si rinomina, così chi legge trova il file vecchio o il nuovo, mai uno
//! a metà. Lo usa solo il thread «gc-tiles»: nessun lucchetto.

use std::fs;
use std::io::Write;
use std::path::{Path, PathBuf};

use gc_core::flight::geo::TileId;
use gc_core::flight::tiles::{cache_file, evictions, provider, CacheMeta, Layer};

/// Dopo quante scritture si rifà lo sgombero (spec §9.7, task 14).
const PRUNE_EVERY: u32 = 200;
/// Il foglietto più lungo che si legge: una riga di quattro campi.
const META_MAX: u64 = 512;
/// Tentativi al più per un nome libero del `.tmp`.
const TMP_ATTEMPTS: u32 = 64;

/// La cache su disco.
pub(super) struct Disk {
    root: PathBuf,
    writable: bool,
    /// Il numero del prossimo `.tmp`.
    tmp_counter: u64,
    writes_since_prune: u32,
    /// L'ultima misura: quella dello sgombero, più e meno le scritture e le
    /// cancellazioni di poi.
    bytes: u64,
}

impl Disk {
    /// La cache in `root`, creata se manca. Una cartella che non si crea (per
    /// esempio perché è un file) lascia la cache non scrivibile: solo memoria.
    pub(super) fn open(root: PathBuf) -> Disk {
        let writable = fs::create_dir_all(&root).is_ok() && root.is_dir();
        Disk {
            root,
            writable,
            tmp_counter: 0,
            writes_since_prune: 0,
            bytes: 0,
        }
    }

    pub(super) fn writable(&self) -> bool {
        self.writable
    }

    pub(super) fn bytes(&self) -> u64 {
        self.bytes
    }

    fn image_path(&self, layer: Layer, t: TileId) -> PathBuf {
        self.root.join(cache_file(layer, t))
    }

    fn meta_path(&self, layer: Layer, t: TileId) -> PathBuf {
        meta_of(&self.image_path(layer, t))
    }

    /// Il foglietto della tessera su disco; `None` se non c'è. Un foglietto rotto,
    /// o senza il file dell'immagine, si cancella con l'immagine.
    pub(super) fn lookup(&mut self, layer: Layer, t: TileId) -> Option<CacheMeta> {
        let image = self.image_path(layer, t);
        let meta = meta_of(&image);
        let image_there = image.is_file();
        let read = read_meta(&meta);
        match read {
            Some(m) if image_there => Some(m),
            _ => {
                if image_there || meta.is_file() {
                    self.remove(layer, t);
                }
                None
            }
        }
    }

    /// I byte dell'immagine su disco.
    pub(super) fn read_image(&self, layer: Layer, t: TileId) -> Option<Vec<u8>> {
        fs::read(self.image_path(layer, t)).ok()
    }

    /// Scrive immagine e foglietto; falso se non riesce (allora niente resta su
    /// disco e la cache diventa non scrivibile: solo memoria). Il foglietto vecchio
    /// si toglie per primo: un'immagine nuova non sta mai con il foglietto di prima.
    pub(super) fn store(&mut self, layer: Layer, t: TileId, body: &[u8], meta: &CacheMeta) -> bool {
        if !self.writable {
            return false;
        }
        self.remove(layer, t);
        let image = self.image_path(layer, t);
        let ok = self.write_atomic(&image, body)
            && self.write_atomic(&meta_of(&image), meta.to_line().as_bytes());
        if ok {
            self.bytes = self
                .bytes
                .saturating_add(file_len(&image))
                .saturating_add(file_len(&meta_of(&image)));
            self.counted_write();
        } else {
            self.writable = false;
            self.remove(layer, t);
        }
        ok
    }

    /// Rinnova solo il foglietto (dopo un 304); falso se non riesce, e allora la
    /// tessera si toglie dal disco.
    pub(super) fn store_meta(&mut self, layer: Layer, t: TileId, meta: &CacheMeta) -> bool {
        let path = self.meta_path(layer, t);
        let ok = self.writable && self.write_atomic(&path, meta.to_line().as_bytes());
        if ok {
            self.counted_write();
        } else {
            self.writable = false;
            self.remove(layer, t);
        }
        ok
    }

    /// Toglie immagine e foglietto di una tessera.
    pub(super) fn remove(&mut self, layer: Layer, t: TileId) {
        let image = self.image_path(layer, t);
        for path in [meta_of(&image), image] {
            let len = file_len(&path);
            if fs::remove_file(&path).is_ok() {
                self.bytes = self.bytes.saturating_sub(len);
            }
        }
    }

    /// Svuota la cartella di un servizio.
    pub(super) fn clear(&mut self, layer: Layer) {
        let _ = fs::remove_dir_all(self.root.join(provider(layer).folder));
        self.prune();
    }

    /// Lo sgombero (spec §9.7): cancella i file senza foglietto o con il foglietto
    /// rotto e gli avanzi dei `.tmp`; poi, se la cache supera `DISK_MAX`, le più
    /// vecchie fino a `DISK_KEEP`. Rifà la misura. Una tessera scaduta resta: la
    /// volta dopo si rivalida con il suo `ETag` (un 304 leggero), e si cancella
    /// quando la si incontra senza poterla usare (rete mancata fuori da
    /// `stale-if-error`, o un 304 che non la conferma).
    pub(super) fn prune(&mut self) {
        self.writes_since_prune = 0;
        let mut kept: Vec<(String, u64, u64)> = Vec::new();
        for layer in [Layer::Streets, Layer::Satellite] {
            let folder = self.root.join(provider(layer).folder);
            for file in files_of(&folder) {
                let Some(name) = file.file_name().and_then(|n| n.to_str()) else {
                    let _ = fs::remove_file(&file);
                    continue;
                };
                if name.ends_with(".meta") {
                    // Un foglietto senza la sua immagine.
                    let image = file.with_extension("");
                    if !image.is_file() {
                        let _ = fs::remove_file(&file);
                    }
                    continue;
                }
                let meta_path = meta_of(&file);
                let meta = is_image_name(name, provider(layer).ext)
                    .then(|| read_meta(&meta_path))
                    .flatten();
                match meta {
                    Some(m) => {
                        if let Some(rel) = file.strip_prefix(&self.root).ok().and_then(Path::to_str)
                        {
                            let bytes = file_len(&file).saturating_add(file_len(&meta_path));
                            kept.push((rel.to_owned(), bytes, m.stored_s));
                        }
                    }
                    None => {
                        let _ = fs::remove_file(&meta_path);
                        let _ = fs::remove_file(&file);
                    }
                }
            }
        }
        let gone = evictions(&kept);
        for rel in &gone {
            let image = self.root.join(rel);
            let _ = fs::remove_file(meta_of(&image));
            let _ = fs::remove_file(&image);
        }
        self.bytes = kept
            .iter()
            .filter(|(rel, _, _)| !gone.contains(rel))
            .map(|(_, bytes, _)| *bytes)
            .sum();
    }

    /// Vero quando è ora di rifare lo sgombero.
    pub(super) fn prune_due(&self) -> bool {
        self.writes_since_prune >= PRUNE_EVERY
    }

    fn counted_write(&mut self) {
        self.writes_since_prune = self.writes_since_prune.saturating_add(1);
    }

    /// Scrive `bytes` in `target` attraverso un `.tmp` nella stessa cartella,
    /// portato sul disco e poi rinominato. Se qualcosa va storto il `.tmp` si toglie.
    fn write_atomic(&mut self, target: &Path, bytes: &[u8]) -> bool {
        let (Some(dir), Some(name)) =
            (target.parent(), target.file_name().and_then(|n| n.to_str()))
        else {
            return false;
        };
        if fs::create_dir_all(dir).is_err() {
            return false;
        }
        for _ in 0..TMP_ATTEMPTS {
            let n = self.tmp_counter;
            self.tmp_counter = self.tmp_counter.wrapping_add(1);
            let tmp = dir.join(format!("{name}.{}-{n}.tmp", std::process::id()));
            let mut file = match fs::OpenOptions::new()
                .write(true)
                .create_new(true)
                .open(&tmp)
            {
                Ok(f) => f,
                Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => continue,
                Err(_) => return false,
            };
            let written = file.write_all(bytes).and_then(|()| file.sync_all());
            drop(file);
            let renamed = written.and_then(|()| fs::rename(&tmp, target));
            if renamed.is_err() {
                let _ = fs::remove_file(&tmp);
                return false;
            }
            return true;
        }
        false
    }
}

/// Il foglietto di un'immagine: lo stesso nome con `.meta` in fondo.
fn meta_of(image: &Path) -> PathBuf {
    let mut s = image.as_os_str().to_owned();
    s.push(".meta");
    PathBuf::from(s)
}

/// Il foglietto letto; `None` se manca, è troppo lungo o non si legge.
fn read_meta(path: &Path) -> Option<CacheMeta> {
    if file_len(path) > META_MAX {
        return None;
    }
    let text = fs::read_to_string(path).ok()?;
    CacheMeta::from_line(&text)
}

fn file_len(path: &Path) -> u64 {
    fs::symlink_metadata(path).map_or(0, |m| if m.is_file() { m.len() } else { 0 })
}

/// Vero per `<cifre>.<ext>`, il nome di un'immagine di `cache_file`.
fn is_image_name(name: &str, ext: &str) -> bool {
    name.strip_suffix(ext)
        .and_then(|s| s.strip_suffix('.'))
        .is_some_and(|y| !y.is_empty() && y.bytes().all(|b| b.is_ascii_digit()))
}

/// I file normali di una cartella di servizio, nelle sottocartelle `<z>/<x>`
/// (solo cifre). I collegamenti simbolici non si seguono; il resto non si tocca.
fn files_of(folder: &Path) -> Vec<PathBuf> {
    let mut out = Vec::new();
    for z in digit_dirs(folder) {
        for x in digit_dirs(&z) {
            let Ok(entries) = fs::read_dir(&x) else {
                continue;
            };
            for e in entries.flatten() {
                if e.file_type().is_ok_and(|t| t.is_file()) {
                    out.push(e.path());
                }
            }
            // Una cartella rimasta vuota se ne va; una piena resta.
            let _ = fs::remove_dir(&x);
        }
        let _ = fs::remove_dir(&z);
    }
    out
}

/// Le sottocartelle con un nome di sole cifre (non collegamenti).
fn digit_dirs(dir: &Path) -> Vec<PathBuf> {
    let Ok(entries) = fs::read_dir(dir) else {
        return Vec::new();
    };
    entries
        .flatten()
        .filter(|e| e.file_type().is_ok_and(|t| t.is_dir()))
        .filter(|e| {
            e.file_name()
                .to_str()
                .is_some_and(|n| !n.is_empty() && n.bytes().all(|b| b.is_ascii_digit()))
        })
        .map(|e| e.path())
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tiles::engine::tests::TempDir;

    const T: TileId = TileId {
        z: 17,
        x: 69_000,
        y: 47_000,
    };

    fn meta(stored_s: u64) -> CacheMeta {
        CacheMeta {
            stored_s,
            fresh_s: 100,
            stale_if_error_s: 50,
            etag: Some("\"e\"".to_owned()),
        }
    }

    #[test]
    fn files_and_meta_round_trip_and_prune_drops_orphans() {
        let dir = TempDir::new("disk-round-trip");
        let mut disk = Disk::open(dir.path().to_path_buf());
        assert!(disk.writable());
        assert!(disk.store(Layer::Streets, T, b"png", &meta(1_000)));
        assert_eq!(disk.lookup(Layer::Streets, T), Some(meta(1_000)));
        assert_eq!(
            disk.read_image(Layer::Streets, T).as_deref(),
            Some(&b"png"[..])
        );
        // Un'immagine senza foglietto e un avanzo di `.tmp` se ne vanno.
        let orphan = dir.path().join("osm/17/69000/47001.png");
        assert!(fs::write(&orphan, b"x").is_ok());
        let tmp = dir.path().join("osm/17/69000/47000.png.1-1.tmp");
        assert!(fs::write(&tmp, b"x").is_ok());
        disk.prune();
        assert!(!orphan.exists() && !tmp.exists());
        assert!(disk.lookup(Layer::Streets, T).is_some());
        assert!(disk.bytes() > 0);
        disk.remove(Layer::Streets, T);
        assert_eq!(disk.lookup(Layer::Streets, T), None);
        assert_eq!(disk.bytes(), 0);
    }

    #[test]
    fn a_broken_meta_deletes_the_tile() {
        let dir = TempDir::new("disk-broken");
        let mut disk = Disk::open(dir.path().to_path_buf());
        assert!(disk.store(Layer::Satellite, T, b"jpg", &meta(1_000)));
        let meta_path = dir.path().join("esri/17/69000/47000.jpg.meta");
        assert!(fs::write(&meta_path, b"rotto").is_ok());
        assert_eq!(disk.lookup(Layer::Satellite, T), None);
        assert!(!dir.path().join("esri/17/69000/47000.jpg").exists());
        assert!(!meta_path.exists());
    }
}
