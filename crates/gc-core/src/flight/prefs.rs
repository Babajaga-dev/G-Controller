//! Le preferenze della schermata di volo (task 16 del piano; spec §2.4, §9.2): dove
//! l'utente ha lasciato i due divisori e lo zoom della mappa, la quota di «Decolla»
//! (task 32) e l'ambiente della vista di addestramento (Campo o Giardino). Nessuna
//! coordinata: la
//! vista della mappa resta in memoria fino alla chiusura (spec §9.4). Il livello che
//! l'utente sceglie sulla mappa vale solo per la sessione; quello con cui la mappa si
//! apre è un'altra preferenza, nelle Impostazioni (`DefaultMap`, task 33). Nella stessa
//! cartella, in un file suo (`PAD_FILE`), il joypad scelto dall'utente (il GUID), che
//! all'avvio si sceglie di nuovo se è collegato: ricordarlo non lo attiva.
//!
//! I divisori si salvano come **proporzioni** della cornice (la colonna sinistra sulla
//! larghezza, l'HUD sull'altezza), non in punti: così valgono anche dopo che la finestra
//! cambia misura, e `flight::layout::page` li porta nei limiti di oggi. Un valore salvato
//! fuori dai limiti (una proporzione non finita, nulla o oltre 1, uno zoom che la mappa
//! non ha) si corregge in silenzio; un file illeggibile si ignora, con i valori iniziali e
//! il motivo, e non si cancella: la prossima scrittura lo sostituisce.
//!
//! Il file (`FILE`, JSON) si scrive sempre intero e atomico (`fsutil::write_atomic`): chi
//! legge trova il file vecchio o quello nuovo, mai uno a metà. Quando scrivere lo decide
//! `Saver`, con il tempo dato: non a ogni punto trascinato, ma `SAVE_QUIET` dopo l'ultimo
//! cambio e mai durante un trascinamento.

use std::path::Path;
use std::sync::atomic::AtomicU64;
use std::time::{Duration, Instant};

use serde::{Deserialize, Serialize};

use super::actions::{takeoff_alt, TAKEOFF_ALT_DEFAULT_M};
use super::geo::{MAX_ZOOM, MIN_ZOOM, START_ZOOM};
use super::layout::{hud_h_from_pointer, map_w_from_pointer, Box2, Split};
use crate::fsutil;
use crate::training::Environment;

/// Il nome del file delle preferenze nella cartella dei dati dell'utente.
pub const FILE: &str = "volo.json";
/// Il file della mappa predefinita, nella stessa cartella.
pub const MAP_FILE: &str = "mappa.json";
/// Il file del joypad scelto, nella stessa cartella.
pub const PAD_FILE: &str = "joypad.json";

/// Quanto aspettare dopo l'ultimo cambio prima di scrivere: un trascinamento o una
/// raffica di scatti della rotella diventano una scrittura sola. Scelta del programma.
pub const SAVE_QUIET: Duration = Duration::from_millis(500);

/// I numeri dei `.tmp` delle scritture di questo processo.
static TMP_COUNTER: AtomicU64 = AtomicU64::new(0);

/// Le preferenze della schermata di volo, solo questi cinque valori.
///
/// `map_w` è la larghezza della colonna sinistra divisa per quella della cornice, `hud_h`
/// l'altezza dell'HUD divisa per quella della cornice: proporzioni fra 0 e 1, `None` per
/// la misura iniziale della spec §2.4 (il doppio clic sul divisore). `zoom` è lo zoom
/// della mappa scelto dall'utente. `takeoff_alt_m` è
/// la quota di «Decolla» (task 32), in metri sopra casa: un file scritto prima del task 32
/// non l'ha e prende quella di fabbrica. `training_env` è l'ambiente della vista di
/// addestramento del simulatore (Campo o Giardino): un file di prima non l'ha e prende il
/// Campo, un nome che la versione non conosce pure.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FlightPrefs {
    pub map_w: Option<f32>,
    pub hud_h: Option<f32>,
    pub zoom: u8,
    #[serde(default = "default_takeoff_alt")]
    pub takeoff_alt_m: f32,
    #[serde(default)]
    pub training_env: Environment,
}

/// La quota del decollo di un file che non la dice.
fn default_takeoff_alt() -> f32 {
    TAKEOFF_ALT_DEFAULT_M
}

impl Default for FlightPrefs {
    fn default() -> FlightPrefs {
        FlightPrefs {
            map_w: None,
            hud_h: None,
            zoom: START_ZOOM,
            takeoff_alt_m: TAKEOFF_ALT_DEFAULT_M,
            training_env: Environment::default(),
        }
    }
}

/// Una proporzione salvata che si può usare: finita, sopra 0 e non oltre 1.
fn share(v: Option<f32>) -> Option<f32> {
    v.filter(|v| v.is_finite() && *v > 0.0 && *v <= 1.0)
}

impl FlightPrefs {
    /// Le stesse preferenze con i valori fuori dai limiti corretti: una proporzione non
    /// usabile torna alla misura iniziale, lo zoom fra `MIN_ZOOM` e `MAX_ZOOM`, la quota
    /// del decollo fuori dai limiti del campo a quella di fabbrica.
    pub fn sanitized(self) -> FlightPrefs {
        FlightPrefs {
            map_w: share(self.map_w),
            hud_h: share(self.hud_h),
            zoom: self.zoom.clamp(MIN_ZOOM, MAX_ZOOM),
            takeoff_alt_m: takeoff_alt(self.takeoff_alt_m).unwrap_or(TAKEOFF_ALT_DEFAULT_M),
            training_env: self.training_env,
        }
    }

    /// Le misure dei divisori in punti per la cornice `area`; `flight::layout::page` le
    /// porta nei limiti di quell'area.
    pub fn split(&self, area: Box2) -> Split {
        Split {
            map_w: share(self.map_w).map(|f| f * area.w),
            hud_h: share(self.hud_h).map(|f| f * area.h),
        }
    }

    /// La colonna sinistra con il divisore verticale portato alla `x` del puntatore, nei
    /// limiti della cornice `area`; `false` (niente cambia) se la cornice non ci sta o
    /// `x` non è un numero.
    pub fn drag_map(&mut self, area: Box2, x: f32) -> bool {
        match map_w_from_pointer(area, x).and_then(|w| share(Some(w / area.w))) {
            Some(f) => {
                self.map_w = Some(f);
                true
            }
            None => false,
        }
    }

    /// L'HUD con il divisore orizzontale portato alla `y` del puntatore, nei limiti
    /// della cornice `area` con gli strumenti che vogliono `gauges_want`
    /// (`layout::hud_max`); `false` (niente cambia) senza cornice (sotto 794 × 370 px) o se
    /// `y` non è un numero.
    pub fn drag_hud(&mut self, area: Box2, y: f32, gauges_want: f32) -> bool {
        match hud_h_from_pointer(area, y, gauges_want).and_then(|h| share(Some(h / area.h))) {
            Some(f) => {
                self.hud_h = Some(f);
                true
            }
            None => false,
        }
    }

    /// Il testo del file.
    pub fn to_text(&self) -> String {
        // Quattro campi semplici: la serializzazione non può fallire.
        serde_json::to_string_pretty(self).unwrap_or_default()
    }

    /// Le preferenze dal testo del file, corrette nei limiti; il motivo se il testo non
    /// è un file di preferenze (guasto, troncato, con chiavi sconosciute o mancanti).
    /// La chiave `satellite` dei file delle versioni di prima (il livello lasciato sul
    /// selettore della mappa, che ora vale solo per la sessione) si lascia cadere: non
    /// è una preferenza, e la mappa predefinita è `DefaultMap`.
    pub fn parse(text: &str) -> Result<FlightPrefs, String> {
        let mut value: serde_json::Value = serde_json::from_str(text).map_err(|e| e.to_string())?;
        if let Some(object) = value.as_object_mut() {
            object.remove("satellite");
        }
        serde_json::from_value::<FlightPrefs>(value)
            .map(FlightPrefs::sanitized)
            .map_err(|e| e.to_string())
    }
}

/// Le preferenze lette da `dir` e, se il file c'era ma non si è potuto usare, il
/// motivo da dire una volta. Senza il file: i valori iniziali, nessun motivo.
pub fn load(dir: &Path) -> (FlightPrefs, Option<String>) {
    fsutil::remove_orphan_tmps(dir, |target| target == FILE);
    match std::fs::read_to_string(dir.join(FILE)) {
        Ok(text) => match FlightPrefs::parse(&text) {
            Ok(p) => (p, None),
            Err(why) => (FlightPrefs::default(), Some(why)),
        },
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => (FlightPrefs::default(), None),
        Err(e) => (FlightPrefs::default(), Some(e.to_string())),
    }
}

/// Scrive `prefs` in `dir`, atomico; il motivo se non ci riesce.
pub fn save(dir: &Path, prefs: &FlightPrefs) -> Result<(), String> {
    fsutil::write_atomic(dir, FILE, prefs.to_text().as_bytes(), &TMP_COUNTER)
        .map_err(|e| e.to_string())
}

/// La mappa con cui si apre la schermata di volo (Impostazioni › Mappe): di fabbrica
/// Satellite (Esri); se manca la chiave o Esri non funziona la mappa passa da sola a
/// Strade (OpenStreetMap), e a Satellite torna quando Esri funziona di nuovo.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DefaultMap {
    #[default]
    Satellite,
    Streets,
}

/// Il contenuto del file `MAP_FILE`.
#[derive(Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct MapFile {
    default_map: DefaultMap,
}

/// La mappa predefinita letta da `dir` e, se il file c'era ma non si è potuto usare, il
/// motivo da dire una volta. Senza il file: quella di fabbrica, nessun motivo.
pub fn load_default_map(dir: &Path) -> (DefaultMap, Option<String>) {
    fsutil::remove_orphan_tmps(dir, |target| target == MAP_FILE);
    match std::fs::read_to_string(dir.join(MAP_FILE)) {
        Ok(text) => match serde_json::from_str::<MapFile>(&text) {
            Ok(f) => (f.default_map, None),
            Err(e) => (DefaultMap::default(), Some(e.to_string())),
        },
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => (DefaultMap::default(), None),
        Err(e) => (DefaultMap::default(), Some(e.to_string())),
    }
}

/// Scrive la mappa predefinita in `dir`, atomico; il motivo se non ci riesce.
pub fn save_default_map(dir: &Path, map: DefaultMap) -> Result<(), String> {
    let text =
        serde_json::to_string_pretty(&MapFile { default_map: map }).map_err(|e| e.to_string())?;
    fsutil::write_atomic(dir, MAP_FILE, text.as_bytes(), &TMP_COUNTER).map_err(|e| e.to_string())
}

/// Il contenuto del file `PAD_FILE`: il GUID del joypad scelto dall'utente.
#[derive(Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct PadFile {
    guid: String,
}

/// Il joypad scelto letto da `dir` e, se il file c'era ma non si è potuto usare, il motivo.
/// Senza il file, o con un GUID vuoto: nessuno, nessun motivo.
pub fn load_chosen_pad(dir: &Path) -> (Option<String>, Option<String>) {
    fsutil::remove_orphan_tmps(dir, |target| target == PAD_FILE);
    match std::fs::read_to_string(dir.join(PAD_FILE)) {
        Ok(text) => match serde_json::from_str::<PadFile>(&text) {
            Ok(f) => (Some(f.guid).filter(|g| !g.trim().is_empty()), None),
            Err(e) => (None, Some(e.to_string())),
        },
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => (None, None),
        Err(e) => (None, Some(e.to_string())),
    }
}

/// Scrive in `dir` il joypad scelto `guid`, atomico; il motivo se non ci riesce.
pub fn save_chosen_pad(dir: &Path, guid: &str) -> Result<(), String> {
    let text = serde_json::to_string_pretty(&PadFile {
        guid: guid.to_owned(),
    })
    .map_err(|e| e.to_string())?;
    fsutil::write_atomic(dir, PAD_FILE, text.as_bytes(), &TMP_COUNTER).map_err(|e| e.to_string())
}

/// Che cosa fare delle preferenze in questo quadro.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Step {
    /// Niente da scrivere, o un trascinamento in corso (i suoi quadri arrivano da soli).
    Idle,
    /// Da scrivere fra questo tempo: un quadro allora.
    Wait(Duration),
    /// Da scrivere adesso.
    Write(FlightPrefs),
}

/// Quando scrivere le preferenze: `SAVE_QUIET` dopo l'ultimo cambio, mai durante un
/// trascinamento, e solo se sono diverse dall'ultima scrittura chiesta.
#[derive(Debug, Clone)]
pub struct Saver {
    /// Le preferenze del quadro prima.
    seen: FlightPrefs,
    /// Le ultime preferenze date da scrivere (o lette all'apertura).
    sent: FlightPrefs,
    /// L'istante dell'ultimo cambio non ancora scritto.
    since: Option<Instant>,
}

impl Saver {
    /// Il conto parte dalle preferenze `loaded`, che sono già sul disco.
    pub fn new(loaded: FlightPrefs) -> Saver {
        Saver {
            seen: loaded,
            sent: loaded,
            since: None,
        }
    }

    /// Il passo di questo quadro: `now` è l'ora, `current` le preferenze di adesso,
    /// `busy` un trascinamento in corso.
    pub fn step(&mut self, now: Instant, current: FlightPrefs, busy: bool) -> Step {
        if current != self.seen {
            self.seen = current;
            self.since = Some(now);
        }
        if current == self.sent {
            self.since = None;
            return Step::Idle;
        }
        if busy {
            self.since = Some(now);
            return Step::Idle;
        }
        let since = *self.since.get_or_insert(now);
        let waited = now.saturating_duration_since(since);
        if waited >= SAVE_QUIET {
            self.sent = current;
            self.since = None;
            Step::Write(current)
        } else {
            Step::Wait(SAVE_QUIET - waited)
        }
    }

    /// Le preferenze cambiate e non ancora date da scrivere (alla chiusura si scrivono
    /// senza aspettare).
    pub fn pending(&self) -> Option<FlightPrefs> {
        (self.seen != self.sent).then_some(self.seen)
    }
}

#[cfg(test)]
mod tests {
    use std::fs;
    use std::path::PathBuf;
    use std::sync::atomic::{AtomicU32, Ordering};

    use super::*;

    static DIRS: AtomicU32 = AtomicU32::new(0);

    /// Una cartella di prova sotto `temp_dir` (mai la cartella dell'utente), tolta alla
    /// fine del test.
    struct Dir(PathBuf);

    impl Dir {
        fn new() -> Dir {
            let n = DIRS.fetch_add(1, Ordering::SeqCst);
            let p =
                std::env::temp_dir().join(format!("gc-core-volo-prefs-{}-{n}", std::process::id()));
            let _ = fs::remove_dir_all(&p);
            fs::create_dir_all(&p).unwrap_or_else(|e| panic!("cartella di prova: {e}"));
            Dir(p)
        }
    }

    impl Drop for Dir {
        fn drop(&mut self) {
            let _ = fs::remove_dir_all(&self.0);
        }
    }

    /// La cornice alla finestra minima (spec §2.4): 908 × 526.
    const SMALL: Box2 = Box2 {
        x: 0.0,
        y: 0.0,
        w: 908.0,
        h: 526.0,
    };

    fn moved() -> FlightPrefs {
        FlightPrefs {
            map_w: Some(0.3),
            hud_h: Some(0.4),
            zoom: 12,
            takeoff_alt_m: 3.5,
            training_env: Environment::Garden,
        }
    }

    /// Il file ha solo i cinque valori della pagina: nessuna coordinata, nessun centro
    /// della mappa, nessun livello. Scritto e riletto torna uguale.
    #[test]
    fn preferences_round_trip_without_coordinates() {
        let text = moved().to_text();
        let value: serde_json::Value =
            serde_json::from_str(&text).unwrap_or_else(|e| panic!("{e}"));
        let keys: Vec<&String> = value
            .as_object()
            .unwrap_or_else(|| panic!("non è un oggetto"))
            .keys()
            .collect();
        assert_eq!(
            keys,
            ["hud_h", "map_w", "takeoff_alt_m", "training_env", "zoom"]
        );
        assert_eq!(FlightPrefs::parse(&text), Ok(moved()));
        let dir = Dir::new();
        save(&dir.0, &moved()).unwrap_or_else(|e| panic!("{e}"));
        assert_eq!(load(&dir.0), (moved(), None));
    }

    /// Un valore salvato fuori dai limiti di oggi si corregge: una proporzione non
    /// usabile torna alla misura iniziale, lo zoom entra fra i livelli della mappa.
    #[test]
    fn saved_values_out_of_bounds_are_corrected() {
        for bad in [0.0, -0.2, 1.5, f32::NAN, f32::INFINITY] {
            let p = FlightPrefs {
                map_w: Some(bad),
                hud_h: Some(bad),
                ..moved()
            }
            .sanitized();
            assert_eq!((p.map_w, p.hud_h), (None, None), "{bad}");
        }
        let text = r#"{"map_w": 0.3, "hud_h": 2.0, "zoom": 40}"#;
        let p = FlightPrefs::parse(text).unwrap_or_else(|e| panic!("{e}"));
        assert_eq!((p.map_w, p.hud_h, p.zoom), (Some(0.3), None, MAX_ZOOM));
        // La vista arriva a 21 (due livelli oltre le tessere), non oltre.
        for (saved, want) in [(21, 21), (22, 21), (19, 19)] {
            let text = format!(r#"{{"map_w": null, "hud_h": null, "zoom": {saved}}}"#);
            assert_eq!(
                FlightPrefs::parse(&text).map(|p| p.zoom),
                Ok(want),
                "{saved}"
            );
        }
        let text = r#"{"map_w": null, "hud_h": null, "zoom": 0}"#;
        assert_eq!(FlightPrefs::parse(text).map(|p| p.zoom), Ok(MIN_ZOOM));
    }

    /// La quota del decollo (task 32) si salva; un file di prima, senza, la prende di
    /// fabbrica (2 m), e una quota fuori dai limiti del campo (1-20 m) o non finita torna
    /// a quella di fabbrica.
    #[test]
    fn the_takeoff_altitude_is_kept_or_corrected() {
        let old = r#"{"map_w": 0.3, "hud_h": null, "zoom": 12, "satellite": true}"#;
        let p = FlightPrefs::parse(old).unwrap_or_else(|e| panic!("{e}"));
        assert_eq!(
            (p.map_w, p.takeoff_alt_m),
            (Some(0.3), TAKEOFF_ALT_DEFAULT_M)
        );
        assert_eq!(FlightPrefs::default().takeoff_alt_m, 2.0);
        for (saved, want) in [(7.5, 7.5), (0.5, 2.0), (25.0, 2.0), (f32::NAN, 2.0)] {
            let p = FlightPrefs {
                takeoff_alt_m: saved,
                ..moved()
            }
            .sanitized();
            assert_eq!(p.takeoff_alt_m, want, "{saved}");
        }
    }

    /// L'ambiente dell'addestramento si salva e si rilegge; un file di prima non l'ha e
    /// prende il Campo, e il nome di una versione più nuova pure (senza rendere
    /// illeggibile tutto il file).
    #[test]
    fn the_training_environment_is_kept_and_defaults_to_the_field() {
        assert_eq!(FlightPrefs::default().training_env, Environment::Field);
        let garden = FlightPrefs {
            training_env: Environment::Garden,
            ..FlightPrefs::default()
        };
        assert_eq!(FlightPrefs::parse(&garden.to_text()), Ok(garden));
        let old = r#"{"map_w": 0.3, "hud_h": null, "zoom": 12}"#;
        let p = FlightPrefs::parse(old).unwrap_or_else(|e| panic!("{e}"));
        assert_eq!(p.training_env, Environment::Field);
        let newer = r#"{"map_w": null, "hud_h": null, "zoom": 12, "training_env": "Villa"}"#;
        let p = FlightPrefs::parse(newer).unwrap_or_else(|e| panic!("{e}"));
        assert_eq!(p.training_env, Environment::Field);
        assert_eq!(garden.sanitized().training_env, Environment::Garden);
    }

    /// Un `volo.json` scritto da una versione più nuova, con un ambiente che questa non
    /// conosce, si legge lo stesso: l'ambiente è il Campo, il resto del file resta, e non
    /// c'è nessun motivo da dire (il file non è illeggibile).
    #[test]
    fn an_unknown_environment_name_in_the_file_gives_the_field() {
        let dir = Dir::new();
        fs::write(
            dir.0.join(FILE),
            r#"{"map_w": 0.3, "hud_h": 0.4, "zoom": 12, "takeoff_alt_m": 3.5, "training_env": "Villa"}"#,
        )
        .unwrap_or_else(|e| panic!("{e}"));
        let (p, why) = load(&dir.0);
        assert_eq!(why, None);
        assert_eq!(
            p,
            FlightPrefs {
                training_env: Environment::Field,
                ..moved()
            }
        );
    }

    /// Un file guasto, troncato, con una chiave sconosciuta o senza una chiave non si
    /// usa a metà: i valori iniziali e il motivo; il file resta com'è. Senza file
    /// nessun motivo.
    #[test]
    fn an_unreadable_file_gives_the_defaults_and_says_why() {
        let dir = Dir::new();
        assert_eq!(load(&dir.0), (FlightPrefs::default(), None));
        let good = moved().to_text();
        for text in [
            "non è JSON".to_string(),
            good[..good.len() / 2].to_string(),
            good.replacen("\"zoom\"", "\"centro\"", 1),
            r#"{"map_w": null, "hud_h": null, "zoom": 12, "centro": [45.0, 7.6]}"#.to_string(),
            r#"{"map_w": null, "hud_h": null}"#.to_string(),
            r#"{"map_w": "largo", "hud_h": null, "zoom": 12}"#.to_string(),
        ] {
            fs::write(dir.0.join(FILE), &text).unwrap_or_else(|e| panic!("{e}"));
            let (p, why) = load(&dir.0);
            assert_eq!(p, FlightPrefs::default(), "{text}");
            assert!(why.is_some_and(|w| !w.is_empty()), "{text}");
            let kept = fs::read_to_string(dir.0.join(FILE)).unwrap_or_default();
            assert_eq!(kept, text);
        }
    }

    /// La scrittura è atomica: il file di prima viene sostituito intero e nella
    /// cartella non resta nessun `.tmp`; gli avanzi di una scrittura interrotta si
    /// tolgono alla lettura.
    #[test]
    fn writing_replaces_the_file_whole() {
        let dir = Dir::new();
        fs::write(dir.0.join(FILE), "guasto").unwrap_or_else(|e| panic!("{e}"));
        let orphan = dir.0.join(format!("{FILE}.1-7.tmp"));
        fs::write(&orphan, "mezzo").unwrap_or_else(|e| panic!("{e}"));
        save(&dir.0, &moved()).unwrap_or_else(|e| panic!("{e}"));
        assert_eq!(load(&dir.0), (moved(), None));
        let names: Vec<String> = fs::read_dir(&dir.0)
            .unwrap_or_else(|e| panic!("{e}"))
            .flatten()
            .map(|e| e.file_name().to_string_lossy().into_owned())
            .collect();
        assert_eq!(names, [FILE]);
    }

    /// I divisori si salvano come proporzioni: la stessa posizione in una finestra
    /// più grande dà la stessa parte della cornice, portata nei limiti di oggi.
    #[test]
    fn dividers_are_saved_as_proportions() {
        let mut p = FlightPrefs::default();
        assert!(p.drag_map(SMALL, 300.0));
        assert!(p.drag_hud(SMALL, 200.0, f32::NAN));
        let share_w = p.map_w.unwrap_or_else(|| panic!("map_w"));
        let share_h = p.hud_h.unwrap_or_else(|| panic!("hud_h"));
        assert!((share_w - 300.0 / 908.0).abs() < 1e-6);
        assert!((share_h - 200.0 / 526.0).abs() < 1e-6);
        let big = Box2 {
            w: 1268.0,
            h: 746.0,
            ..SMALL
        };
        let s = p.split(big);
        assert!((s.map_w.unwrap_or(0.0) - share_w * 1268.0).abs() < 1e-3);
        assert!((s.hud_h.unwrap_or(0.0) - share_h * 746.0).abs() < 1e-3);
        // Oltre i limiti il puntatore porta al limite, mai fuori.
        assert!(p.drag_map(SMALL, -500.0));
        assert!((p.map_w.unwrap_or(0.0) * 908.0 - 240.0).abs() < 1e-3);
        assert!(p.drag_map(SMALL, 5000.0));
        assert!((p.map_w.unwrap_or(0.0) * 908.0 - (908.0 - 554.0)).abs() < 1e-3);
    }

    /// Senza cornice (anche troppo bassa) o con un puntatore che
    /// non è un numero le preferenze non cambiano.
    #[test]
    fn a_drag_without_a_divider_changes_nothing() {
        let mut p = moved();
        let narrow = Box2 { w: 700.0, ..SMALL };
        let low = Box2 { h: 300.0, ..SMALL };
        assert!(!p.drag_map(narrow, 300.0));
        assert!(!p.drag_hud(low, 200.0, f32::NAN));
        assert!(!p.drag_map(SMALL, f32::NAN));
        assert!(!p.drag_hud(SMALL, f32::INFINITY, f32::NAN));
        assert_eq!(p, moved());
    }

    /// Si scrive `SAVE_QUIET` dopo l'ultimo cambio, una volta sola, mai durante un
    /// trascinamento; preferenze tornate come quelle scritte non si riscrivono.
    #[test]
    fn writes_wait_for_quiet_and_never_during_a_drag() {
        let t0 = Instant::now();
        let at = |ms: u64| t0 + Duration::from_millis(ms);
        let mut s = Saver::new(FlightPrefs::default());
        assert_eq!(s.step(at(0), FlightPrefs::default(), false), Step::Idle);
        let a = FlightPrefs {
            map_w: Some(0.3),
            ..FlightPrefs::default()
        };
        let b = FlightPrefs {
            map_w: Some(0.35),
            ..FlightPrefs::default()
        };
        // Durante il trascinamento niente, a ogni punto.
        assert_eq!(s.step(at(10), a, true), Step::Idle);
        assert_eq!(s.step(at(900), b, true), Step::Idle);
        assert_eq!(s.pending(), Some(b));
        // Lasciato il divisore, si aspetta la quiete dall'ultimo cambio.
        assert_eq!(
            s.step(at(1000), b, false),
            Step::Wait(SAVE_QUIET - Duration::from_millis(100))
        );
        assert_eq!(s.step(at(1400), b, false), Step::Write(b));
        assert_eq!(s.step(at(5000), b, false), Step::Idle);
        assert_eq!(s.pending(), None);
        // Un cambio e il ritorno a quello scritto prima della quiete: niente.
        assert_eq!(s.step(at(6000), a, false), Step::Wait(SAVE_QUIET));
        assert_eq!(s.step(at(6100), b, false), Step::Idle);
        assert_eq!(s.step(at(9000), b, false), Step::Idle);
    }

    /// Il file delle versioni di prima aveva anche `satellite`, il livello che l'utente
    /// aveva lasciato sul selettore della mappa. Si legge lo stesso, con le misure e lo
    /// zoom salvati, e il livello si lascia: non è una preferenza (la mappa predefinita è
    /// quella delle Impostazioni, `DefaultMap`). Alla prossima scrittura la chiave non
    /// c'è più.
    #[test]
    fn a_file_from_before_reads_and_drops_the_old_map_choice() {
        // Un file di prima non ha nemmeno la quota del decollo (task 32) né l'ambiente:
        // quelli di fabbrica.
        let before = || FlightPrefs {
            takeoff_alt_m: TAKEOFF_ALT_DEFAULT_M,
            training_env: Environment::Field,
            ..moved()
        };
        for old in ["true", "false"] {
            let text = format!(r#"{{"map_w": 0.3, "hud_h": 0.4, "zoom": 12, "satellite": {old}}}"#);
            assert_eq!(FlightPrefs::parse(&text), Ok(before()), "{old}");
        }
        let dir = Dir::new();
        fs::write(
            dir.0.join(FILE),
            r#"{"map_w": 0.3, "hud_h": 0.4, "zoom": 12, "satellite": true}"#,
        )
        .unwrap_or_else(|e| panic!("{e}"));
        assert_eq!(load(&dir.0), (before(), None));
        save(&dir.0, &before()).unwrap_or_else(|e| panic!("{e}"));
        let kept = fs::read_to_string(dir.0.join(FILE)).unwrap_or_default();
        assert!(!kept.contains("satellite"), "{kept}");
    }

    /// Di fabbrica la mappa predefinita è Satellite; la scelta si scrive e si rilegge,
    /// e senza file è quella di fabbrica, senza motivo.
    #[test]
    fn the_default_map_is_satellite_and_round_trips() {
        assert_eq!(DefaultMap::default(), DefaultMap::Satellite);
        let dir = Dir::new();
        assert_eq!(load_default_map(&dir.0), (DefaultMap::Satellite, None));
        save_default_map(&dir.0, DefaultMap::Streets).unwrap_or_else(|e| panic!("{e}"));
        assert_eq!(load_default_map(&dir.0), (DefaultMap::Streets, None));
        save_default_map(&dir.0, DefaultMap::Satellite).unwrap_or_else(|e| panic!("{e}"));
        assert_eq!(load_default_map(&dir.0), (DefaultMap::Satellite, None));
        let text = fs::read_to_string(dir.0.join(MAP_FILE)).unwrap_or_default();
        assert!(text.contains("satellite"), "{text}");
    }

    /// Un file della mappa predefinita guasto, con una chiave in più o con una scelta
    /// che non esiste dà quella di fabbrica e il motivo; il file resta com'è.
    #[test]
    fn an_unreadable_default_map_gives_the_factory_one_and_says_why() {
        let dir = Dir::new();
        for text in [
            "non è JSON",
            r#"{"default_map": "terreno"}"#,
            r#"{"default_map": "streets", "zoom": 3}"#,
            "{}",
        ] {
            fs::write(dir.0.join(MAP_FILE), text).unwrap_or_else(|e| panic!("{e}"));
            let (d, why) = load_default_map(&dir.0);
            assert_eq!(d, DefaultMap::Satellite, "{text}");
            assert!(why.is_some_and(|w| !w.is_empty()), "{text}");
            let kept = fs::read_to_string(dir.0.join(MAP_FILE)).unwrap_or_default();
            assert_eq!(kept, text);
        }
    }

    /// Il joypad scelto si scrive e si rilegge (nella cartella della prova); senza file
    /// nessuno; un file guasto dà nessuno e il motivo, e resta com'è.
    #[test]
    fn the_chosen_pad_round_trips() {
        let dir = Dir::new();
        assert_eq!(load_chosen_pad(&dir.0), (None, None));
        let guid = "030000005e040000e002000000007801";
        save_chosen_pad(&dir.0, guid).unwrap_or_else(|e| panic!("{e}"));
        assert_eq!(load_chosen_pad(&dir.0), (Some(guid.to_string()), None));
        for text in [
            "non è JSON",
            r#"{"guid": 3}"#,
            r#"{"guid": "a", "nome": "b"}"#,
        ] {
            fs::write(dir.0.join(PAD_FILE), text).unwrap_or_else(|e| panic!("{e}"));
            let (g, why) = load_chosen_pad(&dir.0);
            assert_eq!(g, None, "{text}");
            assert!(why.is_some(), "{text}");
            assert_eq!(
                fs::read_to_string(dir.0.join(PAD_FILE)).unwrap_or_default(),
                text
            );
        }
        fs::write(dir.0.join(PAD_FILE), r#"{"guid": " "}"#).unwrap_or_else(|e| panic!("{e}"));
        assert_eq!(load_chosen_pad(&dir.0), (None, None));
    }
}
