//! Suggerimenti di SDL3 da impostare prima di `SDL_Init`.

use std::ffi::CStr;

use sdl3_sys::hints::{
    SDL_HINT_JOYSTICK_ALLOW_BACKGROUND_EVENTS, SDL_HINT_JOYSTICK_ENHANCED_REPORTS,
    SDL_HINT_JOYSTICK_HIDAPI, SDL_HINT_JOYSTICK_HIDAPI_8BITDO, SDL_HINT_JOYSTICK_HIDAPI_PS4,
    SDL_HINT_JOYSTICK_HIDAPI_PS5, SDL_HINT_JOYSTICK_HIDAPI_XBOX, SDL_HINT_JOYSTICK_RAWINPUT,
    SDL_HINT_JOYSTICK_THREAD,
};

/// Valore che accende un suggerimento.
const ON: &CStr = c"1";

/// I nove suggerimenti della spec, tutti accesi, con i nomi di `sdl3-sys`:
/// - gli eventi del joypad arrivano anche con la finestra in secondo piano
///   (di fabbrica SDL li ferma);
/// - la scoperta dei joypad gira su un thread di SDL;
/// - RawInput e i driver HIDAPI: generico, PS4, PS5, Xbox e 8BitDo;
/// - i rapporti estesi, che servono alla vibrazione dei PlayStation via
///   Bluetooth. Una volta accesi non si spengono senza riaccendere il joypad, e
///   altri programmi che usano DirectInput non lo leggono più bene.
pub const HINTS: [(&CStr, &CStr); 9] = {
    // SAFETY: ogni costante `SDL_HINT_*` di sdl3-sys è `c"…".as_ptr()`: punta a
    // un letterale statico, immutabile e chiuso da NUL, come chiede `from_ptr`.
    unsafe {
        [
            (
                CStr::from_ptr(SDL_HINT_JOYSTICK_ALLOW_BACKGROUND_EVENTS),
                ON,
            ),
            (CStr::from_ptr(SDL_HINT_JOYSTICK_THREAD), ON),
            (CStr::from_ptr(SDL_HINT_JOYSTICK_RAWINPUT), ON),
            (CStr::from_ptr(SDL_HINT_JOYSTICK_HIDAPI), ON),
            (CStr::from_ptr(SDL_HINT_JOYSTICK_HIDAPI_PS4), ON),
            (CStr::from_ptr(SDL_HINT_JOYSTICK_HIDAPI_PS5), ON),
            (CStr::from_ptr(SDL_HINT_JOYSTICK_HIDAPI_XBOX), ON),
            (CStr::from_ptr(SDL_HINT_JOYSTICK_HIDAPI_8BITDO), ON),
            (CStr::from_ptr(SDL_HINT_JOYSTICK_ENHANCED_REPORTS), ON),
        ]
    }
};

/// Valore che spegne un suggerimento.
#[cfg(test)]
const OFF: &CStr = c"0";

/// Solo per i test: spegne ogni driver dei joypad veri di Windows e i
/// rapporti estesi, che in SDL 3.4.20 sono già accesi di fabbrica:
/// - HIDAPI e ciascuno dei suoi driver, uno per uno: una variabile d'ambiente
///   come `SDL_JOYSTICK_HIDAPI_SWITCH=1` fa così fallire l'avvio prima di
///   `SDL_Init`, invece di riaccendere un driver;
/// - RawInput, GameInput, WGI, DirectInput e XInput.
///
/// Resta solo il driver virtuale di SDL: i test non aprono mai i joypad
/// dell'utente. Le opzioni dei driver (luci, intervalli, Joy-Con uniti) non
/// aprono joypad e restano fuori.
#[cfg(test)]
pub(crate) const NO_DEVICES: [(&CStr, &CStr); 33] = {
    use sdl3_sys::hints::*;
    // SAFETY: come per `HINTS`, ogni costante `SDL_HINT_*` di sdl3-sys punta a un
    // letterale `c"…"` statico, immutabile e chiuso da NUL.
    unsafe {
        [
            (CStr::from_ptr(SDL_HINT_JOYSTICK_HIDAPI), OFF),
            (CStr::from_ptr(SDL_HINT_JOYSTICK_HIDAPI_8BITDO), OFF),
            (CStr::from_ptr(SDL_HINT_JOYSTICK_HIDAPI_FLYDIGI), OFF),
            (CStr::from_ptr(SDL_HINT_JOYSTICK_HIDAPI_GAMECUBE), OFF),
            (CStr::from_ptr(SDL_HINT_JOYSTICK_HIDAPI_GIP), OFF),
            (CStr::from_ptr(SDL_HINT_JOYSTICK_HIDAPI_JOY_CONS), OFF),
            (CStr::from_ptr(SDL_HINT_JOYSTICK_HIDAPI_LG4FF), OFF),
            (CStr::from_ptr(SDL_HINT_JOYSTICK_HIDAPI_LUNA), OFF),
            (
                CStr::from_ptr(SDL_HINT_JOYSTICK_HIDAPI_NINTENDO_CLASSIC),
                OFF,
            ),
            (CStr::from_ptr(SDL_HINT_JOYSTICK_HIDAPI_PS3), OFF),
            (
                CStr::from_ptr(SDL_HINT_JOYSTICK_HIDAPI_PS3_SIXAXIS_DRIVER),
                OFF,
            ),
            (CStr::from_ptr(SDL_HINT_JOYSTICK_HIDAPI_PS4), OFF),
            (CStr::from_ptr(SDL_HINT_JOYSTICK_HIDAPI_PS5), OFF),
            (CStr::from_ptr(SDL_HINT_JOYSTICK_HIDAPI_SHIELD), OFF),
            (CStr::from_ptr(SDL_HINT_JOYSTICK_HIDAPI_SINPUT), OFF),
            (CStr::from_ptr(SDL_HINT_JOYSTICK_HIDAPI_STADIA), OFF),
            (CStr::from_ptr(SDL_HINT_JOYSTICK_HIDAPI_STEAM), OFF),
            (CStr::from_ptr(SDL_HINT_JOYSTICK_HIDAPI_STEAMDECK), OFF),
            (CStr::from_ptr(SDL_HINT_JOYSTICK_HIDAPI_STEAM_HORI), OFF),
            (CStr::from_ptr(SDL_HINT_JOYSTICK_HIDAPI_SWITCH), OFF),
            (CStr::from_ptr(SDL_HINT_JOYSTICK_HIDAPI_SWITCH2), OFF),
            (CStr::from_ptr(SDL_HINT_JOYSTICK_HIDAPI_WII), OFF),
            (CStr::from_ptr(SDL_HINT_JOYSTICK_HIDAPI_XBOX), OFF),
            (CStr::from_ptr(SDL_HINT_JOYSTICK_HIDAPI_XBOX_360), OFF),
            (
                CStr::from_ptr(SDL_HINT_JOYSTICK_HIDAPI_XBOX_360_WIRELESS),
                OFF,
            ),
            (CStr::from_ptr(SDL_HINT_JOYSTICK_HIDAPI_XBOX_ONE), OFF),
            (CStr::from_ptr(SDL_HINT_JOYSTICK_HIDAPI_ZUIKI), OFF),
            (CStr::from_ptr(SDL_HINT_JOYSTICK_RAWINPUT), OFF),
            (CStr::from_ptr(SDL_HINT_JOYSTICK_GAMEINPUT), OFF),
            (CStr::from_ptr(SDL_HINT_JOYSTICK_WGI), OFF),
            (CStr::from_ptr(SDL_HINT_JOYSTICK_DIRECTINPUT), OFF),
            (CStr::from_ptr(SDL_HINT_XINPUT_ENABLED), OFF),
            (CStr::from_ptr(SDL_HINT_JOYSTICK_ENHANCED_REPORTS), OFF),
        ]
    }
};

/// Solo per i test: una cartella temporanea di questo processo con un
/// `gamecontrollerdb.txt` vuoto, al posto del file dell'utente
/// (`%APPDATA%\G-Controller\gamecontrollerdb.txt`), che nessun test deve
/// leggere. Ogni valore ha la sua cartella (`gc-pad-test-<processo>-<numero>`),
/// tolta quando cade: SDL legge le mappe all'avvio, e dopo non servono più.
#[cfg(test)]
pub(crate) struct TestDb {
    dir: std::path::PathBuf,
    db: std::path::PathBuf,
    c_db: std::ffi::CString,
}

#[cfg(test)]
impl TestDb {
    pub(crate) fn new() -> TestDb {
        use std::sync::atomic::{AtomicU32, Ordering};
        static NEXT: AtomicU32 = AtomicU32::new(0);
        let n = NEXT.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!("gc-pad-test-{}-{n}", std::process::id()));
        std::fs::create_dir_all(&dir).expect("cartella temporanea dei test");
        let db = dir.join("gamecontrollerdb.txt");
        std::fs::write(&db, "").expect("mappe vuote dei test");
        let text = db.to_str().expect("percorso temporaneo in UTF-8");
        let c_db = std::ffi::CString::new(text).expect("percorso senza NUL");
        TestDb { dir, db, c_db }
    }

    /// La cartella, dove un test può mettere altri file suoi.
    pub(crate) fn dir(&self) -> &std::path::Path {
        &self.dir
    }

    /// Il file di mappe vuoto.
    pub(crate) fn mappings(&self) -> &std::path::Path {
        &self.db
    }

    /// `NO_DEVICES` e le due vie con cui SDL prende mappe dall'ambiente, chiuse:
    /// `SDL_GAMECONTROLLERCONFIG_FILE` sul file vuoto e `SDL_GAMECONTROLLERCONFIG`
    /// vuoto. Una variabile d'ambiente dell'utente con un altro valore fa fallire
    /// l'avvio con il suo nome, invece di dare a SDL le sue mappe.
    pub(crate) fn hints(&self) -> Vec<(&'static CStr, &CStr)> {
        use sdl3_sys::hints::{SDL_HINT_GAMECONTROLLERCONFIG, SDL_HINT_GAMECONTROLLERCONFIG_FILE};
        let mut hints: Vec<(&'static CStr, &CStr)> = NO_DEVICES.to_vec();
        // SAFETY: come per `HINTS`, le costanti `SDL_HINT_*` puntano a letterali
        // `c"…"` statici, immutabili e chiusi da NUL.
        unsafe {
            hints.push((
                CStr::from_ptr(SDL_HINT_GAMECONTROLLERCONFIG_FILE),
                self.c_db.as_c_str(),
            ));
            hints.push((CStr::from_ptr(SDL_HINT_GAMECONTROLLERCONFIG), c""));
        }
        hints
    }
}

#[cfg(test)]
impl Drop for TestDb {
    fn drop(&mut self) {
        // Una cartella che non si toglie resta nella cartella temporanea del sistema:
        // nessun test ne dipende.
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tests_read_an_empty_mapping_file_of_their_own() {
        let db = TestDb::new();
        let other = TestDb::new();
        assert_ne!(db.dir(), other.dir(), "una cartella per valore");
        let pid = format!("gc-pad-test-{}-", std::process::id());
        let name = db.dir().file_name().and_then(|n| n.to_str()).unwrap_or("");
        assert!(name.starts_with(&pid), "{name}");
        assert!(db.mappings().starts_with(std::env::temp_dir()));
        assert_eq!(std::fs::read(db.mappings()).expect("file dei test"), b"");
        if let Some(appdata) = std::env::var_os("APPDATA") {
            assert!(
                !db.mappings().starts_with(appdata),
                "mai la cartella dell'utente"
            );
        }
        let hints = db.hints();
        assert_eq!(&hints[..NO_DEVICES.len()], &NO_DEVICES[..]);
        assert_eq!(hints[NO_DEVICES.len()].0, c"SDL_GAMECONTROLLERCONFIG_FILE");
        assert_eq!(
            hints[NO_DEVICES.len()].1.to_str().ok(),
            db.mappings().to_str()
        );
        assert_eq!(
            hints[NO_DEVICES.len() + 1],
            (c"SDL_GAMECONTROLLERCONFIG", c"")
        );
        // Quando cade, la cartella sparisce.
        let dir = db.dir().to_path_buf();
        drop(hints);
        drop(db);
        assert!(!dir.exists(), "{}", dir.display());
    }

    #[test]
    fn no_devices_turns_off_every_windows_backend() {
        let nomi: Vec<&CStr> = NO_DEVICES.iter().map(|&(nome, _)| nome).collect();
        assert_eq!(
            nomi,
            [
                c"SDL_JOYSTICK_HIDAPI",
                c"SDL_JOYSTICK_HIDAPI_8BITDO",
                c"SDL_JOYSTICK_HIDAPI_FLYDIGI",
                c"SDL_JOYSTICK_HIDAPI_GAMECUBE",
                c"SDL_JOYSTICK_HIDAPI_GIP",
                c"SDL_JOYSTICK_HIDAPI_JOY_CONS",
                c"SDL_JOYSTICK_HIDAPI_LG4FF",
                c"SDL_JOYSTICK_HIDAPI_LUNA",
                c"SDL_JOYSTICK_HIDAPI_NINTENDO_CLASSIC",
                c"SDL_JOYSTICK_HIDAPI_PS3",
                c"SDL_JOYSTICK_HIDAPI_PS3_SIXAXIS_DRIVER",
                c"SDL_JOYSTICK_HIDAPI_PS4",
                c"SDL_JOYSTICK_HIDAPI_PS5",
                c"SDL_JOYSTICK_HIDAPI_SHIELD",
                c"SDL_JOYSTICK_HIDAPI_SINPUT",
                c"SDL_JOYSTICK_HIDAPI_STADIA",
                c"SDL_JOYSTICK_HIDAPI_STEAM",
                c"SDL_JOYSTICK_HIDAPI_STEAMDECK",
                c"SDL_JOYSTICK_HIDAPI_STEAM_HORI",
                c"SDL_JOYSTICK_HIDAPI_SWITCH",
                c"SDL_JOYSTICK_HIDAPI_SWITCH2",
                c"SDL_JOYSTICK_HIDAPI_WII",
                c"SDL_JOYSTICK_HIDAPI_XBOX",
                c"SDL_JOYSTICK_HIDAPI_XBOX_360",
                c"SDL_JOYSTICK_HIDAPI_XBOX_360_WIRELESS",
                c"SDL_JOYSTICK_HIDAPI_XBOX_ONE",
                c"SDL_JOYSTICK_HIDAPI_ZUIKI",
                c"SDL_JOYSTICK_RAWINPUT",
                c"SDL_JOYSTICK_GAMEINPUT",
                c"SDL_JOYSTICK_WGI",
                c"SDL_JOYSTICK_DIRECTINPUT",
                c"SDL_XINPUT_ENABLED",
                c"SDL_JOYSTICK_ENHANCED_REPORTS",
            ]
        );
        for (nome, valore) in NO_DEVICES {
            assert_eq!(valore, c"0", "{nome:?}");
        }
    }

    #[test]
    fn hints_are_the_nine_of_the_spec() {
        let nomi: Vec<&CStr> = HINTS.iter().map(|&(nome, _)| nome).collect();
        assert_eq!(
            nomi,
            [
                c"SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS",
                c"SDL_JOYSTICK_THREAD",
                c"SDL_JOYSTICK_RAWINPUT",
                c"SDL_JOYSTICK_HIDAPI",
                c"SDL_JOYSTICK_HIDAPI_PS4",
                c"SDL_JOYSTICK_HIDAPI_PS5",
                c"SDL_JOYSTICK_HIDAPI_XBOX",
                c"SDL_JOYSTICK_HIDAPI_8BITDO",
                c"SDL_JOYSTICK_ENHANCED_REPORTS",
            ]
        );
        for (nome, valore) in HINTS {
            assert_eq!(valore, c"1", "{nome:?}");
        }
    }
}
