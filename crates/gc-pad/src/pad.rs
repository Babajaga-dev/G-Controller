//! `SdlPad`: il joypad letto con SDL3, sul thread del lettore.
//!
//! La fabbrica avvia SDL con `SDL_Init(SDL_INIT_GAMEPAD)`, senza video, dentro
//! il thread del lettore. SDL vuole che avvio, eventi e chiusura passino dal
//! thread che lo ha avviato: ogni chiamata parte da lì (`on_owner_thread`).
//! SDL è uno per processo e `SDL_Quit` lo spegne tutto, quindi esiste un solo
//! `SdlPad` alla volta.

use std::ffi::{c_char, c_int, CStr, CString};
use std::path::{Path, PathBuf};
use std::ptr::NonNull;
use std::sync::atomic::{AtomicU8, Ordering};
use std::thread::{self, ThreadId};
use std::time::{Duration, Instant};

use gc_core::pilot::{
    PadAxis, PadBattery, PadBus, PadButton, PadInfo, PadInput, PadPoll, PadReading, AXES,
};
use sdl3_sys::error::SDL_GetError;
use sdl3_sys::events::{SDL_Event, SDL_EventType, SDL_PollEvent};
use sdl3_sys::gamepad::{
    SDL_AddGamepadMappingsFromFile, SDL_CloseGamepad, SDL_Gamepad, SDL_GamepadHasSensor,
    SDL_GamepadType, SDL_GetGamepadAxis, SDL_GetGamepadButton, SDL_GetGamepadConnectionState,
    SDL_GetGamepadGUIDForID, SDL_GetGamepadMapping, SDL_GetGamepadNameForID,
    SDL_GetGamepadPowerInfo, SDL_GetGamepadTypeForID, SDL_OpenGamepad, SDL_RumbleGamepad,
    SDL_SetGamepadSensorEnabled,
};
use sdl3_sys::guid::SDL_GUIDToString;
use sdl3_sys::hints::{SDL_GetHint, SDL_SetHint};
use sdl3_sys::init::{SDL_Init, SDL_Quit, SDL_INIT_GAMEPAD};
use sdl3_sys::joystick::SDL_JoystickID;
use sdl3_sys::sensor::SDL_SensorType;
use sdl3_sys::stdinc::{SDL_free, SDL_getenv};

use crate::{convert, linked_version, EXPECTED_VERSION, HINTS};

/// Ogni quanto si rilegge la batteria del joypad scelto.
const BATTERY_PERIOD: Duration = Duration::from_secs(1);

/// Byte del GUID come testo: 32 cifre esadecimali e il NUL finale.
const GUID_TEXT_LEN: usize = 33;

/// Nome di un joypad di cui SDL non sa il nome.
const NO_NAME: &str = "—";

/// Avviso di una poll fatta da un thread che non ha avviato SDL.
const FOREIGN_THREAD: &str =
    "lettore del joypad usato fuori dal thread che ha avviato SDL: nessuna lettura";

/// SDL è libero: un nuovo `SdlPad` lo può avviare.
const SDL_FREE: u8 = 0;
/// SDL è di un `SdlPad` vivo.
const SDL_TAKEN: u8 = 1;
/// Un `SdlPad` è stato chiuso fuori dal suo thread: SDL è rimasto avviato e
/// nessuno lo può più chiudere.
const SDL_ABANDONED: u8 = 2;

/// Di chi è SDL, che è uno solo per processo: `SDL_FREE`, `SDL_TAKEN` o
/// `SDL_ABANDONED`.
static SDL_STATE: AtomicU8 = AtomicU8::new(SDL_FREE);

/// Prende SDL per un nuovo `SdlPad`, se è libero.
fn claim_sdl() -> Result<(), String> {
    match SDL_STATE.compare_exchange(SDL_FREE, SDL_TAKEN, Ordering::AcqRel, Ordering::Acquire) {
        Ok(_) => Ok(()),
        Err(SDL_ABANDONED) => Err(
            "il lettore del joypad è stato chiuso fuori dal suo thread e SDL è rimasto \
             avviato: riavvia G-Controller"
                .into(),
        ),
        Err(_) => Err("SDL è già avviato da un altro lettore del joypad".into()),
    }
}

/// L'ultimo errore di SDL in questo thread.
fn sdl_error() -> String {
    // SAFETY: SDL_GetError dà una stringa C di SDL, valida fino alla prossima
    // chiamata a SDL di questo thread; `sdl_text` la copia subito.
    unsafe { sdl_text(SDL_GetError()) }
        .filter(|text| !text.is_empty())
        .unwrap_or_else(|| "SDL non dice il motivo".into())
}

/// Copia una stringa C di SDL, o `None` se il puntatore è NULL.
///
/// # Safety
/// `p` è NULL o punta a una stringa C chiusa da NUL, valida per la chiamata.
unsafe fn sdl_text(p: *const c_char) -> Option<String> {
    if p.is_null() {
        return None;
    }
    // SAFETY: `p` non è NULL e chi chiama garantisce che sia una stringa C valida.
    Some(unsafe { CStr::from_ptr(p) }.to_string_lossy().into_owned())
}

/// Il testo esatto della mappa di un joypad: i byte di `c` tali e quali, o `None` se non
/// sono UTF-8.
///
/// Mai una conversione con caratteri sostituiti: due mappe diverse darebbero lo stesso
/// testo, e la prova al banco ([`gc_core::pilot::config::fingerprint`]) varrebbe per una
/// mappa che non è quella provata.
fn mapping_text(c: &CStr) -> Option<String> {
    c.to_str().ok().map(str::to_owned)
}

/// Perché un joypad aperto non ha la mappa di SDL: in `PadInfo.sdl_mapping` resta il testo
/// vuoto (la prova al banco non si registra e non vale) e il motivo va negli avvisi.
#[derive(Debug, Clone, PartialEq)]
enum NoMapping {
    /// SDL non dà la mappa (NULL o testo vuoto), con il suo motivo.
    Missing(String),
    /// SDL dà una mappa che non è UTF-8 valido, per esempio da un `gamecontrollerdb.txt`
    /// salvato in un'altra codifica.
    NotText,
}

impl NoMapping {
    /// L'avviso per l'utente, con il nome del joypad `pad`.
    fn notice(&self, pad: &str) -> String {
        match self {
            NoMapping::Missing(why) => {
                format!("SDL non dà la mappa di questo joypad: {why} (joypad «{pad}»)")
            }
            NoMapping::NotText => {
                format!("La mappa di SDL per questo joypad non è testo valido (joypad «{pad}»)")
            }
        }
    }
}

/// Una stringa C allocata da SDL per chi chiama: la libera il `Drop`, con `SDL_free`, una
/// volta sola e su ogni percorso.
struct SdlString(NonNull<c_char>);

impl SdlString {
    /// Prende `p`, che SDL ha allocato per chi chiama; `None` se è NULL (niente da liberare).
    ///
    /// # Safety
    /// `p` è NULL o una stringa C chiusa da NUL allocata da SDL, che chi chiama deve liberare
    /// con `SDL_free` e che nessun altro libera o usa.
    unsafe fn take(p: *mut c_char) -> Option<SdlString> {
        NonNull::new(p).map(SdlString)
    }

    fn as_c_str(&self) -> &CStr {
        // SAFETY: il puntatore è una stringa C valida di SDL (vedi `take`), viva finché vive
        // `self`, e il prestito non va oltre.
        unsafe { CStr::from_ptr(self.0.as_ptr()) }
    }
}

impl Drop for SdlString {
    fn drop(&mut self) {
        // SAFETY: la stringa è di SDL, data a chi chiama da liberare (vedi `take`); questo è
        // il solo `SDL_free` e dopo non si usa più.
        unsafe { SDL_free(self.0.as_ptr().cast()) };
    }
}

/// Imposta il suggerimento `name` a `value`.
///
/// SDL rifiuta il suggerimento se c'è una variabile d'ambiente con lo stesso
/// nome, che ha la precedenza, anche quando vale già quello che serve: allora
/// si rilegge il valore in vigore e va bene se è quello giusto. Altrimenti
/// l'errore nomina la variabile e il suo valore, così l'utente sa cosa togliere.
fn set_hint(name: &CStr, value: &CStr) -> Result<(), String> {
    // SAFETY: nome e valore sono stringhe C valide per tutta la chiamata; SDL ne
    // tiene una copia.
    if unsafe { SDL_SetHint(name.as_ptr(), value.as_ptr()) } {
        return Ok(());
    }
    let why = sdl_error();
    // SAFETY: `name` è una stringa C valida; SDL_GetHint dà NULL o una stringa C
    // sua, che `sdl_text` copia subito.
    let in_force = unsafe { sdl_text(SDL_GetHint(name.as_ptr())) };
    let wanted = value.to_string_lossy();
    if in_force.as_deref() == Some(&*wanted) {
        return Ok(());
    }
    let shown = name.to_string_lossy();
    // SAFETY: `name` è una stringa C valida; SDL_getenv legge l'ambiente di SDL,
    // quello che decide il rifiuto, e dà NULL o una stringa C sua.
    match unsafe { sdl_text(SDL_getenv(name.as_ptr())) } {
        Some(env) => Err(format!(
            "la variabile d'ambiente {shown} vale «{env}» e prevale su «{wanted}», che serve \
             a G-Controller: toglila, o mettila a «{wanted}», e riavvia G-Controller"
        )),
        None => Err(format!("suggerimento {shown} di SDL non impostato: {why}")),
    }
}

/// Il file facoltativo dell'utente con le mappe dei joypad, che G-Controller
/// non installa: `%APPDATA%\G-Controller\gamecontrollerdb.txt`.
fn user_mappings() -> Option<PathBuf> {
    std::env::var_os("APPDATA").map(|dir| {
        PathBuf::from(dir)
            .join("G-Controller")
            .join("gamecontrollerdb.txt")
    })
}

/// Carica in SDL le mappe di `path`; l'errore è il testo dell'avviso.
fn add_mappings(path: &Path) -> Result<(), String> {
    let fail = |why: &str| format!("mappe dei joypad di {} non caricate: {why}", path.display());
    let text = path
        .to_str()
        .ok_or_else(|| fail("il percorso non è in UTF-8"))?;
    let c_path = CString::new(text).map_err(|_| fail("il percorso contiene un NUL"))?;
    // SAFETY: `c_path` è una stringa C valida per tutta la chiamata; SDL legge il
    // file e non tiene il puntatore. SDL è avviato da questo thread.
    if unsafe { SDL_AddGamepadMappingsFromFile(c_path.as_ptr()) } < 0 {
        return Err(fail(&sdl_error()));
    }
    Ok(())
}

/// GUID del joypad `id`, in esadecimale minuscolo.
fn guid_of(id: SDL_JoystickID) -> String {
    // SAFETY: SDL è avviato; un `id` non più valido dà il GUID zero.
    let guid = unsafe { SDL_GetGamepadGUIDForID(id) };
    let mut text = [0u8; GUID_TEXT_LEN];
    // SAFETY: `text` ha GUID_TEXT_LEN byte scrivibili e SDL ne scrive al più
    // altrettanti, NUL compreso.
    unsafe { SDL_GUIDToString(guid, text.as_mut_ptr().cast(), GUID_TEXT_LEN as c_int) };
    let end = text.iter().position(|&b| b == 0).unwrap_or(text.len());
    String::from_utf8_lossy(&text[..end]).to_ascii_lowercase()
}

/// Nome del joypad `id`, o «—» se SDL non lo sa.
fn name_of(id: SDL_JoystickID) -> String {
    // SAFETY: SDL è avviato; dà NULL o una stringa C sua, valida finché il
    // joypad è collegato, che `sdl_text` copia subito.
    unsafe { sdl_text(SDL_GetGamepadNameForID(id)) }.unwrap_or_else(|| NO_NAME.into())
}

/// Tipo del joypad `id`, con la sua mappa.
fn type_of(id: SDL_JoystickID) -> SDL_GamepadType {
    // SAFETY: SDL è avviato; un `id` non più valido dà il tipo ignoto.
    unsafe { SDL_GetGamepadTypeForID(id) }
}

/// Un joypad aperto con `SDL_OpenGamepad`. Lo chiude il suo `Drop`.
///
/// Solo `SdlPad` ne crea e ne tiene, sul thread che ha avviato SDL, e li chiude
/// tutti prima di `SDL_Quit`: `handle` vale per tutta la vita del valore.
struct Gamepad {
    id: SDL_JoystickID,
    handle: NonNull<SDL_Gamepad>,
    info: PadInfo,
}

impl Gamepad {
    /// Apre il joypad `id` e accende giroscopio e accelerometro, se ci sono. La mappa di SDL
    /// la legge `SdlPad::added` con `reread_mapping`, che dà anche l'avviso se manca.
    fn open(id: SDL_JoystickID) -> Result<Gamepad, String> {
        // SAFETY: SDL è avviato da questo thread; un `id` non più valido dà NULL.
        let raw = unsafe { SDL_OpenGamepad(id) };
        let Some(handle) = NonNull::new(raw) else {
            let why = sdl_error();
            return Err(format!("joypad «{}» non aperto: {why}", name_of(id)));
        };
        // Da qui il Drop di `Gamepad` chiude il joypad in ogni caso. Collegamento
        // e sensori si leggono dal joypad aperto.
        let mut pad = Gamepad {
            id,
            handle,
            info: PadInfo {
                guid: guid_of(id),
                name: name_of(id),
                style: convert::style(type_of(id)),
                bus: PadBus::Unknown,
                sensors: false,
                sdl_mapping: String::new(),
            },
        };
        pad.info.bus = pad.bus();
        // I sensori mandano rapporti continui: segnali di vita anche a levette ferme.
        let gyro = pad.enable_sensor(SDL_SensorType::GYRO);
        let accel = pad.enable_sensor(SDL_SensorType::ACCEL);
        pad.info.sensors = gyro || accel;
        Ok(pad)
    }

    fn ptr(&self) -> *mut SDL_Gamepad {
        self.handle.as_ptr()
    }

    fn bus(&self) -> PadBus {
        // SAFETY: `handle` è un joypad aperto (vedi `Gamepad`).
        convert::bus(unsafe { SDL_GetGamepadConnectionState(self.ptr()) })
    }

    /// La mappa che SDL usa ora per il joypad, copiata con `mapping_text`, o perché non c'è.
    fn mapping(&self) -> Result<String, NoMapping> {
        // SAFETY: `handle` è un joypad aperto (vedi `Gamepad`) e SDL è avviato da questo
        // thread. SDL dà NULL o una stringa C allocata per chi chiama, che `SdlString`
        // libera una volta sola con `SDL_free`, dopo la copia.
        let owned = unsafe { SdlString::take(SDL_GetGamepadMapping(self.ptr())) };
        // Il motivo di un NULL si legge subito, prima di ogni altra chiamata a SDL.
        let Some(owned) = owned else {
            return Err(NoMapping::Missing(sdl_error()));
        };
        match mapping_text(owned.as_c_str()) {
            Some(text) if !text.trim().is_empty() => Ok(text),
            Some(_) => Err(NoMapping::Missing("SDL ha dato un testo vuoto".into())),
            None => Err(NoMapping::NotText),
        }
    }

    /// Rilegge la mappa in `info.sdl_mapping`: vuota se non c'è, e allora rende l'avviso
    /// con il motivo.
    fn reread_mapping(&mut self) -> Option<String> {
        match self.mapping() {
            Ok(text) => {
                self.info.sdl_mapping = text;
                None
            }
            Err(why) => {
                self.info.sdl_mapping.clear();
                Some(why.notice(&self.info.name))
            }
        }
    }

    /// Accende il sensore `s`; vero se c'è e si è acceso.
    fn enable_sensor(&self, s: SDL_SensorType) -> bool {
        // SAFETY: `handle` è un joypad aperto (vedi `Gamepad`).
        unsafe {
            SDL_GamepadHasSensor(self.ptr(), s) && SDL_SetGamepadSensorEnabled(self.ptr(), s, true)
        }
    }

    fn axes(&self) -> [f32; AXES] {
        PadAxis::ALL.map(|a| {
            // SAFETY: `handle` è un joypad aperto (vedi `Gamepad`).
            let raw = unsafe { SDL_GetGamepadAxis(self.ptr(), convert::gamepad_axis(a)) };
            if a.is_stick() {
                convert::axis(raw)
            } else {
                convert::trigger(raw)
            }
        })
    }

    /// Maschera dei pulsanti premuti; i grilletti come pulsanti li decide il lettore.
    fn buttons(&self) -> u32 {
        PadButton::ALL
            .into_iter()
            .fold(0, |mask, b| match convert::button(b) {
                // SAFETY: `handle` è un joypad aperto (vedi `Gamepad`).
                Some(sdl) if unsafe { SDL_GetGamepadButton(self.ptr(), sdl) } => mask | b.bit(),
                _ => mask,
            })
    }

    fn battery(&self) -> PadBattery {
        let mut percent: c_int = -1;
        // SAFETY: `handle` è un joypad aperto (vedi `Gamepad`); `percent` è un
        // intero scrivibile per tutta la chiamata.
        let state = unsafe { SDL_GetGamepadPowerInfo(self.ptr(), &mut percent) };
        convert::battery(state, percent)
    }

    fn rumble(&self, low: f32, high: f32, d: Duration) {
        // La vibrazione è solo un avviso in più: un joypad senza motori risponde
        // falso, e non c'è niente da fare, quindi l'esito non si guarda.
        // SAFETY: `handle` è un joypad aperto (vedi `Gamepad`).
        unsafe {
            SDL_RumbleGamepad(
                self.ptr(),
                convert::rumble_strength(low),
                convert::rumble_strength(high),
                convert::rumble_ms(d),
            )
        };
    }
}

impl Drop for Gamepad {
    fn drop(&mut self) {
        // SAFETY: `handle` è un joypad aperto e dopo questa chiamata non si usa più.
        unsafe { SDL_CloseGamepad(self.ptr()) };
    }
}

/// Il joypad che si legge: il primo aperto con il GUID scelto.
fn reading<'a>(pads: &'a [Gamepad], selected: Option<&str>) -> Option<&'a Gamepad> {
    let guid = selected?;
    pads.iter().find(|p| p.info.guid == guid)
}

/// Quello che conta per il lettore in un evento di SDL.
enum PadEvent {
    Added(SDL_JoystickID),
    Removed(SDL_JoystickID),
    /// Un rapporto del joypad (asse, pulsante, sensore): segnale di vita.
    Life(SDL_JoystickID),
    /// La mappa del joypad è cambiata: non è un segnale di vita.
    Remapped(SDL_JoystickID),
}

fn classify(e: &SDL_Event) -> Option<PadEvent> {
    // SAFETY: per ogni tipo d'evento si legge il membro dell'unione che SDL
    // scrive per quel tipo.
    unsafe {
        match e.event_type() {
            SDL_EventType::GAMEPAD_ADDED => Some(PadEvent::Added(e.gdevice.which)),
            SDL_EventType::GAMEPAD_REMOVED => Some(PadEvent::Removed(e.gdevice.which)),
            SDL_EventType::GAMEPAD_REMAPPED => Some(PadEvent::Remapped(e.gdevice.which)),
            SDL_EventType::GAMEPAD_AXIS_MOTION => Some(PadEvent::Life(e.gaxis.which)),
            SDL_EventType::GAMEPAD_BUTTON_DOWN | SDL_EventType::GAMEPAD_BUTTON_UP => {
                Some(PadEvent::Life(e.gbutton.which))
            }
            SDL_EventType::GAMEPAD_SENSOR_UPDATE => Some(PadEvent::Life(e.gsensor.which)),
            _ => None,
        }
    }
}

/// Il joypad letto con SDL3. Lo crea `crate::factory` sul thread del lettore.
///
/// Elenca solo i «gamepad» di SDL: un joystick senza mappatura da gamepad non
/// manda `GAMEPAD_ADDED` e non è elencato.
pub struct SdlPad {
    /// Il thread che ha avviato SDL: l'unico da cui si chiama SDL.
    owner: ThreadId,
    /// Joypad aperti, nell'ordine in cui sono arrivati.
    pads: Vec<Gamepad>,
    /// GUID scelto dall'interfaccia, in minuscolo.
    selected: Option<String>,
    /// Ultima batteria letta: di quale joypad, quando e quanto.
    battery: Option<(SDL_JoystickID, Instant, PadBattery)>,
    /// Avvisi per la prossima poll.
    notices: Vec<String>,
}

// SAFETY: `SdlPad` non è `Send` da solo perché tiene i puntatori dei joypad; la
// trait `PadInput` lo chiede. Spostarlo è sicuro perché `poll`, `rumble` e `Drop`
// chiamano SDL solo dal thread che lo ha avviato (`on_owner_thread`), e
// `&mut self` esclude due usi insieme. Le funzioni dei joypad di SDL sono
// comunque thread-safe (documentazione di `SDL_LockJoysticks`).
unsafe impl Send for SdlPad {}

impl SdlPad {
    /// Avvia SDL su questo thread con i suggerimenti della spec (`HINTS`) e le
    /// mappe facoltative dell'utente (`user_mappings`).
    pub(crate) fn open() -> Result<SdlPad, String> {
        SdlPad::open_with(&HINTS, user_mappings())
    }

    /// Solo per i test: come `open`, ma con i suggerimenti dei test (`TestDb::hints`:
    /// nessun joypad vero, nessuna mappa dall'ambiente) e con un file di mappe vuoto
    /// in una cartella temporanea del processo, tolta appena SDL è partito, al posto di
    /// quello dell'utente: nessun test legge un file dell'utente né dipende da lui.
    #[cfg(test)]
    pub(crate) fn open_test() -> Result<SdlPad, String> {
        let db = crate::hints::TestDb::new();
        SdlPad::open_with(&db.hints(), Some(db.mappings().to_path_buf()))
    }

    /// Avvia SDL su questo thread, solo con i joypad e con i suggerimenti
    /// `hints`, e carica le mappe di `mappings`, se il file c'è.
    pub(crate) fn open_with(
        hints: &[(&CStr, &CStr)],
        mappings: Option<PathBuf>,
    ) -> Result<SdlPad, String> {
        // Una SDL3.dll di un'altra versione si rifiuta prima di ogni altra chiamata.
        let (a, b, c) = linked_version();
        if (a, b, c) != EXPECTED_VERSION {
            let (x, y, z) = EXPECTED_VERSION;
            return Err(format!("SDL3.dll {a}.{b}.{c} invece della {x}.{y}.{z}"));
        }
        claim_sdl()?;
        // Da qui un errore lascia cadere `pad`: il suo Drop chiama SDL_Quit e libera SDL.
        let mut pad = SdlPad {
            owner: thread::current().id(),
            pads: Vec::new(),
            selected: None,
            battery: None,
            notices: Vec::new(),
        };
        for &(name, value) in hints {
            set_hint(name, value)?;
        }
        // SAFETY: SDL si avvia dal thread che poi lo userà, senza video.
        if !unsafe { SDL_Init(SDL_INIT_GAMEPAD) } {
            return Err(format!("SDL non avviato: {}", sdl_error()));
        }
        if let Some(path) = mappings.filter(|p| p.is_file()) {
            if let Err(e) = add_mappings(&path) {
                pad.notices.push(e);
            }
        }
        Ok(pad)
    }

    fn on_owner_thread(&self) -> bool {
        thread::current().id() == self.owner
    }

    /// Apre un joypad appena arrivato e ne legge la mappa; un errore, o la mappa che
    /// manca, diventa un avviso.
    fn added(&mut self, id: SDL_JoystickID) {
        if self.pads.iter().any(|p| p.id == id) {
            return;
        }
        match Gamepad::open(id) {
            Ok(mut pad) => {
                self.notices.extend(pad.reread_mapping());
                self.pads.push(pad);
            }
            Err(e) => self.notices.push(e),
        }
    }

    /// Chiude un joypad tolto; vero se aveva il GUID scelto.
    fn removed(&mut self, id: SDL_JoystickID) -> bool {
        let Some(i) = self.pads.iter().position(|p| p.id == id) else {
            return false;
        };
        let pad = self.pads.remove(i);
        self.selected.as_deref() == Some(pad.info.guid.as_str())
    }

    /// Rilegge la mappa di un joypad aperto, con l'avviso se manca; un joypad che non è
    /// aperto si ignora.
    fn remapped(&mut self, id: SDL_JoystickID) {
        if let Some(pad) = self.pads.iter_mut().find(|p| p.id == id) {
            self.notices.extend(pad.reread_mapping());
        }
    }

    /// Vero se `id` è il joypad che si legge.
    fn is_reading(&self, id: SDL_JoystickID) -> bool {
        reading(&self.pads, self.selected.as_deref()).is_some_and(|p| p.id == id)
    }

    /// Lettura del joypad scelto, con la batteria riletta una volta al secondo.
    fn read_selected(&mut self, life: u32, now: Instant) -> Option<PadReading> {
        let pad = reading(&self.pads, self.selected.as_deref())?;
        let battery = match self.battery {
            Some((id, at, b))
                if id == pad.id && now.saturating_duration_since(at) < BATTERY_PERIOD =>
            {
                b
            }
            _ => {
                let b = pad.battery();
                self.battery = Some((pad.id, now, b));
                b
            }
        };
        Some(PadReading {
            info: pad.info.clone(),
            axes: pad.axes(),
            buttons: pad.buttons(),
            battery,
            life,
        })
    }
}

impl PadInput for SdlPad {
    fn poll(&mut self) -> PadPoll {
        if !self.on_owner_thread() {
            return PadPoll {
                pads: Vec::new(),
                selected: None,
                disconnected: false,
                notice: Some(FOREIGN_THREAD.into()),
            };
        }
        let mut life = 0u32;
        let mut disconnected = false;
        let mut event = SDL_Event::default();
        // SAFETY: `event` è un SDL_Event scrivibile, in cui SDL copia l'evento.
        // SDL_PollEvent fa anche il pump, dal thread che ha avviato SDL.
        while unsafe { SDL_PollEvent(&mut event) } {
            match classify(&event) {
                Some(PadEvent::Added(id)) => self.added(id),
                Some(PadEvent::Removed(id)) => disconnected |= self.removed(id),
                // La mappa nuova vale già in questa poll: la prova al banco non si
                // confronta mai con una mappa che SDL non usa più.
                Some(PadEvent::Remapped(id)) => self.remapped(id),
                Some(PadEvent::Life(id)) if self.is_reading(id) => life = life.saturating_add(1),
                Some(PadEvent::Life(_)) | None => {}
            }
        }
        let selected = self.read_selected(life, Instant::now());
        let notice =
            (!self.notices.is_empty()).then(|| std::mem::take(&mut self.notices).join("; "));
        PadPoll {
            pads: self.pads.iter().map(|p| p.info.clone()).collect(),
            selected,
            disconnected,
            notice,
        }
    }

    fn select(&mut self, guid: Option<&str>) {
        // Non chiama SDL: vale da qualunque thread.
        self.selected = guid.map(str::to_ascii_lowercase);
    }

    fn rumble(&mut self, low: f32, high: f32, d: Duration) {
        // Fuori dal thread di SDL non si chiama SDL: lo segnala la poll.
        if !self.on_owner_thread() {
            return;
        }
        if let Some(pad) = reading(&self.pads, self.selected.as_deref()) {
            pad.rumble(low, high, d);
        }
    }
}

impl Drop for SdlPad {
    fn drop(&mut self) {
        if !self.on_owner_thread() {
            // Fuori dal thread di SDL non si chiude niente: i joypad restano aperti
            // e SDL resta avviato. SDL passa ad abbandonato, così un nuovo lettore
            // riceve un errore che chiede di riavviare, invece di usare SDL da un
            // altro thread.
            std::mem::forget(std::mem::take(&mut self.pads));
            SDL_STATE.store(SDL_ABANDONED, Ordering::Release);
            return;
        }
        // I joypad si chiudono prima di SDL_Quit.
        self.pads.clear();
        // SAFETY: questo è il thread che ha chiamato SDL_Init, e nessun joypad
        // resta aperto.
        unsafe { SDL_Quit() };
        SDL_STATE.store(SDL_FREE, Ordering::Release);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sdl3_sys::events::{
        SDL_GamepadAxisEvent, SDL_GamepadButtonEvent, SDL_GamepadDeviceEvent,
        SDL_GamepadSensorEvent, SDL_JoyAxisEvent, SDL_PushEvent,
    };
    use sdl3_sys::gamepad::{SDL_GamepadAxis, SDL_GamepadButton, SDL_SetGamepadMapping};
    use sdl3_sys::init::{SDL_InitFlags, SDL_WasInit, SDL_INIT_VIDEO};
    use sdl3_sys::joystick::{
        SDL_AttachVirtualJoystick, SDL_DetachVirtualJoystick, SDL_GetJoystickFromID,
        SDL_HasJoystick, SDL_Joystick, SDL_JoystickType, SDL_SendJoystickVirtualSensorData,
        SDL_SetJoystickVirtualAxis, SDL_SetJoystickVirtualButton, SDL_VirtualJoystickDesc,
        SDL_VirtualJoystickSensorDesc,
    };
    use sdl3_sys::stdinc::{
        SDL_GetEnvironment, SDL_SetEnvironmentVariable, SDL_UnsetEnvironmentVariable,
    };
    use std::sync::{Mutex, MutexGuard, PoisonError};

    fn device(t: SDL_EventType, id: u32) -> SDL_Event {
        let mut e = SDL_Event::default();
        e.gdevice = SDL_GamepadDeviceEvent {
            r#type: t,
            which: SDL_JoystickID(id),
            ..Default::default()
        };
        e
    }

    #[test]
    fn gamepad_events_are_classified() {
        assert!(matches!(
            classify(&device(SDL_EventType::GAMEPAD_ADDED, 3)),
            Some(PadEvent::Added(SDL_JoystickID(3)))
        ));
        assert!(matches!(
            classify(&device(SDL_EventType::GAMEPAD_REMOVED, 4)),
            Some(PadEvent::Removed(SDL_JoystickID(4)))
        ));

        let mut e = SDL_Event::default();
        e.gaxis = SDL_GamepadAxisEvent {
            r#type: SDL_EventType::GAMEPAD_AXIS_MOTION,
            which: SDL_JoystickID(5),
            ..Default::default()
        };
        assert!(matches!(
            classify(&e),
            Some(PadEvent::Life(SDL_JoystickID(5)))
        ));

        for t in [
            SDL_EventType::GAMEPAD_BUTTON_DOWN,
            SDL_EventType::GAMEPAD_BUTTON_UP,
        ] {
            let mut e = SDL_Event::default();
            e.gbutton = SDL_GamepadButtonEvent {
                r#type: t,
                which: SDL_JoystickID(6),
                ..Default::default()
            };
            assert!(matches!(
                classify(&e),
                Some(PadEvent::Life(SDL_JoystickID(6)))
            ));
        }

        let mut e = SDL_Event::default();
        e.gsensor = SDL_GamepadSensorEvent {
            r#type: SDL_EventType::GAMEPAD_SENSOR_UPDATE,
            which: SDL_JoystickID(7),
            ..Default::default()
        };
        assert!(matches!(
            classify(&e),
            Some(PadEvent::Life(SDL_JoystickID(7)))
        ));
    }

    #[test]
    fn remapped_event_is_classified() {
        assert!(matches!(
            classify(&device(SDL_EventType::GAMEPAD_REMAPPED, 10)),
            Some(PadEvent::Remapped(SDL_JoystickID(10)))
        ));
    }

    #[test]
    fn mapping_text_is_exact_or_empty() {
        // Byte non UTF-8: nessun testo, mai una mappa con caratteri sostituiti.
        assert_eq!(mapping_text(c"0300,pad \xff\xfe,a:b0,"), None);
        assert_eq!(mapping_text(c"").as_deref(), Some(""));
        // Un testo valido torna tale e quale, byte per byte, spazi e accenti compresi.
        let bytes = "0300abcd,Joypad «è» ,a:b0,b:b1, platform:Windows,\0".as_bytes();
        let valida = CStr::from_bytes_with_nul(bytes).expect("C valida");
        let text = mapping_text(valida).expect("testo UTF-8");
        assert_eq!(text.as_bytes(), &bytes[..bytes.len() - 1]);
    }

    #[test]
    fn a_missing_mapping_says_why() {
        assert_eq!(
            NoMapping::Missing("Out of memory".into()).notice("Pad X"),
            "SDL non dà la mappa di questo joypad: Out of memory (joypad «Pad X»)"
        );
        assert_eq!(
            NoMapping::NotText.notice("Pad X"),
            "La mappa di SDL per questo joypad non è testo valido (joypad «Pad X»)"
        );
    }

    #[test]
    fn other_events_do_not_count() {
        // Un joystick senza mappatura da gamepad dà solo eventi JOYSTICK_*: non è
        // elencato e i suoi assi non sono segnali di vita.
        let mut e = SDL_Event::default();
        e.jaxis = SDL_JoyAxisEvent {
            r#type: SDL_EventType::JOYSTICK_AXIS_MOTION,
            which: SDL_JoystickID(8),
            ..Default::default()
        };
        assert!(classify(&e).is_none());
        for t in [
            SDL_EventType::JOYSTICK_ADDED,
            SDL_EventType::GAMEPAD_TOUCHPAD_MOTION,
            SDL_EventType::GAMEPAD_UPDATE_COMPLETE,
            SDL_EventType::QUIT,
        ] {
            assert!(classify(&device(t, 9)).is_none(), "{}", t.0);
        }
    }

    // --- Test con SDL avviato: solo il driver virtuale, mai i joypad dell'utente.

    /// SDL è uno solo per processo: i test che lo avviano passano uno alla volta.
    static SDL_TESTS: Mutex<()> = Mutex::new(());

    fn sdl_alone() -> MutexGuard<'static, ()> {
        SDL_TESTS.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// I sottosistemi di SDL avviati in questo momento.
    fn running() -> SDL_InitFlags {
        // SAFETY: SDL_WasInit legge solo i contatori dei sottosistemi; i test la
        // chiamano dal thread che ha avviato SDL, uno alla volta (`sdl_alone`).
        unsafe { SDL_WasInit(SDL_InitFlags(0)) }
    }

    /// Subito dopo l'avvio, prima di ogni poll: SDL non vede nessun joystick.
    /// Un driver di Windows rimasto acceso fa fallire il test invece di aprire
    /// un joypad dell'utente.
    fn assert_no_devices() {
        // SAFETY: SDL è avviato; la funzione legge solo l'elenco dei joystick.
        let any = unsafe { SDL_HasJoystick() };
        assert!(!any, "SDL vede un joystick: un driver è rimasto acceso");
    }

    /// Avvia SDL con i soli joypad virtuali e controlla che non ne veda altri.
    fn open_virtual() -> SdlPad {
        let pad = SdlPad::open_test().expect("SDL parte con i suggerimenti dei test");
        assert_no_devices();
        pad
    }

    /// Il giroscopio dei joypad virtuali: statico, perché SDL ne riceve il puntatore.
    static GYRO: [SDL_VirtualJoystickSensorDesc; 1] = [SDL_VirtualJoystickSensorDesc {
        r#type: SDL_SensorType::GYRO,
        rate: 0.0,
    }];

    const PAD_A: &CStr = c"G-Controller prova A";
    const PAD_B: &CStr = c"G-Controller prova B";
    const TWIN: &CStr = c"G-Controller gemello";

    /// Collega un joypad virtuale: gamepad standard con sei assi, quindici
    /// pulsanti e giroscopio. Stessi nome e prodotto danno lo stesso GUID.
    fn attach(name: &'static CStr, product: u16) -> SDL_JoystickID {
        let desc = SDL_VirtualJoystickDesc {
            r#type: SDL_JoystickType::GAMEPAD.0 as u16,
            vendor_id: 0x1209,
            product_id: product,
            naxes: 6,
            nbuttons: 15,
            nsensors: 1,
            axis_mask: (1 << 6) - 1,
            button_mask: (1 << 15) - 1,
            name: name.as_ptr(),
            sensors: GYRO.as_ptr(),
            ..Default::default()
        };
        // SAFETY: `desc` è valido per la chiamata e punta a nome e sensori statici.
        let id = unsafe { SDL_AttachVirtualJoystick(&desc) };
        assert_ne!(id.0, 0, "joypad virtuale non creato: {}", sdl_error());
        id
    }

    /// Il joystick del joypad virtuale `id`, già aperto dal lettore.
    fn joystick(id: SDL_JoystickID) -> *mut SDL_Joystick {
        // SAFETY: SDL è avviato; dà NULL se nessuno ha aperto il joystick.
        let j = unsafe { SDL_GetJoystickFromID(id) };
        assert!(!j.is_null(), "il lettore non ha aperto il joypad {}", id.0);
        j
    }

    fn set_axis(id: SDL_JoystickID, axis: c_int, value: i16) {
        // SAFETY: `joystick` dà un joystick virtuale aperto e ancora collegato.
        let ok = unsafe { SDL_SetJoystickVirtualAxis(joystick(id), axis, value) };
        assert!(ok, "{}", sdl_error());
    }

    fn press(id: SDL_JoystickID, button: c_int) {
        // SAFETY: `joystick` dà un joystick virtuale aperto e ancora collegato.
        let ok = unsafe { SDL_SetJoystickVirtualButton(joystick(id), button, true) };
        assert!(ok, "{}", sdl_error());
    }

    fn gyro_sample(id: SDL_JoystickID) {
        let data = [0.1f32, 0.2, 0.3];
        // SAFETY: `joystick` dà un joystick virtuale aperto e ancora collegato;
        // `data` ha i tre valori dichiarati.
        let ok = unsafe {
            SDL_SendJoystickVirtualSensorData(
                joystick(id),
                SDL_SensorType::GYRO,
                0,
                data.as_ptr(),
                3,
            )
        };
        assert!(ok, "{}", sdl_error());
    }

    fn detach(id: SDL_JoystickID) {
        // SAFETY: SDL è avviato; `id` è un joystick virtuale collegato.
        let ok = unsafe { SDL_DetachVirtualJoystick(id) };
        assert!(ok, "{}", sdl_error());
    }

    /// La lettura del joypad scelto, che deve esserci.
    fn read(pad: &mut SdlPad) -> PadReading {
        pad.poll().selected.expect("il joypad scelto si legge")
    }

    #[test]
    fn sdl_starts_on_a_worker_thread_without_video() {
        let _sdl = sdl_alone();
        thread::spawn(|| {
            let mut pad = crate::test_factory()().expect("SDL deve partire su un thread di lavoro");
            assert_no_devices();
            assert_eq!((running() & SDL_INIT_GAMEPAD).0, SDL_INIT_GAMEPAD.0);
            assert_eq!((running() & SDL_INIT_VIDEO).0, 0, "SDL senza video");
            // Torna anche senza joypad collegati.
            let poll = pad.poll();
            assert!(!poll.disconnected);
            assert!(poll.selected.is_none(), "nessun joypad è stato scelto");
            drop(pad);
            assert_eq!(running().0, 0, "il drop chiude SDL");
        })
        .join()
        .expect("il thread di lavoro non deve fallire");
    }

    #[test]
    fn a_second_reader_is_refused_while_the_first_lives() {
        let _sdl = sdl_alone();
        let first = open_virtual();
        let err = SdlPad::open_test()
            .err()
            .expect("il secondo lettore va rifiutato");
        assert!(err.contains("già avviato"), "{err}");
        drop(first);
        let again = open_virtual();
        drop(again);
        assert_eq!(running().0, 0);
    }

    #[test]
    fn a_reader_moved_off_its_thread_leaves_sdl_alone() {
        let _sdl = sdl_alone();
        let pad = open_virtual();
        let pad = thread::spawn(move || {
            let mut pad = pad;
            let poll = pad.poll();
            let notice = poll.notice.expect("un avviso spiega la poll vuota");
            assert!(notice.contains("thread"), "{notice}");
            assert!(poll.pads.is_empty() && poll.selected.is_none());
            pad.rumble(1.0, 1.0, Duration::from_millis(1));
            pad
        })
        .join()
        .expect("il secondo thread non deve fallire");
        assert_ne!(running().0, 0, "SDL è ancora avviato");
        // Tornato sul suo thread, il drop chiude SDL come sempre.
        drop(pad);
        assert_eq!(running().0, 0);
    }

    #[test]
    fn a_reader_dropped_off_its_thread_asks_for_a_restart() {
        /// Pulizia del test, anche se fallisce: questo thread ha avviato SDL e
        /// lo chiude, poi lo libera per gli altri test.
        struct Cleanup;
        impl Drop for Cleanup {
            fn drop(&mut self) {
                // SAFETY: si chiama dal thread che ha avviato SDL; i joypad
                // abbandonati non si usano più.
                unsafe { SDL_Quit() };
                SDL_STATE.store(SDL_FREE, Ordering::Release);
            }
        }
        let _sdl = sdl_alone();
        let pad = open_virtual();
        let _cleanup = Cleanup;
        thread::spawn(move || drop(pad))
            .join()
            .expect("il drop su un altro thread non deve fallire");
        assert_ne!(running().0, 0, "fuori dal suo thread SDL non si chiude");
        let err = SdlPad::open_test()
            .err()
            .expect("SDL abbandonato va rifiutato");
        assert!(
            err.contains("chiuso fuori dal suo thread") && err.contains("riavvia G-Controller"),
            "{err}"
        );
        assert!(!err.contains("già avviato"), "{err}");
    }

    /// Una variabile nell'ambiente di SDL, tolta quando il valore cade.
    struct SdlEnv(&'static CStr);

    impl SdlEnv {
        fn set(name: &'static CStr, value: &CStr) -> SdlEnv {
            // SAFETY: SDL_GetEnvironment dà l'ambiente di SDL, valido per tutto
            // il processo; nome e valore sono stringhe C valide per la chiamata.
            let ok = unsafe {
                SDL_SetEnvironmentVariable(
                    SDL_GetEnvironment(),
                    name.as_ptr(),
                    value.as_ptr(),
                    true,
                )
            };
            assert!(ok, "{}", sdl_error());
            SdlEnv(name)
        }
    }

    impl Drop for SdlEnv {
        fn drop(&mut self) {
            // SAFETY: come in `set`.
            unsafe { SDL_UnsetEnvironmentVariable(SDL_GetEnvironment(), self.0.as_ptr()) };
        }
    }

    #[test]
    fn a_hint_forced_by_the_environment_passes_when_it_matches() {
        let _sdl = sdl_alone();
        let _env = SdlEnv::set(c"SDL_JOYSTICK_WGI", c"0");
        let pad = SdlPad::open_test().expect("la variabile vale già 0: va bene");
        assert_no_devices();
        drop(pad);
        assert_eq!(running().0, 0);
    }

    #[test]
    fn a_hint_forced_otherwise_by_the_environment_names_the_variable() {
        let _sdl = sdl_alone();
        let _env = SdlEnv::set(c"SDL_JOYSTICK_WGI", c"1");
        let err = SdlPad::open_test()
            .err()
            .expect("la variabile contraddice il suggerimento");
        assert!(
            err.contains("variabile d'ambiente SDL_JOYSTICK_WGI vale «1»")
                && err.contains("mettila a «0»"),
            "{err}"
        );
        assert_eq!(running().0, 0, "SDL non parte e torna libero");
        assert_eq!(SDL_STATE.load(Ordering::Acquire), SDL_FREE);
    }

    #[test]
    fn a_virtual_pad_is_listed_and_selected_by_its_lowercase_guid() {
        let _sdl = sdl_alone();
        let mut pad = open_virtual();
        let id = attach(PAD_A, 1);
        let poll = pad.poll();
        assert_eq!(poll.pads.len(), 1);
        let info = poll.pads[0].clone();
        assert_eq!(info.name, "G-Controller prova A");
        assert!(info.sensors, "il giroscopio virtuale si accende");
        assert_eq!(info.guid.len(), 32);
        assert!(
            info.guid
                .chars()
                .all(|c| c.is_ascii_digit() || ('a'..='f').contains(&c)),
            "{}",
            info.guid
        );
        // SAFETY: SDL è avviato e `id` è collegato.
        let sdl_guid = unsafe { SDL_GetGamepadGUIDForID(id) };
        let hex: String = sdl_guid.data.iter().map(|b| format!("{b:02x}")).collect();
        assert_eq!(info.guid, hex, "i sedici byte del GUID, in esadecimale");
        assert!(
            poll.selected.is_none(),
            "niente è scelto finché non sceglie l'interfaccia"
        );
        // Il GUID scelto vale anche scritto in maiuscolo.
        pad.select(Some(&info.guid.to_ascii_uppercase()));
        assert_eq!(read(&mut pad).info, info);
        drop(pad);
        assert_eq!(running().0, 0);
    }

    #[test]
    fn axes_buttons_and_life_follow_the_selected_pad() {
        let _sdl = sdl_alone();
        let mut pad = open_virtual();
        let id = attach(PAD_A, 1);
        pad.poll();
        pad.select(Some(&guid_of(id)));
        let quiet = read(&mut pad);
        assert_eq!(quiet.life, 0, "fermo, nessun segnale di vita");
        assert_eq!(quiet.buttons, 0);

        set_axis(id, SDL_GamepadAxis::LEFTX.0, i16::MAX);
        set_axis(id, SDL_GamepadAxis::LEFTY.0, i16::MIN);
        set_axis(id, SDL_GamepadAxis::LEFT_TRIGGER.0, i16::MAX);
        press(id, SDL_GamepadButton::SOUTH.0);
        let moved = read(&mut pad);
        assert_eq!(moved.axes[PadAxis::LeftX.index()], 1.0);
        assert_eq!(moved.axes[PadAxis::LeftY.index()], -1.0);
        assert_eq!(moved.axes[PadAxis::LeftTrigger.index()], 1.0);
        assert_eq!(moved.buttons, PadButton::South.bit());
        assert!(moved.life >= 4, "tre assi e un pulsante: {}", moved.life);

        gyro_sample(id);
        let felt = read(&mut pad);
        assert!(felt.life >= 1, "il giroscopio è un segnale di vita");
        assert_eq!(felt.axes, moved.axes);
        assert_eq!(read(&mut pad).life, 0, "di nuovo fermo");
    }

    #[test]
    fn life_counts_only_for_the_pad_being_read() {
        let _sdl = sdl_alone();
        let mut pad = open_virtual();
        let a = attach(PAD_A, 1);
        let b = attach(PAD_B, 2);
        let pads = pad.poll().pads;
        assert_eq!(pads.len(), 2);
        assert_ne!(
            pads[0].guid, pads[1].guid,
            "nomi e prodotti diversi, GUID diversi"
        );
        pad.select(Some(&guid_of(a)));
        pad.poll();
        set_axis(b, 0, i16::MAX);
        press(b, 0);
        gyro_sample(b);
        assert_eq!(read(&mut pad).life, 0, "i rapporti di B non sono vita di A");
        set_axis(a, 0, i16::MAX);
        gyro_sample(a);
        assert!(read(&mut pad).life >= 2);
    }

    #[test]
    fn detaching_the_selected_pad_reports_the_disconnect() {
        let _sdl = sdl_alone();
        let mut pad = open_virtual();
        let a = attach(PAD_A, 1);
        let b = attach(PAD_B, 2);
        pad.poll();
        pad.select(Some(&guid_of(a)));
        read(&mut pad);

        detach(b);
        let poll = pad.poll();
        assert!(
            !poll.disconnected,
            "togliere un altro joypad non scollega quello scelto"
        );
        assert_eq!(poll.pads.len(), 1);
        assert!(poll.selected.is_some());

        detach(a);
        let poll = pad.poll();
        assert!(poll.disconnected);
        assert!(poll.selected.is_none());
        assert!(poll.pads.is_empty());
        // Lo scollegamento si dice una volta: lo ricorda il lettore.
        assert!(!pad.poll().disconnected);
    }

    #[test]
    fn twins_share_a_guid_and_the_first_one_is_read() {
        let _sdl = sdl_alone();
        let mut pad = open_virtual();
        let first = attach(TWIN, 3);
        let second = attach(TWIN, 3);
        let poll = pad.poll();
        assert_eq!(poll.pads.len(), 2);
        assert_eq!(poll.pads[0].guid, poll.pads[1].guid);
        pad.select(Some(&poll.pads[0].guid));
        read(&mut pad);
        assert!(pad.is_reading(first) && !pad.is_reading(second));

        set_axis(second, 0, i16::MAX);
        assert_eq!(read(&mut pad).life, 0, "il gemello non letto non dà vita");
        set_axis(first, 0, i16::MAX);
        assert!(read(&mut pad).life >= 1);

        detach(first);
        let poll = pad.poll();
        assert!(poll.disconnected, "il joypad letto è andato via");
        assert!(poll.selected.is_some(), "si legge il gemello");
        assert!(pad.is_reading(second));
        set_axis(second, 1, i16::MIN);
        assert!(read(&mut pad).life >= 1, "ora la vita è del gemello");

        detach(second);
        let poll = pad.poll();
        assert!(poll.disconnected);
        assert!(poll.selected.is_none());
    }

    #[test]
    fn battery_is_reread_when_the_pad_being_read_changes() {
        /// Di quale joypad e quando è l'ultima batteria letta.
        fn cached(pad: &SdlPad) -> Option<(u32, Instant)> {
            pad.battery.map(|(id, at, _)| (id.0, at))
        }
        let _sdl = sdl_alone();
        let mut pad = open_virtual();
        let first = attach(TWIN, 3);
        let second = attach(TWIN, 3);
        let other = attach(PAD_B, 2);
        pad.poll();
        pad.select(Some(&guid_of(first)));

        // Tempo virtuale: istanti costruiti da una base.
        let t0 = Instant::now();
        pad.read_selected(0, t0);
        assert_eq!(cached(&pad), Some((first.0, t0)));
        pad.read_selected(0, t0 + Duration::from_millis(999));
        assert_eq!(
            cached(&pad),
            Some((first.0, t0)),
            "entro un secondo non si rilegge"
        );
        let t1 = t0 + BATTERY_PERIOD;
        pad.read_selected(0, t1);
        assert_eq!(cached(&pad), Some((first.0, t1)), "dopo un secondo sì");

        // Il joypad letto cambia con la stessa scelta: resta il gemello.
        detach(first);
        pad.poll();
        assert_eq!(cached(&pad).map(|(id, _)| id), Some(second.0));

        // Cambia la scelta.
        pad.select(Some(&guid_of(other)));
        pad.read_selected(0, t1);
        assert_eq!(cached(&pad), Some((other.0, t1)));
    }

    #[test]
    fn virtual_pad_has_its_mapping() {
        let _sdl = sdl_alone();
        let mut pad = open_virtual();
        let id = attach(PAD_A, 1);
        pad.select(Some(&guid_of(id)));
        let poll = pad.poll();
        assert!(poll.notice.is_none(), "{:?}", poll.notice);
        assert_eq!(poll.pads.len(), 1);
        // La mappa che SDL genera per il joypad virtuale (misurata con SDL 3.4.20):
        // GUID, nome del joystick, collegamenti, `platform:Windows,` in coda.
        let mapping = &poll.pads[0].sdl_mapping;
        let guid = guid_of(id);
        assert!(
            mapping.starts_with(&format!("{guid},G-Controller prova A,a:b0,b:b1,")),
            "{mapping}"
        );
        assert!(mapping.contains(",leftx:a0,lefty:a1,"), "{mapping}");
        assert!(mapping.ends_with(",platform:Windows,"), "{mapping}");
        let selected = poll.selected.expect("il joypad scelto si legge");
        assert_eq!(&selected.info.sdl_mapping, mapping);
    }

    /// Una mappa con A e B scambiati per il joypad `guid`, con il nome `name` (byte qualsiasi).
    fn swapped(guid: &str, name: &[u8]) -> CString {
        let mut text = format!("{guid},").into_bytes();
        text.extend_from_slice(name);
        text.extend_from_slice(
            b",a:b1,b:b0,x:b2,y:b3,back:b4,guide:b5,start:b6,\
              leftx:a0,lefty:a1,rightx:a2,righty:a3,lefttrigger:a4,righttrigger:a5,",
        );
        CString::new(text).expect("senza NUL")
    }

    /// Dà a SDL la mappa `m` per il joypad `id`: SDL la applica e manda REMAPPED.
    fn set_mapping(id: SDL_JoystickID, m: &CStr) {
        // SAFETY: SDL è avviato; `id` è collegato e `m` è una stringa C valida per la
        // chiamata, che SDL copia.
        let ok = unsafe { SDL_SetGamepadMapping(id, m.as_ptr()) };
        assert!(ok, "{}", sdl_error());
    }

    #[test]
    fn remapping_rereads_the_mapping() {
        let _sdl = sdl_alone();
        let mut pad = open_virtual();
        let id = attach(PAD_A, 1);
        let guid = guid_of(id);
        pad.select(Some(&guid));
        let before = read(&mut pad).info.sdl_mapping;
        assert!(!before.is_empty());

        set_mapping(id, &swapped(&guid, PAD_A.to_bytes()));

        let poll = pad.poll();
        assert!(poll.notice.is_none(), "{:?}", poll.notice);
        assert!(!poll.disconnected, "la mappa nuova non scollega il joypad");
        assert_eq!(poll.pads.len(), 1);
        let after = poll.pads[0].sdl_mapping.clone();
        assert_ne!(after, before, "la poll dopo REMAPPED rilegge la mappa");
        assert!(after.contains("a:b1,b:b0"), "{after}");
        let selected = poll.selected.expect("il joypad scelto si legge ancora");
        assert_eq!(selected.info.sdl_mapping, after);
        assert_eq!(selected.life, 0, "la mappa nuova non è un segnale di vita");
    }

    #[test]
    fn remapping_an_unselected_pad_rereads_its_entry() {
        let _sdl = sdl_alone();
        let mut pad = open_virtual();
        let a = attach(PAD_A, 1);
        let b = attach(PAD_B, 2);
        pad.select(Some(&guid_of(a)));
        let before = pad.poll();
        assert_eq!(before.pads.len(), 2);

        set_mapping(b, &swapped(&guid_of(b), PAD_B.to_bytes()));

        let after = pad.poll();
        assert!(!after.disconnected);
        assert!(after.notice.is_none(), "{:?}", after.notice);
        assert_eq!(after.pads[0], before.pads[0], "A non cambia");
        let mapping_b = &after.pads[1].sdl_mapping;
        assert_ne!(mapping_b, &before.pads[1].sdl_mapping);
        assert!(mapping_b.contains("a:b1,b:b0"), "{mapping_b}");
        let selected = after.selected.expect("A si legge ancora");
        assert_eq!(selected.info, before.pads[0]);
        assert_eq!(selected.life, 0, "la mappa di B non è vita di A");
    }

    #[test]
    fn a_mapping_that_is_not_text_is_empty_with_its_notice() {
        let _sdl = sdl_alone();
        let mut pad = open_virtual();
        let id = attach(PAD_A, 1);
        let guid = guid_of(id);
        pad.select(Some(&guid));
        read(&mut pad);

        // Come una voce di gamecontrollerdb.txt salvata in Windows-1252: «è» è il byte E8.
        set_mapping(id, &swapped(&guid, b"Joypad caff\xe8"));

        let poll = pad.poll();
        assert!(!poll.disconnected);
        assert_eq!(
            poll.pads[0].sdl_mapping, "",
            "mai una mappa con caratteri sostituiti"
        );
        let selected = poll.selected.expect("il joypad scelto si legge ancora");
        assert_eq!(selected.info.sdl_mapping, "");
        let notice = poll.notice.expect("la mappa vuota dice perché");
        assert_eq!(
            notice,
            "La mappa di SDL per questo joypad non è testo valido (joypad «G-Controller prova A»)"
        );
        assert!(pad.poll().notice.is_none(), "l'avviso si dà una volta");

        // Una mappa valida di nuovo: il testo torna, senza avvisi.
        set_mapping(id, &swapped(&guid, PAD_A.to_bytes()));
        let poll = pad.poll();
        assert!(poll.notice.is_none(), "{:?}", poll.notice);
        assert!(poll.pads[0].sdl_mapping.contains("a:b1,b:b0"));
    }

    #[test]
    fn only_the_given_mapping_file_is_loaded() {
        let _sdl = sdl_alone();
        // Il GUID del joypad virtuale A, che dipende solo da nome e prodotto.
        let guid = {
            let _pad = open_virtual();
            let id = attach(PAD_A, 1);
            let guid = guid_of(id);
            detach(id);
            guid
        };
        // Un file di mappe con A e B scambiati, nella cartella temporanea del test. Da un
        // file SDL prende solo le righe con la piattaforma.
        let db = crate::hints::TestDb::new();
        let file = db.dir().join("mappe-scambiate.txt");
        let mut line = swapped(&guid, PAD_A.to_bytes()).into_bytes();
        line.extend_from_slice(b"platform:Windows,\n");
        std::fs::write(&file, line).expect("file di mappe del test");
        let mut pad = SdlPad::open_with(&db.hints(), Some(file))
            .expect("SDL parte con i suggerimenti dei test");
        assert_no_devices();
        let id = attach(PAD_A, 1);
        pad.select(Some(&guid));
        let poll = pad.poll();
        assert!(poll.notice.is_none(), "{:?}", poll.notice);
        let mapping = &poll.pads[0].sdl_mapping;
        assert!(
            mapping.contains("a:b1,b:b0"),
            "la mappa del file: {mapping}"
        );
        detach(id);
        drop(pad);
        // Con le mappe vuote dei test torna quella che SDL genera.
        let mut pad = open_virtual();
        let id = attach(PAD_A, 1);
        pad.select(Some(&guid));
        let mapping = read(&mut pad).info.sdl_mapping;
        assert!(mapping.contains(",a:b0,b:b1,"), "{mapping}");
        detach(id);
    }

    #[test]
    fn remap_of_an_unopened_pad_is_ignored() {
        let _sdl = sdl_alone();
        let mut pad = open_virtual();
        let id = attach(PAD_A, 1);
        pad.select(Some(&guid_of(id)));
        let before = pad.poll();

        let mut e = device(SDL_EventType::GAMEPAD_REMAPPED, id.0.wrapping_add(1000));
        // SAFETY: SDL è avviato; `e` è un evento valido che SDL copia nella coda.
        let ok = unsafe { SDL_PushEvent(&mut e) };
        assert!(ok, "{}", sdl_error());

        let after = pad.poll();
        assert_eq!(after.pads, before.pads, "nessun joypad cambia");
        assert!(!after.disconnected);
        assert!(after.notice.is_none(), "{:?}", after.notice);
        let selected = after.selected.expect("il joypad scelto si legge ancora");
        assert_eq!(selected.info, before.pads[0]);
        assert_eq!(selected.life, 0, "l'evento non è un segnale di vita");
    }
}
