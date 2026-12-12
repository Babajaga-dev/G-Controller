//! Joypad finto, per `--sim` e per i test: la stessa trait del joypad vero, comandata da
//! `FakePadHandle`. Non apre nessun dispositivo e non avvia SDL.
//!
//! Parte collegato e vivo (un segnale di vita per lettura), con la batteria all'80 % non
//! in carica. Ogni modifica vale dalla poll successiva.

use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::time::Duration;

use super::{
    PadAxis, PadBattery, PadBus, PadButton, PadFactory, PadInfo, PadInput, PadPoll, PadReading,
    PadStyle, AXES,
};

/// GUID del joypad finto.
pub const FAKE_GUID: &str = "00000000000000000000000000000001";
/// Nome del joypad finto.
pub const FAKE_NAME: &str = "Joypad finto (--sim)";
/// Mappa di SDL del joypad finto all'avvio, nella forma che `SDL_GetGamepadMapping` dà su
/// Windows: GUID, nome, collegamenti e `platform:Windows,` in coda.
pub const FAKE_MAPPING: &str = "00000000000000000000000000000001,Joypad finto (--sim),a:b0,b:b1,back:b4,leftx:a0,lefty:a1,rightx:a2,righty:a3,start:b6,platform:Windows,";

/// Quello che una lettura mostra.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Frame {
    axes: [f32; AXES],
    buttons: u32,
    battery: PadBattery,
}

struct FakeState {
    live: Frame,
    /// Stato congelato da `set_silent`.
    frozen: Option<Frame>,
    connected: bool,
    life_on_change_only: bool,
    twin: bool,
    /// GUID scelto dal lettore.
    selected: Option<String>,
    /// Scollegamento del joypad scelto, da riferire alla prossima poll.
    removed: bool,
    /// Ultimo stato dato al lettore, per il segnale di vita «solo ai cambi».
    last_given: Option<Frame>,
    rumbles: u32,
    /// Segnali di vita per lettura, quando il joypad ne dà.
    life_per_read: u32,
    /// Avviso dato a ogni poll, finché è impostato.
    notice: Option<String>,
    /// Mappa di SDL del joypad (e del gemello).
    mapping: String,
}

impl FakeState {
    fn reads_fake(&self) -> bool {
        self.selected
            .as_deref()
            .is_some_and(|g| g.eq_ignore_ascii_case(FAKE_GUID))
    }

    fn info(&self) -> PadInfo {
        PadInfo {
            guid: FAKE_GUID.into(),
            name: FAKE_NAME.into(),
            style: PadStyle::Xbox,
            bus: PadBus::Wireless,
            sensors: false,
            sdl_mapping: self.mapping.clone(),
        }
    }
}

/// Comandi del joypad finto, condivisi con la sorgente che il lettore usa.
#[derive(Clone)]
pub struct FakePadHandle {
    state: Arc<Mutex<FakeState>>,
}

impl FakePadHandle {
    fn lock(&self) -> MutexGuard<'_, FakeState> {
        self.state.lock().unwrap_or_else(PoisonError::into_inner)
    }

    pub fn set_axis(&self, a: PadAxis, v: f32) {
        self.lock().live.axes[a.index()] = v;
    }

    pub fn set_button(&self, b: PadButton, down: bool) {
        let mut s = self.lock();
        if down {
            s.live.buttons |= b.bit();
        } else {
            s.live.buttons &= !b.bit();
        }
    }

    /// Joypad muto che Windows crede ancora collegato: le letture ripetono lo stato di
    /// adesso, senza segnale di vita, finché non si spegne.
    pub fn set_silent(&self, on: bool) {
        let mut s = self.lock();
        if !on {
            s.frozen = None;
        } else if s.frozen.is_none() {
            s.frozen = Some(s.live);
        }
    }

    /// Collega o scollega il joypad (con il gemello, se c'è).
    pub fn set_connected(&self, on: bool) {
        let mut s = self.lock();
        if s.connected && !on && s.reads_fake() {
            s.removed = true;
        }
        s.connected = on;
    }

    pub fn set_battery(&self, b: PadBattery) {
        self.lock().live.battery = b;
    }

    /// Segnale di vita solo quando lo stato cambia, come XInput.
    pub fn set_life_on_change_only(&self, on: bool) {
        self.lock().life_on_change_only = on;
    }

    /// Un secondo joypad con lo stesso GUID.
    pub fn set_twin(&self, on: bool) {
        self.lock().twin = on;
    }

    /// Il joypad letto va via e uno con lo stesso GUID arriva, fra due poll: la prossima
    /// riferisce lo scollegamento e trova il joypad collegato.
    pub fn replug(&self) {
        let mut s = self.lock();
        if s.connected && s.reads_fake() {
            s.removed = true;
        }
    }

    /// Il joypad letto va via e il gemello resta (il gemello deve esserci).
    pub fn unplug_leaving_twin(&self) {
        let mut s = self.lock();
        if s.connected && s.twin && s.reads_fake() {
            s.twin = false;
            s.removed = true;
        }
    }

    /// Segnali di vita per lettura (1 all'avvio), come un joypad che manda più rapporti
    /// fra due poll.
    pub fn set_life_per_read(&self, n: u32) {
        self.lock().life_per_read = n;
    }

    /// Avviso della sorgente, dato a ogni poll finché è impostato.
    pub fn set_notice(&self, notice: Option<String>) {
        self.lock().notice = notice;
    }

    /// La mappa di SDL cambia, come con `SDL_EVENT_GAMEPAD_REMAPPED`: le poll dopo danno
    /// `m`, senza scollegamento e senza segnale di vita.
    pub fn set_mapping(&self, m: &str) {
        self.lock().mapping = m.to_string();
    }

    /// Vibrazioni arrivate al joypad.
    pub fn rumbles(&self) -> u32 {
        self.lock().rumbles
    }
}

/// La sorgente finta che il lettore usa.
struct FakePad {
    handle: FakePadHandle,
}

impl PadInput for FakePad {
    fn poll(&mut self) -> PadPoll {
        let mut s = self.handle.lock();
        let pads = match (s.connected, s.twin) {
            (false, _) => Vec::new(),
            (true, false) => vec![s.info()],
            (true, true) => vec![s.info(), s.info()],
        };
        let disconnected = std::mem::take(&mut s.removed);
        let selected = if s.connected && s.reads_fake() {
            let (frame, life) = match s.frozen {
                Some(f) => (f, 0),
                None => {
                    let changed = s.last_given != Some(s.live);
                    let life = if !s.life_on_change_only || changed {
                        s.life_per_read
                    } else {
                        0
                    };
                    (s.live, life)
                }
            };
            s.last_given = Some(frame);
            Some(PadReading {
                info: s.info(),
                axes: frame.axes,
                buttons: frame.buttons,
                battery: frame.battery,
                life,
            })
        } else {
            None
        };
        PadPoll {
            pads,
            selected,
            disconnected,
            notice: s.notice.clone(),
        }
    }

    fn select(&mut self, guid: Option<&str>) {
        let mut s = self.handle.lock();
        // Come `SdlPad`, che confronta lo scollegamento con il GUID scelto quando lo legge:
        // con un altro GUID non si riferisce più, con lo stesso sì.
        let same = match (s.selected.as_deref(), guid) {
            (Some(a), Some(b)) => a.eq_ignore_ascii_case(b),
            (None, None) => true,
            _ => false,
        };
        if !same {
            s.removed = false;
        }
        s.selected = guid.map(str::to_string);
        s.last_given = None;
    }

    fn rumble(&mut self, _low: f32, _high: f32, _d: Duration) {
        // Come il joypad vero: vibra solo il joypad letto.
        let mut s = self.handle.lock();
        if s.connected && s.reads_fake() {
            s.rumbles += 1;
        }
    }
}

/// La fabbrica del joypad finto e i suoi comandi.
pub fn fake_pad() -> (PadFactory, FakePadHandle) {
    let handle = FakePadHandle {
        state: Arc::new(Mutex::new(FakeState {
            live: Frame {
                axes: [0.0; AXES],
                buttons: 0,
                battery: PadBattery::Percent {
                    pct: 80,
                    charging: false,
                },
            },
            frozen: None,
            connected: true,
            life_on_change_only: false,
            twin: false,
            selected: None,
            removed: false,
            last_given: None,
            rumbles: 0,
            life_per_read: 1,
            notice: None,
            mapping: FAKE_MAPPING.into(),
        })),
    };
    let pad = FakePad {
        handle: handle.clone(),
    };
    let factory: PadFactory = Box::new(move || Ok(Box::new(pad) as Box<dyn PadInput>));
    (factory, handle)
}
