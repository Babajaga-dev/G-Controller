//! Conversioni pure dai valori di SDL3 ai tipi del pilota.

use std::ffi::c_int;
use std::time::Duration;

use gc_core::pilot::{PadAxis, PadBattery, PadBus, PadButton, PadStyle};
use sdl3_sys::gamepad::{SDL_GamepadAxis, SDL_GamepadButton, SDL_GamepadType};
use sdl3_sys::joystick::SDL_JoystickConnectionState;
use sdl3_sys::power::SDL_PowerState;

/// Fondo scala degli assi di SDL: levette da −32768 a 32767, grilletti da 0 a 32767.
const AXIS_FULL: f32 = 32767.0;

/// Levetta di SDL (−32768..32767) in −1..1, con l'alto negativo come in SDL.
/// −32768 si ferma a −1: le due metà della corsa hanno lo stesso fondo scala.
pub fn axis(v: i16) -> f32 {
    (f32::from(v) / AXIS_FULL).max(-1.0)
}

/// Grilletto di SDL (0..32767) in 0..1; un valore negativo vale 0.
pub fn trigger(v: i16) -> f32 {
    (f32::from(v) / AXIS_FULL).max(0.0)
}

/// Batteria da `SDL_GetGamepadPowerInfo`: stato e percentuale (−1 se ignota).
///
/// Senza batteria (via cavo) è `NoBattery`. Con una batteria, la percentuale
/// vale solo fra 0 e 100: altrimenti, come con un errore o uno stato ignoto, la
/// batteria è `Unknown`. `charging` è vero solo mentre si carica: una batteria
/// carica e attaccata al cavo non lo è più.
pub fn battery(state: SDL_PowerState, percent: c_int) -> PadBattery {
    match state {
        SDL_PowerState::NO_BATTERY => PadBattery::NoBattery,
        SDL_PowerState::ON_BATTERY | SDL_PowerState::CHARGING | SDL_PowerState::CHARGED => {
            match u8::try_from(percent) {
                Ok(pct) if pct <= 100 => PadBattery::Percent {
                    pct,
                    charging: state == SDL_PowerState::CHARGING,
                },
                _ => PadBattery::Unknown,
            }
        }
        _ => PadBattery::Unknown,
    }
}

/// Aspetto del joypad: PlayStation per PS3, PS4 e PS5, Nintendo per Switch Pro e Joy-Con,
/// Xbox per tutti gli altri.
pub fn style(t: SDL_GamepadType) -> PadStyle {
    match t {
        SDL_GamepadType::PS3 | SDL_GamepadType::PS4 | SDL_GamepadType::PS5 => PadStyle::PlayStation,
        SDL_GamepadType::NINTENDO_SWITCH_PRO
        | SDL_GamepadType::NINTENDO_SWITCH_JOYCON_LEFT
        | SDL_GamepadType::NINTENDO_SWITCH_JOYCON_RIGHT
        | SDL_GamepadType::NINTENDO_SWITCH_JOYCON_PAIR => PadStyle::Nintendo,
        _ => PadStyle::Xbox,
    }
}

/// Collegamento del joypad: cavo, senza fili o ignoto.
pub fn bus(c: SDL_JoystickConnectionState) -> PadBus {
    match c {
        SDL_JoystickConnectionState::WIRED => PadBus::Wired,
        SDL_JoystickConnectionState::WIRELESS => PadBus::Wireless,
        _ => PadBus::Unknown,
    }
}

/// Pulsante di SDL di un `PadButton`. I grilletti come pulsanti sono virtuali
/// (li decide il lettore dagli assi) e non ne hanno uno: `None`.
pub fn button(b: PadButton) -> Option<SDL_GamepadButton> {
    Some(match b {
        PadButton::South => SDL_GamepadButton::SOUTH,
        PadButton::East => SDL_GamepadButton::EAST,
        PadButton::West => SDL_GamepadButton::WEST,
        PadButton::North => SDL_GamepadButton::NORTH,
        PadButton::Back => SDL_GamepadButton::BACK,
        PadButton::Guide => SDL_GamepadButton::GUIDE,
        PadButton::Start => SDL_GamepadButton::START,
        PadButton::LeftStick => SDL_GamepadButton::LEFT_STICK,
        PadButton::RightStick => SDL_GamepadButton::RIGHT_STICK,
        PadButton::LeftShoulder => SDL_GamepadButton::LEFT_SHOULDER,
        PadButton::RightShoulder => SDL_GamepadButton::RIGHT_SHOULDER,
        PadButton::DpadUp => SDL_GamepadButton::DPAD_UP,
        PadButton::DpadDown => SDL_GamepadButton::DPAD_DOWN,
        PadButton::DpadLeft => SDL_GamepadButton::DPAD_LEFT,
        PadButton::DpadRight => SDL_GamepadButton::DPAD_RIGHT,
        PadButton::Misc1 => SDL_GamepadButton::MISC1,
        PadButton::Touchpad => SDL_GamepadButton::TOUCHPAD,
        PadButton::LeftTrigger | PadButton::RightTrigger => return None,
    })
}

/// Asse di SDL di un `PadAxis`.
pub fn gamepad_axis(a: PadAxis) -> SDL_GamepadAxis {
    match a {
        PadAxis::LeftX => SDL_GamepadAxis::LEFTX,
        PadAxis::LeftY => SDL_GamepadAxis::LEFTY,
        PadAxis::RightX => SDL_GamepadAxis::RIGHTX,
        PadAxis::RightY => SDL_GamepadAxis::RIGHTY,
        PadAxis::LeftTrigger => SDL_GamepadAxis::LEFT_TRIGGER,
        PadAxis::RightTrigger => SDL_GamepadAxis::RIGHT_TRIGGER,
    }
}

/// Intensità della vibrazione, da 0..1 a 0..65535; fuori scala si ferma ai
/// limiti e un valore non numerico vale 0.
pub fn rumble_strength(x: f32) -> u16 {
    if x.is_nan() {
        return 0;
    }
    // Dopo il clamp il prodotto sta in 0..=65535: il cast non perde nulla.
    (x.clamp(0.0, 1.0) * f32::from(u16::MAX)).round() as u16
}

/// Durata della vibrazione in millisecondi, fermata a `u32::MAX`.
pub fn rumble_ms(d: Duration) -> u32 {
    u32::try_from(d.as_millis()).unwrap_or(u32::MAX)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn axis_and_trigger_conversion() {
        assert_eq!(axis(-32768), -1.0);
        assert_eq!(axis(32767), 1.0);
        assert_eq!(axis(0), 0.0);
        assert_eq!(trigger(-5), 0.0);
        assert_eq!(trigger(0), 0.0);
        assert_eq!(trigger(32767), 1.0);
    }

    #[test]
    fn battery_mapping() {
        use PadBattery::*;
        assert_eq!(battery(SDL_PowerState::NO_BATTERY, -1), NoBattery);
        assert_eq!(
            battery(SDL_PowerState::ON_BATTERY, 45),
            Percent {
                pct: 45,
                charging: false
            }
        );
        assert_eq!(
            battery(SDL_PowerState::CHARGING, 70),
            Percent {
                pct: 70,
                charging: true
            }
        );
        assert_eq!(battery(SDL_PowerState::ON_BATTERY, -1), Unknown);
        assert_eq!(battery(SDL_PowerState::CHARGING, -1), Unknown);
        assert_eq!(battery(SDL_PowerState::ERROR, 50), Unknown);
        assert_eq!(battery(SDL_PowerState::UNKNOWN, 50), Unknown);
        // Carica completa: attaccato al cavo ma non più in carica.
        assert_eq!(
            battery(SDL_PowerState::CHARGED, 100),
            Percent {
                pct: 100,
                charging: false
            }
        );
        // Una percentuale fuori da 0..=100 non è un dato vero.
        assert_eq!(battery(SDL_PowerState::ON_BATTERY, 101), Unknown);
    }

    #[test]
    fn style_and_bus_mapping() {
        for t in [
            SDL_GamepadType::PS3,
            SDL_GamepadType::PS4,
            SDL_GamepadType::PS5,
        ] {
            assert_eq!(style(t), PadStyle::PlayStation, "{}", t.0);
        }
        for t in [
            SDL_GamepadType::NINTENDO_SWITCH_PRO,
            SDL_GamepadType::NINTENDO_SWITCH_JOYCON_LEFT,
            SDL_GamepadType::NINTENDO_SWITCH_JOYCON_RIGHT,
            SDL_GamepadType::NINTENDO_SWITCH_JOYCON_PAIR,
        ] {
            assert_eq!(style(t), PadStyle::Nintendo, "{}", t.0);
        }
        for t in [
            SDL_GamepadType::XBOXONE,
            SDL_GamepadType::XBOX360,
            SDL_GamepadType::STANDARD,
            SDL_GamepadType::UNKNOWN,
        ] {
            assert_eq!(style(t), PadStyle::Xbox, "{}", t.0);
        }
        assert_eq!(bus(SDL_JoystickConnectionState::WIRELESS), PadBus::Wireless);
        assert_eq!(bus(SDL_JoystickConnectionState::WIRED), PadBus::Wired);
        assert_eq!(bus(SDL_JoystickConnectionState::UNKNOWN), PadBus::Unknown);
        assert_eq!(bus(SDL_JoystickConnectionState::INVALID), PadBus::Unknown);
    }

    #[test]
    fn buttons_map_to_sdl_and_the_virtual_triggers_do_not() {
        use PadButton::*;
        let attesi = [
            (South, SDL_GamepadButton::SOUTH),
            (East, SDL_GamepadButton::EAST),
            (West, SDL_GamepadButton::WEST),
            (North, SDL_GamepadButton::NORTH),
            (Back, SDL_GamepadButton::BACK),
            (Guide, SDL_GamepadButton::GUIDE),
            (Start, SDL_GamepadButton::START),
            (LeftStick, SDL_GamepadButton::LEFT_STICK),
            (RightStick, SDL_GamepadButton::RIGHT_STICK),
            (LeftShoulder, SDL_GamepadButton::LEFT_SHOULDER),
            (RightShoulder, SDL_GamepadButton::RIGHT_SHOULDER),
            (DpadUp, SDL_GamepadButton::DPAD_UP),
            (DpadDown, SDL_GamepadButton::DPAD_DOWN),
            (DpadLeft, SDL_GamepadButton::DPAD_LEFT),
            (DpadRight, SDL_GamepadButton::DPAD_RIGHT),
            (Misc1, SDL_GamepadButton::MISC1),
            (Touchpad, SDL_GamepadButton::TOUCHPAD),
        ];
        for (b, sdl) in attesi {
            assert_eq!(button(b).map(|s| s.0), Some(sdl.0), "{b:?}");
        }
        assert_eq!(button(LeftTrigger).map(|s| s.0), None);
        assert_eq!(button(RightTrigger).map(|s| s.0), None);
        // Ogni pulsante di PadButton è nella tabella o è uno dei due virtuali.
        assert_eq!(attesi.len() + 2, PadButton::ALL.len());
    }

    #[test]
    fn axes_follow_the_sdl_axes() {
        let attesi = [
            (PadAxis::LeftX, SDL_GamepadAxis::LEFTX),
            (PadAxis::LeftY, SDL_GamepadAxis::LEFTY),
            (PadAxis::RightX, SDL_GamepadAxis::RIGHTX),
            (PadAxis::RightY, SDL_GamepadAxis::RIGHTY),
            (PadAxis::LeftTrigger, SDL_GamepadAxis::LEFT_TRIGGER),
            (PadAxis::RightTrigger, SDL_GamepadAxis::RIGHT_TRIGGER),
        ];
        assert_eq!(attesi.len(), PadAxis::ALL.len());
        for (a, sdl) in attesi {
            assert_eq!(gamepad_axis(a).0, sdl.0, "{a:?}");
        }
    }

    #[test]
    fn rumble_strength_and_duration() {
        assert_eq!(rumble_strength(0.0), 0);
        assert_eq!(rumble_strength(1.0), u16::MAX);
        assert_eq!(rumble_strength(0.5), 32768);
        assert_eq!(rumble_strength(-1.0), 0);
        assert_eq!(rumble_strength(2.0), u16::MAX);
        assert_eq!(rumble_strength(f32::NAN), 0);
        assert_eq!(rumble_ms(Duration::from_millis(300)), 300);
        assert_eq!(rumble_ms(Duration::from_secs(u64::MAX)), u32::MAX);
    }
}
