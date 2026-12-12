//! Lettura del joypad attraverso SDL3.
//!
//! È un involucro sottile sopra `sdl3-sys`. La libreria è la SDL3 3.4.20 di
//! `vendor/sdl3`, collegata da `build.rs`.

pub mod convert;
mod hints;
mod pad;

pub use hints::HINTS;
pub use pad::SdlPad;

use gc_core::pilot::{PadFactory, PadInput};
use sdl3_sys::version::{
    SDL_GetVersion, SDL_VERSIONNUM_MAJOR, SDL_VERSIONNUM_MICRO, SDL_VERSIONNUM_MINOR,
};

/// La fabbrica del lettore del joypad: crea `SdlPad`, e quindi avvia SDL, nel
/// thread che la chiama, cioè quello del lettore.
pub fn factory() -> PadFactory {
    Box::new(|| SdlPad::open().map(|pad| Box::new(pad) as Box<dyn PadInput>))
}

/// Solo per i test: come `factory`, ma con `SdlPad::open_test`, così SDL vede
/// solo i joypad virtuali e mai quelli dell'utente, e nessuna mappa dell'utente.
#[cfg(test)]
pub(crate) fn test_factory() -> PadFactory {
    Box::new(|| SdlPad::open_test().map(|pad| Box::new(pad) as Box<dyn PadInput>))
}

/// La versione di SDL3 che G-Controller porta con sé in `vendor/sdl3`:
/// (maggiore, minore, micro).
pub const EXPECTED_VERSION: (u32, u32, u32) = (3, 4, 20);

/// La versione della SDL3 caricata davvero, cioè quella di `SDL3.dll` trovata
/// all'avvio: (maggiore, minore, micro).
///
/// `SDL_GetVersion` si può chiamare in ogni momento, anche prima di `SDL_Init`,
/// e da qualunque thread.
pub fn linked_version() -> (u32, u32, u32) {
    let version = SDL_GetVersion();
    // SDL compone la versione come maggiore × 1 000 000 + minore × 1000 + micro:
    // le tre parti non sono mai negative.
    (
        SDL_VERSIONNUM_MAJOR(version) as u32,
        SDL_VERSIONNUM_MINOR(version) as u32,
        SDL_VERSIONNUM_MICRO(version) as u32,
    )
}

// La scelta di build.rs sulla copia di SDL3.dll, inclusa qui solo per provarla.
#[cfg(test)]
#[path = "../dll_copy.rs"]
mod dll_copy;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn linked_sdl_is_the_vendored_version() {
        assert_eq!(linked_version(), EXPECTED_VERSION);
    }
}

/// Il controllo dei letterali di testo dei sorgenti di gc-pad
/// (`gc_core::source_text`): i suggerimenti e i testi del joypad vanno
/// nell'interfaccia, e un a capo con rientro, un a capo vero o tre spazi di
/// fila sarebbero un buco nella frase.
#[cfg(test)]
mod source_text {
    use std::path::Path;

    use gc_core::source_text::{not_allowed, spaced_literals, Allowed};

    /// I letterali ammessi di gc-pad, ognuno con il suo perché e i suoi casi
    /// (`Allowed`).
    const ALLOWED: &[Allowed] = &[
        // L'esempio da riga di comando allinea le colonne della sua stampa nel
        // terminale: non va nell'interfaccia.
        ("examples/mapping.rs", "GUID:", 1),
        ("examples/mapping.rs", "Nome:", 1),
        ("examples/mapping.rs", "Motivo:", 2),
        ("examples/mapping.rs", "Riassunto:", 1),
    ];

    #[test]
    fn gc_pad_has_no_spaced_literals() {
        let root = Path::new(env!("CARGO_MANIFEST_DIR"));
        let hits = spaced_literals(root).expect("sorgenti");
        let wrong = not_allowed(&hits, ALLOWED);
        assert!(wrong.is_empty(), "{wrong:#?}");
    }
}
