//! Le mappe di SDL dei gamepad collegati, per la verifica della mappa SDL.
//!
//! `cargo run -p gc-pad --example mapping` avvia il lettore vero (`gc_pad::factory()`, con i
//! suggerimenti e le mappe dell'utente di G-Controller), lo legge per 5 s e scrive, per ogni
//! gamepad che SDL elenca, GUID, nome, collegamento, la mappa di SDL tale e quale e un suo
//! riassunto corto da confrontare a occhio fra un avvio e l'altro. Legge i joypad veri: lo
//! lancia solo l'utente.
//!
//! Attenzione: come G-Controller, il lettore accende i rapporti estesi dei joypad
//! (`SDL_HINT_JOYSTICK_ENHANCED_REPORTS`). Su un joypad PlayStation restano accesi finché il
//! joypad non si spegne e riaccende: fino ad allora altri programmi (o una console) lo
//! possono vedere diverso dal solito.

use std::process::ExitCode;
use std::thread;
use std::time::{Duration, Instant};

use gc_core::pilot::{PadBus, PadInfo};

/// Per quanto si leggono i joypad: SDL li elenca nelle prime poll.
const LISTEN: Duration = Duration::from_secs(5);
/// Pausa fra due poll.
const PAUSE: Duration = Duration::from_millis(50);

fn bus(b: PadBus) -> &'static str {
    match b {
        PadBus::Wired => "via cavo",
        PadBus::Wireless => "senza fili",
        PadBus::Unknown => "non noto",
    }
}

/// Riassunto della mappa: FNV-1a a 64 bit dei suoi byte, lo stesso algoritmo dell'impronta
/// della prova al banco (ma non la stessa impronta, che comprende anche la configurazione).
/// Due mappe che differiscono anche di un byte hanno quasi certamente riassunti diversi.
fn digest(text: &str) -> u64 {
    text.bytes().fold(0xcbf2_9ce4_8422_2325, |h, b| {
        (h ^ u64::from(b)).wrapping_mul(0x0000_0100_0000_01b3)
    })
}

fn main() -> ExitCode {
    let mut pad = match gc_pad::factory()() {
        Ok(pad) => pad,
        Err(e) => {
            eprintln!("Lettore del joypad non avviato: {e}");
            return ExitCode::FAILURE;
        }
    };
    println!("Lettura dei gamepad per {} s…", LISTEN.as_secs());
    let start = Instant::now();
    let mut pads: Vec<PadInfo> = Vec::new();
    let mut notices: Vec<String> = Vec::new();
    while start.elapsed() < LISTEN {
        let poll = pad.poll();
        if let Some(notice) = poll.notice {
            println!("Avviso: {notice}");
            notices.push(notice);
        }
        pads = poll.pads;
        thread::sleep(PAUSE);
    }
    if pads.is_empty() {
        println!("Nessun gamepad collegato.");
        return ExitCode::SUCCESS;
    }
    for (i, info) in pads.iter().enumerate() {
        println!();
        println!("Gamepad {}", i + 1);
        println!("  GUID:          {}", info.guid);
        println!("  Nome:          {}", info.name);
        println!("  Collegamento:  {}", bus(info.bus));
        if info.sdl_mapping.is_empty() {
            println!("  Mappa di SDL:  vuota, la prova al banco non vale");
            // Il lettore dice il motivo negli avvisi, con il nome del joypad.
            let tag = format!("«{}»", info.name);
            let why: Vec<&String> = notices.iter().filter(|n| n.contains(&tag)).collect();
            if why.is_empty() {
                println!("  Motivo:        nessun avviso del lettore per questo joypad");
            }
            for n in why {
                println!("  Motivo:        {n}");
            }
        } else {
            println!(
                "  Riassunto:     {:016x} ({} byte)",
                digest(&info.sdl_mapping),
                info.sdl_mapping.len()
            );
            println!("  Mappa di SDL:");
            println!("{}", info.sdl_mapping);
        }
    }
    ExitCode::SUCCESS
}
