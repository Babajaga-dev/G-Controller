//! G-Controller: ground station per la FC_RPi3.

// Nella versione installata nessuna console nera accanto alla finestra; gli errori di
// avvio e i panic si mostrano in una finestra di messaggio (`show_error`). La build di
// debug tiene la console per i messaggi di chi sviluppa.
#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

mod app;
mod banner;
mod calib_ui;
mod chrome;
mod config_ui;
mod conn;
#[cfg(windows)]
mod dpapi;
mod drone;
mod fields;
mod fmt;
mod instance;
mod keystore;
mod lanes;
mod pad_idle;
mod pages;
mod quad;
mod rail;
mod scene3d;
mod shell;
mod simlog;
mod sphere;
mod table;
#[cfg(test)]
mod testkit;
mod theme;
mod tiles;
mod video;
mod widgets;

use eframe::egui;

/// Il nome con cui eframe salva i dati dell'utente (`%APPDATA%\G-Controller\data`):
/// lì sta anche il file della chiave ArcGIS (`keystore`).
pub const APP_ID: &str = "G-Controller";

/// Il titolo della finestra, con la versione: lo cerca anche una seconda istanza
/// per portare in primo piano la prima (`instance::show_existing`).
const TITLE: &str = concat!("G-Controller ", env!("CARGO_PKG_VERSION"));

/// L'icona della finestra (barra del titolo, Alt+Tab, pulsante della finestra
/// aperta sulla barra delle applicazioni). eframe la riduce alle misure del
/// sistema (16-48 px fino al 150 %, 32-64 px al 200 %): da quella da 64 px, che
/// ha i tratti grossi, resta nitida; da quella da 256 px la scala di rollio
/// diventerebbe una sbavatura. Il prezzo: oltre il 200 % eframe la ingrandisce e
/// perde un po' di nitidezza. Esplora risorse, i collegamenti e l'app aggiunta
/// alla barra delle applicazioni usano invece l'ICO a più misure che `build.rs`
/// mette nell'eseguibile.
const ICON_PNG: &[u8] = include_bytes!("../../../assets/icon/g-controller-64.png");

/// Le opzioni della riga di comando.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Options {
    /// `--sim`: il veicolo finto e il joypad finto comandato dalla pagina; nessun esito
    /// della prova al banco si scrive su disco.
    pub sim: bool,
    /// `--sdl`, con `--sim`: il joypad vero (SDL) con il veicolo finto.
    pub sdl: bool,
}

/// Legge le opzioni dagli argomenti, senza il nome del programma. Gli altri argomenti
/// non contano.
pub fn parse_args(args: impl Iterator<Item = String>) -> Options {
    let mut o = Options::default();
    for a in args {
        match a.as_str() {
            "--sim" => o.sim = true,
            "--sdl" => o.sdl = true,
            _ => {}
        }
    }
    o
}

/// Il testo della finestra di errore quando l'applicazione non parte.
fn startup_error(error: &eframe::Error) -> String {
    format!(
        "G-Controller non è riuscito ad avviarsi.\n\n{error}\n\nSe l'errore parla della \
         scheda video, aggiornane il driver e riprova."
    )
}

/// Mostra un errore in una finestra di messaggio di sistema: senza console è l'unico
/// modo perché chi usa l'applicazione lo veda.
fn show_error(text: &str) {
    show_message(rfd::MessageLevel::Error, text);
}

fn show_message(level: rfd::MessageLevel, text: &str) {
    rfd::MessageDialog::new()
        .set_level(level)
        .set_title("G-Controller")
        .set_description(text)
        .set_buttons(rfd::MessageButtons::Ok)
        .show();
}

/// Il testo della finestra di un panic.
fn panic_text(info: &str) -> String {
    format!(
        "G-Controller ha avuto un errore interno e si chiude: con una parte ferma i dati \
         sullo schermo non sarebbero più aggiornati. Riaprilo per ricollegarti.\n\n{info}"
    )
}

/// Un panic (un errore di programma) su qualunque thread si mostra in una finestra
/// di messaggio (nella versione installata) e poi chiude l'applicazione: una
/// finestra che resta aperta con il collegamento fermo mostrerebbe dati vecchi come
/// se fossero attuali.
fn show_panics() {
    let default = std::panic::take_hook();
    std::panic::set_hook(Box::new(move |info| {
        default(info);
        // Nella build di debug il messaggio sta già nella console.
        if cfg!(not(debug_assertions)) {
            show_error(&panic_text(&info.to_string()));
        }
        std::process::exit(101);
    }));
}

/// Avvia con `run`; un errore lo passa a `show` prima di restituirlo.
fn run_and_report(run: impl FnOnce() -> eframe::Result, show: impl FnOnce(&str)) -> eframe::Result {
    let result = run();
    if let Err(error) = &result {
        show(&startup_error(error));
    }
    result
}

/// Le opzioni della finestra: titolo, misure e icona; disegnatore wgpu su DirectX 12
/// (`wgpu_options`), antialiasing e profondità di fabbrica (un campione, nessuna
/// profondità), quelle che la copertura della vista 3D si aspetta (`scene3d`).
fn native_options() -> eframe::NativeOptions {
    let mut viewport = egui::ViewportBuilder::default()
        .with_title(TITLE)
        .with_inner_size(app::START_SIZE)
        .with_min_inner_size(app::MIN_SIZE);
    // L'icona incorporata è provata dai test; se non si leggesse, meglio partire
    // con l'icona di sistema che non partire.
    if let Ok(icon) = eframe::icon_data::from_png_bytes(ICON_PNG) {
        viewport = viewport.with_icon(icon);
    }
    eframe::NativeOptions {
        viewport,
        wgpu_options: wgpu_options(),
        ..Default::default()
    }
}

/// Le interfacce grafiche fra cui wgpu sceglie: su Windows solo DirectX 12. Con quelle di
/// fabbrica di egui (Vulkan, DirectX 12 e OpenGL nella stessa istanza) wgpu sceglie Vulkan,
/// e con DirectX 12 accanto la finestra mostra ogni tanto un quadro vuoto, solo il fondo:
/// il lampo di tutta la pagina della 0.4.6, decine al minuto con la scheda collegata e il
/// video (misurato il 10/12 su Intel Arc; nessun lampo con DirectX 12 da solo). DirectX 12
/// c'è su ogni Windows 10 e 11 ed è quello su cui si prova la vista 3D (WARP).
/// `WGPU_BACKEND` la cambia ancora, per una prova.
fn wgpu_options() -> eframe::egui_wgpu::WgpuConfiguration {
    use eframe::egui_wgpu::{WgpuConfiguration, WgpuSetup, WgpuSetupCreateNew};
    use eframe::wgpu::Backends;
    let mut setup = WgpuSetupCreateNew::without_display_handle();
    if cfg!(windows) {
        setup.instance_descriptor.backends = Backends::from_env().unwrap_or(Backends::DX12);
    }
    WgpuConfiguration {
        wgpu_setup: WgpuSetup::CreateNew(setup),
        ..Default::default()
    }
}

fn main() -> eframe::Result {
    show_panics();
    let opts = parse_args(std::env::args().skip(1));
    // Una sola istanza (`instance`), tenuta fino alla fine di `main`; `--sim` non la
    // chiede, così una prova si apre accanto all'istanza in uso.
    let _instance = if opts.sim {
        None
    } else {
        match instance::claim(instance::MUTEX) {
            Some(i) => Some(i),
            None => {
                if !instance::show_existing(TITLE) {
                    show_message(rfd::MessageLevel::Info, instance::ALREADY_OPEN);
                }
                return Ok(());
            }
        }
    };
    let options = native_options();
    run_and_report(
        || {
            eframe::run_native(
                APP_ID,
                options,
                Box::new(move |cc| Ok(Box::new(app::GcApp::new(cc, opts)))),
            )
        },
        show_error,
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_args_flags() {
        let args = |list: &[&str]| parse_args(list.iter().map(|a| a.to_string()));
        assert_eq!(
            args(&[]),
            Options {
                sim: false,
                sdl: false
            }
        );
        assert_eq!(
            args(&["--sim"]),
            Options {
                sim: true,
                sdl: false
            }
        );
        assert_eq!(
            args(&["--sim", "--sdl"]),
            Options {
                sim: true,
                sdl: true
            }
        );
        assert_eq!(args(&["--altro"]), Options::default());
    }

    /// Su Windows wgpu sceglie solo fra le schede di DirectX 12: mai Vulkan con DirectX 12
    /// accanto, che fa i lampi di tutta la pagina.
    #[cfg(windows)]
    #[test]
    fn the_window_is_drawn_with_directx_12_alone() {
        let eframe::egui_wgpu::WgpuSetup::CreateNew(setup) =
            native_options().wgpu_options.wgpu_setup
        else {
            panic!("la configurazione di wgpu deve crearne una nuova");
        };
        let expected = eframe::wgpu::Backends::from_env().unwrap_or(eframe::wgpu::Backends::DX12);
        assert_eq!(setup.instance_descriptor.backends, expected);
    }

    #[test]
    fn window_icon_is_the_64_px_png() {
        let icon = eframe::icon_data::from_png_bytes(super::ICON_PNG).unwrap();
        assert_eq!((icon.width, icon.height), (64, 64));
        assert_eq!(icon.rgba.len(), 64 * 64 * 4);
    }

    #[test]
    fn the_panic_text_says_the_app_closes() {
        let text = panic_text("thread 'gc-link' panicked");
        assert!(text.contains("si chiude"), "{text}");
        assert!(text.ends_with("thread 'gc-link' panicked"), "{text}");
        assert!(!text.contains("  "), "{text}");
    }

    #[test]
    fn a_startup_error_is_shown_and_returned() {
        let mut shown = None;
        let result = run_and_report(
            || Err(eframe::Error::AppCreation("nessuna scheda video".into())),
            |text| shown = Some(text.to_string()),
        );
        assert!(result.is_err());
        let shown = shown.expect("errore mostrato");
        assert!(shown.contains("non è riuscito ad avviarsi"), "{shown}");
        assert!(shown.contains("nessuna scheda video"), "{shown}");
        // Senza errore non si mostra niente.
        let mut called = false;
        assert!(run_and_report(|| Ok(()), |_| called = true).is_ok());
        assert!(!called);
    }
}

/// Il controllo dei letterali di testo dei sorgenti di gc-app
/// (`gc_core::source_text`): nessun a capo con rientro senza `\` e nessun
/// trio di spazi, che egui disegnerebbe come un buco nella frase.
#[cfg(test)]
mod source_text {
    use std::path::Path;

    use gc_core::source_text::{not_allowed, spaced_literals, Allowed};

    /// I letterali ammessi di gc-app, ognuno con il suo perché e i suoi casi
    /// (`Allowed`).
    const ALLOWED: &[Allowed] = &[
        // Le tre celle dell'inclinazione con il valore mancante: «—»
        // allineato a destra nella sua larghezza fissa, come lo scrive
        // `tilt_cells`. Un quarto letterale con «rollio» e gli spazi fallisce.
        ("src/pages/accelerometri/level/tests.rs", "rollio", 3),
    ];

    #[test]
    fn gc_app_has_no_spaced_literals() {
        let root = Path::new(env!("CARGO_MANIFEST_DIR"));
        let hits = spaced_literals(root).expect("sorgenti");
        let wrong = not_allowed(&hits, ALLOWED);
        assert!(wrong.is_empty(), "{wrong:#?}");
    }
}
