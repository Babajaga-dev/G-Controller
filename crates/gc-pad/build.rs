//! Collega gc-pad alla SDL3 3.4.20 di `vendor/sdl3` (Windows x64, MSVC).
//!
//! - Il linker cerca `SDL3.lib`, che sdl3-sys chiede, nella cartella di vendor.
//! - `SDL3.dll` va accanto agli eseguibili che cargo produce, che la caricano
//!   all'avvio: la cartella del profilo (`cargo run`), la sua `deps` (`cargo
//!   test` e i bench) e la sua `examples` (`cargo run --example`). L'MSI la
//!   installa invece accanto a `gc-app.exe`.

use std::env;
use std::fs;
use std::path::PathBuf;

mod dll_copy;

fn main() {
    // I binari di vendor/sdl3 valgono solo per questo bersaglio: con un altro il
    // collegamento fallirebbe più avanti, con un errore meno chiaro.
    let target = env::var("TARGET").expect("cargo dà sempre TARGET");
    assert!(
        target == "x86_64-pc-windows-msvc",
        "vendor/sdl3 ha SDL3 solo per x86_64-pc-windows-msvc, non per {target}"
    );

    let manifest = PathBuf::from(
        env::var_os("CARGO_MANIFEST_DIR").expect("cargo dà sempre CARGO_MANIFEST_DIR"),
    );
    // crates/gc-pad → G-Controller/vendor/sdl3
    let vendor = manifest
        .ancestors()
        .nth(2)
        .expect("gc-pad sta in G-Controller/crates/")
        .join("vendor")
        .join("sdl3");
    let dll = vendor.join("SDL3.dll");
    let lib = vendor.join("SDL3.lib");

    println!("cargo:rustc-link-search=native={}", vendor.display());
    println!("cargo:rerun-if-changed={}", dll.display());
    println!("cargo:rerun-if-changed={}", lib.display());

    // OUT_DIR è <profilo>/build/gc-pad-<impronta>/out (o, con le versioni più nuove
    // di cargo, <profilo>/build/gc-pad/<impronta>/out): il profilo è la cartella che
    // contiene `build`.
    let out = PathBuf::from(env::var_os("OUT_DIR").expect("cargo dà sempre OUT_DIR"));
    let profile = out
        .ancestors()
        .find(|d| d.file_name().is_some_and(|n| n == "build"))
        .and_then(|d| d.parent())
        .expect("OUT_DIR sta sotto <profilo>/build");
    for dir in [
        profile.to_path_buf(),
        profile.join("deps"),
        profile.join("examples"),
    ] {
        // In una costruzione da zero `deps` ed `examples` possono non esserci ancora.
        fs::create_dir_all(&dir)
            .unwrap_or_else(|e| panic!("{} non creata: {e}", dir.display()));
        let dest = dir.join("SDL3.dll");
        let identical = dll_copy::same_bytes(&dll, &dest).unwrap_or_else(|e| {
            panic!(
                "{} non confrontata con {}: {e}",
                dll.display(),
                dest.display()
            )
        });
        // Una copia uguale resta com'è: un gc-app.exe o un test in esecuzione può
        // tenerla caricata, e Windows non la lascerebbe sovrascrivere.
        if !identical {
            fs::copy(&dll, &dest).unwrap_or_else(|e| {
                panic!(
                    "{} non copiata in {}: {e}. La tiene caricata un programma in esecuzione?",
                    dll.display(),
                    dest.display()
                )
            });
        }
        // Se la copia sparisce (cancellata a mano), cargo rifà questo passo.
        println!("cargo:rerun-if-changed={}", dest.display());
    }
}
