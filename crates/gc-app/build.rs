//! Incorpora nell'eseguibile Windows l'icona di G-Controller (Esplora risorse,
//! barra delle applicazioni, collegamenti), il nome che mostra Gestione
//! attività e la versione, che winresource prende da Cargo.toml. L'icona si
//! rifà con `assets/icon/gen_icons.py`.

const ICON: &str = "../../assets/icon/g-controller.ico";

fn main() {
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-changed={ICON}");
    #[cfg(windows)]
    if std::env::var("CARGO_CFG_TARGET_OS").as_deref() == Ok("windows") {
        winresource::WindowsResource::new()
            .set_icon(ICON)
            .set("ProductName", "G-Controller")
            .set("FileDescription", "G-Controller")
            .compile()
            .expect("risorse di Windows non compilate: serve rc.exe del Windows SDK");
    }
}
