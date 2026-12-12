//! Una sola istanza di G-Controller per sessione di Windows: due finestre
//! collegate alla stessa scheda le manderebbero comandi tutte e due (il joypad
//! al posto della radio, le calibrazioni). La seconda non parte e porta in primo
//! piano la finestra che c'è. Con `--sim` (il veicolo finto, il modo delle prove)
//! il controllo non si fa, così una prova si apre accanto all'istanza in uso
//! (`main`).
//!
//! L'istanza la tiene un mutex con nome: il sistema lo libera quando il processo
//! finisce, anche dopo un panic o una chiusura forzata, quindi non resta mai un
//! blocco vecchio da togliere a mano.

/// Il nome del mutex: `Local\` è la sessione di Windows dell'utente.
pub const MUTEX: &str = "Local\\G-Controller-istanza";

/// Il messaggio quando un'altra istanza c'è ma la sua finestra non si trova
/// (per esempio un'altra versione, con un altro titolo).
pub const ALREADY_OPEN: &str = "G-Controller è già aperto.";

/// L'istanza presa: finché vive, un altro G-Controller non parte.
pub struct Instance {
    #[cfg(windows)]
    handle: windows_sys::Win32::Foundation::HANDLE,
}

/// Prende l'istanza `name`; `None` se un altro processo (o questo) la tiene già.
/// Se il sistema non crea il mutex G-Controller parte lo stesso: meglio due
/// istanze possibili che nessuna.
#[cfg(windows)]
pub fn claim(name: &str) -> Option<Instance> {
    use windows_sys::Win32::Foundation::{CloseHandle, GetLastError, ERROR_ALREADY_EXISTS};
    use windows_sys::Win32::System::Threading::CreateMutexW;
    let name = wide(name);
    // SAFETY: `name` è una stringa larga terminata da zero che vive fino alla fine
    // della chiamata; nessun attributo di sicurezza, il mutex non è posseduto.
    let handle = unsafe { CreateMutexW(std::ptr::null(), 0, name.as_ptr()) };
    // SAFETY: legge l'errore del filo, subito dopo la chiamata che lo imposta.
    let already = unsafe { GetLastError() } == ERROR_ALREADY_EXISTS;
    if already {
        // SAFETY: con ERROR_ALREADY_EXISTS il sistema dà comunque una maniglia
        // valida, che qui non serve.
        unsafe { CloseHandle(handle) };
        return None;
    }
    Some(Instance { handle })
}

#[cfg(not(windows))]
pub fn claim(_name: &str) -> Option<Instance> {
    Some(Instance {})
}

#[cfg(windows)]
impl Drop for Instance {
    fn drop(&mut self) {
        if !self.handle.is_null() {
            // SAFETY: la maniglia è quella di `claim`, chiusa una volta sola qui.
            unsafe { windows_sys::Win32::Foundation::CloseHandle(self.handle) };
        }
    }
}

/// Porta in primo piano la finestra con il titolo `title`, rimettendola a misura
/// se è ridotta a icona; `false` se non c'è.
#[cfg(windows)]
pub fn show_existing(title: &str) -> bool {
    use windows_sys::Win32::UI::WindowsAndMessaging::{
        FindWindowW, IsIconic, SetForegroundWindow, ShowWindow, SW_RESTORE,
    };
    let title = wide(title);
    // SAFETY: `title` è terminata da zero e vive fino alla fine della chiamata;
    // nessuna classe di finestra richiesta.
    let window = unsafe { FindWindowW(std::ptr::null(), title.as_ptr()) };
    if window.is_null() {
        return false;
    }
    // SAFETY: `window` è una finestra trovata adesso; se si chiude nel frattempo le
    // chiamate falliscono senza effetti.
    unsafe {
        if IsIconic(window) != 0 {
            ShowWindow(window, SW_RESTORE);
        }
        SetForegroundWindow(window);
    }
    true
}

#[cfg(not(windows))]
pub fn show_existing(_title: &str) -> bool {
    false
}

/// `s` come stringa larga terminata da zero, per le funzioni di Windows.
#[cfg(windows)]
fn wide(s: &str) -> Vec<u16> {
    s.encode_utf16().chain(std::iter::once(0)).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Un nome solo di questa prova: l'istanza vera di chi usa il PC non conta.
    fn test_name(what: &str) -> String {
        format!("Local\\G-Controller-prova-{what}-{}", std::process::id())
    }

    #[cfg(windows)]
    #[test]
    fn the_second_claim_is_refused_until_the_first_ends() {
        let name = test_name("seconda");
        let first = claim(&name).expect("la prima istanza parte");
        assert!(claim(&name).is_none(), "la seconda non parte");
        drop(first);
        assert!(claim(&name).is_some(), "chiusa la prima, si riparte");
    }

    #[cfg(windows)]
    #[test]
    fn a_missing_window_is_not_shown() {
        assert!(!show_existing(&test_name("nessuna-finestra")));
    }

    #[test]
    fn the_message_has_no_double_spaces() {
        assert!(!ALREADY_OPEN.contains("  "));
        assert!(MUTEX.starts_with("Local\\"));
    }
}
