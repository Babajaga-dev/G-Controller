//! La DPAPI di Windows (`CryptProtectData` / `CryptUnprotectData`): cifra dei byte
//! per l'utente di Windows collegato, così che solo lui, su questo PC, li possa
//! rileggere. Con `tiles/winhttp.rs` è uno dei due posti di gc-app con `unsafe`:
//! fuori da qui ci sono solo `protect` e `unprotect`, sicure.

use std::{io, ptr, slice};

use windows_sys::Win32::Foundation::LocalFree;
use windows_sys::Win32::Security::Cryptography::{
    CryptProtectData, CryptUnprotectData, CRYPTPROTECT_UI_FORBIDDEN, CRYPT_INTEGER_BLOB,
};

/// L'entropia aggiunta di G-Controller: un altro programma dello stesso utente che
/// chiama `CryptUnprotectData` sul file senza saperla non lo decifra. Fa parte del
/// formato del file: cambiarla, anche solo per un refuso, rende illeggibili tutte le
/// chiavi salvate. Non si cambia mai senza alzare la versione dell'intestazione
/// (`MAGIC`, «… DPAPI 1», in `keystore.rs`).
const ENTROPY: &[u8] = b"G-Controller: chiave ArcGIS Location Platform";

/// Il blob di DPAPI che descrive `data` (la DPAPI lo legge e basta).
fn blob(data: &[u8]) -> io::Result<CRYPT_INTEGER_BLOB> {
    let len = u32::try_from(data.len())
        .map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, "dati troppo grandi"))?;
    Ok(CRYPT_INTEGER_BLOB {
        cbData: len,
        pbData: data.as_ptr().cast_mut(),
    })
}

/// Il buffer che la DPAPI restituisce, allocato da lei con `LocalAlloc`: si libera
/// sempre con `LocalFree`, anche se la copia non si fa. Con `wipe` si azzera prima di
/// liberarlo (il testo in chiaro non resta nella memoria liberata).
struct Returned {
    blob: CRYPT_INTEGER_BLOB,
    wipe: bool,
}

impl Returned {
    fn empty(wipe: bool) -> Returned {
        Returned {
            blob: CRYPT_INTEGER_BLOB {
                cbData: 0,
                pbData: ptr::null_mut(),
            },
            wipe,
        }
    }

    fn to_vec(&self) -> Vec<u8> {
        if self.blob.pbData.is_null() {
            return Vec::new();
        }
        // SAFETY: dopo una chiamata riuscita la DPAPI mette in `pbData` un buffer suo
        // di `cbData` byte, valido finché non lo si libera in `drop`.
        unsafe { slice::from_raw_parts(self.blob.pbData, self.blob.cbData as usize) }.to_vec()
    }
}

impl Drop for Returned {
    fn drop(&mut self) {
        if self.blob.pbData.is_null() {
            return;
        }
        if self.wipe {
            // SAFETY: lo stesso buffer di `to_vec`, ancora valido e scrivibile: la
            // DPAPI lo dà al chiamante, che lo libera.
            unsafe { ptr::write_bytes(self.blob.pbData, 0, self.blob.cbData as usize) };
        }
        // SAFETY: il buffer viene da `LocalAlloc` dentro la DPAPI e si libera una
        // volta sola, qui; dopo non lo usa più nessuno.
        unsafe { LocalFree(self.blob.pbData.cast()) };
    }
}

/// Cifra `plain` per l'utente di Windows collegato.
pub fn protect(plain: &[u8]) -> io::Result<Vec<u8>> {
    let input = blob(plain)?;
    let entropy = blob(ENTROPY)?;
    let mut out = Returned::empty(false);
    // SAFETY: `input` ed `entropy` puntano a slice vive per tutta la chiamata, che le
    // legge soltanto; descrizione, riservato e richiesta all'utente sono nulli (sono
    // facoltativi e `CRYPTPROTECT_UI_FORBIDDEN` vieta le finestre); `out.blob` è un
    // blob valido dove la DPAPI scrive il suo buffer, che `Returned` libera.
    let ok = unsafe {
        CryptProtectData(
            &input,
            ptr::null(),
            &entropy,
            ptr::null(),
            ptr::null(),
            CRYPTPROTECT_UI_FORBIDDEN,
            &mut out.blob,
        )
    };
    if ok == 0 {
        return Err(io::Error::last_os_error());
    }
    Ok(out.to_vec())
}

/// Decifra quello che `protect` ha cifrato, per lo stesso utente di Windows.
pub fn unprotect(sealed: &[u8]) -> io::Result<Vec<u8>> {
    let input = blob(sealed)?;
    let entropy = blob(ENTROPY)?;
    let mut out = Returned::empty(true);
    // SAFETY: come in `protect`; in più la descrizione salvata non si chiede
    // (puntatore nullo), così la DPAPI non alloca nient'altro da liberare.
    let ok = unsafe {
        CryptUnprotectData(
            &input,
            ptr::null_mut(),
            &entropy,
            ptr::null(),
            ptr::null(),
            CRYPTPROTECT_UI_FORBIDDEN,
            &mut out.blob,
        )
    };
    if ok == 0 {
        return Err(io::Error::last_os_error());
    }
    Ok(out.to_vec())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Una stringa finta e diversa a ogni prova, solo in memoria.
    fn dummy() -> String {
        let nanos = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map_or(0, |d| d.as_nanos());
        format!("PROVA-FINTA-{nanos:x}")
    }

    #[test]
    fn a_round_trip_gives_back_the_same_bytes() {
        let plain = dummy();
        let sealed = protect(plain.as_bytes()).expect("cifratura");
        assert!(
            !sealed.windows(plain.len()).any(|w| w == plain.as_bytes()),
            "il testo in chiaro sta nel cifrato"
        );
        let back = unprotect(&sealed).expect("decifratura");
        assert!(back == plain.as_bytes(), "il testo decifrato è diverso");
    }

    #[test]
    fn a_damaged_blob_is_an_error_not_a_crash() {
        let mut sealed = protect(dummy().as_bytes()).expect("cifratura");
        let last = sealed.len() - 1;
        sealed[last] ^= 0xFF;
        assert!(unprotect(&sealed).is_err());
        assert!(unprotect(b"non e' un blob").is_err());
        assert!(unprotect(&[]).is_err());
    }
}
