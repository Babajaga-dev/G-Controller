//! Le richieste delle tessere con WinHTTP (spec §9.7): HTTPS con il TLS e i
//! certificati di Windows, il proxy automatico di sistema, nessun reindirizzamento
//! seguito, nessun biscotto, tempi e corpo limitati. È l'unico file delle tessere
//! con `unsafe`; ogni blocco ha il suo commento `// SAFETY:`. Le funzioni pure
//! (percorso sul filo, stringhe larghe, stato, intestazioni unite) hanno le loro
//! prove; nessuna prova apre una connessione.

use std::ffi::c_void;
use std::ptr;
use std::time::{Duration, Instant};

use windows_sys::Win32::Foundation::{GetLastError, ERROR_INSUFFICIENT_BUFFER};
use windows_sys::Win32::Networking::WinHttp::{
    WinHttpAddRequestHeaders, WinHttpCloseHandle, WinHttpConnect, WinHttpOpen, WinHttpOpenRequest,
    WinHttpQueryDataAvailable, WinHttpQueryHeaders, WinHttpReadData, WinHttpReceiveResponse,
    WinHttpSendRequest, WinHttpSetOption, WinHttpSetTimeouts, ERROR_WINHTTP_HEADER_NOT_FOUND,
    INTERNET_DEFAULT_HTTPS_PORT, WINHTTP_ACCESS_TYPE_AUTOMATIC_PROXY, WINHTTP_ADDREQ_FLAG_ADD,
    WINHTTP_DISABLE_COOKIES, WINHTTP_FLAG_SECURE, WINHTTP_OPTION_DISABLE_FEATURE,
    WINHTTP_OPTION_REDIRECT_POLICY, WINHTTP_OPTION_REDIRECT_POLICY_NEVER, WINHTTP_QUERY_AGE,
    WINHTTP_QUERY_CACHE_CONTROL, WINHTTP_QUERY_CONTENT_TYPE, WINHTTP_QUERY_DATE,
    WINHTTP_QUERY_ETAG, WINHTTP_QUERY_EXPIRES, WINHTTP_QUERY_FLAG_NUMBER,
    WINHTTP_QUERY_STATUS_CODE,
};

use super::{zero_string, FetchError, Secret, TileFetch, TileRequest, TileResponse, USER_AGENT};

/// Il corpo più grande accettato (spec §9.7).
const BODY_MAX: usize = 2 * 1024 * 1024;
/// La riga d'intestazione più lunga che si legge: oltre, la risposta non si usa.
const HEADER_MAX_BYTES: u32 = 8 * 1024;
/// Quante righe della stessa intestazione si leggono al più.
const HEADER_MAX_LINES: u32 = 32;
/// Tempi in millisecondi: risoluzione del nome, collegamento, invio, risposta.
const RESOLVE_MS: i32 = 5_000;
const CONNECT_MS: i32 = 5_000;
const SEND_MS: i32 = 5_000;
const RECEIVE_MS: i32 = 10_000;
/// Il tempo totale di una richiesta, dal collegamento all'ultimo byte del corpo.
/// Senza un totale un servizio che manda un byte ogni 9 s terrebbe la richiesta
/// aperta fino ai 2 MB. Prima di ogni chiamata che aspetta (invio, risposta, byte
/// pronti) l'attesa di WinHTTP si porta al minore fra la sua e il tempo che manca
/// (`capped_ms`), e dopo la scadenza non parte nessuna chiamata: ogni attesa finisce
/// quindi entro la scadenza. Non è contato il collegamento a più indirizzi dentro
/// l'invio, dove `CONNECT_MS` vale per ogni indirizzo provato e WinHTTP non lascia
/// vedere i tentativi.
const REQUEST_MAX: Duration = Duration::from_secs(30);

/// Una maniglia di WinHTTP, chiusa in `Drop`.
struct Handle(*mut c_void);

impl Handle {
    fn new(raw: *mut c_void) -> Option<Handle> {
        (!raw.is_null()).then_some(Handle(raw))
    }
}

impl Drop for Handle {
    fn drop(&mut self) {
        // SAFETY: `self.0` è una maniglia non nulla data da WinHTTP e mai chiusa
        // prima: `Handle` è l'unico proprietario e la chiude una volta sola.
        unsafe { WinHttpCloseHandle(self.0) };
    }
}

/// Una sessione WinHTTP: una per thread di rete.
pub(super) struct WinHttp {
    session: Handle,
}

// SAFETY: le maniglie di WinHTTP si possono usare da qualunque thread (la sessione
// è sincrona, senza callback); `WinHttp` si sposta nel suo thread di rete e lì
// resta, senza condivisioni.
unsafe impl Send for WinHttp {}

impl WinHttp {
    /// Apre la sessione con `USER_AGENT`, il proxy automatico e i tempi; `None` se
    /// non si apre. Nessuna connessione parte qui.
    pub(super) fn open() -> Option<WinHttp> {
        let agent = wide(USER_AGENT);
        // SAFETY: `agent` è una stringa larga chiusa da 0 viva per tutta la
        // chiamata; proxy e liste d'esclusione nulli sono ammessi con il proxy
        // automatico.
        let raw = unsafe {
            WinHttpOpen(
                agent.as_ptr(),
                WINHTTP_ACCESS_TYPE_AUTOMATIC_PROXY,
                ptr::null(),
                ptr::null(),
                0,
            )
        };
        let session = Handle::new(raw)?;
        // SAFETY: `session.0` è una sessione aperta qui sopra.
        let ok =
            unsafe { WinHttpSetTimeouts(session.0, RESOLVE_MS, CONNECT_MS, SEND_MS, RECEIVE_MS) };
        (ok != 0).then_some(WinHttp { session })
    }

    fn fetch(&mut self, req: &TileRequest) -> Result<TileResponse, FetchError> {
        let deadline = Instant::now() + REQUEST_MAX;
        let host = wide(req.host);
        // SAFETY: la sessione è aperta; `host` è chiusa da 0 e viva per la chiamata.
        let raw = unsafe {
            WinHttpConnect(
                self.session.0,
                host.as_ptr(),
                INTERNET_DEFAULT_HTTPS_PORT,
                0,
            )
        };
        let connection = Handle::new(raw).ok_or(FetchError::Network)?;
        let request = open_request(&connection, &req.path, req.token.as_ref())?;
        if let Some(etag) = req.if_none_match.as_deref().filter(|e| header_safe(e)) {
            let line = wide(&format!("If-None-Match: {etag}\r\n"));
            // SAFETY: `request` è aperta; `line` è chiusa da 0 e `u32::MAX` (-1L)
            // dice a WinHTTP di misurarla da sé.
            let ok = unsafe {
                WinHttpAddRequestHeaders(
                    request.0,
                    line.as_ptr(),
                    u32::MAX,
                    WINHTTP_ADDREQ_FLAG_ADD,
                )
            };
            if ok == 0 {
                return Err(FetchError::Network);
            }
        }
        limit_waits(&request, deadline)?;
        // SAFETY: `request` è aperta; nessuna intestazione in più e nessun corpo.
        let sent = unsafe { WinHttpSendRequest(request.0, ptr::null(), 0, ptr::null(), 0, 0, 0) };
        if sent == 0 {
            return Err(FetchError::Network);
        }
        limit_waits(&request, deadline)?;
        // SAFETY: `request` è aperta e mandata; il secondo argomento è riservato.
        if unsafe { WinHttpReceiveResponse(request.0, ptr::null_mut()) } == 0 {
            return Err(FetchError::Network);
        }
        if Instant::now() >= deadline {
            return Err(FetchError::Network);
        }
        let status = status_code(&request).ok_or(FetchError::Network)?;
        classify(status)?;
        let response = TileResponse {
            status,
            content_type: header(&request, WINHTTP_QUERY_CONTENT_TYPE)?,
            cache_control: header(&request, WINHTTP_QUERY_CACHE_CONTROL)?,
            age: header(&request, WINHTTP_QUERY_AGE)?,
            etag: header(&request, WINHTTP_QUERY_ETAG)?,
            expires: header(&request, WINHTTP_QUERY_EXPIRES)?,
            date: header(&request, WINHTTP_QUERY_DATE)?,
            body: if status == 304 {
                Vec::new()
            } else {
                body(&request, deadline)?
            },
        };
        Ok(response)
    }
}

impl TileFetch for WinHttp {
    fn get(&mut self, req: &TileRequest) -> Result<TileResponse, FetchError> {
        self.fetch(req)
    }
}

/// Apre la richiesta GET in HTTPS sul percorso con il token, senza
/// reindirizzamenti né biscotti. Il percorso con il token esiste solo qui dentro e
/// si azzera subito dopo: WinHTTP ne tiene la sua copia per l'invio.
fn open_request(
    connection: &Handle,
    path: &str,
    token: Option<&Secret>,
) -> Result<Handle, FetchError> {
    let mut on_the_wire = wire_path(path, token);
    let mut object = wide(&on_the_wire);
    zero_string(&mut on_the_wire);
    let verb = wide("GET");
    // SAFETY: `connection` è aperta; verbo e percorso sono chiusi da 0 e vivi per
    // la chiamata; versione, referer e tipi accettati nulli valgono i predefiniti
    // (HTTP/1.1, nessun referer, nessun `Accept`).
    let raw = unsafe {
        WinHttpOpenRequest(
            connection.0,
            verb.as_ptr(),
            object.as_ptr(),
            ptr::null(),
            ptr::null(),
            ptr::null(),
            WINHTTP_FLAG_SECURE,
        )
    };
    object.fill(0);
    std::hint::black_box(&object);
    let request = Handle::new(raw).ok_or(FetchError::Network)?;
    set_u32(
        &request,
        WINHTTP_OPTION_REDIRECT_POLICY,
        WINHTTP_OPTION_REDIRECT_POLICY_NEVER,
    )?;
    set_u32(
        &request,
        WINHTTP_OPTION_DISABLE_FEATURE,
        WINHTTP_DISABLE_COOKIES,
    )?;
    Ok(request)
}

/// Una opzione numerica su una richiesta aperta.
fn set_u32(request: &Handle, option: u32, value: u32) -> Result<(), FetchError> {
    // SAFETY: `request` è aperta; il buffer è un `u32` vivo per la chiamata, con la
    // sua misura.
    let ok = unsafe {
        WinHttpSetOption(
            request.0,
            option,
            ptr::from_ref(&value).cast(),
            size_of::<u32>() as u32,
        )
    };
    if ok == 0 {
        Err(FetchError::Network)
    } else {
        Ok(())
    }
}

/// Lo stato HTTP della risposta.
fn status_code(request: &Handle) -> Option<u16> {
    let mut status: u32 = 0;
    let mut len = size_of::<u32>() as u32;
    // SAFETY: `request` ha ricevuto la risposta; con `FLAG_NUMBER` WinHTTP scrive
    // un `u32` nel buffer di `len` byte; nome e indice nulli sono ammessi.
    let ok = unsafe {
        WinHttpQueryHeaders(
            request.0,
            WINHTTP_QUERY_STATUS_CODE | WINHTTP_QUERY_FLAG_NUMBER,
            ptr::null(),
            ptr::from_mut(&mut status).cast(),
            &mut len,
            ptr::null_mut(),
        )
    };
    if ok == 0 {
        return None;
    }
    u16::try_from(status).ok()
}

/// Tutte le righe di un'intestazione, unite con «, »; `Ok(None)` se manca.
/// Una riga troppo lunga, troppe righe o una lettura che non riesce rendono la
/// risposta inutilizzabile (`Network`): meglio niente che un'intestazione a metà.
fn header(request: &Handle, query: u32) -> Result<Option<String>, FetchError> {
    let mut lines = Vec::new();
    let mut index: u32 = 0;
    loop {
        if lines.len() as u32 >= HEADER_MAX_LINES {
            return Err(FetchError::Network);
        }
        let mut len: u32 = 0;
        let before = index;
        // SAFETY: `request` ha ricevuto la risposta; un buffer nullo con misura 0
        // chiede solo la misura, scritta in `len`; `index` è un `u32` vivo.
        let ok = unsafe {
            WinHttpQueryHeaders(
                request.0,
                query,
                ptr::null(),
                ptr::null_mut(),
                &mut len,
                &mut index,
            )
        };
        // SAFETY: nessun argomento; legge l'errore di questo thread.
        let error = unsafe { GetLastError() };
        if ok != 0 {
            // Una riga vuota: niente da leggere.
            if index == before {
                return Err(FetchError::Network);
            }
            continue;
        }
        if error == ERROR_WINHTTP_HEADER_NOT_FOUND {
            break;
        }
        if error != ERROR_INSUFFICIENT_BUFFER || len == 0 || len > HEADER_MAX_BYTES {
            return Err(FetchError::Network);
        }
        let mut buffer = vec![0u16; (len as usize).div_ceil(2)];
        // SAFETY: `buffer` ha almeno `len` byte, vivi per la chiamata; WinHTTP
        // scrive al più `len` byte e mette in `len` quelli scritti senza lo 0.
        let ok = unsafe {
            WinHttpQueryHeaders(
                request.0,
                query,
                ptr::null(),
                buffer.as_mut_ptr().cast(),
                &mut len,
                &mut index,
            )
        };
        if ok == 0 || index == before {
            return Err(FetchError::Network);
        }
        let chars = (len as usize / 2).min(buffer.len());
        let line = buffer.get(..chars).ok_or(FetchError::Network)?;
        lines.push(String::from_utf16(line).map_err(|_| FetchError::Network)?);
    }
    Ok(join_lines(&lines))
}

/// Il corpo, al più `BODY_MAX` byte.
fn body(request: &Handle, deadline: Instant) -> Result<Vec<u8>, FetchError> {
    let mut available = || {
        limit_waits(request, deadline)?;
        let mut n: u32 = 0;
        // SAFETY: `request` ha ricevuto la risposta; `n` è un `u32` vivo.
        if unsafe { WinHttpQueryDataAvailable(request.0, &mut n) } == 0 {
            return Err(FetchError::Network);
        }
        Ok(n)
    };
    let mut read = |chunk: &mut [u8]| {
        let len = u32::try_from(chunk.len()).map_err(|_| FetchError::Network)?;
        let mut n: u32 = 0;
        // SAFETY: `chunk` ha `len` byte scrivibili, vivi per la chiamata; WinHTTP
        // ne scrive al più tanti e mette in `n` quanti.
        if unsafe { WinHttpReadData(request.0, chunk.as_mut_ptr().cast(), len, &mut n) } == 0 {
            return Err(FetchError::Network);
        }
        Ok(n)
    };
    read_body(deadline, &Instant::now, &mut available, &mut read)
}

/// Le attese di WinHTTP di questa richiesta, ognuna al minore fra la sua e il tempo
/// che manca alla scadenza; a scadenza passata, errore di rete.
fn limit_waits(request: &Handle, deadline: Instant) -> Result<(), FetchError> {
    let left = deadline.saturating_duration_since(Instant::now());
    if left.is_zero() {
        return Err(FetchError::Network);
    }
    // SAFETY: `request` è una richiesta aperta.
    let ok = unsafe {
        WinHttpSetTimeouts(
            request.0,
            capped_ms(RESOLVE_MS, left),
            capped_ms(CONNECT_MS, left),
            capped_ms(SEND_MS, left),
            capped_ms(RECEIVE_MS, left),
        )
    };
    if ok == 0 {
        return Err(FetchError::Network);
    }
    Ok(())
}

/// L'attesa `own_ms` ridotta al tempo che manca; mai 0, che in WinHTTP vuol dire
/// «senza limite».
fn capped_ms(own_ms: i32, left: Duration) -> i32 {
    let left_ms = i32::try_from(left.as_millis()).unwrap_or(i32::MAX);
    own_ms.min(left_ms).max(1)
}

/// Il ciclo del corpo, senza WinHTTP: `available` dice quanti byte sono pronti
/// (0 = fine), `read` li copia nel pezzo dato e dice quanti.
fn read_body(
    deadline: Instant,
    now: &dyn Fn() -> Instant,
    available: &mut dyn FnMut() -> Result<u32, FetchError>,
    read: &mut dyn FnMut(&mut [u8]) -> Result<u32, FetchError>,
) -> Result<Vec<u8>, FetchError> {
    let mut out = Vec::new();
    loop {
        if now() >= deadline {
            return Err(FetchError::Network);
        }
        let ready = available()? as usize;
        if ready == 0 {
            return Ok(out);
        }
        if ready > BODY_MAX - out.len() {
            return Err(FetchError::TooLarge);
        }
        let start = out.len();
        out.resize(start + ready, 0);
        let chunk = out.get_mut(start..).ok_or(FetchError::Network)?;
        let got = read(chunk)? as usize;
        out.truncate(start + got.min(ready));
        if got == 0 {
            return Ok(out);
        }
    }
}

/// Il percorso che va sul filo: quello della tessera e, per Esri, `?token=` con la
/// chiave scritta in percentuali fuori dai caratteri non riservati (RFC 3986 §2.3),
/// così un `+` o un `/` della chiave non cambiano significato. Il buffer nasce
/// della misura finale (ogni byte della chiave ne prende al più 3) e non ricresce
/// mai: nessuna copia della chiave resta in un buffer lasciato senza azzerarlo.
fn wire_path(path: &str, token: Option<&Secret>) -> String {
    let token = token.map(Secret::expose);
    let room = token.map_or(0, |k| "?token=".len() + 3 * k.len());
    let mut out = String::with_capacity(path.len() + room);
    out.push_str(path);
    if let Some(token) = token {
        out.push_str("?token=");
        for b in token.bytes() {
            if b.is_ascii_alphanumeric() || matches!(b, b'-' | b'.' | b'_' | b'~') {
                out.push(char::from(b));
            } else {
                out.push('%');
                out.push(hex_digit(b >> 4));
                out.push(hex_digit(b & 0x0f));
            }
        }
    }
    out
}

/// La cifra esadecimale maiuscola di un mezzo byte (0-15).
fn hex_digit(n: u8) -> char {
    char::from(if n < 10 { b'0' + n } else { b'A' + (n - 10) })
}

/// Una stringa larga (UTF-16) chiusa da 0, come la vogliono le API di Windows. Le
/// unità UTF-16 non sono più dei byte UTF-8: il buffer nasce della misura finale e
/// non ricresce (per il percorso con la chiave, che poi si azzera).
fn wide(s: &str) -> Vec<u16> {
    let mut out = Vec::with_capacity(s.len() + 1);
    out.extend(s.encode_utf16());
    out.push(0);
    out
}

/// Uno stato che non si usa come risposta: ogni 3xx tranne il 304 è un
/// reindirizzamento, e non si segue mai (la chiave non deve arrivare altrove).
fn classify(status: u16) -> Result<(), FetchError> {
    match status {
        304 => Ok(()),
        300..=399 => Err(FetchError::Redirect(status)),
        _ => Ok(()),
    }
}

/// Le righe della stessa intestazione unite con «, » (RFC 9110 §5.3); `None` senza
/// righe.
fn join_lines(lines: &[String]) -> Option<String> {
    (!lines.is_empty()).then(|| lines.join(", "))
}

/// Un valore che si può mettere in una riga d'intestazione: solo ASCII visibile e
/// spazi, niente a capo.
fn header_safe(value: &str) -> bool {
    !value.is_empty() && value.bytes().all(|b| b == b' ' || b.is_ascii_graphic())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_token_is_appended_only_to_the_wire_path() {
        let path = "/arcgis/rest/services/World_Imagery/MapServer/tile/17/3/5".to_owned();
        let token = Secret::new("chiave-di-prova".to_owned());
        let wire = wire_path(&path, Some(&token));
        assert_eq!(wire, format!("{path}?token=chiave-di-prova"));
        assert!(!path.contains("chiave-di-prova"));
        assert_eq!(wire_path("/3/1/2.png", None), "/3/1/2.png");
        let odd = Secret::new("a+b/c=".to_owned());
        assert_eq!(wire_path("/t", Some(&odd)), "/t?token=a%2Bb%2Fc%3D");
    }

    /// Ogni attesa di WinHTTP si limita al tempo che manca alla scadenza, e non è
    /// mai 0 (nessun limite).
    #[test]
    fn waits_are_capped_by_the_time_left() {
        assert_eq!(capped_ms(RECEIVE_MS, Duration::from_secs(30)), RECEIVE_MS);
        assert_eq!(capped_ms(RECEIVE_MS, Duration::from_millis(2_500)), 2_500);
        assert_eq!(capped_ms(RECEIVE_MS, Duration::from_micros(10)), 1);
        assert_eq!(capped_ms(RECEIVE_MS, Duration::ZERO), 1);
        assert_eq!(capped_ms(5_000, Duration::from_secs(u64::MAX / 4)), 5_000);
    }

    /// Un corpo che arriva un byte ogni 9 s (tempo finto) finisce alla scadenza
    /// totale, non ai 2 MB.
    #[test]
    fn a_dripping_body_ends_at_the_deadline() {
        let start = Instant::now();
        let clock = std::cell::Cell::new(start);
        let deadline = start + REQUEST_MAX;
        let mut calls = 0u32;
        let mut available = || {
            clock.set(clock.get() + Duration::from_secs(9));
            Ok(1)
        };
        let mut read = |chunk: &mut [u8]| {
            calls += 1;
            chunk.fill(b'x');
            Ok(u32::try_from(chunk.len()).unwrap_or(0))
        };
        let got = read_body(deadline, &|| clock.get(), &mut available, &mut read);
        assert_eq!(got, Err(FetchError::Network));
        assert!(calls <= 4, "{calls}");
        // Un corpo normale si legge tutto.
        let left = std::cell::Cell::new(3u32);
        let mut available = || Ok(left.get());
        let mut read = |chunk: &mut [u8]| {
            chunk.fill(b'y');
            let n = u32::try_from(chunk.len()).unwrap_or(0);
            left.set(left.get() - n);
            Ok(n)
        };
        let body = read_body(deadline, &Instant::now, &mut available, &mut read);
        assert_eq!(body, Ok(b"yyy".to_vec()));
    }

    /// Il percorso con il token e la sua stringa larga si scrivono in un buffer
    /// della misura finale: nessuna ricrescita lascia copie della chiave.
    #[test]
    fn the_wire_path_never_reallocates() {
        let token = Secret::new("a+b/c=prova".to_owned());
        let path = "/arcgis/rest/services/World_Imagery/MapServer/tile/17/3/5";
        let wire = wire_path(path, Some(&token));
        assert_eq!(wire.capacity(), path.len() + 7 + 3 * token.expose().len());
        let w = wide(&wire);
        assert_eq!(w.capacity(), wire.len() + 1);
        assert_eq!(wire_path(path, None).capacity(), path.len());
    }

    #[test]
    fn wide_strings_end_with_a_zero() {
        assert_eq!(wide(""), vec![0]);
        assert_eq!(
            wide("GET"),
            vec![u16::from(b'G'), u16::from(b'E'), u16::from(b'T'), 0]
        );
        assert_eq!(wide("è").last(), Some(&0));
        assert_eq!(wide(USER_AGENT).iter().filter(|c| **c == 0).count(), 1);
    }

    #[test]
    fn a_304_is_a_response_not_a_redirect() {
        for s in [300, 301, 302, 303, 307, 308] {
            assert_eq!(classify(s), Err(FetchError::Redirect(s)));
        }
        for s in [200, 204, 304, 404, 429, 498] {
            assert_eq!(classify(s), Ok(()));
        }
    }

    #[test]
    fn header_lines_are_joined_with_a_comma() {
        assert_eq!(join_lines(&[]), None);
        assert_eq!(
            join_lines(&["max-age=60".to_owned()]).as_deref(),
            Some("max-age=60")
        );
        assert_eq!(
            join_lines(&["max-age=60".to_owned(), "no-store".to_owned()]).as_deref(),
            Some("max-age=60, no-store")
        );
    }

    #[test]
    fn only_safe_etags_reach_a_header_line() {
        assert!(header_safe("\"abc\""));
        assert!(header_safe("W/\"abc\""));
        assert!(!header_safe("\"a\"\r\nX: y"));
        assert!(!header_safe(""));
    }
}
